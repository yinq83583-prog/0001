#include "LayerTimeSmooth.hpp"

#include <algorithm>
#include <cstddef>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <limits>
#include <map>
#include <numeric>
#include <iomanip>
#include <ios>
#include <regex>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

namespace Slic3r::GCodeSmoothing {
namespace {
struct LayerStats {
    double total = 0.0;
    double fixed = 0.0;
    double adjustable = 0.0;
    double max_adjustable_time = 0.0;
    std::size_t eligible = 0;
    std::vector<std::pair<double, double>> eligible_floors;
};
struct LayerSpan {
    std::size_t begin = 0;
    std::size_t end = 0;
};
struct Analysis {
    std::vector<LayerSpan> spans;
    std::vector<LayerStats> stats;
    std::vector<double> times;
    std::vector<int> line_to_layer;
    // Only allocated for native timing calibration. One entry per source line.
    std::vector<double> nominal_eligible;
    std::vector<double> native_adjustable;
};

double clampv(double value, double lo, double hi)
{
    return std::max(lo, std::min(hi, value));
}

std::string trim(std::string value)
{
    const auto first = std::find_if_not(value.begin(), value.end(),
        [](unsigned char c) { return std::isspace(c) != 0; });
    const auto last = std::find_if_not(value.rbegin(), value.rend(),
        [](unsigned char c) { return std::isspace(c) != 0; }).base();
    if (first >= last)
        return {};
    return std::string(first, last);
}

std::string lower_copy(std::string value)
{
    std::transform(value.begin(), value.end(), value.begin(),
        [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return value;
}

std::string code_part(const std::string& line)
{
    return line.substr(0, line.find(';'));
}

std::string comment_part(const std::string& line)
{
    const auto pos = line.find(';');
    return pos == std::string::npos ? std::string() : line.substr(pos);
}

std::string command(const std::string& code)
{
    std::istringstream input(trim(code));
    std::string result;
    input >> result;
    std::transform(result.begin(), result.end(), result.begin(),
        [](unsigned char c) { return static_cast<char>(std::toupper(c)); });
    return result;
}

bool is_linear_motion_command(const std::string& cmd)
{
    return cmd == "G0" || cmd == "G00" || cmd == "G1" || cmd == "G01";
}

bool is_arc_motion_command(const std::string& cmd)
{
    return cmd == "G2" || cmd == "G02" || cmd == "G3" || cmd == "G03";
}

std::map<char, double> words(const std::string& code)
{
    static const std::regex word_re(R"(([A-Za-z])\s*(-?(?:\d+(?:\.\d*)?|\.\d+)))");
    std::map<char, double> result;
    for (std::sregex_iterator it(code.begin(), code.end(), word_re), end; it != end; ++it) {
        const char key = static_cast<char>(std::toupper((*it)[1].str()[0]));
        result[key] = std::strtod((*it)[2].str().c_str(), nullptr);
    }
    return result;
}

bool is_layer_marker(const std::string& line)
{
    static const std::regex marker_re(
        R"(^\s*;\s*(?:LAYER_CHANGE\b|CHANGE_LAYER\b|LAYER\s*:\s*-?\d+))",
        std::regex::icase);
    return std::regex_search(line, marker_re);
}

bool parse_z_marker(const std::string& line, double& z)
{
    static const std::regex z_re(
        R"(^\s*;\s*(?:Z_HEIGHT|Z)\s*:\s*(-?\d+(?:\.\d+)?))",
        std::regex::icase);
    std::smatch match;
    if (!std::regex_search(line, match, z_re))
        return false;
    z = std::strtod(match[1].str().c_str(), nullptr);
    return true;
}

std::vector<LayerSpan> layer_spans(const std::vector<std::string>& lines)
{
    std::vector<std::size_t> starts;
    for (std::size_t i = 0; i < lines.size(); ++i)
        if (is_layer_marker(lines[i]))
            starts.push_back(i);

    if (starts.empty()) {
        double last_z = std::numeric_limits<double>::quiet_NaN();
        for (std::size_t i = 0; i < lines.size(); ++i) {
            double z = 0.0;
            if (!parse_z_marker(lines[i], z))
                continue;
            if (!std::isfinite(last_z) || std::abs(z - last_z) > 1e-6) {
                starts.push_back(i);
                last_z = z;
            }
        }
    }

    std::vector<LayerSpan> result;
    result.reserve(starts.size());
    for (std::size_t i = 0; i < starts.size(); ++i)
        result.push_back({starts[i], i + 1 < starts.size() ? starts[i + 1] : lines.size()});
    return result;
}

std::string extract_role(const std::string& line, const std::string& current)
{
    const auto semicolon = line.find(';');
    if (semicolon == std::string::npos)
        return current;
    const std::string comment = trim(line.substr(semicolon + 1));
    const std::string lower = lower_copy(comment);
    if (lower.rfind("type:", 0) == 0)
        return trim(comment.substr(5));
    static const std::regex feature_re(R"(^FEATURE\s*:\s*(.*?)\s*$)", std::regex::icase);
    std::smatch match;
    if (std::regex_match(comment, match, feature_re))
        return trim(match[1].str());
    return current;
}

bool role_allowed(const std::string& role, const LayerTimeSmoothConfig& config)
{
    std::string normalized = lower_copy(role);
    std::replace(normalized.begin(), normalized.end(), '_', ' ');
    if (normalized.find("prime tower") != std::string::npos ||
        normalized.find("wipe tower") != std::string::npos ||
        normalized.find("purge") != std::string::npos)
        return false;
    if (normalized.find("bridge") != std::string::npos ||
        normalized.find("overhang") != std::string::npos)
        return config.adjust_bridges;
    if (normalized.find("support") != std::string::npos)
        return config.adjust_support;
    if (normalized.find("gap fill") != std::string::npos ||
        normalized.find("gapfill") != std::string::npos)
        return config.adjust_gap_fill;
    if (normalized.find("top surface") != std::string::npos ||
        normalized.find("top solid") != std::string::npos ||
        normalized.find("ironing") != std::string::npos)
        return config.adjust_top_surface;
    if (normalized.find("outer wall") != std::string::npos ||
        normalized.find("external perimeter") != std::string::npos)
        return !config.preserve_outer_walls;
    if (normalized.find("inner wall") != std::string::npos ||
        normalized.find("internal perimeter") != std::string::npos ||
        normalized.find("perimeter") != std::string::npos)
        return config.adjust_inner_walls;
    if (normalized.find("infill") != std::string::npos ||
        normalized.find("solid infill") != std::string::npos ||
        normalized.find("internal solid") != std::string::npos ||
        normalized.find("sparse infill") != std::string::npos ||
        normalized.find("bottom surface") != std::string::npos)
        return config.adjust_infill;
    return false;
}

Analysis analyze_gcode(const std::vector<std::string>& lines, const LayerTimeSmoothConfig& config,
    const std::vector<double>* native_times = nullptr, const Analysis* calibration = nullptr)
{
    Analysis result;
    result.spans = layer_spans(lines);
    result.line_to_layer.assign(lines.size(), -1);
    if (result.spans.empty())
        return result;

    result.stats.resize(result.spans.size());
    if (native_times) {
        result.nominal_eligible.resize(lines.size(), 0.0);
        result.native_adjustable.resize(lines.size(), 0.0);
    }
    for (std::size_t li = 0; li < result.spans.size(); ++li)
        for (std::size_t line = result.spans[li].begin; line < result.spans[li].end; ++line)
            result.line_to_layer[line] = static_cast<int>(li);

    double x = std::numeric_limits<double>::quiet_NaN();
    double y = std::numeric_limits<double>::quiet_NaN();
    double z = std::numeric_limits<double>::quiet_NaN();
    int active_tool = 0;
    std::map<int, double> last_e_by_tool;
    bool absolute_xyz = true;
    bool absolute_e = true;
    double units = 1.0;
    double feed = 1800.0;
    std::string role;

    for (std::size_t index = 0; index < lines.size(); ++index) {
        const int layer_index = result.line_to_layer[index];
        // Import all time the native preview attributes to this line,
        // including retracts, arcs, tool changes, dwell and acceleration.
        // Non-extrusion time remains fixed, even on a short layer.
        const double native_duration = native_times ? (*native_times)[index] : 0.0;
        if (native_times && layer_index >= 0) {
            auto& stats = result.stats[static_cast<std::size_t>(layer_index)];
            stats.total += native_duration;
            stats.fixed += native_duration;
        }
        role = extract_role(lines[index], role);
        const std::string code = code_part(lines[index]);
        const std::string cmd = command(code);
        if (cmd.empty())
            continue;
        const auto parsed = words(code);

        if (cmd.size() > 1 && cmd.front() == 'T' &&
            std::all_of(cmd.begin() + 1, cmd.end(),
                [](unsigned char c) { return std::isdigit(c) != 0; })) {
            active_tool = std::atoi(cmd.c_str() + 1);
            continue;
        }

        if (cmd == "G90") { absolute_xyz = true; continue; }
        if (cmd == "G91") { absolute_xyz = false; continue; }
        if (cmd == "M82") { absolute_e = true; continue; }
        if (cmd == "M83") { absolute_e = false; continue; }
        if (cmd == "G20") { units = 25.4; continue; }
        if (cmd == "G21") { units = 1.0; continue; }
        if (cmd == "G92") {
            if (parsed.count('X')) x = parsed.at('X') * units;
            if (parsed.count('Y')) y = parsed.at('Y') * units;
            if (parsed.count('Z')) z = parsed.at('Z') * units;
            if (parsed.count('E')) last_e_by_tool[active_tool] = parsed.at('E') * units;
            continue;
        }
        const bool linear_motion = is_linear_motion_command(cmd);
        const bool arc_motion = is_arc_motion_command(cmd);
        if (!linear_motion && !arc_motion)
            continue;

        if (parsed.count('F'))
            feed = parsed.at('F') * units;

        const auto axis = [&](char key, double old) {
            if (!parsed.count(key))
                return old;
            const double value = parsed.at(key) * units;
            return absolute_xyz || !std::isfinite(old) ? value : old + value;
        };
        const double new_x = axis('X', x);
        const double new_y = axis('Y', y);
        const double new_z = axis('Z', z);
        double distance = 0.0;
        if (std::isfinite(x) && std::isfinite(y) &&
            std::isfinite(new_x) && std::isfinite(new_y)) {
            const double dx = new_x - x;
            const double dy = new_y - y;
            const double dz = std::isfinite(z) && std::isfinite(new_z) ? new_z - z : 0.0;
            distance = std::sqrt(dx * dx + dy * dy + dz * dz);
        }
        x = new_x;
        y = new_y;
        z = new_z;

        bool extrusion = false;
        if (parsed.count('E')) {
            const double extrusion_value = parsed.at('E') * units;
            auto last_e = last_e_by_tool.find(active_tool);
            const double delta = absolute_e ?
                (last_e != last_e_by_tool.end() && std::isfinite(last_e->second) ?
                    extrusion_value - last_e->second : extrusion_value) :
                extrusion_value;
            if (absolute_e)
                last_e_by_tool[active_tool] = extrusion_value;
            else if (last_e != last_e_by_tool.end() && std::isfinite(last_e->second))
                last_e->second += extrusion_value;
            extrusion = delta > 1e-8;
        }

        if (layer_index < 0 || distance <= 1e-8 || feed <= 1e-6)
            continue;

        LayerStats& stats = result.stats[static_cast<std::size_t>(layer_index)];
        const double nominal = distance / (feed / 60.0);
        const bool eligible = linear_motion && extrusion && role_allowed(role, config);
        double duration = nominal;
        if (native_times) {
            if (!eligible)
                continue;
            // Keep native overhead separate from the speed-responsive
            // motion component. A 30% feed reduction must not be
            // credited with slowing an entire toolchange or acceleration
            // delay by 30%.
            const double original_nominal = calibration ? calibration->nominal_eligible[index] : nominal;
            const double original_adjustable = calibration ? calibration->native_adjustable[index] :
                std::min(native_duration, nominal);
            duration = original_nominal > 1e-12 ?
                original_adjustable * nominal / original_nominal : 0.0;
            result.nominal_eligible[index] = nominal;
            result.native_adjustable[index] = duration;
            stats.fixed -= original_adjustable;
            stats.total += duration - original_adjustable;
            if (duration <= 1e-12)
                continue;
        } else {
            stats.total += duration;
        }
        if (eligible) {
            stats.adjustable += duration;
            ++stats.eligible;
            const double min_speed = config.keep_min_speed ? config.min_speed_mm_s : 1.0;
            const double min_allowed = std::min(feed,
                std::max(min_speed * 60.0,
                    feed * (1.0 - config.max_slowdown_percent / 100.0)));
            const double floor = clampv(min_allowed / feed, 0.01, 1.0);
            stats.eligible_floors.emplace_back(duration, floor);
            stats.max_adjustable_time += duration / floor;
        } else {
            stats.fixed += duration;
        }
    }

    result.times.reserve(result.stats.size());
    for (const LayerStats& stats : result.stats)
        result.times.push_back(std::max(stats.total, 0.001));
    return result;
}

std::vector<double> gaussian_smooth(const std::vector<double>& values, int radius)
{
    if (values.empty() || radius <= 1)
        return values;
    const double sigma = std::max(0.65, static_cast<double>(radius) / 2.0);
    const int half = std::max(1, static_cast<int>(std::ceil(static_cast<double>(radius) * 1.5)));
    // Gaussian weights depend only on the layer offset, not on the layer.
    std::vector<double> weights(static_cast<std::size_t>(half + 1));
    for (int d = 0; d <= half; ++d)
        weights[static_cast<std::size_t>(d)] = std::exp(-double(d * d) / (2.0 * sigma * sigma));
    std::vector<double> result(values.size(), 0.0);
    for (std::size_t i = 0; i < values.size(); ++i) {
        double total = 0.0;
        double weight_sum = 0.0;
        const int begin = std::max(0, static_cast<int>(i) - half);
        const int end = std::min(static_cast<int>(values.size()) - 1, static_cast<int>(i) + half);
        for (int j = begin; j <= end; ++j) {
            const double weight = weights[static_cast<std::size_t>(std::abs(j - static_cast<int>(i)))];
            total += values[static_cast<std::size_t>(j)] * weight;
            weight_sum += weight;
        }
        result[i] = total / std::max(weight_sum, 1e-12);
    }
    return result;
}

double profile_at(const std::vector<double>& profile, double position)
{
    if (profile.empty())
        return 1.0;
    const double p = clampv(position, 0.0, 1.0) * static_cast<double>(profile.size() - 1);
    const std::size_t low = static_cast<std::size_t>(std::floor(p));
    const std::size_t high = std::min(profile.size() - 1, low + 1);
    const double fraction = p - static_cast<double>(low);
    return clampv(profile[low] * (1.0 - fraction) + profile[high] * fraction, 0.0, 1.0);
}

// Bounds are built once and reused by the budget search. Work in physical
// seconds for the movement limits, and in log-time for smooth relative ramps.
struct TargetConstraints {
    std::vector<double> caps;
    std::vector<double> edge_ratio;
    std::vector<double> strength;
};

TargetConstraints target_constraints(const std::vector<double>& times,
    const std::vector<LayerStats>& stats, const LayerTimeSmoothConfig& config)
{
    TargetConstraints result;
    result.caps.reserve(times.size());
    result.edge_ratio.reserve(times.size() - 1);
    result.strength.reserve(times.size());
    for (std::size_t i = 0; i < times.size(); ++i) {
        const auto& layer = stats[i];
        const double strength = config.quality_speed * profile_at(config.manual_profile,
            static_cast<double>(i) / static_cast<double>(std::max<std::size_t>(1, times.size() - 1)));
        const double capacity = layer.adjustable > 1e-9 && layer.eligible != 0 ?
            std::max(0.0, layer.fixed + layer.max_adjustable_time - times[i]) : 0.0;
        // Zero profile is a hard protection. Intermediate strength limits
        // how much of the safe slowdown range may be used.
        result.strength.push_back(strength);
        result.caps.push_back(times[i] + strength * capacity);
        if (i != 0)
            result.edge_ratio.push_back(std::max(times[i], times[i - 1]) /
                std::min(times[i], times[i - 1]));
    }
    return result;
}

std::vector<double> local_safe_caps(const std::vector<double>& times,
    const TargetConstraints& bounds, double ratio)
{
    // If a neighboring layer is pinned by its speed floor or profile,
    // reducing another layer cannot create a larger local jump than the
    // original jump (or the budget-adjusted target). Propagate these upper
    // bounds both ways instead of dropping the entire smoothing operation.
    auto caps = bounds.caps;
    for (std::size_t i = 1; i < times.size(); ++i)
        caps[i] = std::max(times[i], std::min(caps[i],
            caps[i - 1] * std::max(ratio, bounds.edge_ratio[i - 1])));
    for (std::size_t i = times.size(); i > 1; --i)
        caps[i - 2] = std::max(times[i - 2], std::min(caps[i - 2],
            caps[i - 1] * std::max(ratio, bounds.edge_ratio[i - 2])));
    return caps;
}

std::vector<double> project_targets(const std::vector<double>& seed,
    const std::vector<double>& caps, double ratio)
{
    // Minimum slowdown envelope in both directions. Its time requirement
    // decreases monotonically with the allowed relative jump, allowing a
    // logarithmic budget search even on very tall models.
    std::vector<double> target = seed;
    for (std::size_t i = 1; i < target.size(); ++i)
        target[i] = std::max(target[i], std::min(caps[i], target[i - 1] / ratio));
    for (std::size_t i = target.size(); i > 1; --i)
        target[i - 2] = std::max(target[i - 2], std::min(caps[i - 2], target[i - 1] / ratio));
    return target;
}

double log_roughness(const std::vector<double>& times)
{
    // Penalize abrupt relative changes and abrupt changes of that slope.
    // The latter distinguishes a gradual ramp from a sawtooth.
    double score = 0.0;
    double previous = 0.0;
    for (std::size_t i = 1; i < times.size(); ++i) {
        const double slope = std::log(times[i] / times[i - 1]);
        score += slope * slope;
        if (i > 1) {
            const double curvature = slope - previous;
            score += 0.5 * curvature * curvature;
        }
        previous = slope;
    }
    return score;
}

std::vector<double> ease_targets(const std::vector<double>& times,
    const std::vector<double>& primary, const std::vector<double>& caps,
    const TargetConstraints& bounds, double ratio, const LayerTimeSmoothConfig& config)
{
    if (config.smooth_radius <= 1)
        return primary;
    std::vector<double> log_times;
    log_times.reserve(times.size());
    std::vector<double> log_gain;
    log_gain.reserve(times.size());
    bool changed = false;
    for (std::size_t i = 0; i < times.size(); ++i) {
        log_times.push_back(std::log(primary[i]));
        log_gain.push_back(std::max(0.0, log_times.back() - std::log(times[i])));
        changed = changed || primary[i] > times[i] + 1e-9;
    }
    if (!changed)
        return primary;

    // Blur the logarithmic time envelope, not added seconds. Lift only
    // its valleys so critical short layers retain the primary adjustment.
    // Limit the lift by the nearby correction to avoid slowing unrelated
    // plateaus, and fade toward zero when the budget is tight.
    const auto smoothed = gaussian_smooth(log_times, config.smooth_radius);
    const auto local_gain = gaussian_smooth(log_gain, config.smooth_radius);
    std::vector<double> eased = primary;
    for (std::size_t i = 0; i < times.size(); ++i) {
        if (local_gain[i] <= 1e-12 || bounds.strength[i] <= 0.0)
            continue;
        const double lift = std::min(2.0 * local_gain[i],
            std::max(0.0, smoothed[i] - log_times[i]));
        eased[i] = std::max(primary[i], std::min(caps[i],
            std::exp(log_times[i] + lift * bounds.strength[i])));
    }
    return project_targets(eased, caps, ratio);
}

struct ScaleResult {
    std::vector<double> scales;
    std::vector<double> targets;
    double effective_ratio = 1.0;
};

ScaleResult compute_layer_scales(
    const std::vector<double>& times, const std::vector<LayerStats>& stats,
    const LayerTimeSmoothConfig& config)
{
    const double ratio = 1.0 + config.max_layer_variation_percent / 100.0;
    const auto bounds = target_constraints(times, stats, config);
    ScaleResult result;
    result.targets = project_targets(times, bounds.caps, ratio);
    result.effective_ratio = ratio;

    const double baseline_total = std::accumulate(times.begin(), times.end(), 0.0);
    const double budget = baseline_total * config.max_total_time_increase_percent / 100.0;
    const auto added_time = [&](const std::vector<double>& target) {
        double extra = 0.0;
        for (std::size_t i = 0; i < times.size(); ++i)
            extra += std::max(0.0, target[i] - times[i]);
        return extra;
    };

    // First spend the budget on reducing the largest adjacent-layer jump.
    // Never relax that target merely to reserve time for cosmetic easing.
    if (added_time(result.targets) > budget + 1e-6) {
        double low = ratio;
        double high = ratio;
        for (double edge : bounds.edge_ratio)
            high = std::max(high, edge);
        for (int iteration = 0; iteration < 36; ++iteration) {
            const double mid = std::exp((std::log(low) + std::log(high)) / 2.0);
            const auto trial = project_targets(times, bounds.caps, mid);
            if (added_time(trial) <= budget)
                high = mid;
            else
                low = mid;
        }
        result.effective_ratio = high;
    }

    const auto caps = local_safe_caps(times, bounds, result.effective_ratio);
    result.targets = project_targets(times, caps, result.effective_ratio);

    // A 25% adjacent limit alone misses several successive 5-20%
    // changes: no individual step violates the limit, yet the preview
    // shows distinct bands. Use the remaining budget for a tighter
    // multiscale ramp, with a progressively smaller preferred change as
    // the smoothing radius increases. Then round its shoulders in log time.
    // Uniform plateaus have zero correction, and protected speed caps
    // remain hard constraints.
    const double remaining = std::max(0.0, budget - added_time(result.targets));
    if (config.smooth_radius > 1 && remaining > 1e-8) {
        const double preferred_ratio = std::pow(ratio,
            1.0 / std::sqrt(static_cast<double>(config.smooth_radius)));
        const auto ramp = project_targets(result.targets, caps,
            std::min(result.effective_ratio, preferred_ratio));
        auto eased = ease_targets(times, ramp, caps, bounds,
            std::min(result.effective_ratio, preferred_ratio), config);
        const double ease_cost = added_time(eased) - added_time(result.targets);
        if (ease_cost > 1e-8) {
            const double blend = std::min(1.0, remaining / ease_cost);
            for (std::size_t i = 0; i < times.size(); ++i)
                eased[i] = result.targets[i] + blend * (eased[i] - result.targets[i]);
            if (log_roughness(eased) < log_roughness(result.targets) - 1e-9)
                result.targets = std::move(eased);
        }
    }

    result.scales.reserve(times.size());
    for (std::size_t i = 0; i < times.size(); ++i) {
        const LayerStats& layer = stats[i];
        const double target = result.targets[i];
        if (layer.adjustable <= 1e-9 || layer.eligible == 0 || target <= times[i] + 1e-8) {
            result.scales.push_back(1.0);
            continue;
        }

        const double desired_time = std::max(target - layer.fixed, layer.adjustable);
        // The duration function is piecewise B/s + C where s is the
        // layer scale. Sort speed floors once and solve the exact interval
        // rather than scanning every extrusion move in 40 iterations.
        if (desired_time >= layer.max_adjustable_time - 1e-8) {
            const auto least_floor = std::min_element(layer.eligible_floors.begin(),
                layer.eligible_floors.end(), [](const auto& x, const auto& y) {
                    return x.second < y.second;
                });
            result.scales.push_back(least_floor->second);
            continue;
        }

        auto floors = layer.eligible_floors;
        std::sort(floors.begin(), floors.end(), [](const auto& x, const auto& y) {
            return x.second > y.second;
        });
        double active = layer.adjustable;
        double saturated = 0.0;
        double previous = 1.0;
        double scale = floors.back().second;
        for (std::size_t j = 0; j < floors.size();) {
            const double floor = floors[j].second;
            const double boundary_time = saturated + active / floor;
            if (desired_time <= boundary_time + 1e-10 && desired_time > saturated) {
                scale = clampv(active / (desired_time - saturated), floor, previous);
                break;
            }
            do {
                saturated += floors[j].first / floor;
                active -= floors[j].first;
                ++j;
            } while (j < floors.size() && floors[j].second == floor);
            previous = floor;
        }
        result.scales.push_back(scale);
    }
    return result;
}

std::string replace_feed(const std::string& code, double feed, double units)
{
    static const std::regex feed_re(R"(\b[Ff]\s*-?(?:\d+(?:\.\d*)?|\.\d+))");
    const bool trailing_cr = !code.empty() && code.back() == '\r';
    const std::string input = trailing_cr ? code.substr(0, code.size() - 1) : code;
    std::string output = std::regex_replace(input, feed_re, "");
    while (!output.empty() && std::isspace(static_cast<unsigned char>(output.back())) != 0)
        output.pop_back();
    // One decimal of F is too coarse for tight time budgets repeated
    // over thousands of layers (especially in G20 inch mode). Retain
    // sub-millimeter precision while keeping integral restores readable.
    std::ostringstream formatted;
    formatted << std::fixed << std::setprecision(6) << feed / units;
    std::string feed_text = formatted.str();
    while (feed_text.size() > 1 && feed_text.back() == '0' &&
        feed_text[feed_text.size() - 2] != '.')
        feed_text.pop_back();
    output += " F" + feed_text;
    if (trailing_cr)
        output += '\r';
    return output;
}

struct RewriteResult {
    std::vector<std::string> lines;
    std::size_t changed_moves = 0;
    std::size_t restored_moves = 0;
};

RewriteResult rewrite_gcode(
    const std::vector<std::string>& lines, const Analysis& analysis,
    const std::vector<double>& scales, const LayerTimeSmoothConfig& config)
{
    RewriteResult result;
    result.lines.reserve(lines.size());
    double x = std::numeric_limits<double>::quiet_NaN();
    double y = std::numeric_limits<double>::quiet_NaN();
    double z = std::numeric_limits<double>::quiet_NaN();
    int active_tool = 0;
    std::map<int, double> last_e_by_tool;
    bool absolute_xyz = true;
    bool absolute_e = true;
    double units = 1.0;
    double original_feed = 1800.0;
    double output_feed = 1800.0;
    std::string role;

    for (std::size_t index = 0; index < lines.size(); ++index) {
        const std::string& line = lines[index];
        role = extract_role(line, role);
        const std::string code = code_part(line);
        const std::string comment = comment_part(line);
        const std::string cmd = command(code);
        if (cmd.empty()) {
            result.lines.push_back(line);
            continue;
        }
        const auto parsed = words(code);

        if (cmd.size() > 1 && cmd.front() == 'T' &&
            std::all_of(cmd.begin() + 1, cmd.end(),
                [](unsigned char c) { return std::isdigit(c) != 0; })) {
            active_tool = std::atoi(cmd.c_str() + 1);
            result.lines.push_back(line);
            continue;
        }

        if (cmd == "G90") { absolute_xyz = true; result.lines.push_back(line); continue; }
        if (cmd == "G91") { absolute_xyz = false; result.lines.push_back(line); continue; }
        if (cmd == "M82") { absolute_e = true; result.lines.push_back(line); continue; }
        if (cmd == "M83") { absolute_e = false; result.lines.push_back(line); continue; }
        if (cmd == "G20") { units = 25.4; result.lines.push_back(line); continue; }
        if (cmd == "G21") { units = 1.0; result.lines.push_back(line); continue; }
        if (cmd == "G92") {
            if (parsed.count('X')) x = parsed.at('X') * units;
            if (parsed.count('Y')) y = parsed.at('Y') * units;
            if (parsed.count('Z')) z = parsed.at('Z') * units;
            if (parsed.count('E')) last_e_by_tool[active_tool] = parsed.at('E') * units;
            result.lines.push_back(line);
            continue;
        }
        const bool linear_motion = is_linear_motion_command(cmd);
        const bool arc_motion = is_arc_motion_command(cmd);
        if (!linear_motion && !arc_motion) {
            result.lines.push_back(line);
            continue;
        }

        if (parsed.count('F'))
            original_feed = parsed.at('F') * units;
        const auto axis = [&](char key, double old) {
            if (!parsed.count(key))
                return old;
            const double value = parsed.at(key) * units;
            return absolute_xyz || !std::isfinite(old) ? value : old + value;
        };
        const double new_x = axis('X', x);
        const double new_y = axis('Y', y);
        const double new_z = axis('Z', z);
        double distance = 0.0;
        if (std::isfinite(x) && std::isfinite(y) &&
            std::isfinite(new_x) && std::isfinite(new_y)) {
            const double dx = new_x - x;
            const double dy = new_y - y;
            const double dz = std::isfinite(z) && std::isfinite(new_z) ? new_z - z : 0.0;
            distance = std::sqrt(dx * dx + dy * dy + dz * dz);
        }
        x = new_x;
        y = new_y;
        z = new_z;

        bool extrusion = false;
        if (parsed.count('E')) {
            const double extrusion_value = parsed.at('E') * units;
            auto last_e = last_e_by_tool.find(active_tool);
            const double delta = absolute_e ?
                (last_e != last_e_by_tool.end() && std::isfinite(last_e->second) ?
                    extrusion_value - last_e->second : extrusion_value) :
                extrusion_value;
            if (absolute_e)
                last_e_by_tool[active_tool] = extrusion_value;
            else if (last_e != last_e_by_tool.end() && std::isfinite(last_e->second))
                last_e->second += extrusion_value;
            extrusion = delta > 1e-8;
        }

        const int layer_index = analysis.line_to_layer[index];
        const bool eligible = linear_motion && layer_index >= 0 && distance > 1e-8 && extrusion &&
            role_allowed(role, config) && original_feed > 0.0;
        double desired_feed = original_feed;
        if (eligible) {
            const double min_speed = config.keep_min_speed ? config.min_speed_mm_s : 1.0;
            const double min_allowed = std::min(original_feed,
                std::max(min_speed * 60.0,
                    original_feed * (1.0 - config.max_slowdown_percent / 100.0)));
            desired_feed = std::max(original_feed * scales[static_cast<std::size_t>(layer_index)], min_allowed);
        }

        if (eligible && desired_feed < original_feed - 0.05)
            ++result.changed_moves;
        if (!eligible && std::abs(desired_feed - output_feed) > 0.05)
            ++result.restored_moves;

        const bool has_feed_word = parsed.count('F') != 0;
        const bool need_write = std::abs(desired_feed - output_feed) > 0.05 ||
            (has_feed_word && std::abs(desired_feed - original_feed) > 0.05);
        if (need_write) {
            result.lines.push_back(replace_feed(code, desired_feed, units) + comment);
            output_feed = desired_feed;
        } else {
            result.lines.push_back(line);
            // Modal feed is what was actually emitted, not an unwritten
            // desired value. Otherwise tiny changes can accumulate.
            if (has_feed_word)
                output_feed = original_feed;
        }
    }
    return result;
}

double max_relative_jump(const std::vector<double>& values)
{
    double result = 0.0;
    for (std::size_t i = 1; i < values.size(); ++i)
        result = std::max(result, std::abs(values[i] - values[i - 1]) /
            std::max(1e-6, std::min(values[i], values[i - 1])));
    return result;
}

double sum_values(const std::vector<double>& values)
{
    return std::accumulate(values.begin(), values.end(), 0.0);
}

std::string join_lines(const std::vector<std::string>& lines, bool trailing_newline)
{
    std::string result;
    std::size_t size = trailing_newline ? 1 : 0;
    for (const std::string& line : lines)
        size += line.size() + 1;
    result.reserve(size);
    for (std::size_t i = 0; i < lines.size(); ++i) {
        result += lines[i];
        if (i + 1 < lines.size() || trailing_newline)
            result += '\n';
    }
    return result;
}
} // namespace

bool LayerTimeSmooth::process(
    std::string& gcode, const LayerTimeSmoothConfig& input, LayerTimeSmoothReport* report,
    const std::vector<double>* native_line_times)
{
    LayerTimeSmoothReport result;
    const auto finish = [&](LayerTimeSmoothReport::Status status, const std::string& message, bool changed = false) {
        result.status = status;
        result.message = message;
        if (report != nullptr)
            *report = result;
        return changed;
    };

    if (!input.enabled)
        return finish(LayerTimeSmoothReport::Status::Disabled, "Layer Time Smooth disabled.");
    if (gcode.find("LAYER_TIME_SMOOTH_V5_PROCESSED") != std::string::npos ||
        gcode.find("LAYER_TIME_SMOOTH_V521_NATIVE") != std::string::npos)
        return finish(LayerTimeSmoothReport::Status::AlreadyProcessed, "G-code already processed; skipped.");

    LayerTimeSmoothConfig config = input;
    config.max_slowdown_percent = clampv(config.max_slowdown_percent, 0.0, 70.0);
    config.min_speed_mm_s = clampv(config.min_speed_mm_s, 1.0, 100.0);
    config.max_total_time_increase_percent = clampv(config.max_total_time_increase_percent, 0.0, 50.0);
    config.max_layer_variation_percent = clampv(config.max_layer_variation_percent, 0.0, 100.0);
    config.quality_speed = clampv(config.quality_speed, 0.0, 1.0);
    config.smooth_radius = static_cast<int>(clampv(config.smooth_radius, 1.0, 20.0));
    if (config.manual_profile.size() != 64)
        config.manual_profile.assign(64, 1.0);
    for (double& value : config.manual_profile)
        value = clampv(value, 0.0, 1.0);

    // G93 and G95 change the physical meaning of F (inverse-time or
    // units/revolution). Rewriting these as mm/min could cause unsafe motion.
    // Refuse the entire file, even if G94 appears later, until the pipeline
    // explicitly models transitions between feed modes.
    {
        std::istringstream safety_input(gcode);
        std::string safety_line;
        while (std::getline(safety_input, safety_line)) {
            const std::string mode = command(code_part(safety_line));
            if (mode == "G93" || mode == "G95")
                return finish(LayerTimeSmoothReport::Status::Failed,
                    "Unsupported G93/G95 feedrate mode; G-code left unchanged.");
        }
    }

    const bool trailing_newline = !gcode.empty() && gcode.back() == '\n';
    std::vector<std::string> lines;
    std::istringstream input_stream(gcode);
    std::string line;
    while (std::getline(input_stream, line))
        lines.push_back(line);

    if (native_line_times && (native_line_times->size() != lines.size() ||
        std::any_of(native_line_times->begin(), native_line_times->end(),
            [](double t) { return !std::isfinite(t) || t < 0.0; })))
        return finish(LayerTimeSmoothReport::Status::Failed,
            "Native layer timing is not aligned with the G-code; unchanged.");
    const Analysis before = analyze_gcode(lines, config, native_line_times);
    if (before.spans.size() < 3)
        return finish(LayerTimeSmoothReport::Status::NoLayers,
            "Fewer than three reliable layer markers; G-code unchanged.");

    const ScaleResult scales = compute_layer_scales(before.times, before.stats, config);
    RewriteResult rewritten = rewrite_gcode(lines, before, scales.scales, config);
    if (rewritten.changed_moves == 0)
        return finish(LayerTimeSmoothReport::Status::NoChange,
            "No eligible extrusion moves could be safely slowed.");

    const Analysis after = analyze_gcode(rewritten.lines, config, native_line_times,
        native_line_times ? &before : nullptr);
    const double total_before = sum_values(before.times);
    const double total_after = sum_values(after.times);
    // Validate *rewritten* F words, not only theoretical layer targets.
    // Rounding and modal-feed restores must not silently exceed the configured
    // whole-print time budget. Reject on an unsafe estimate without modifying
    // the original G-code.
    const double budget_limit = total_before *
        (1.0 + config.max_total_time_increase_percent / 100.0);
    if (after.spans.size() != before.spans.size() ||
        !std::isfinite(total_before) || !std::isfinite(total_after) ||
        total_before <= 0.0 ||
        total_after > budget_limit + std::max(0.01, total_before * 1e-6))
        return finish(LayerTimeSmoothReport::Status::Failed,
            "Rewritten feedrates failed the layer-count or total-time budget check; G-code unchanged.");
    // Do not accept a rewrite that increases the worst adjacent-layer jump.
    // This can occur when feature protections leave a neighboring layer
    // with no adjustment capacity, or due to feedrate quantization.
    if (max_relative_jump(after.times) > max_relative_jump(before.times) + 1e-7)
        return finish(LayerTimeSmoothReport::Status::NoChange,
            "Smoothing would worsen the maximum adjacent-layer variation; G-code unchanged.");
    // Validate the local transition promises after rounding actual F words.
    // A single protected layer can make the requested global ratio
    // unreachable; do not let the rewrite worsen other nearby transitions.
    for (std::size_t i = 1; i < before.times.size(); ++i) {
        const double original_ratio = std::max(before.times[i], before.times[i - 1]) /
            std::min(before.times[i], before.times[i - 1]);
        const double rewritten_ratio = std::max(after.times[i], after.times[i - 1]) /
            std::min(after.times[i], after.times[i - 1]);
        const double allowed = std::max(original_ratio, scales.effective_ratio);
        if (rewritten_ratio > allowed + 1e-4 * allowed)
            return finish(LayerTimeSmoothReport::Status::NoChange,
                "A protected neighboring layer would have an excessive time transition; G-code unchanged.");
    }
    if (log_roughness(after.times) > log_roughness(before.times) + 1e-7)
        return finish(LayerTimeSmoothReport::Status::NoChange,
            "Smoothing would increase layer-time roughness; G-code unchanged.");
    result.layers = before.spans.size();
    result.changed_moves = rewritten.changed_moves;
    result.restored_moves = rewritten.restored_moves;
    result.time_before = total_before;
    result.time_after = total_after;
    result.time_before_per_layer = before.times;
    result.time_after_per_layer = after.times;
    result.max_jump_before = max_relative_jump(before.times);
    result.max_jump_after = max_relative_jump(after.times);
    result.effective_layer_ratio = scales.effective_ratio;
    result.scale_profile = scales.scales;

    const bool crlf = !lines.empty() && !lines[before.spans.front().begin].empty() &&
        lines[before.spans.front().begin].back() == '\r';
    const std::string line_suffix = crlf ? "\r" : "";
    std::vector<std::string> markers;
    markers.push_back("; LAYER_TIME_SMOOTH_V5_PROCESSED=1" + line_suffix);
    if (native_line_times)
        markers.push_back("; LTS_V5_NATIVE_TIMING=0" + line_suffix);
    if (config.write_layer_report) {
        std::ostringstream estimate;
        estimate << "; LTS_V5_ESTIMATED_TIME_BEFORE=" << std::fixed << std::setprecision(2)
                 << total_before << "s AFTER=" << total_after << "s" << line_suffix;
        markers.push_back(estimate.str());
    }
    std::ostringstream details;
    details << "; LTS_V5_LAYERS=" << before.spans.size()
            << " CHANGED_EXTRUSION_MOVES=" << rewritten.changed_moves
            << " RESTORE_FEED_MOVES=" << rewritten.restored_moves << line_suffix;
    markers.push_back(details.str());
    // Insert global metadata once and one record after each physical layer
    // marker. Build the output in a single pass: repeated vector::insert in
    // a multi-million-line G-code can become quadratic.
    std::vector<std::string> annotated;
    annotated.reserve(rewritten.lines.size() + markers.size() +
        (config.write_layer_report ? before.spans.size() : 0));
    std::size_t layer_index = 0;
    for (std::size_t i = 0; i < rewritten.lines.size(); ++i) {
        if (i == before.spans.front().begin)
            annotated.insert(annotated.end(), markers.begin(), markers.end());
        annotated.push_back(std::move(rewritten.lines[i]));
        if (layer_index < before.spans.size() && i == before.spans[layer_index].begin) {
            if (config.write_layer_report) {
                std::ostringstream entry;
                entry << "; LTS_V5_LAYER_INDEX=" << layer_index
                      << " TIME_BEFORE_S=" << std::fixed << std::setprecision(2)
                      << before.times[layer_index]
                      << " TIME_AFTER_S=" << after.times[layer_index]
                      << line_suffix;
                annotated.push_back(entry.str());
            }
            ++layer_index;
        }
    }
    rewritten.lines = std::move(annotated);

    std::ostringstream message;
    message << "V5.2.1 processed " << before.spans.size() << " layers; adjusted "
            << rewritten.changed_moves << " extrusion moves and restored "
            << rewritten.restored_moves << " non-target moves. Estimated time "
            << std::fixed << std::setprecision(1) << total_before << "s -> " << total_after
            << "s; maximum adjacent-layer variation "
            << result.max_jump_before * 100.0 << "% -> " << result.max_jump_after * 100.0 << "%.";
    const double requested_ratio = 1.0 + config.max_layer_variation_percent / 100.0;
    if (std::isfinite(scales.effective_ratio) &&
        scales.effective_ratio > requested_ratio + 1e-3) {
        message << " Total-time budget relaxed the target to "
                << (scales.effective_ratio - 1.0) * 100.0 << "%.";
    }
    if (result.max_jump_after > config.max_layer_variation_percent / 100.0 + 0.005)
        message << " Some layers remain above target due to the time budget, strength, profile or speed limits.";
    result.status = LayerTimeSmoothReport::Status::Processed;
    result.native_timing_used = native_line_times != nullptr;
    result.message = message.str();

    gcode = join_lines(rewritten.lines, trailing_newline);
    if (report != nullptr)
        *report = result;
    return true;
}

bool LayerTimeSmooth::verify_native_result(std::string& gcode,
    const std::vector<double>& native_line_times,
    const LayerTimeSmoothConfig& config, LayerTimeSmoothReport& report)
{
    report.native_timing_verified = false;
    if (!report.native_timing_used || report.time_before_per_layer.empty())
        return false;
    const bool trailing_newline = !gcode.empty() && gcode.back() == '\n';
    std::vector<std::string> lines;
    std::istringstream input(gcode);
    std::string line;
    while (std::getline(input, line))
        lines.push_back(line);

    const auto spans = layer_spans(lines);
    if (native_line_times.size() != lines.size() ||
        spans.size() != report.time_before_per_layer.size() ||
        std::any_of(native_line_times.begin(), native_line_times.end(),
            [](double t) { return !std::isfinite(t) || t < 0.0; })) {
        report.message = "Native preview timing could not be aligned; original G-code retained.";
        return false;
    }

    std::vector<double> after;
    after.reserve(spans.size());
    for (const auto& span : spans)
        after.push_back(std::max(0.001, std::accumulate(
            native_line_times.begin() + span.begin, native_line_times.begin() + span.end, 0.0)));

    const double total_before = sum_values(report.time_before_per_layer);
    const double total_after = sum_values(after);
    const double before_jump = max_relative_jump(report.time_before_per_layer);
    const double after_jump = max_relative_jump(after);
    const double rough_before = log_roughness(report.time_before_per_layer);
    const double rough_after = log_roughness(after);
    const double budget = total_before * clampv(config.max_total_time_increase_percent, 0.0, 50.0) / 100.0;
    // Check the actual motion times, not the idealized duration model.
    // A small floating point allowance is for the planner's float times.
    if (!std::isfinite(total_after) || total_before <= 0.0 ||
        total_after > total_before + budget + std::max(0.01, total_before * 1e-6)) {
        report.message = "Native preview exceeded the configured total time budget; candidate rejected.";
        return false;
    }
    if (after_jump > before_jump + 1e-5 || rough_after > rough_before + 1e-7) {
        report.message = "Native preview layer transitions became less uniform; candidate rejected.";
        return false;
    }
    const double requested_ratio = 1.0 + clampv(config.max_layer_variation_percent, 0.0, 100.0) / 100.0;
    const double allowed_ratio = std::max(requested_ratio, report.effective_layer_ratio);
    for (std::size_t i = 1; i < after.size(); ++i) {
        const auto& before = report.time_before_per_layer;
        const double old_ratio = std::max(before[i], before[i - 1]) /
            std::min(before[i], before[i - 1]);
        const double new_ratio = std::max(after[i], after[i - 1]) /
            std::min(after[i], after[i - 1]);
        // Native acceleration changes can affect the neighboring move.
        // Permit a small planning tolerance, not a new visible jump.
        if (new_ratio > std::max(old_ratio, allowed_ratio) + 0.01) {
            report.message = "Native preview introduced a new local layer-time jump; candidate rejected.";
            return false;
        }
    }

    report.time_before = total_before;
    report.time_after = total_after;
    report.time_after_per_layer = std::move(after);
    report.max_jump_before = before_jump;
    report.max_jump_after = after_jump;
    report.native_roughness_before = rough_before;
    report.native_roughness_after = rough_after;
    report.native_timing_verified = true;
    std::ostringstream message;
    message << "Native preview verified " << spans.size() << " layers; "
            << std::fixed << std::setprecision(1) << total_before << "s -> " << total_after
            << "s; maximum adjacent variation " << before_jump * 100.0 << "% -> "
            << after_jump * 100.0 << "%.";
    if (after_jump > requested_ratio - 1.0 + 0.005)
        message << " Remaining variation is limited by the permitted speed range, protected moves and time budget.";
    report.message = message.str();

    // Replace only timing comments, keeping every native line index intact.
    const std::string layer_prefix = "; LTS_V5_LAYER_INDEX=";
    for (auto& entry : lines) {
        const std::string suffix = !entry.empty() && entry.back() == '\r' ? "\r" : "";
        if (entry.rfind("; LTS_V5_NATIVE_TIMING=", 0) == 0) {
            entry = "; LTS_V5_NATIVE_TIMING=1" + suffix;
        } else if (entry.rfind("; LTS_V5_ESTIMATED_TIME_BEFORE=", 0) == 0) {
            std::ostringstream value;
            value << "; LTS_V5_ESTIMATED_TIME_BEFORE=" << std::fixed << std::setprecision(2)
                  << total_before << "s AFTER=" << total_after << "s";
            entry = value.str() + suffix;
        } else if (entry.rfind(layer_prefix, 0) == 0) {
            const auto index = static_cast<std::size_t>(std::strtoull(
                entry.c_str() + layer_prefix.size(), nullptr, 10));
            if (index < report.time_after_per_layer.size()) {
                std::ostringstream value;
                value << layer_prefix << index << " TIME_BEFORE_S=" << std::fixed << std::setprecision(2)
                      << report.time_before_per_layer[index] << " TIME_AFTER_S="
                      << report.time_after_per_layer[index];
                entry = value.str() + suffix;
            }
        }
    }
    gcode = join_lines(lines, trailing_newline);
    return true;
}

} // namespace Slic3r::GCodeSmoothing
