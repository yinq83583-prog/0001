#include "../src/libslic3r/GCode/LayerTimeSmooth.hpp"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <iostream>
#include <string>
#include <sstream>

using Slic3r::GCodeSmoothing::LayerTimeSmooth;
using Slic3r::GCodeSmoothing::LayerTimeSmoothConfig;
using Slic3r::GCodeSmoothing::LayerTimeSmoothReport;

static std::string layers(const std::string& role) {
    return "G21\nG94\nG90\nM83\nG92 X0 Y0 Z0 E0\n"
        ";LAYER_CHANGE\n;TYPE:" + role + "\nG1 X60 Y0 E2 F3600\n"
        ";LAYER_CHANGE\n;TYPE:" + role + "\nG1 X1260 Y0 E2 F3600\n"
        ";LAYER_CHANGE\n;TYPE:" + role + "\nG1 X1320 Y0 E2 F3600\n"
        ";TYPE:Travel\nG0 X1330 Y0\n";
}

static LayerTimeSmoothConfig settings() {
    LayerTimeSmoothConfig c;
    c.max_layer_variation_percent = 25;
    c.max_slowdown_percent = 60;
    c.min_speed_mm_s = 1;
    c.max_total_time_increase_percent = 50;
    c.quality_speed = 1;
    c.smooth_radius = 1;
    return c;
}

static bool changed_with(const std::string& role, const LayerTimeSmoothConfig& config) {
    std::string gcode = layers(role);
    LayerTimeSmoothReport report;
    const bool changed = LayerTimeSmooth::process(gcode, config, &report);
    assert(changed == (report.status == LayerTimeSmoothReport::Status::Processed));
    return changed;
}

// Generate one eligible move per physical layer with known ideal duration.
// A selected index may be made immutable through outer-wall protection.
static std::string duration_profile(const std::vector<double>& seconds, int protected_index = -1) {
    std::string gcode = "G21\nG94\nG90\nM83\nG92 X0 Y0 Z0 E0\n";
    double x = 0.0;
    for (std::size_t i = 0; i < seconds.size(); ++i) {
        x += seconds[i] * 60.0;
        gcode += ";LAYER_CHANGE\n;TYPE:";
        gcode += static_cast<int>(i) == protected_index ? "Outer wall\n" : "Inner wall\n";
        gcode += "G1 X" + std::to_string(x) + " Y0 E1 F3600\n";
    }
    return gcode;
}

static double curvature_energy(const std::vector<double>& seconds) {
    double score = 0.0;
    for (std::size_t i = 2; i < seconds.size(); ++i) {
        const double a = std::log(seconds[i - 1] / seconds[i - 2]);
        const double b = std::log(seconds[i] / seconds[i - 1]);
        score += (b - a) * (b - a);
    }
    return score;
}

int main() {
    LayerTimeSmoothReport report;

    // Protected outer walls: untouched by default, opt-in allows smoothing.
    auto c = settings();
    assert(!changed_with("Outer wall", c));
    c.preserve_outer_walls = false;
    assert(changed_with("Outer wall", c));

    // Adjustability for each feature is independent.
    c = settings();
    assert(changed_with("Inner wall", c));
    c.adjust_inner_walls = false;
    assert(!changed_with("Inner wall", c));
    c = settings();
    assert(changed_with("Sparse infill", c));
    c.adjust_infill = false;
    assert(!changed_with("Sparse infill", c));
    c = settings();
    assert(changed_with("Top surface", c));
    c.adjust_top_surface = false;
    assert(!changed_with("Top surface", c));
    c = settings();
    assert(!changed_with("Support material", c));
    c.adjust_support = true;
    assert(changed_with("Support material", c));
    c = settings();
    assert(!changed_with("Bridge infill", c));
    c.adjust_bridges = true;
    assert(changed_with("Bridge infill", c));

    // Enforce no slowdown and enforce an original-speed floor.
    c = settings();
    c.max_slowdown_percent = 0;
    assert(!changed_with("Inner wall", c));
    c = settings();
    c.min_speed_mm_s = 60; // all movements start at exactly 60 mm/s
    assert(!changed_with("Inner wall", c));

    // A transformed file is idempotent and obeys the total-time budget.
    c = settings();
    std::string gcode = layers("Inner wall");
    assert(LayerTimeSmooth::process(gcode, c, &report));
    assert(report.layers == 3);
    assert(report.changed_moves > 0);
    assert(report.time_after >= report.time_before);
    assert(report.time_after <= report.time_before * 1.50 + 0.01);
    assert(report.time_before_per_layer.size() == 3);
    assert(report.time_after_per_layer.size() == 3);
    assert(gcode.find("; LTS_V5_LAYER_INDEX=0 TIME_BEFORE_S=") != std::string::npos);
    assert(gcode.find("; LTS_V5_LAYER_INDEX=1 TIME_BEFORE_S=") != std::string::npos);
    assert(gcode.find("; LTS_V5_LAYER_INDEX=2 TIME_BEFORE_S=") != std::string::npos);
    const std::string processed = gcode;
    assert(!LayerTimeSmooth::process(gcode, c, &report));
    assert(report.status == LayerTimeSmoothReport::Status::AlreadyProcessed);
    assert(gcode == processed);

    // A user can suppress line-by-line reports without disabling smoothing.
    c.write_layer_report = false;
    std::string no_report = layers("Inner wall");
    assert(LayerTimeSmooth::process(no_report, c, &report));
    assert(no_report.find("LTS_V5_LAYER_INDEX") == std::string::npos);
    assert(no_report.find("LTS_V5_ESTIMATED_TIME_BEFORE") == std::string::npos);
    assert(no_report.find("LAYER_TIME_SMOOTH_V5_PROCESSED") != std::string::npos);
    c.write_layer_report = true;

    // Feed mode G93 (inverse-time) or G95 (per-revolution) is unsafe to
    // interpret as mm/min. Such input must remain byte-for-byte untouched.
    for (const std::string mode : {"G93", "G95"}) {
        std::string unsafe = mode + "\n" + layers("Inner wall");
        const std::string before = unsafe;
        assert(!LayerTimeSmooth::process(unsafe, c, &report));
        assert(report.status == LayerTimeSmoothReport::Status::Failed);
        assert(unsafe == before);
    }

    // CRLF lines must stay CRLF, including injected reports and restored feed.
    std::string windows = layers("Inner wall");
    for (std::size_t i = 0; i < windows.size(); ++i)
        if (windows[i] == '\n') { windows.insert(i, 1, '\r'); ++i; }
    assert(LayerTimeSmooth::process(windows, c, &report));
    assert(windows.find("\r\r\n") == std::string::npos);
    assert(windows.find("; LAYER_TIME_SMOOTH_V5_PROCESSED=1\r\n") != std::string::npos);


    // Severe (>10x) variation and a small budget still admit a useful
    // slowdown. Previously a fixed ratio-search ceiling skipped the file.
    c = settings();
    c.max_total_time_increase_percent = 0.5;
    std::string extreme =
        "G21\nG94\nG90\nM83\nG92 X0 Y0 Z0 E0\n"
        ";LAYER_CHANGE\n;TYPE:Inner wall\nG1 X60 Y0 E2 F3600\n"
        ";LAYER_CHANGE\n;TYPE:Inner wall\nG1 X12060 Y0 E2 F3600\n"
        ";LAYER_CHANGE\n;TYPE:Inner wall\nG1 X12120 Y0 E2 F3600\n";
    assert(LayerTimeSmooth::process(extreme, c, &report));
    assert(report.max_jump_after < report.max_jump_before);
    assert(report.time_after <= report.time_before * 1.005 + 0.01);

    // Layer-scale solving must honor distinct speed floors in one layer.
    c = settings();
    c.min_speed_mm_s = 20;
    std::string varied =
        "G21\nG94\nG90\nM83\nG92 X0 Y0 Z0 E0\n"
        ";LAYER_CHANGE\n;TYPE:Inner wall\nG1 X10 Y0 E1 F1200\nG1 X70 Y0 E1 F3600\nG1 X130 Y0 E1 F6000\n"
        ";LAYER_CHANGE\n;TYPE:Inner wall\nG1 X730 Y0 E4 F3600\n"
        ";LAYER_CHANGE\n;TYPE:Inner wall\nG1 X790 Y0 E1 F3600\n";
    assert(LayerTimeSmooth::process(varied, c, &report));
    assert(varied.find("G1 X10 Y0 E1 F1200") != std::string::npos);
    assert(report.max_jump_after <= report.max_jump_before);
    assert(report.time_after <= report.time_before * 1.50 + 0.01);

    // Bidirectional propagation across a long chain must not require
    // repeated full-length relaxation passes.
    c = settings();
    c.max_layer_variation_percent = 0;
    std::string long_chain = "G21\nG94\nG90\nM83\nG92 X0 Y0 Z0 E0\n";
    for (int i = 0; i < 2048; ++i) {
        long_chain += ";LAYER_CHANGE\n;TYPE:Inner wall\nG1 X";
        long_chain += std::to_string((i + 1) * 60 + (i >= 1024 ? 600 : 0));
        long_chain += " Y0 E1 F3600\n";
    }
    assert(LayerTimeSmooth::process(long_chain, c, &report));
    assert(report.layers == 2048);
    assert(report.max_jump_after <= report.max_jump_before);
    assert(report.time_after <= report.time_before * 1.50 + 0.01);

    // A real bidirectional ramp: do not blur the required correction away
    // at the short/long boundary or slow the long plateau unnecessarily.
    const std::vector<double> plateau = {10,10,10,10,10,10,10,
        20,20,20,20,20,20,10,10,10,10,10,10};
    c = settings();
    c.max_slowdown_percent = 70;
    c.max_total_time_increase_percent = 15;
    c.quality_speed = 0.5;
    c.smooth_radius = 1;
    auto primary = duration_profile(plateau);
    LayerTimeSmoothReport primary_report;
    assert(LayerTimeSmooth::process(primary, c, &primary_report));
    c.smooth_radius = 5;
    auto eased = duration_profile(plateau);
    assert(LayerTimeSmooth::process(eased, c, &report));
    assert(report.max_jump_after <= 0.25001);
    assert(report.time_after <= report.time_before * 1.15 + 0.01);
    assert(curvature_energy(report.time_after_per_layer) <
        0.85 * curvature_energy(primary_report.time_after_per_layer));
    for (std::size_t i = 7; i <= 12; ++i)
        assert(std::abs(report.time_after_per_layer[i] - 20.0) < 1e-6);

    // With a tight budget, prioritize local jumps rather than spending the
    // available time on broad easing. The previous blur produced >90% jumps.
    c.max_total_time_increase_percent = 5;
    c.quality_speed = 1;
    eased = duration_profile(plateau);
    assert(LayerTimeSmooth::process(eased, c, &report));
    assert(report.max_jump_after < 0.35);
    assert(report.time_after <= report.time_before * 1.05 + 0.01);
    c.smooth_radius = 1;
    primary = duration_profile(plateau);
    assert(LayerTimeSmooth::process(primary, c, &primary_report));
    assert(report.max_jump_after <= primary_report.max_jump_after + 1e-6);

    // No wasted time on an already uniform layer-time profile.
    c.smooth_radius = 10;
    auto uniform = duration_profile(std::vector<double>(50, 12.0));
    const auto uniform_before = uniform;
    assert(!LayerTimeSmooth::process(uniform, c, &report));
    assert(uniform == uniform_before);

    // The zero-strength center must remain unchanged and never induce new
    // excessive local jumps around a pinned layer.
    c.max_total_time_increase_percent = 20;
    c.smooth_radius = 5;
    c.manual_profile[31] = c.manual_profile[32] = 0;
    const std::vector<double> pinned = {10,10,20,10,10,20,10,10,10,20,10,10,10};
    auto constrained = duration_profile(pinned, 3);
    assert(LayerTimeSmooth::process(constrained, c, &report));
    assert(std::abs(report.time_after_per_layer[3] - pinned[3]) < 1e-6);
    assert(std::abs(report.time_after_per_layer[6] - pinned[6]) < 1e-6);
    for (std::size_t i = 1; i < pinned.size(); ++i) {
        const double before_ratio = std::max(pinned[i], pinned[i - 1]) /
            std::min(pinned[i], pinned[i - 1]);
        const auto& after = report.time_after_per_layer;
        const double after_ratio = std::max(after[i], after[i - 1]) /
            std::min(after[i], after[i - 1]);
        assert(after_ratio <= std::max(before_ratio, report.effective_layer_ratio) + 1e-5);
    }

    // Repeated mild bands: every neighboring jump is already below 25%,
    // but the visual transition is still striped. Large radius must
    // actively smooth this pattern without changing the user's limits.
    c = settings();
    c.max_slowdown_percent = 30;
    c.min_speed_mm_s = 18;
    c.max_total_time_increase_percent = 15;
    c.smooth_radius = 20;
    const std::vector<double> bands = {70,70,77,84.7,93.17,84.7,77,70,
        77,84.7,93.17,84.7,77,70,70};
    auto striped = duration_profile(bands);
    assert(LayerTimeSmooth::process(striped, c, &report));
    assert(report.max_jump_before < 0.25);
    assert(report.max_jump_after < report.max_jump_before);
    assert(curvature_energy(report.time_after_per_layer) <
        curvature_energy(report.time_before_per_layer));
    assert(report.time_after <= report.time_before * 1.15 + 0.01);

    // The ideal distance/feed profile is perfectly uniform. Native motion
    // timing exposes alternating immutable extra time (e.g. a tool-change
    // dwell or acceleration overhead) which the old solver could not see.
    const std::string multi = "G21\nG94\nG90\nM83\nG92 X0 Y0 Z0 E0\n"
        "; CHANGE_LAYER\n;TYPE:Inner wall\nG1 X600 Y0 E1 F3600\n"
        "; CHANGE_LAYER\n;TYPE:Inner wall\nG1 X1200 Y0 E1 F3600\nG4 S8\n"
        "; CHANGE_LAYER\n;TYPE:Inner wall\nG1 X1800 Y0 E1 F3600\n"
        "; CHANGE_LAYER\n;TYPE:Inner wall\nG1 X2400 Y0 E1 F3600\nG4 S8\n"
        "; CHANGE_LAYER\n;TYPE:Inner wall\nG1 X3000 Y0 E1 F3600\n";
    const auto mock_native = [](const std::string& code) {
        std::istringstream input(code);
        std::vector<double> result;
        std::string line;
        double feed = 3600.0;
        while (std::getline(input, line)) {
            if (line.rfind("G1 X", 0) == 0) {
                const auto pos = line.find(" F");
                if (pos != std::string::npos)
                    feed = std::stod(line.substr(pos + 2));
                result.push_back(36000.0 / feed);
            } else if (line == "G4 S8") {
                result.push_back(8.0);
            } else {
                result.push_back(0.0);
            }
        }
        return result;
    };
    c = settings();
    c.smooth_radius = 5;
    c.max_slowdown_percent = 60;
    c.max_total_time_increase_percent = 30;
    auto uncalibrated = multi;
    assert(!LayerTimeSmooth::process(uncalibrated, c, &report));
    assert(uncalibrated == multi);
    const auto native_before = mock_native(multi);
    auto calibrated = multi;
    assert(LayerTimeSmooth::process(calibrated, c, &report, &native_before));
    assert(report.native_timing_used && !report.native_timing_verified);
    assert(report.time_before_per_layer.size() == 5);
    assert(std::abs(report.time_before_per_layer[1] - 18.0) < 1e-6);
    assert(report.max_jump_after < report.max_jump_before);
    assert(calibrated.find("G4 S8\n") != std::string::npos);
    const auto actual = mock_native(calibrated);
    assert(LayerTimeSmooth::verify_native_result(calibrated, actual, c, report));
    assert(report.native_timing_verified);
    assert(calibrated.find("; LTS_V5_NATIVE_TIMING=1") != std::string::npos);
    assert(mock_native(calibrated).size() == actual.size());
    assert(report.max_jump_after <= 0.2501);
    assert(report.time_after <= report.time_before * 1.30 + 0.01);

    // A rerender with unexpectedly high planner timing must be rejected,
    // leaving the candidate bytes untouched for the caller to discard.
    auto over_budget = actual;
    for (double& seconds : over_budget)
        seconds *= 2.0;
    const auto before_validation = calibrated;
    assert(!LayerTimeSmooth::verify_native_result(calibrated, over_budget, c, report));
    assert(calibrated == before_validation);
    auto misaligned = multi;
    auto bad_timing = native_before;
    bad_timing.pop_back();
    assert(!LayerTimeSmooth::process(misaligned, c, &report, &bad_timing));
    assert(report.status == LayerTimeSmoothReport::Status::Failed);
    assert(misaligned == multi);

    std::cout << "Layer Time Smooth safety and feature tests passed\n";
}
