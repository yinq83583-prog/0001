#ifndef SLIC3R_SLA_SUPPORT_BRUSH_HPP
#define SLIC3R_SLA_SUPPORT_BRUSH_HPP

#include <algorithm>
#include <cmath>
#include "SupportPoint.hpp"
#include "libslic3r/Geometry.hpp"

namespace Slic3r::sla {

// The viewport supplies an actual raycast contact in model coordinates.
// Distances are evaluated in physical print millimeters, including model
// scale and orientation. Existing point metadata stays unchanged.
inline bool support_brush_add(SupportPoints& points, const Vec3d& model_pos,
    const Transform3d& to_print, double spacing, double radius)
{
    if (!model_pos.allFinite() || !to_print.matrix().allFinite() ||
        !std::isfinite(spacing) || spacing <= 0. || !std::isfinite(radius) || radius <= 0.)
        return false;
    const Vec3d pos = to_print * model_pos;
    if (!pos.allFinite()) return false;
    for (const auto& point : points) {
        const double limit = std::max(spacing, radius + double(point.head_front_radius));
        if ((to_print * point.pos.cast<double>() - pos).squaredNorm() < limit * limit)
            return false;
    }
    points.emplace_back(model_pos.cast<float>(), float(radius), false);
    return true;
}

template<class Visible>
size_t support_brush_erase(SupportPoints& points, const Vec3d& model_pos,
    const Transform3d& to_print, double radius, Visible&& visible)
{
    if (!model_pos.allFinite() || !to_print.matrix().allFinite() ||
        !std::isfinite(radius) || radius <= 0. || points.size() <= 1)
        return 0;
    const Vec3d pos = to_print * model_pos;
    if (!pos.allFinite()) return 0;
    size_t removed = 0;
    const size_t max_removed = points.size() - 1; // use explicit clear/disable for all
    const auto end = std::remove_if(points.begin(), points.end(), [&](const SupportPoint& p) {
        if (removed >= max_removed ||
            (to_print * p.pos.cast<double>() - pos).squaredNorm() > radius * radius || !visible(p))
            return false;
        ++removed;
        return true;
    });
    points.erase(end, points.end());
    return removed;
}

// Closed screen-space region and perimeter sampling. The GUI raycasts every
// returned sample onto the selected visible model; this function cannot
// create a point through an empty hole, another object, or off the surface.
// A hard candidate budget avoids freezing on zoomed large selections.
struct SupportBrushRegionSamples {
    std::vector<Vec2d> positions;
    bool coarsened = false;
};

inline bool support_brush_region_contains(const std::vector<Vec2d>& polygon, const Vec2d& p)
{
    if (polygon.size() < 3 || !p.allFinite()) return false;
    bool inside = false;
    for (size_t i = 0, j = polygon.size()-1; i < polygon.size(); j = i++) {
        const Vec2d& a = polygon[j];
        const Vec2d& b = polygon[i];
        if ((a.y() > p.y()) != (b.y() > p.y()) &&
            p.x() < a.x() + (b.x()-a.x()) * (p.y()-a.y())/(b.y()-a.y()))
            inside = !inside;
    }
    return inside;
}

inline SupportBrushRegionSamples support_brush_region_samples(
    const std::vector<Vec2d>& path, bool perimeter, size_t budget = 4096)
{
    SupportBrushRegionSamples result;
    if (path.size() < 3 || budget < 3 ||
        std::any_of(path.begin(), path.end(), [](const Vec2d& p) { return !p.allFinite(); })) return result;
    // The captured coordinates are bounded to the actual wx canvas. Reject
    // malformed/synthetic values before conversions to sample counts.
    Vec2d lo = path.front(), hi = lo;
    for (const auto& p : path) { lo = lo.cwiseMin(p); hi = hi.cwiseMax(p); }
    const Vec2d span = hi - lo;
    if (!span.allFinite() || span.minCoeff() < 4. || span.maxCoeff() > 100000.) return result;
    constexpr double nominal = 5.;
    if (perimeter) {
        std::vector<double> length(path.size());
        double total = 0.;
        for (size_t i = 0; i < path.size(); ++i) {
            length[i] = (path[(i+1)%path.size()]-path[i]).norm();
            total += length[i];
        }
        if (!std::isfinite(total) || total < 12.) return result;
        const double desired = std::max(3., std::ceil(total/nominal));
        const size_t count = size_t(std::min(desired, double(budget)));
        result.coarsened = desired > double(budget);
        result.positions.reserve(count);
        size_t segment = 0;
        double offset = 0.;
        for (size_t i = 0; i < count; ++i) {
            const double distance = total * double(i) / double(count);
            while (segment+1 < path.size() && offset+length[segment] <= distance) {
                offset += length[segment]; ++segment;
            }
            if (length[segment] <= 1e-8) continue;
            const double t = std::clamp((distance-offset)/length[segment],0.,1.);
            result.positions.emplace_back(path[segment] + t*(path[(segment+1)%path.size()]-path[segment]));
        }
        return result;
    }
    // Fill only the odd/even interior, including concave outlines. Increase
    // the grid pitch only when the bounding grid exceeds the raycast budget.
    double pitch = nominal;
    auto count = [&] { return std::ceil(span.x()/pitch) * std::ceil(span.y()/pitch); };
    while (count() > double(budget)) { pitch *= 1.2; result.coarsened = true; }
    const size_t nx = size_t(std::ceil(span.x()/pitch)), ny = size_t(std::ceil(span.y()/pitch));
    result.positions.reserve(std::min(budget,nx*ny));
    // Place centers in equal-width cells instead of missing thin strips at
    // the last row/column when the bounding rectangle is not a pitch multiple.
    const double dx = span.x()/double(nx), dy = span.y()/double(ny);
    for (size_t y = 0; y < ny; ++y)
        for (size_t x = 0; x < nx; ++x) {
            const Vec2d p(lo.x()+(double(x)+0.5)*dx, lo.y()+(double(y)+0.5)*dy);
            if (support_brush_region_contains(path,p)) result.positions.push_back(p);
        }
    return result;
}

} // namespace Slic3r::sla
#endif
