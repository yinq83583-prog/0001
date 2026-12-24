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
} // namespace Slic3r::sla
#endif
