#ifndef SLA_ROTFINDER_HPP
#define SLA_ROTFINDER_HPP

#include <functional>
#include <array>
#include <vector>

#include <libslic3r/Point.hpp>
#include <utility>

namespace Slic3r {

class ModelObject;
class SLAPrintObject;
class TriangleMesh;
class DynamicPrintConfig;

namespace sla {

using RotOptimizeStatusCB = std::function<bool(int)>;

class RotOptimizeParams {
    float m_accuracy = 1.;
    const DynamicPrintConfig *m_print_config = nullptr;
    RotOptimizeStatusCB m_statuscb = [](int) { return true; };

public:

    RotOptimizeParams &accuracy(float a) { m_accuracy = a; return *this; }
    RotOptimizeParams &print_config(const DynamicPrintConfig *c)
    {
        m_print_config = c;
        return *this;
    }
    RotOptimizeParams &statucb(RotOptimizeStatusCB cb)
    {
        m_statuscb = std::move(cb);
        return *this;
    }

    float accuracy() const { return m_accuracy; }
    const DynamicPrintConfig * print_config() const { return m_print_config; }
    const RotOptimizeStatusCB &statuscb() const { return m_statuscb; }
};

/**
  * The function should find the best rotation for SLA upside down printing.
  *
  * @param modelobj The model object representing the 3d mesh.
  * @param accuracy The optimization accuracy from 0.0f to 1.0f. Currently,
  * the nlopt genetic optimizer is used and the number of iterations is
  * accuracy * 100000. This can change in the future.
  * @param statuscb A status indicator callback called with the int
  * argument spanning from 0 to 100. May not reach 100 if the optimization finds
  * an optimum before max iterations are reached. It should return a boolean
  * signaling if the operation may continue (true) or not (false). A status
  * value lower than 0 shall not update the status but still return a valid
  * continuation indicator.
  *
  * @return Returns the rotations around each axis (x, y, z)
  */
Vec2d find_best_misalignment_rotation(const ModelObject &modelobj,
                                      const RotOptimizeParams & = {});

Vec2d find_least_supports_rotation(const ModelObject &modelobj,
                                   const RotOptimizeParams & = {});

Vec2d find_min_z_height_rotation(const ModelObject &mo,
                                 const RotOptimizeParams &params = {});

// Read-only deterministic comparison of real physical selected-instance mesh.
// Downward-facing area is only a geometric support-risk proxy, not supports or suction simulation.
struct OrientationOption {
    Vec3d axis=Vec3d::UnitX();
    double radians=0.,height_mm=0.,downward_area_mm2=0.,xy_box_area_mm2=0.;
};
struct OrientationAdvice {
    std::array<OrientationOption,5> options; // current, low height, low downward area, balanced, example tilt
    size_t candidates=0,triangles=0,degenerate=0;
    bool evaluated=false,coarse=false,limited=false;
};
OrientationAdvice analyze_orientation_options(const TriangleMesh& mesh,const Transform3d& instance,
    size_t work_budget=40000000);
// Apply exactly one selected instance, leaving every sibling transform intact.
// Caller owns the editor snapshot and background refresh.
bool apply_orientation_option_to_instance(ModelObject& object,size_t instance_index,const OrientationOption& option,
    const Transform3d& expected_before);
// Compare real horizontal model-only section areas at sampled physical heights.
// Finite sampling does not establish the global peak or a separation force.
struct OrientationSectionOption { double peak_mm2=0.,mean_mm2=0.,peak_z_mm=0.; };
struct OrientationSectionAdvice {
    std::array<OrientationSectionOption,5> options;
    size_t samples_per_option=0,best_option=0;
    bool evaluated=false,limited=false,open_mesh=false;
};
OrientationSectionAdvice analyze_orientation_sections(const TriangleMesh& mesh,const Transform3d& instance,
    const OrientationAdvice& advice,size_t work_budget=12000000);

// Complete model-only mid-layer sections for a selected physical orientation.
// Nominal pitch and the truncated final interval are independent of printer settings.
struct OrientationLayerSection { double z_mm=0.,thickness_mm=0.,area_mm2=0.,uncovered_mm2=0.,island_mm2=0.; size_t islands=0; };
struct OrientationLayerProfile {
    std::vector<OrientationLayerSection> layers;
    size_t peak_layer=0,largest_change_layer=0;
    double peak_mm2=0.,largest_change_mm2=0.,volume_mm3=0.;
    size_t island_layers=0,island_regions=0,peak_island_layer=0;
    double peak_island_mm2=0.,peak_uncovered_mm2=0.;
    bool evaluated=false,limited=false,open_mesh=false,connectivity_evaluated=false,connectivity_limited=false;
};
OrientationLayerProfile analyze_orientation_layer_profile(const TriangleMesh& mesh,const Transform3d& instance,
    const OrientationOption& option,double pitch_mm,size_t work_budget=12000000,size_t contour_budget=2000000);

// Compare complete nominal layer profiles for all five physical orientations.
// All candidates must be evaluated; no claim about actual support/raft or exposure.
struct OrientationLayerRiskSummary {
    size_t layer_count=0,island_layers=0,island_regions=0;
    double peak_island_mm2=0.,peak_uncovered_mm2=0.,peak_mm2=0.;
};
struct OrientationLayerRiskComparison {
    std::array<OrientationLayerRiskSummary,5> options;
    size_t best_option=0;
    bool evaluated=false,limited=false;
};
OrientationLayerRiskComparison compare_orientation_layer_risks(const TriangleMesh& mesh,const Transform3d& instance,
    const OrientationAdvice& advice,double pitch_mm,size_t work_budget=12000000,size_t contour_budget=2000000);

} // namespace sla
} // namespace Slic3r

#endif // SLAROTFINDER_HPP
