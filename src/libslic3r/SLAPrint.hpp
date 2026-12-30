#ifndef slic3r_SLAPrint_hpp_
#define slic3r_SLAPrint_hpp_

#include <cstddef>
#include <cmath>
#include <algorithm>
#include <cstdint>
#include <limits>
#include <memory>
#include <functional>
#include <mutex>
#include <optional>
#include "ObjectID.hpp"
#include <vector>
#include "ExPolygon.hpp"
#include "TriangleMesh.hpp"
#include <type_traits>
#include "Config.hpp"
#include <string>
#include "Polygon.hpp"
#include <utility>
#include "PrintBase.hpp"
#include "PrintConfig.hpp"
#include "SLA/Hollowing.hpp"
#include "SLA/JobController.hpp"
#include "SLA/Pad.hpp"
#include "SLA/RasterBase.hpp"
#include "SLA/SupportPoint.hpp"
#include "SLA/SupportTree.hpp"
#include "Execution/ExecutionTBB.hpp"
#include "Point.hpp"
#include "MTUtils.hpp"
#include "Zipper.hpp"
#include "libslic3r.h"

namespace Slic3r {

enum SLAPrintStep : unsigned int {
    slapsMergeSlicesAndEval,
    slapsRasterize,
	slapsCount
};

enum SLAPrintObjectStep : unsigned int {
    slaposHollowing,
    slaposDrillHoles,
	slaposObjectSlice,
	slaposSupportPoints,
	slaposSupportTree,
	slaposPad,
    slaposSliceSupports,
	slaposCount
};

class SLAPrint;
class GLCanvas;

using _SLAPrintObjectBase =
    PrintObjectBaseWithState<SLAPrint, SLAPrintObjectStep, slaposCount>;

// Layers according to quantized height levels. This will be consumed by
// the printer (rasterizer) in the SLAPrint class.
// using coord_t = int64_t;

enum SliceOrigin { soSupport, soModel };

// Geometry from completed merged model, support and pad sections (mm).
struct SLAIslandRegion {
    double area_mm2 = 0.;
    double center_x_mm = 0.;
    double center_y_mm = 0.;
};
struct SLAIslandFinding {
    size_t layer = 0; // zero-based, same index as the exposure preview
    double z_mm = 0.;
    SLAIslandRegion region;
};
// Completed print geometry in one shared bed-relative frame. Separate pieces
// must never be individually lowered, or supports will lose their alignment.
namespace sla { struct VariableSLAOptions; struct VariableSLAPlan; struct VariableSLAStack; struct VariableSLAGeometrySnapshot; }
struct SLAGeometryComponents {
    TriangleMesh model, supports, pad;
    TriangleMesh combined(bool include_model, bool include_supports, bool include_pad) const;
};
// Cross-instance geometry screening. Triangle contacts include touching
// surfaces, not a measured Boolean overlap volume. Intentional same-instance
// model/support/pad connections are excluded.
struct SLAExactComponentChoice {
    std::string object_name;
    size_t instance_id=0,faces=0;
    int kind=0; // 0 model, 1 supports, 2 pad
};
struct SLAExactOverlapResult {
    bool valid=false,empty=false,limited=false,shell_union_attempted=false,shell_union_applied=false;
    size_t first_shells=0,second_shells=0;
    double first_volume_mm3=0.,second_volume_mm3=0.,overlap_volume_mm3=0.;
};
struct SLAExactPlatePair {
    size_t first=0,second=0;
    bool verified=false,limited=false;
    double overlap_volume_mm3=0.;
};
struct SLAExactPlateReport {
    size_t components=0,unavailable_instances=0,invalid_components=0;
    size_t cross_instance_pairs=0,separated_pairs=0,exact_attempts=0,positive_pairs=0,zero_pairs=0,unverified_pairs=0,unchecked_pairs=0;
    bool limited=false;
    std::vector<SLAExactComponentChoice> choices;
    std::vector<SLAExactPlatePair> findings;
};
struct SLAPlateCollisionPair {
    size_t first_instance=0, second_instance=0;
    int first_component=0, second_component=0; // 0 model, 1 supports, 2 pad
    size_t surface_pairs=0, inside_vertices=0, ambiguous_vertices=0;
};
struct SLAPlateCollisionReport {
    size_t instances=0, components=0, model_components=0, support_components=0, pad_components=0;
    size_t component_pairs=0, broadphase_rejected=0, checked_pairs=0;
    size_t triangle_candidates=0, containment_queries=0, reviewed_vertices=0;
    size_t surface_pairs=0, inside_vertices=0, ambiguous_vertices=0, suspect_component_pairs=0;
    size_t invalid_components=0, unavailable_geometry=0;
    bool limited=false;
    std::vector<std::string> labels;
    std::vector<SLAPlateCollisionPair> findings;
};
SLAPlateCollisionReport review_sla_component_collisions(const std::vector<SLAGeometryComponents>& instances,
    size_t triangle_budget=2000000,size_t containment_budget=250000);

// Union of all positive-area overlaps between distinct actual instance
// sections at each native layer. Triple overlaps are counted once.
struct SLAPlateOverlapLayer {size_t layer=0,pairs=0;double z_mm=0.,area_mm2=0.;};
struct SLAPlateOverlapReport {
    size_t checked_layers=0,total_layers=0,compared_pairs=0,affected_layers=0;
    double peak_area_mm2=0.,overlap_volume_mm3=0.;
    size_t peak_layer=0; // one based, zero when no overlap
    bool limited=false,invalid=false;
    std::vector<SLAPlateOverlapLayer> findings;
};
// Within each native physical instance, intersections between actual model
// and actual support/pad slices are measured separately from cross-instance
// overlap. Intended head penetration may be included.
struct SLASupportChainStep {
    ExPolygons reachable;
    size_t regions=0,unlinked_regions=0;
    double area_mm2=0.,unlinked_area_mm2=0.;
    bool limited=false,invalid=false;
};
SLASupportChainStep sla_support_chain_step(const ExPolygons& section,const ExPolygons& previous_reachable,bool first_plate_layer,size_t& vertex_budget,size_t& pair_budget);
struct SLASupportChainReport {
    size_t checked_layers=0,instance_layer_pairs=0,regions=0,unlinked_regions=0,affected_layers=0,peak_layer=0;
    double volume_mm3=0.,unlinked_volume_mm3=0.,peak_area_mm2=0.;
    std::vector<size_t> reachable_layers,unlinked_layers;
    ExPolygons reachable_geometry,unlinked_geometry;
    bool invalid=false,limited=false;
};
struct SLAMergedOriginTrace {
    size_t source_layer=0,source_region=0;
    double source_z_mm=0.,source_area_mm2=0.,current_area_mm2=0.;
};
struct SLAMergedChainReport {
    size_t checked_layers=0,regions=0,unlinked_regions=0,locally_isolated_regions=0,inherited_unlinked_regions=0,affected_layers=0,peak_layer=0;
    double volume_mm3=0.,unlinked_volume_mm3=0.,peak_area_mm2=0.;
    std::vector<size_t> affected_layer_indices,inherited_layer_indices;
    ExPolygons unlinked_geometry,inherited_geometry;
    std::vector<SLAMergedOriginTrace> origins; // one earliest verified ancestor per selected inherited region
    bool invalid=false,limited=false;
};
struct SLASupportOverlapReport {
    size_t total_layers=0,checked_layers=0,affected_layers=0,instance_layer_pairs=0,positive_pairs=0,peak_layer=0;
    double overlap_volume_mm3=0.,peak_area_mm2=0.;
    bool limited=false,invalid=false;
    std::vector<SLAPlateOverlapLayer> findings;
};
struct SLAIslandReport {
    size_t checked_layers = 0;
    size_t affected_layers = 0;
    size_t disconnected_regions = 0;
    double disconnected_area_mm2 = 0.;
    std::vector<size_t> affected_layer_indices; // complete ordered navigation list
    std::vector<SLAIslandFinding> findings; // bounded display list, totals are complete
};

// Geometric area coverage of individual merged exposure regions against the
// immediately preceding physical layer. This is not support strength analysis.
struct SLALayerContactRegion {
    double area_mm2=0.,covered_mm2=0.,center_x_mm=0.,center_y_mm=0.;
};
struct SLALayerContactFinding {
    size_t layer=0;
    double z_mm=0.;
    SLALayerContactRegion region;
};
struct SLALayerContactReport {
    size_t checked_layers=0,checked_regions=0,affected_layers=0,weak_regions=0,disconnected_regions=0;
    double weak_uncovered_area_mm2=0.,minimum_positive_ratio=1.;
    size_t worst_layer=0; // one-based; zero if no weak connection
    bool limited=false;
    std::vector<SLALayerContactFinding> findings;
    std::vector<size_t> affected_layer_indices;
};
std::vector<SLALayerContactRegion> sla_layer_contact_coverage(const ExPolygons& section,const ExPolygons& below,
    double min_area_mm2,size_t& work,size_t budget=10000000,ExPolygons* reviewed_geometry=nullptr);

// Immutable analytic snapshot of a completed plate. Areas are merged
// model/support/pad polygon areas, not anti-aliased pixel counts.
struct SLAPrintReportLayer {
    double z_center_mm = 0., thickness_mm = 0., area_mm2 = 0., cycle_seconds = 0.;
    size_t island_regions = 0;
    double island_area_mm2 = 0.;
};
struct SLAPrintReport {
    size_t objects = 0, instances = 0, fast_layers = 0, slow_layers = 0;
    size_t affected_layers = 0, disconnected_regions = 0;
    double model_volume_mm3 = 0., support_pad_volume_mm3 = 0., estimated_seconds = 0.;
    double peak_area_mm2 = 0., disconnected_area_mm2 = 0., min_island_area_mm2 = 0.01;
    std::vector<SLAPrintReportLayer> layers;
    void export_zip(Zipper& zipper) const;
};

// Geometric vector analysis of one actual merged layer. No laser power,
// speed, device commands, beam compensation or printer compatibility claim.
struct SLALaserVectorSegment {
    Vec2d start=Vec2d::Zero(),end=Vec2d::Zero();
};
struct SLALaserVectorPlan {
    size_t layer_index=0,first_layer_passes_requested=1,geometry_passes=1;
    double z_mm=0.,spacing_mm=0.,angle_degrees=0.,area_mm2=0.;
    double base_spacing_mm=0.,density_percent=100.;
    double short_fill_threshold_mm=0.,short_fill_length_mm=0.;
    size_t short_fill_segments=0;
    double contour_length_mm=0.,hatch_length_mm=0.;
    bool concentric=false,grid=false;
    size_t grid_primary_segments=0;
    size_t requested_contour_passes=1,applied_contour_passes=0;
    double contour_gap_mm=.4;
    // In concentric mode, hatches stores independent closed inward-offset ring segments.
    std::vector<SLALaserVectorSegment> contours,hatches;
    double weighted_contour_length_mm() const {return contour_length_mm*double(geometry_passes);}
    double weighted_fill_length_mm() const {return hatch_length_mm*double(geometry_passes);}
    double weighted_short_fill_length_mm() const {return short_fill_length_mm*double(geometry_passes);}
    bool is_short_fill(const SLALaserVectorSegment& seg) const {return short_fill_threshold_mm>0.&&(seg.end-seg.start).norm()<short_fill_threshold_mm;}
    std::string csv() const;
};
SLALaserVectorPlan plan_sla_laser_section(const ExPolygons& section,double spacing_mm,double angle_degrees,bool concentric=false,size_t contour_passes=1,double contour_gap_mm=.4,bool grid=false,double density_percent=100.,double short_fill_threshold_mm=0.);
double sla_laser_vector_angle(double base_angle_degrees,bool alternate,size_t layer_index);
std::string sla_laser_vector_entry_name(size_t layer_index);
struct SLALaserVectorStackSummary {
    size_t layers=0,contour_segments=0,hatch_segments=0,short_fill_segments=0;
    double contour_length_mm=0.,hatch_length_mm=0.,peak_area_mm2=0.,short_fill_length_mm=0.;
    double weighted_contour_length_mm=0.,weighted_fill_length_mm=0.,weighted_short_fill_length_mm=0.;
    bool complete=false;
};

// Void connectivity on actual model-only SLA cross sections. Positive
// area connectivity in adjacent printed layers is a discretized risk
// check, not a guarantee of resin flow or pressure relief.
struct SLACavityLayerView {
    const ExPolygons* model = nullptr;
    double z_mm = 0., thickness_mm = 0.;
};
struct SLACavityFinding {
    double volume_mm3 = 0., bottom_z_mm = 0., top_z_mm = 0.;
    double peak_area_mm2 = 0., peak_x_mm = 0., peak_y_mm = 0.;
    size_t sections = 0;
    // Actual peak void cross-section, including any material islands.
    double peak_z_mm = 0.;
    ExPolygon peak_section;
    // Bounded triangle soup of the complete discretized void boundary.
    // Empty means not requested or omitted as a whole by a display limit.
    Pointf3s volume_triangles;
};
// Direct in-plane material crossing candidate. Not a 3D drill cylinder,
// fluid flow guarantee, surface normal, or automatic geometry edit.
struct SLACavityWallPath {
    bool evaluated=false,valid=false,limited=false;
    size_t segment_pairs=0,verified_candidates=0;
    Vec2d cavity_boundary=Vec2d::Zero(),exterior_boundary=Vec2d::Zero();
    double material_length_mm=0.;
};
SLACavityWallPath analyze_sla_cavity_wall_path(const ExPolygons& model,const ExPolygons& cavity,
    const ExPolygons& layer_exterior,size_t pair_limit=100000,size_t candidate_limit=256);
// Real original and current shell mesh centerline verification. No
// cylinder radius or surrounding support clearance is evaluated.
struct SLACavityWallRayReview {
    bool evaluated=false,valid=false,limited=false,geometry_unavailable=false,axis_eligible=false;
    size_t original_hits=0,shell_hits=0;
    Vec3d entry=Vec3d::Zero(),exit=Vec3d::Zero(),inward_axis=Vec3d::Zero(),outward_normal=Vec3d::Zero();
    double wall_mm=0.,angle_deg=0.,entry_error_mm=0.,exit_error_mm=0.;
};
SLACavityWallRayReview verify_sla_cavity_wall_ray(const TriangleMesh& original,const TriangleMesh& shell,
    const SLACavityWallPath& path,double z_mm,double tolerance_mm=.15);
// Sampled finite-diameter center/annulus ray bundle, not a proof that
// the complete cylinder or the future liquid path is clear.
struct SLACavityBoreReview {
    bool evaluated=false,valid=false,limited=false;
    size_t rays_expected=0,rays_checked=0,rays_valid=0;
    double diameter_mm=0.,minimum_wall_mm=0.,maximum_wall_mm=0.,required_depth_mm=0.,outer_extension_mm=0.;
};
SLACavityBoreReview verify_sla_cavity_bore_rays(const TriangleMesh& original,const TriangleMesh& shell,
    const SLACavityWallRayReview& center,double diameter_mm,double tolerance_mm=.15);
// The outer polygonal envelope conservatively encloses the sampled bore
// plus a 0.05 mm margin; separation does not certify fluid flow.
enum class SLABoreObstacleStatus { Disabled, Unavailable, Separated, EnvelopeOverlap, Unverified };
struct SLABoreObstacleReview {
    SLABoreObstacleStatus status=SLABoreObstacleStatus::Unavailable;
    double overlap_mm3=0.;
    bool exact_attempted=false,limited=false;
};
struct SLACavityBoreClearance {
    bool evaluated=false,clear=false;
    SLABoreObstacleReview support,pad;
};
SLACavityBoreClearance review_sla_bore_clearance(const SLACavityWallRayReview& center,const SLACavityBoreReview& bore,
    bool supports_enabled,const TriangleMesh* supports,bool pad_enabled,const TriangleMesh* pad);
// Actual closed-solid shell intersection with inner/outer polygonal bore
// approximations and conservative end-cap slabs. Not a fluid flow guarantee.
struct SLACavityBoreSolidReview {
    bool evaluated=false,valid=false,limited=false;
    bool outer_cap_clear=false,inner_cap_clear=false;
    double inscribed_material_mm3=0.,circumscribed_material_mm3=0.;
    double outer_cap_overlap_mm3=0.,inner_cap_overlap_mm3=0.;
};
SLACavityBoreSolidReview review_sla_bore_solid(const TriangleMesh& shell,const SLACavityWallRayReview& center,
    const SLACavityBoreReview& bore);
struct SLABorePlateFinding {
    size_t instance_id=0;
    int kind=0; // 0 model, 1 support, 2 pad
    SLABoreObstacleReview review;
};
struct SLABorePlateReview {
    bool evaluated=false,clear=false,limited=false;
    size_t other_instances=0,checked_components=0,separated_components=0,obstructed_components=0,unverified_components=0,unavailable_instances=0;
    std::vector<SLABorePlateFinding> findings;
};
struct SLACrossMiniAudit {
    sla::CrossMiniReport review;
    std::vector<std::pair<size_t,std::string>> labels;
    Transform3d plate_to_selected=Transform3d::Identity();
    size_t selected_support_stamp=0;
};
Pointf3s sla_bore_candidate_wireframe(const SLACavityWallRayReview& center,const SLACavityBoreReview& bore);
struct SLASharedBoreFinding {
    size_t instance_id=0;
    bool included=false,compatible=false,checked=false,clear=false;
    size_t obstacles=0,unverified=0;
};
struct SLASharedBoreReview {
    bool evaluated=false,all_clear=false,limited=false;
    size_t source_instances=0,included_instances=0,excluded_instances=0,incompatible_instances=0,checked_instances=0,clear_instances=0;
    double actual_outer_extension_mm=0.;
    std::vector<SLASharedBoreFinding> findings;
};
struct SLABorePlacementInstance {
    size_t instance_id=0;
    Point shift=Point(0,0);
    float rotation=0.f;
    Transform3d source_matrix=Transform3d::Identity();
};
struct SLABorePlacementPlan {
    bool valid=false;
    sla::DrainHole hole;
    double actual_outer_extension_mm=0.,inner_depth_mm=0.,diameter_mm=0.;
    size_t object_id=0,instance_id=0,source_stamp=0,before_components=0,hole_index=0;
    double before_enclosed_volume_mm3=0.;
    Point shift=Point(0,0);
    float rotation=0.f;
    bool left_handed=false;
    indexed_triangle_set source_mesh;
    Transform3d source_instance_matrix=Transform3d::Identity();
    std::vector<SLABorePlacementInstance> source_instances;
    std::vector<std::pair<std::string,std::string>> source_config;
    sla::DrainHoles expected_holes;
};
struct SLACavityReport {
    size_t layers = 0, checked_layers = 0, void_sections = 0, inner_void_sections = 0;
    size_t pair_checks = 0, exterior_connected_inner_sections = 0, enclosed_components = 0;
    double enclosed_volume_mm3 = 0.;
    // Geometrically open regions whose contiguous-layer path lacks a
    // single positive opening meeting the requested area threshold.
    // Side-connected planar regions are not width/flow validated.
    double vent_area_threshold_mm2=0.,restricted_vent_volume_mm3=0.;
    size_t restricted_vent_sections=0,restricted_vent_components=0;
    size_t restricted_vent_layers=0,restricted_vent_peak_layer=0;
    double restricted_vent_peak_area_mm2=0.,restricted_vent_peak_z_mm=0.;
    std::vector<double> restricted_vent_area_by_layer; // true disjoint inner section areas, zero-based
    ExPolygons restricted_vent_peak_outlines,restricted_vent_selected_outlines;
    bool restricted_vent_peak_limited=false,restricted_vent_selected_limited=false;
    size_t restricted_vent_selected_layer=0;
    double restricted_vent_selected_area_mm2=0.,restricted_vent_selected_z_mm=0.;
    // For components eventually open to exterior, count interior sections
    // without a positive-area path to exterior in the already-built prefix.
    // Not a fluid or pressure simulation; sealed components remain separate.
    size_t temporary_pocket_sections = 0, temporary_pocket_layers = 0;
    size_t temporary_pocket_peak_layer = 0; // one-based, zero if none
    double temporary_pocket_peak_area_mm2 = 0., temporary_pocket_peak_z_mm = 0.;
    // All exact unvented regions at the reported peak, including holes.
    // Empty on budget overflow (never display a misleading partial peak).
    ExPolygons temporary_pocket_peak_outlines;
    bool temporary_pocket_outlines_limited = false;
    std::vector<size_t> temporary_pocket_affected_layers; // one-based sorted
    size_t temporary_pocket_selected_layer = 0; // explicit request; zero if none
    double temporary_pocket_selected_area_mm2 = 0., temporary_pocket_selected_z_mm = 0.;
    ExPolygons temporary_pocket_selected_outlines;
    bool temporary_pocket_selected_limited = false;
    bool evaluated = false, limited = false, invalid_layers = false;
    std::vector<SLACavityFinding> findings; // largest 100 enclosed components
    size_t outline_sections = 0;
    bool outlines_limited = false; // whole peak outlines omitted, never truncated
    size_t volume_components = 0, volume_triangle_count = 0;
    bool volumes_limited = false;
    // A user-selected enclosed component (one-based volume-ranked list)
    // and its exact complete sampled section geometry. Zero selects none.
    size_t selected_cavity=0,selected_cavity_layer=0,selected_cavity_peak_layer=0;
    size_t selected_cavity_first_layer=0,selected_cavity_last_layer=0,selected_cavity_layers=0;
    double selected_cavity_area_mm2=0.,selected_cavity_peak_area_mm2=0.,selected_cavity_z_mm=0.;
    bool selected_cavity_valid=false,selected_cavity_outline_limited=false;
    std::vector<double> selected_cavity_area_by_layer;
    ExPolygons selected_cavity_outlines;
    SLACavityWallPath selected_cavity_wall_path;
    SLACavityWallRayReview selected_cavity_wall_ray;
    SLACavityBoreReview selected_cavity_bore;
    SLACavityBoreClearance selected_cavity_bore_clearance;
    SLACavityBoreSolidReview selected_cavity_bore_solid;
};
SLACavityReport analyze_sla_cavities(const std::vector<SLACavityLayerView>& layers,
    size_t pair_limit = 500000, bool include_volume = false, size_t pocket_layer = 0,double vent_area_threshold_mm2=0.,size_t cavity_component=0,size_t cavity_layer=0);

// Read-only bore screening against the actual model and support/pad slices.
struct SLADrainCoreLayerView {
    const ExPolygons* model=nullptr;
    const ExPolygons* support=nullptr;
    double z_mm=0.,thickness_mm=0.;
    size_t slice_record=0; // original native 1-based record, not exposure ordinal
};
struct SLADrainCoreSample {
    size_t slice_record=0;
    double z_mm=0.,original_area_mm2=0.,model_area_mm2=0.,support_area_mm2=0.;
};
struct SLADrainOpenLayer {
    size_t slice_record=0;
    ExPolygons free_regions;
};
struct SLADrainConnectivity {
    size_t sampled_layers=0,first_record=0,last_record=0,first_unreachable_record=0,gaps=0;
    double minimum_transition_mm2=0.;
    bool evaluated=false,continuous=false,limited=false;
};
// Positive-area, monotonically increasing native slice-record reachability.
// This does not prove physical flow, connectivity outside the sampled core, or an exterior vent.
SLADrainConnectivity analyze_sla_bore_connectivity(const std::vector<SLADrainOpenLayer>& layers,size_t& contour_budget,size_t& pair_budget);
struct SLADrainCoreFinding {
    size_t hole_index=0,sampled_layers=0,original_shell_layers=0,model_residual_layers=0,support_residual_layers=0;
    double original_core_mm3=0.,model_residual_mm3=0.,support_residual_mm3=0.;
    std::vector<SLADrainCoreSample> samples;
    SLADrainCoreSample model_peak,support_peak;
    SLADrainConnectivity connectivity;
};
struct SLADrainCoreSection {
    size_t hole_index=0;
    SLADrainCoreSample sample;
    ExPolygons core,original_overlap,model_overlap,support_overlap;
};
struct SLADrainCoreReport {
    std::vector<SLADrainCoreFinding> holes;
    SLADrainCoreSection section;
    bool evaluated=false,limited=false,geometry_unavailable=false;
};
struct SLABorePlacementReview {
    bool evaluated=false,stale=false,waiting=false,limited=false;
    size_t before_components=0,after_components=0,hole_index=0,source_winding_changes=0,affected_instances=0;
    double before_enclosed_volume_mm3=0.,after_enclosed_volume_mm3=0.,original_core_mm3=0.,model_residual_mm3=0.,support_residual_mm3=0.,source_bottom_z_delta_mm=0.;
    SLADrainConnectivity connectivity;
};
SLADrainCoreReport analyze_sla_drain_cores(const TriangleMesh& original,const sla::DrainHoles& holes,
    const std::vector<SLADrainCoreLayerView>& layers,size_t work_limit=12000000,size_t contour_limit=2000000,
    size_t selected_hole=0,size_t selected_record=0,bool check_connectivity=false);

// A read-only proposal for a completed exposure stack. Each edit appends real
// surface contacts while retaining existing points (in model object coordinates).
struct SLAIslandSupportEdit {
    ObjectID object_id;
    sla::SupportPoints points;
    size_t added = 0;
};
struct SLAIslandSupportPlan {
    size_t regions = 0;
    size_t proposed_regions = 0;
    size_t added_points = 0;
    size_t unresolved_regions = 0;
    size_t requested_contacts=0,fully_sampled_regions=0;
    bool limited=false;
    std::vector<SLAIslandSupportEdit> edits;
};

// Exact positive-area polygon overlap with the preceding section; holes
// remain holes. A tiny connection may still be physically too weak.
std::vector<SLAIslandRegion> find_sla_layer_islands(const ExPolygons &section,
    const ExPolygons &below, double min_area_mm2 = 0.01, ExPolygons *geometry = nullptr);

class SLAPrintObject : public _SLAPrintObjectBase
{
private: // Prevents erroneous use by other classes.
    using Inherited = _SLAPrintObjectBase;

public:

    // I refuse to grantee copying (Tamas)
    SLAPrintObject(const SLAPrintObject&) = delete;
    SLAPrintObject& operator=(const SLAPrintObject&) = delete;

    const SLAPrintObjectConfig& config() const { return m_config; }
    const Transform3d&          trafo()  const { return m_trafo; }
    bool                        is_left_handed() const { return m_left_handed; }

    struct Instance {
        Instance(ObjectID inst_id, const Point &shft, float rot) : instance_id(inst_id), shift(shft), rotation(rot) {}
        bool operator==(const Instance &rhs) const { return this->instance_id == rhs.instance_id && this->shift == rhs.shift && this->rotation == rhs.rotation; }
        // ID of the corresponding ModelInstance.
        ObjectID instance_id;
        // Slic3r::Point objects in scaled G-code coordinates
        Point 	shift;
        // Rotation along the Z axis, in radians.
        float 	rotation;
    };
    const std::vector<Instance>& instances() const { return m_instances; }

    bool                    has_mesh(SLAPrintObjectStep step) const;
    TriangleMesh            get_mesh(SLAPrintObjectStep step) const;

    // Get a support mesh centered around origin in XY, and with zero rotation around Z applied.
    // Support mesh is only valid if this->is_step_done(slaposSupportTree) is true.
    const TriangleMesh&     support_mesh() const;
    // Get a pad mesh centered around origin in XY, and with zero rotation around Z applied.
    // Support mesh is only valid if this->is_step_done(slaposPad) is true.
    const TriangleMesh&     pad_mesh() const;

    // Ready after this->is_step_done(slaposDrillHoles) is true
    const indexed_triangle_set &hollowed_interior_mesh() const;

    // Get the mesh that is going to be printed with all the modifications
    // like hollowing and drilled holes.
    const TriangleMesh & get_mesh_to_print() const {
        return (m_hollowing_data && is_step_done(slaposDrillHoles) &&
                !m_hollowing_data->hollow_mesh_with_holes_trimmed.empty()) ?
            m_hollowing_data->hollow_mesh_with_holes_trimmed : transformed_mesh();
    }

    const TriangleMesh & get_mesh_to_slice() const {
        // Layer cutting applies interior and drain holes separately.
        return transformed_mesh();
    }

    // This will return the transformed mesh which is cached
    const TriangleMesh&     transformed_mesh() const;

    sla::SupportPoints      transformed_support_points() const;
    sla::DrainHoles         transformed_drainhole_points() const;

    // Get the needed Z elevation for the model geometry if supports should be
    // displayed. This Z offset should also be applied to the support
    // geometries. Note that this is not the same as the value stored in config
    // as the pad height also needs to be considered.
    double get_elevation() const;

    // This method returns the needed elevation according to the processing
    // status. If the supports are not ready, it is zero, if they are and the
    // pad is not, then without the pad, otherwise the full value is returned.
    double get_current_elevation() const;

    // This method returns the support points of this SLAPrintObject.
    const std::vector<sla::SupportPoint>& get_support_points() const;
    // Caller must be idle; reuses the support-generation AABB cache.
    sla::SupportQualityReport support_quality() const;
    sla::SupportMemberExactOverlap exact_support_component_overlap(size_t first,size_t second) const;
    sla::SupportSolidDisplay support_solid_display() const;
    const indexed_triangle_set* miniature_base_support_mesh() const;
    sla::PedestalSizeReport pedestal_size_report() const;
    sla::HeadWidthReport head_width_report() const;
    sla::WallThicknessReport wall_thickness_report(double threshold_mm, size_t sample_limit = 40000) const;
    SLACavityReport cavity_report(size_t pair_limit = 500000,bool include_volume = false,size_t pocket_layer = 0,double vent_area_threshold_mm2=0.,size_t cavity_component=0,size_t cavity_layer=0,double bore_diameter_mm=0.) const;
    SLADrainCoreReport drain_core_report(size_t selected_hole=0,size_t selected_record=0,bool check_connectivity=false) const;

    // The public Slice record structure. It corresponds to one printable layer.
    class SliceRecord {
    public:
        // this will be the max limit of size_t
        static const size_t NONE = size_t(-1);

        static const SliceRecord EMPTY;

    private:
        coord_t   m_print_z = 0;      // Top of the layer
        float     m_slice_z = 0.f;    // Exact level of the slice
        float     m_height  = 0.f;     // Height of the sliced layer

        size_t m_model_slices_idx = NONE;
        size_t m_support_slices_idx = NONE;
        const SLAPrintObject *m_po = nullptr;

    public:

        SliceRecord(coord_t key, float slicez, float height):
            m_print_z(key), m_slice_z(slicez), m_height(height) {}

        // The key will be the integer height level of the top of the layer.
        coord_t print_level() const { return m_print_z; }

        // Returns the exact floating point Z coordinate of the slice
        float slice_level() const { return m_slice_z; }

        // Returns the current layer height
        float layer_height() const { return m_height; }

        bool is_valid() const { return m_po && ! std::isnan(m_slice_z); }

        const SLAPrintObject* print_obj() const { return m_po; }

        // Methods for setting the indices into the slice vectors.
        void set_model_slice_idx(const SLAPrintObject &po, size_t id) {
            m_po = &po; m_model_slices_idx = id;
        }

        void set_support_slice_idx(const SLAPrintObject& po, size_t id) {
            m_po = &po; m_support_slices_idx = id;
        }

        const ExPolygons& get_slice(SliceOrigin o) const;
        size_t            get_slice_idx(SliceOrigin o) const
        {
            return o == soModel ? m_model_slices_idx : m_support_slices_idx;
        }
    };

private:
    template<class T> inline static T level(const SliceRecord &sr)
    {
        static_assert(std::is_arithmetic<T>::value, "Arithmetic only!");
        return std::is_integral<T>::value ? T(sr.print_level())
                                          : T(sr.slice_level());
    }

    template<class T> inline static SliceRecord create_slice_record(T val)
    {
        static_assert(std::is_arithmetic<T>::value, "Arithmetic only!");
        return std::is_integral<T>::value
                   ? SliceRecord{coord_t(val), 0.f, 0.f}
                   : SliceRecord{0, float(val), 0.f};
    }

    // This is a template method for searching the slice index either by
    // an integer key: print_level or a floating point key: slice_level.
    // The eps parameter gives the max deviation in + or - direction.
    //
    // This method can be used in const or non-const contexts as well.
    template<class Container, class T>
    static auto closest_slice_record(
            Container& cont,
            T lvl,
            T eps = std::numeric_limits<T>::max()) -> decltype (cont.begin())
    {
        if(cont.empty()) return cont.end();
        if(cont.size() == 1 && std::abs(level<T>(cont.front()) - lvl) > eps)
            return cont.end();

        SliceRecord query = create_slice_record(lvl);

        auto it = std::lower_bound(cont.begin(), cont.end(), query,
                                   [](const SliceRecord& r1,
                                      const SliceRecord& r2)
        {
            return level<T>(r1) < level<T>(r2);
        });

        if(it == cont.end()) return it;

        T diff = std::abs(level<T>(*it) - lvl);

        if(it != cont.begin()) {
            auto it_prev = std::prev(it);
            T diff_prev = std::abs(level<T>(*it_prev) - lvl);
            if(diff_prev < diff) { diff = diff_prev; it = it_prev; }
        }

        if(diff > eps) it = cont.end();

        return it;
    }

    const std::vector<ExPolygons>& get_model_slices() const { return m_model_slices; }
    const std::vector<ExPolygons>& get_support_slices() const;

public:

    // /////////////////////////////////////////////////////////////////////////
    //
    // These methods should be callable on the client side (e.g. UI thread)
    // when the appropriate steps slaposObjectSlice and slaposSliceSupports
    // are ready. All the print objects are processed before slapsRasterize so
    // it is safe to call them during and/or after slapsRasterize.
    //
    // /////////////////////////////////////////////////////////////////////////

    // Retrieve the slice index.
    const std::vector<SliceRecord>& get_slice_index() const {
        return m_slice_index;
    }

    // Search slice index for the closest slice to given print_level.
    // max_epsilon gives the allowable deviation of the returned slice record's
    // level.
    const SliceRecord& closest_slice_to_print_level(
            coord_t print_level,
            coord_t max_epsilon = std::numeric_limits<coord_t>::max()) const
    {
        auto it = closest_slice_record(m_slice_index, print_level, max_epsilon);
        return it == m_slice_index.end() ? SliceRecord::EMPTY : *it;
    }

    // Search slice index for the closest slice to given slice_level.
    // max_epsilon gives the allowable deviation of the returned slice record's
    // level. Use SliceRecord::is_valid() to check the result.
    const SliceRecord& closest_slice_to_slice_level(
            float slice_level,
            float max_epsilon = std::numeric_limits<float>::max()) const
    {
        auto it = closest_slice_record(m_slice_index, slice_level, max_epsilon);
        return it == m_slice_index.end() ? SliceRecord::EMPTY : *it;
    }

protected:
    // to be called from SLAPrint only.
    friend class SLAPrint;

	SLAPrintObject(SLAPrint* print, ModelObject* model_object);
    ~SLAPrintObject();

    void                    config_apply(const ConfigBase &other, bool ignore_nonexistent = false) { m_config.apply(other, ignore_nonexistent); }
    void                    config_apply_only(const ConfigBase &other, const t_config_option_keys &keys, bool ignore_nonexistent = false)
        { m_config.apply_only(other, keys, ignore_nonexistent); }

    void                    set_trafo(const Transform3d& trafo, bool left_handed) {
        m_transformed_rmesh.invalidate([this, &trafo, left_handed](){ m_trafo = trafo; m_left_handed = left_handed; });
    }

    template<class InstVec> inline void set_instances(InstVec&& instances) { m_instances = std::forward<InstVec>(instances); }

    // Invalidates the step, and its depending steps in SLAPrintObject and SLAPrint.
    bool                    invalidate_step(SLAPrintObjectStep step);
    bool                    invalidate_all_steps();
    // Invalidate steps based on a set of parameters changed.
    bool                    invalidate_state_by_config_options(const std::vector<t_config_option_key> &opt_keys);

    // Which steps have to be performed. Implicitly: all
    // to be accessible from SLAPrint
    std::vector<bool>                       m_stepmask;

private:
    // Object specific configuration, pulled from the configuration layer.
    SLAPrintObjectConfig                    m_config;

    // Translation in Z + Rotation by Y and Z + Scaling / Mirroring.
    Transform3d                             m_trafo = Transform3d::Identity();
    // m_trafo is left handed -> 3x3 affine transformation has negative determinant.
    bool                                    m_left_handed = false;

    std::vector<Instance> 					m_instances;

    // Individual 2d slice polygons from lower z to higher z levels
    std::vector<ExPolygons>                 m_model_slices;

    // Exact (float) height levels mapped to the slices. Each record contains
    // the index to the model and the support slice vectors.
    std::vector<SliceRecord>                m_slice_index;

    std::vector<float>                      m_model_height_levels;

    // Caching the transformed (m_trafo) raw mesh of the object
    mutable CachedObject<TriangleMesh>      m_transformed_rmesh;

    class SupportData : public sla::SupportableMesh
    {
    public:
        sla::SupportTree::UPtr  support_tree_ptr; // the supports
        std::vector<ExPolygons> support_slices;   // sliced supports
        TriangleMesh tree_mesh, pad_mesh, full_mesh;

        inline SupportData(const TriangleMesh &t)
            : sla::SupportableMesh{t.its, {}, {}}
        {}

        sla::SupportTree::UPtr &create_support_tree(const sla::JobController &ctl)
        {
            support_tree_ptr = sla::SupportTree::create(*this, ctl);
            tree_mesh = TriangleMesh{support_tree_ptr->retrieve_mesh(sla::MeshType::Support)};
            return support_tree_ptr;
        }

        void create_pad(const ExPolygons &blueprint, const sla::PadConfig &pcfg)
        {
            if (!support_tree_ptr)
                return;

            support_tree_ptr->add_pad(blueprint, pcfg);
            pad_mesh = TriangleMesh{support_tree_ptr->retrieve_mesh(sla::MeshType::Pad)};
        }
    };

    std::unique_ptr<SupportData> m_supportdata;

    class HollowingData
    {
    public:

        sla::InteriorPtr interior;
        mutable TriangleMesh hollow_mesh_with_holes; // caching the complete hollowed mesh
        mutable TriangleMesh hollow_mesh_with_holes_trimmed;
    };

    std::unique_ptr<HollowingData> m_hollowing_data;
};

using PrintObjects = std::vector<SLAPrintObject*>;

using SliceRecord  = SLAPrintObject::SliceRecord;

class TriangleMesh;

struct SLAPrintStatistics
{
    SLAPrintStatistics() { clear(); }
    double                          estimated_print_time;
    double                          objects_used_material;
    double                          support_used_material;
    size_t                          slow_layers_count;
    size_t                          fast_layers_count;
    double                          total_cost;
    double                          total_weight;
    std::vector<double>             layers_times;

    // Config with the filled in print statistics.
    DynamicConfig           config() const;
    // Config with the statistics keys populated with placeholder strings.
    static DynamicConfig    placeholders();
    // Replace the print statistics placeholders in the path.
    std::string             finalize_output_path(const std::string &path_in) const;

    void clear() {
        estimated_print_time = 0.;
        objects_used_material = 0.;
        support_used_material = 0.;
        slow_layers_count = 0;
        fast_layers_count = 0;
        total_cost = 0.;
        total_weight = 0.;
        layers_times.clear();
    }
};

class SLAArchive {
protected:
    std::vector<sla::EncodedRaster> m_layers;

    virtual std::unique_ptr<sla::RasterBase> create_raster() const = 0;
    virtual sla::RasterEncoder get_encoder() const = 0;

public:
    virtual ~SLAArchive() = default;

    virtual void apply(const SLAPrinterConfig &cfg) = 0;

    // Fn have to be thread safe: void(sla::RasterBase& raster, size_t lyrid);
    template<class Fn, class CancelFn, class EP = ExecutionTBB>
    void draw_layers(
        size_t     layer_num,
        Fn &&      drawfn,
        CancelFn cancelfn = []() { return false; },
        const EP & ep       = {})
    {
        // Do not keep a previous job's encoded images after a canceled or
        // incomplete pass. Every layer must come from this rasterization.
        m_layers.clear();
        m_layers.resize(layer_num);
        execution::for_each(
            ep, size_t(0), m_layers.size(),
            [this, &drawfn, &cancelfn](size_t idx) {
                if (cancelfn()) return;

                sla::EncodedRaster &enc = m_layers[idx];
                auto                rst = create_raster();
                drawfn(*rst, idx);
                if (cancelfn()) return;
                enc = rst->encode(get_encoder());
            },
            execution::max_concurrency(ep));
        if (cancelfn()) m_layers.clear();
    }

    // Read an encoded image only while its owning printing process is idle.
    sla::EncodedRaster layer_copy(size_t index) const
    {
        return index < m_layers.size() ? m_layers[index] : sla::EncodedRaster{};
    }

    const sla::EncodedRaster* layer_view(size_t index) const
    {
        return index < m_layers.size() ? &m_layers[index] : nullptr;
    }

    bool has_complete_layers(size_t count) const
    {
        return count > 0 && m_layers.size() == count &&
               std::all_of(m_layers.begin(), m_layers.end(), [](const auto &layer) {
                   return layer.size() != 0;
               });
    }
};

/**
 * @brief This class is the high level FSM for the SLA printing process.
 *
 * It should support the background processing framework and contain the
 * metadata for the support geometries and their slicing. It should also
 * dispatch the SLA printing configuration values to the appropriate calculation
 * steps.
 */
class SLAPrint : public PrintBaseWithState<SLAPrintStep, slapsCount>
{
private: // Prevents erroneous use by other classes.
    typedef PrintBaseWithState<SLAPrintStep, slapsCount> Inherited;

    class Steps; // See SLAPrintSteps.cpp

public:

    SLAPrint(): m_stepmask(slapsCount, true) {}

    virtual ~SLAPrint() override { this->clear(); }

    PrinterTechnology	technology() const noexcept override { return ptSLA; }

    void                clear() override;
    bool                empty() const override { return m_objects.empty(); }
    // List of existing PrintObject IDs, to remove notifications for non-existent IDs.
    std::vector<ObjectID> print_object_ids() const override;
    ApplyStatus         apply(const Model &model, DynamicPrintConfig config, bool extruder_applied = false) override;
    // Selected GUI plate: keep native object coordinates in the scene's world
    // frame, but raster in the selected physical LCD's local frame.
    bool set_plate_context(const Point& origin,std::optional<std::vector<ObjectID>> instance_ids);
    const Point& plate_origin() const { return m_plate_origin; }
    void                set_task(const TaskParams &params) override;
    void                process(long long *time_cost_with_cache = nullptr, bool use_cache = false) override;
    void                finalize() override;
    // Returns true if an object step is done on all objects and there's at least one object.
    bool                is_step_done(SLAPrintObjectStep step) const;
    // Returns true if the last step was finished with success.
    bool                finished() const override { return this->is_step_done(slaposSliceSupports) && this->Inherited::is_step_done(slapsRasterize); }

    const PrintObjects& objects() const { return m_objects; }
    // PrintObject by its ObjectID, to be used to uniquely bind slicing warnings to their source PrintObjects
    // in the notification center.
    const SLAPrintObject* get_print_object_by_model_object_id(ObjectID object_id) const {
        auto it = std::find_if(m_objects.begin(), m_objects.end(),
            [object_id](const SLAPrintObject* obj) { return obj->model_object()->id() == object_id; });
        return (it == m_objects.end()) ? nullptr : *it;
    }
    const SLAPrintObject* get_object(ObjectID object_id) const {
        auto it = std::find_if(m_objects.begin(), m_objects.end(),
            [object_id](const SLAPrintObject *obj) { return obj->id() == object_id; });
        return (it == m_objects.end()) ? nullptr : *it;
    }

    const SLAPrintConfig&       print_config() const { return m_print_config; }
    const SLAPrinterConfig&     printer_config() const { return m_printer_config; }
    const SLAMaterialConfig&    material_config() const { return m_material_config; }
    const SLAPrintObjectConfig& default_object_config() const { return m_default_object_config; }

    // Extracted value from the configuration objects
    Vec3d                       relative_correction() const;

    // Return sla tansformation for a given model_object
    Transform3d sla_trafo(const ModelObject &model_object) const;

	std::string                 output_filename(const std::string &filename_base = std::string()) const override;

    const SLAPrintStatistics&   print_statistics() const { return m_print_statistics; }

    StringObjectException validate(std::vector<StringObjectException> *    warnings          = nullptr,
                                   Polygons *                              collison_polygons = nullptr,
                                   std::vector<std::pair<Polygon, float>> *height_polygons   = nullptr) const override;

    // An aggregation of SliceRecord-s from all the print objects for each
    // occupied layer. Slice record levels dont have to match exactly.
    // They are unified if the level difference is within +/- SCALED_EPSILON
    class PrintLayer {
        coord_t m_level;

        // The collection of slice records for the current level.
        std::vector<std::reference_wrapper<const SliceRecord>> m_slices;

        ExPolygons m_transformed_slices;

        template<class Container> void transformed_slices(Container&& c)
        {
            m_transformed_slices = std::forward<Container>(c);
        }

        friend class SLAPrint::Steps;

    public:

        explicit PrintLayer(coord_t lvl) : m_level(lvl) {}

        // for being sorted in their container (see m_printer_input)
        bool operator<(const PrintLayer& other) const {
            return m_level < other.m_level;
        }

        void add(const SliceRecord& sr) { m_slices.emplace_back(sr); }

        coord_t level() const { return m_level; }

        auto slices() const -> const decltype (m_slices)& { return m_slices; }

        const ExPolygons & transformed_slices() const {
            return m_transformed_slices;
        }
    };

    // The aggregated and leveled print records from various objects.
    // TODO: use this structure for the preview in the future.
    const std::vector<PrintLayer>& print_layers() const { return m_printer_input; }

    // Exposure preview is the exact encoded raster stack used by SL1 export,
    // not a second rendering of the model mesh. Call only when slicing is idle.
    std::vector<double> exposure_layer_heights() const;
    sla::EncodedRaster exposure_layer(size_t index) const;
    bool exposure_stack_ready() const;
    size_t cross_mini_geometry_stamp() const;
    // Exact printer raster images for analysis, not a standalone firmware job.
    void export_exposure_stack(Zipper &zipper) const;
    SLAIslandReport island_report(double min_area_mm2 = 0.01) const;
    SLALayerContactReport layer_contact_report(double minimum_ratio=.20,double min_area_mm2=.01) const;
    ExPolygons weak_contact_layer_polygons(size_t layer,double minimum_ratio=.20,double min_area_mm2=.01) const;
    SLAPrintReport print_report(double min_area_mm2 = 0.01) const;
    SLALaserVectorPlan laser_vector_layer(size_t index,double spacing_mm,double angle_degrees,bool concentric=false,size_t contour_passes=1,double contour_gap_mm=.4,bool grid=false,double density_percent=100.,double short_fill_threshold_mm=0.,size_t first_layer_passes=1) const;
    SLALaserVectorStackSummary export_laser_vector_stack(Zipper& zip,double spacing_mm,double base_angle_degrees,
        bool alternate,const std::function<bool(size_t,size_t)>& progress={},bool concentric=false,size_t contour_passes=1,double contour_gap_mm=.4,bool grid=false,double density_percent=100.,double short_fill_threshold_mm=0.,size_t first_layer_passes=1) const;
    // Exact disconnected polygons for a completed exposure layer, in merged scene XY.
    ExPolygons island_layer_polygons(size_t layer, double min_area_mm2 = 0.01) const;
    // Idle, completed stack only. Propose at most one contact per disconnected region.
    SLAIslandSupportPlan island_support_plan(double min_area_mm2 = 0.01,size_t max_contacts_per_region=1,double xy_spacing_mm=1.5,
        std::optional<size_t> weak_layer={},double weak_ratio=.20,std::optional<size_t> island_layer={},const std::vector<size_t>& island_layers={}) const;
    SLAGeometryComponents geometry_components() const;
    sla::VariableSLAGeometrySnapshot capture_variable_sla_geometry() const;
    sla::VariableSLAPlan variable_sla_plan(const sla::VariableSLAOptions& options) const;
    sla::VariableSLAStack variable_sla_sections(const sla::VariableSLAOptions& options) const;
    SLAPlateCollisionReport plate_collision_report() const;
    SLABorePlateReview review_bore_plate_obstacles(ObjectID selected_object,size_t selected_instance,const SLACavityWallRayReview& center,const SLACavityBoreReview& bore) const;
    std::optional<Transform3d> cross_mini_local_to_plate(ObjectID object_id,size_t instance_id) const;
    std::vector<TriangleMesh> cross_mini_plate_solids(std::vector<std::pair<size_t,size_t>>* owners=nullptr) const;
    SLACrossMiniAudit review_cross_mini_candidates(ObjectID selected_object,size_t selected_instance,const sla::MiniSupportRequest& dimensions,double spacing=2.,size_t limit=64,const sla::CrossMiniExactRequest* exact=nullptr) const;
    SLASharedBoreReview review_shared_cavity_bore(ObjectID selected_object,size_t selected_instance,size_t component,size_t layer,double diameter_mm,const ModelObject* authoritative_source=nullptr) const;
    SLABorePlacementPlan prepare_cavity_bore_placement(ObjectID selected_object,size_t selected_instance,size_t component,size_t layer,double diameter_mm,const ModelObject* authoritative_source=nullptr) const;
    SLABorePlacementReview review_cavity_bore_placement(ObjectID selected_object,size_t selected_instance,const SLABorePlacementPlan& baseline,const ModelObject* authoritative_source=nullptr) const;
    std::vector<SLAExactComponentChoice> plate_exact_components() const;
    SLAExactOverlapResult plate_exact_overlap(size_t first,size_t second,bool try_shell_union=false) const;
    SLAExactPlateReport plate_exact_collision_report(bool try_shell_union=false,size_t pair_budget=32,size_t face_budget=1000000) const;
    SLAPlateOverlapReport plate_overlap_report(size_t vertex_budget=10000000,size_t pair_budget=500000) const;
    SLASupportOverlapReport support_overlap_report(size_t vertex_budget=10000000,size_t pair_budget=500000) const;
    SLASupportChainReport support_chain_report(size_t vertex_budget=10000000,size_t pair_budget=500000,size_t selected_layer=size_t(-1)) const;
    ExPolygons support_chain_layer_polygons(size_t layer,bool reachable) const;
    SLAMergedChainReport merged_chain_report(size_t vertex_budget=10000000,size_t pair_budget=500000,size_t selected_layer=size_t(-1),bool trace_origins=false) const;
    ExPolygons merged_chain_layer_polygons(size_t layer,bool inherited_only) const;
    void export_geometry_components(Zipper &zipper) const;

    void set_printer(SLAArchive *archiver);

private:

    // Implement same logic as in SLAPrintObject
    bool invalidate_step(SLAPrintStep st);

    // Invalidate steps based on a set of parameters changed.
    bool invalidate_state_by_config_options(const std::vector<t_config_option_key> &opt_keys, bool &invalidate_all_model_objects);

    SLAPrintConfig                  m_print_config;
    SLAPrinterConfig                m_printer_config;
    SLAMaterialConfig               m_material_config;
    SLAPrintObjectConfig            m_default_object_config;

    PrintObjects                    m_objects;
    std::vector<bool>               m_stepmask;

    // Ready-made data for rasterization.
    std::vector<PrintLayer>         m_printer_input;
    Point                          m_plate_origin=Point(0,0);
    std::optional<std::vector<ObjectID>> m_plate_instance_ids;

    // The archive object which collects the raster images after slicing
    SLAArchive                     *m_printer = nullptr;

    // Estimated print time, material consumed.
    SLAPrintStatistics              m_print_statistics;

    class StatusReporter
    {
        double m_st = 0;

    public:
        void operator()(SLAPrint &         p,
                        double             st,
                        const std::string &msg,
                        unsigned           flags = SlicingStatus::DEFAULT,
                        const std::string &logmsg = "");

        double status() const { return m_st; }
    } m_report_status;

	friend SLAPrintObject;
};

// Helper functions:

bool is_zero_elevation(const SLAPrintObjectConfig &c);
bool sla_branching_tree_selected(const SLAPrintObjectConfig &c);
double sla_support_head_front_diameter(const SLAPrintObjectConfig &c);
double sla_support_object_elevation(const SLAPrintObjectConfig &c);

sla::SupportTreeConfig make_support_cfg(const SLAPrintObjectConfig& c);

sla::PadConfig::EmbedObject builtin_pad_cfg(const SLAPrintObjectConfig& c);

sla::PadConfig make_pad_cfg(const SLAPrintObjectConfig& c);

bool validate_pad(const indexed_triangle_set &pad, const sla::PadConfig &pcfg);


} // namespace Slic3r

#endif /* slic3r_SLAPrint_hpp_ */
