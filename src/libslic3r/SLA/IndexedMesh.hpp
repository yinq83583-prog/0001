#ifndef SLA_INDEXEDMESH_H
#define SLA_INDEXEDMESH_H

#include <Eigen/Core>
#include <cstddef>
#include <limits>
#include <cmath>
#include <cassert>
#include <functional>
#include <memory>
#include <vector>
#include <array>
#include <optional>
#include <string>

#include <libslic3r/Point.hpp>
#include "SupportPoint.hpp"

// There is an implementation of a hole-aware raycaster that was eventually
// not used in production version. It is now hidden under following define
// for possible future use.
// #define SLIC3R_HOLE_RAYCASTER

#ifdef SLIC3R_HOLE_RAYCASTER
  #include "libslic3r/SLA/Hollowing.hpp"
#endif

struct indexed_triangle_set;

namespace Slic3r {

class TriangleMesh;

namespace sla {

using PointSet = Eigen::MatrixXd;

/// An index-triangle structure for libIGL functions. Also serves as an
/// alternative (raw) input format for the SLASupportTree.
//  Implemented in libslic3r/SLA/Common.cpp
class IndexedMesh {
    class AABBImpl;
    
    const indexed_triangle_set* m_tm;
    double m_ground_level = 0, m_gnd_offset = 0;
    
    std::unique_ptr<AABBImpl> m_aabb;

#ifdef SLIC3R_HOLE_RAYCASTER
    // This holds a copy of holes in the mesh. Initialized externally
    // by load_mesh setter.
    std::vector<DrainHole> m_holes;
#endif

    template<class M> void init(const M &mesh, bool calculate_epsilon);

public:
    
    // calculate_epsilon ... calculate epsilon for triangle-ray intersection from an average triangle edge length.
    // If set to false, a default epsilon is used, which works for "reasonable" meshes.
    explicit IndexedMesh(const indexed_triangle_set &tmesh, bool calculate_epsilon = false);
    explicit IndexedMesh(const TriangleMesh &mesh, bool calculate_epsilon = false);
    
    IndexedMesh(const IndexedMesh& other);
    IndexedMesh& operator=(const IndexedMesh&);
    
    IndexedMesh(IndexedMesh &&other);
    IndexedMesh& operator=(IndexedMesh &&other);
    
    ~IndexedMesh();
    
    inline double ground_level() const { return m_ground_level + m_gnd_offset; }
    inline void ground_level_offset(double o) { m_gnd_offset = o; }
    inline double ground_level_offset() const { return m_gnd_offset; }
    
    const std::vector<Vec3f>& vertices() const;
    const std::vector<Vec3i32>& indices()  const;
    const Vec3f& vertices(size_t idx) const;
    const Vec3i32& indices(size_t idx) const;
    
    // Result of a raycast
    class hit_result {
        // m_t holds a distance from m_source to the intersection.
        double m_t = infty();
        int m_face_id = -1;
        const IndexedMesh *m_mesh = nullptr;
        Vec3d m_dir;
        Vec3d m_source;
        Vec3d m_normal;
        friend class IndexedMesh;
        
        // A valid object of this class can only be obtained from
        // IndexedMesh::query_ray_hit method.
        explicit inline hit_result(const IndexedMesh& em): m_mesh(&em) {}
    public:
        // This denotes no hit on the mesh.
        static inline constexpr double infty() { return std::numeric_limits<double>::infinity(); }
        
        explicit inline hit_result(double val = infty()) : m_t(val) {}
        
        inline double distance() const { return m_t; }
        inline const Vec3d& direction() const { return m_dir; }
        inline const Vec3d& source() const { return m_source; }
        inline Vec3d position() const { return m_source + m_dir * m_t; }
        inline int face() const { return m_face_id; }
        inline bool is_valid() const { return m_mesh != nullptr; }
        inline bool is_hit() const { return m_face_id >= 0 && !std::isinf(m_t); }

        inline const Vec3d& normal() const {
            assert(is_valid());
            return m_normal;
        }

        inline bool is_inside() const {
            return is_hit() && normal().dot(m_dir) > 0;
        }
    };

#ifdef SLIC3R_HOLE_RAYCASTER
    // Inform the object about location of holes
    // creates internal copy of the vector
    void load_holes(const std::vector<DrainHole>& holes) {
        m_holes = holes;
    }

    // Iterates over hits and holes and returns the true hit, possibly
    // on the inside of a hole.
    // This function is currently not used anywhere, it was written when the
    // holes were subtracted on slices, that is, before we started using CGAL
    // to actually cut the holes into the mesh.
    hit_result filter_hits(const std::vector<IndexedMesh::hit_result>& obj_hits) const;
#endif

    // Casting a ray on the mesh, returns the distance where the hit occures.
    hit_result query_ray_hit(const Vec3d &s, const Vec3d &dir) const;
    
    // Casts a ray on the mesh and returns all hits
    std::vector<hit_result> query_ray_hits(const Vec3d &s, const Vec3d &dir) const;

    double squared_distance(const Vec3d& p, int& i, Vec3d& c) const;
    inline double squared_distance(const Vec3d &p) const
    {
        int   i;
        Vec3d c;
        return squared_distance(p, i, c);
    }

    Vec3d normal_by_face_id(int face_id) const;

    const indexed_triangle_set * get_triangle_mesh() const { return m_tm; }
    // Visit every triangle whose bounding box overlaps this query, using the
    // already-built native mesh BVH. A false visitor return stops traversal.
    void visit_intersecting_faces(const Vec3f& lo, const Vec3f& hi,
        const std::function<bool(size_t)>& visitor) const;
};

// Exact triangle surface intersection review within geometric tolerance.
// Pairs are not unique collision volumes. Near-tip pairs are classified
// only when the entire support triangle lies within one contact envelope.
struct SupportMeshIntersectionReport {
    size_t support_faces = 0, reviewed_faces = 0, invalid_faces = 0;
    size_t candidate_pairs = 0, intersection_pairs = 0;
    size_t near_tip_pairs = 0, outside_tip_pairs = 0;
    bool evaluated = false, limited = false;
    // Actual support-face centroids (not the exact intersection point).
    // A face is retained at most once; the display sample cap is separate
    // from the pair-count work limit.
    size_t outside_tip_faces = 0;
    std::vector<Vec3d> outside_tip_face_markers;
};
SupportMeshIntersectionReport assess_support_mesh_intersections(
    const IndexedMesh& model, const SupportPoints& contacts,
    const indexed_triangle_set& support, double allowed_penetration_mm,
    size_t pair_limit = 2000000);

// Two-direction vertex containment screening complements triangle-surface
// intersection. Closed, consistently oriented meshes are assumed for ray
// sign; disagreement is counted rather than treated as safe.
struct SupportContainmentDirection {
    size_t vertices = 0, reviewed = 0, geometric_queries = 0;
    size_t near_tip = 0, outside_tip = 0, ambiguous = 0, invalid = 0;
    double max_suspect_depth_mm = 0.;
    bool evaluated = false, limited = false;
    std::vector<Vec3d> outside_tip_vertex_markers; // actual source vertices, max 1000
};
struct SupportContainmentReport {
    SupportContainmentDirection support_in_model, model_in_support;
    bool reverse_unavailable = false;
};
SupportContainmentReport assess_support_containment(const IndexedMesh& model,
    const SupportPoints& contacts, const indexed_triangle_set& support,
    double allowed_penetration_mm, size_t query_limit = 250000);

// Clearance screening from the actual generated tree's straight members,
// before they are merged into a mesh. It is a capsule/axis proximity
// approximation, not a solid overlap measurement or proof of failure.
enum class SupportMemberKind { Pillar, Bridge, Crossbridge, TaperedBridge, ManualCrossbridge };
struct SupportMember {
    Vec3d start, end;
    double start_radius = 0., end_radius = 0.;
    SupportMemberKind kind = SupportMemberKind::Pillar;
    bool square=false; // native vertical square side = 2 * radius
    double direct_tip_radius=0.; // actual unique directly connected head, zero not verified
};
// Snapshot of one real generated straight member. IDs are local to the
// current support tree revision and are not persistent object IDs.
struct SupportMemberInspection {
    size_t index = 0;
    SupportMember member;
    size_t body_pairs = 0, end_pairs = 0;
};
std::vector<Vec3d> support_member_outline(const SupportMember& member);
// Conservative opt-in expansion: no triangle bounding-box may overlap
// the enlarged segment envelope. If unsure, keep the nominal radius.
double clear_crossbrace_radius(const IndexedMesh& model,const Vec3d& start,const Vec3d& end,
    double nominal_radius,int diameter_percent,double safety_mm);
// Physical print-frame axis key, canonical in both endpoint orders,
// quantized to 0.001 mm. Not a persistent tree-array index.
using CrossbraceAxisKey=std::array<int,6>;
struct CrossbraceWidthOverride {
    CrossbraceAxisKey axis{};
    int percent=100;
    // v2 optional independent pedestal size requests on a unique real pillar.
    // A zero width percent means no member-width request when a base request exists.
    int base_diameter_percent=0,base_height_percent=0;
    // v3: square base with the same physical nominal side dimension.
    int base_shape=0;
    int pillar_shape=0; // v4 independent real vertical section
    int pillar_bottom_percent=0; // v5 relative to actual generated top side/diameter
    int boss_height_cmm=0,boss_diameter_cmm=0; // v6 actual independent bottom boss, 0 diameter automatic
    int pillar_style=0; // v7 0 custom, 1 standard, 2 tapered, 3 fine needle
};
struct PedestalSizeInspection {
    CrossbraceAxisKey axis{};
    Vec3d base=Vec3d::Zero();
    double nominal_diameter=0.,nominal_height=0.,actual_diameter=0.,actual_height=0.,
        top_diameter=0.,pillar_diameter=0.;
    bool actual_square=false;
    double boss_height=0.,boss_diameter=0.;
};
struct HeadWidthRequest {Vec3d contact=Vec3d::Zero();double width=0.;int tip_shape=0;double connector_lower=0.,connector_upper=0.;}; // v4 optional independent connecting section diameters
struct HeadWidthInspection {
    size_t id=0;Vec3d contact=Vec3d::Zero(),direction=Vec3d::Zero();
    double width=0.,front_diameter=0.,back_diameter=0.,penetration=0.,exposed_length=0.;
    int tip_shape=0;
    double connector_lower=0.,connector_upper=0.,connector_lower_max=0.,connector_upper_max=0.; // actual and nominal, expansion limit 150% subject to clearance
};
struct HeadWidthReport {size_t requested=0,applied=0;bool limited=false,blocked=false;std::vector<HeadWidthInspection> heads;
    size_t default_shape_requested=0,default_shape_applied=0,default_shape_excluded=0;bool default_shape_limited=false,default_shape_blocked=false;};
bool parse_head_width_requests(const std::string& value,std::vector<HeadWidthRequest>& out);
std::string serialize_head_width_requests(const std::vector<HeadWidthRequest>& requests);
bool edit_head_shape_request(std::vector<HeadWidthRequest>& requests,const Vec3d& contact,int shape);
bool edit_head_connector_request(std::vector<HeadWidthRequest>& requests,const Vec3d& contact,double lower,double upper);
bool edit_head_width_request(std::vector<HeadWidthRequest>& requests,const Vec3d& contact,std::optional<double> width);
struct PedestalSizeReport {
    size_t requested=0,applied=0;
    bool limited=false;
    std::vector<PedestalSizeInspection> bases;
};
std::optional<CrossbraceAxisKey> crossbrace_axis_key(const Vec3d& a,const Vec3d& b);
bool parse_crossbrace_width_overrides(const std::string& value,std::vector<CrossbraceWidthOverride>& out);
std::string serialize_crossbrace_width_overrides(const std::vector<CrossbraceWidthOverride>& entries);
bool edit_crossbrace_width_override(std::vector<CrossbraceWidthOverride>& entries,const CrossbraceAxisKey& key,int percent);
bool edit_pillar_bottom_override(std::vector<CrossbraceWidthOverride>& entries,const CrossbraceAxisKey& axis,int percent);
bool edit_pillar_shape_override(std::vector<CrossbraceWidthOverride>& entries,const CrossbraceAxisKey& axis,int shape);
bool edit_pillar_style_override(std::vector<CrossbraceWidthOverride>& entries,const CrossbraceAxisKey& axis,int style);
struct PillarStyleBatchPlan {
    bool valid=false,limited=false;
    size_t eligible=0,changed=0,preserved_custom=0,indirect=0,ambiguous=0;
    std::vector<CrossbraceWidthOverride> requests;
};
PillarStyleBatchPlan plan_pillar_style_batch(const std::vector<SupportMember>& members,const std::vector<CrossbraceWidthOverride>& existing,int style);
bool edit_pedestal_size_override(std::vector<CrossbraceWidthOverride>& entries,const CrossbraceAxisKey& axis,int diameter_percent,int height_percent,int shape=0);
bool edit_pedestal_boss_override(std::vector<CrossbraceWidthOverride>& entries,const CrossbraceAxisKey& axis,int height_cmm,int diameter_cmm);
// Enlarges a single generated vertical pillar without moving its endpoint
// anchors or changing the rest of the tree. Reject possible model contact
// and newly introduced straight-member proximity, preserving nominal size.
double clear_pillar_override_radius(const IndexedMesh& model,const std::vector<SupportMember>& members,
    size_t index,int percent,double safety_mm);

// Explicit suppression of a generated redundant automatic crossbridge.
// Keys match exactly at the 0.001mm physical-axis resolution. A request is
// honored only if two distinct uniquely matched vertical pillars still have
// another distinct automatic crossbridge after applying earlier requests.
// The returned indices refer to the original member list.
bool parse_crossbrace_suppressions(const std::string& value,std::vector<CrossbraceAxisKey>& out);
std::string serialize_crossbrace_suppressions(const std::vector<CrossbraceAxisKey>& entries);
bool add_crossbrace_suppression(std::vector<CrossbraceAxisKey>& entries,const CrossbraceAxisKey& key);
std::vector<size_t> plan_crossbrace_suppressions(const std::vector<SupportMember>& members,
    const std::vector<CrossbraceAxisKey>& requests);

// A manual connection joins two actual generated pillars or original automatic
// crossbraces at selected percentages (pillar bottom/top, brace canonical A/B).
// v1 pillar pair, v2 single diagonal, v3 two original diagonal members; keys
// are local to the generated geometry, never arbitrary free-space endpoints.
struct ManualCrossbraceLink {
    CrossbraceAxisKey first{},second{};
    int first_height=20,second_height=80,diameter_percent=80;
    // v4: optional two-segment pillar connection, joint location is measured
    // downward from the higher attachment in physical print coordinates.
    int joint_percent=0;
    std::array<int,3> joint_offset_um{0,0,0};
    // v5: one explicitly identified native root manual rod may be an anchor.
    // Legacy records default to original automatic/pillar anchors only.
    bool first_manual=false,second_manual=false;
    // v6: explicit manual anchor on an already-generated dependent rod.
    bool chain_anchor=false;
};
bool parse_manual_crossbrace_links(const std::string& value,std::vector<ManualCrossbraceLink>& out);
std::string serialize_manual_crossbrace_links(const std::vector<ManualCrossbraceLink>& entries);
bool add_manual_crossbrace_link(std::vector<ManualCrossbraceLink>& entries,ManualCrossbraceLink spec);
// Atomic replacement: preserve the original on invalid/duplicate requests and list order.
bool replace_manual_crossbrace_link(std::vector<ManualCrossbraceLink>& entries,size_t index,ManualCrossbraceLink spec);
// Explicit atomic removal of one verified root and only the v5 children
// that refer to its actual generated axes. Caller must resolve actual axes.
bool remove_manual_root_with_dependents(std::vector<ManualCrossbraceLink>& entries,size_t root_index,
    const std::vector<CrossbraceAxisKey>& actual_axes,size_t& removed);
struct CrossbraceModelRepairFinding {
    CrossbraceAxisKey axis{};
    size_t source_index=0;
    double overlap_volume_mm3=0.;
};
struct CrossbraceModelRepairReport {
    size_t eligible=0,separated=0,exact_attempts=0,positive=0,verified_zero=0,unverified=0,protected_branches=0;
    bool limited=false;
    std::vector<CrossbraceModelRepairFinding> recommended;
};
// Conservative proposal only: exact positive model penetration and at least
// one other model-clear automatic connection on the same unique pillar pair.
CrossbraceModelRepairReport propose_crossbrace_model_repairs(const TriangleMesh& model,
    const std::vector<SupportMember>& members,size_t mesh_steps,const std::vector<ManualCrossbraceLink>& manual,
    const std::vector<CrossbraceAxisKey>& existing,size_t pair_budget=32);

std::optional<SupportMember> make_manual_crossbrace(const ManualCrossbraceLink& spec,
    const SupportMember& first,const SupportMember& second,double slope_rad,double max_length,double minimum_z);
std::optional<std::array<SupportMember,2>> make_split_manual_crossbrace(const ManualCrossbraceLink& spec,
    const SupportMember& first,const SupportMember& second,double slope_rad,double max_length,double minimum_z);
// Complete padded vertical pedestal bounding prism against actual faces and containment.
bool pedestal_envelope_clear(const IndexedMesh& mesh,const Vec3d& base,double radius,double height,double safety_mm);
bool crossbrace_envelope_clear(const IndexedMesh& model,const Vec3d& start,const Vec3d& end,
    double radius,double safety_mm);
// Read-only actual candidate geometry. The envelope check does not replace
// the final tree rebuild's bridge-distance or duplicate/member checks.
struct ManualCrossbracePreview {
    std::vector<SupportMember> sections;
    std::vector<bool> model_clear_by_section;
    double total_length_mm=0.;
    bool geometry_valid=false,model_clear=false;
};
ManualCrossbracePreview preview_manual_crossbrace(const ManualCrossbraceLink& spec,const SupportMember& first,
    const SupportMember& second,const IndexedMesh& model,double slope_rad,double max_length,double minimum_z,double safety_mm);
// Resolve actual generated root rod axes, not predicted absent geometry.
// Returns no value if output or source axes are missing or ambiguous.
std::optional<std::vector<CrossbraceAxisKey>> actual_manual_connection_axes(const ManualCrossbraceLink& spec,
    const std::vector<SupportMember>& members,double slope_rad,double max_length,double minimum_z);
std::optional<std::vector<CrossbraceAxisKey>> actual_manual_root_axes(const ManualCrossbraceLink& spec,
    const std::vector<SupportMember>& members,double slope_rad,double max_length,double minimum_z);
// Actual generated dependency graph; unresolved and ambiguous output/anchor
// ownership disables destructive subtree operations.
struct ManualSupportDependencyGraph {
    std::string source_metadata;
    std::vector<std::optional<size_t>> parent;
    std::vector<std::optional<std::vector<CrossbraceAxisKey>>> output_axes;
    size_t verified_outputs=0,verified_edges=0;
    bool complete=false;
};
ManualSupportDependencyGraph analyze_manual_support_dependencies(const std::vector<ManualCrossbraceLink>& entries,
    const std::vector<SupportMember>& members,double slope_rad,double max_length,double minimum_z);
bool remove_manual_subtree(std::vector<ManualCrossbraceLink>& entries,size_t source_index,
    const ManualSupportDependencyGraph& graph,size_t& removed);
// Whole-subtree relocation preserves the anchor lineage and segment count.
// Only actual old subtree rods are excluded from conservative clearance.
struct ManualSubtreeRodPreview { size_t request_index=0; SupportMember before,after; };
struct ManualSubtreeRelocationPlan {
    std::vector<ManualCrossbraceLink> links;
    std::vector<ManualSubtreeRodPreview> preview_rods;
    size_t moved_requests=0,proposed_rods=0,blocked_request=0,adjusted_descendants=0;
    size_t scaled_descendants=0;double diameter_scale=1.;
    int max_anchor_adjustment_percent=0;
    std::string failure_reason;
    bool valid=false;
};
ManualSubtreeRelocationPlan plan_manual_subtree_relocation(const std::vector<ManualCrossbraceLink>& entries,size_t source_index,
    const ManualCrossbraceLink& root_proposal,const ManualSupportDependencyGraph& graph,const std::vector<SupportMember>& members,
    const IndexedMesh& model,double slope_rad,double max_length,double minimum_z,double safety_mm,bool scale_descendant_diameters=false,bool reanchor_external=false,bool reanchor_parent=false);
// Relocate an actual v5 child, excluding only its own uniquely matched old
// generated rod from conservative straight-member clearance screening.
struct ManualDependentRelocationPreview {
    ManualCrossbracePreview proposed;
    std::optional<CrossbraceAxisKey> old_axis,new_axis;
    bool source_verified=false,other_members_clear=false;
};
ManualDependentRelocationPreview preview_manual_dependent_relocation(const ManualCrossbraceLink& current,
    const ManualCrossbraceLink& proposed,const std::vector<SupportMember>& members,const IndexedMesh& model,
    double slope_rad,double max_length,double minimum_z,double safety_mm);
// An explicitly requested short model-to-model vertical support. The stored
// upper coordinate is object-local; the solver accepts its transformed
// print-space counterpart. Dimensions are physical millimetres.
struct MiniSupportRequest {
    Vec3d upper=Vec3d::Zero();
    double max_gap=3.,shaft_diameter=.5,tip_diameter=.35;
    double upper_penetration=.08,lower_penetration=.08;
    // Optional independent lower diameter and exposed axial head lengths.
    // Zero retains the original symmetric/automatic v1 behavior.
    double lower_tip_diameter=0.,upper_head_length=0.,lower_head_length=0.;
};
struct MiniSupportPlan {
    Vec3d upper=Vec3d::Zero(),lower=Vec3d::Zero();
    std::array<SupportMember,3> segments;
    double gap=0.;
    size_t upper_face=0,lower_face=0; // actual verified nearest/ray face identities
};
bool parse_mini_support_requests(const std::string& value,std::vector<MiniSupportRequest>& out);
std::string serialize_mini_support_requests(const std::vector<MiniSupportRequest>& requests);
bool valid_mini_support_request(const MiniSupportRequest& request);
// Conservative verified planar-contact subset (up to 60 degrees, with
// explicit slope-dependent penetration and head clearance). Returns no plan if the
// complete contact footprint, intervening clearance or penetration cannot be
// verified against real model triangles. An old custom-engine shape is not assumed.
std::optional<MiniSupportPlan> plan_mini_support(const IndexedMesh& model,const MiniSupportRequest& physical,double ground_z);
bool mini_support_clear_of_support_mesh(const MiniSupportPlan& plan,const IndexedMesh& supports,double safety_mm);
bool mini_support_pair_clear(const MiniSupportPlan& a,const MiniSupportPlan& b,double safety_mm);
struct MiniSupportCandidates {std::vector<MiniSupportPlan> plans;bool limited=false;};
MiniSupportCandidates find_mini_support_candidates(const IndexedMesh& model,const MiniSupportRequest& dimensions,double ground_z,
    const IndexedMesh* supports=nullptr,double spacing_mm=2.,size_t limit=64,
    size_t first_face=0,size_t last_face=std::numeric_limits<size_t>::max(),
    const std::function<bool(const MiniSupportPlan&)>& accept={});
// Read-only cross-instance candidate review in one actual common bed frame.
struct CrossMiniInstanceView {
    size_t id=0;
    const indexed_triangle_set *model=nullptr,*supports=nullptr,*pad=nullptr;
};
struct CrossMiniCandidate {size_t upper_instance=0,lower_instance=0;MiniSupportPlan plan;};
struct CrossMiniReport {
    bool evaluated=false,limited=false;
    size_t instances=0,unavailable=0;
    std::vector<CrossMiniCandidate> candidates;
};
// Persistent geometry-bound cross-object link. Identities are object-scoped
// random 128-bit hexadecimal tokens persisted in 3MF; duplicates are errors.
struct CrossMiniSavedLink {
    std::string lower_identity;
    MiniSupportRequest request; // upper point in original source-model coordinates
    Vec3d lower_local=Vec3d::Zero();
};
bool valid_cross_mini_identity(const std::string& identity);
bool parse_cross_mini_links(const std::string& value,std::vector<CrossMiniSavedLink>& out);
std::string serialize_cross_mini_links(const std::vector<CrossMiniSavedLink>& links);
struct CrossMiniExactRequest {
    size_t lower_instance=0;
    Vec3d expected_lower=Vec3d::Zero();
};
// With an exact request, evaluate only the supplied physical upper point;
// never substitute another candidate or another lower instance.
CrossMiniReport find_cross_instance_mini_candidates(const std::vector<CrossMiniInstanceView>& instances,size_t upper_index,
    const MiniSupportRequest& dimensions,double spacing_mm=2.,size_t limit=64,const CrossMiniExactRequest* exact=nullptr);
// Closed 45-sided single solid of a reverified coaxial three-member plan.
// The short shaft overlaps of the native members are absorbed into the
// common outer surface; there are no internal caps or disconnected shells.
TriangleMesh make_cross_mini_solid(const MiniSupportPlan& verified);
// A branch may touch only its two uniquely matched generated target axes.
bool manual_branch_clear(const SupportMember& link,const std::vector<SupportMember>& original,
    const CrossbraceAxisKey& first,const CrossbraceAxisKey& second);
// Whole-request atomic metadata addition for a row of parallel/staggered
// links on two real pillars. Positive or negative step is a percentage of
// each pillar's own height. All new axes must be physically separated.
bool add_manual_crossbrace_series(std::vector<ManualCrossbraceLink>& entries,ManualCrossbraceLink base,
    const SupportMember& first,const SupportMember& second,const IndexedMesh& model,
    int count,int step,double slope_rad,double max_length,double minimum_z,double safety_mm);
// Actual native polygonal straight-member surface/containment findings.
// Intentional tree joints can be reported too; this is not a Boolean overlap volume.
struct SupportMemberMeshPairFinding {
    size_t first=0,second=0,triangle_pairs=0;
    bool contained=false;
};
struct SupportMemberMeshReview {
    size_t members=0,valid_members=0,invalid_members=0;
    size_t sweep_pairs=0,reviewed_pairs=0,triangle_candidates=0;
    size_t surface_pairs=0,contained_pairs=0,uncertain_pairs=0;
    size_t containment_queries=0;
    bool evaluated=false,limited=false;
    std::vector<SupportMemberMeshPairFinding> findings;
};
// Independent exact polygonal review of pairs involving an auxiliary tree
// component. Straight-member pairs are already covered by mesh_review.
// Pair indices: original straight-member source order, then valid heads,
// junctions, pedestals and anchors in their original source order.
struct SupportAuxiliaryMeshReview {
    SupportMemberMeshReview pairs;
    size_t straight=0,heads=0,junctions=0,pedestals=0,anchors=0,mesh_triangles=0;
    size_t meshed_components=0,invalid_mesh_components=0;
};
struct SupportMemberExactOverlap {
    bool valid=false,empty=false,limited=false;
    double first_volume_mm3=0.,second_volume_mm3=0.,overlap_volume_mm3=0.;
};
// Uses actual straight-member mesher and the cached tree facet count.
// Normal support joints may have positive overlap. Not a strength guarantee.
SupportMemberExactOverlap exact_support_member_overlap(const SupportMember& first,const SupportMember& second,size_t mesh_steps);
struct SupportMemberClearanceReport {
    SupportMemberMeshReview mesh_review;
    SupportAuxiliaryMeshReview auxiliary_mesh_review;
    size_t members = 0, valid_members = 0, invalid_members = 0;
    size_t mesh_steps=0; // actual cached facet resolution, zero for standalone descriptor-only review
    size_t pillars = 0, bridges = 0, crossbridges = 0, tapered_bridges = 0, manual_crossbridges = 0;
    size_t manual_links_requested=0, manual_links_applied=0;
    size_t crossbrace_suppressions_requested=0,crossbrace_suppressions_applied=0;
    size_t pillar_width_overrides_requested=0,pillar_width_overrides_applied=0;
    size_t pillar_shape_overrides_requested=0,pillar_shape_overrides_applied=0;
    size_t pillar_bottom_overrides_requested=0,pillar_bottom_overrides_applied=0;
    size_t pillar_styles_requested=0,pillar_styles_applied=0;
    size_t default_styles_requested=0,default_styles_applied=0,default_styles_excluded=0;
    bool default_styles_limited=false;
    size_t candidate_pairs = 0, body_proximity_pairs = 0, end_region_pairs = 0;
    bool evaluated = false, limited = false;
    std::vector<SupportMemberInspection> inspections; // first 500 valid, actual source order
};
SupportMemberClearanceReport assess_support_member_clearance(
    const std::vector<SupportMember>& members, size_t pair_limit = 500000);

// A sampled normal-direction chord through the actual model material.
// Requiring a reciprocal exit rejects ambiguous/open geometry rather than
// claiming exact global minimum wall thickness.
struct WallThicknessFinding {
    size_t face = 0;
    Vec3d point = Vec3d::Zero();
    double thickness_mm = 0.;
};
struct WallThicknessReport {
    size_t faces = 0, sampled_faces = 0, samples = 0, measured = 0, uncertain = 0, thin = 0;
    size_t invalid_indices = 0, invalid_vertices = 0;
    double threshold_mm = 0., min_measured_mm = 0.;
    bool evaluated = false, limited = false, geometry_unavailable = false;
    std::vector<WallThicknessFinding> findings; // bounded list of smallest measured chords
    std::vector<WallThicknessFinding> risk_markers; // deterministic, spatially distributed thin samples (max 2000)
};
WallThicknessReport assess_wall_thickness(const indexed_triangle_set& mesh,
    double threshold_mm, size_t sample_limit = 40000);

// Geometric review of true surface pairs and both mesh vertex sets.
// No geometric check proves print strength or reliable solid containment
// for a non-manifold or inconsistently wound input mesh.
struct SupportQualityReport {
    size_t contacts = 0, invalid_contacts = 0, detached_contacts = 0, deep_contacts = 0;
    size_t overlapping_pairs = 0, sampled_vertices = 0, suspected_penetrating_vertices = 0;
    bool overlap_scan_limited = false;
    double worst_surface_distance_mm = 0.;
    std::vector<size_t> suspect_contact_indices;
    // Bounded actual contact positions, not a claim of verified strength.
    // A finite flagged contact is kept separate from unflagged contacts.
    std::vector<Vec3d> unflagged_contact_markers, flagged_contact_markers;
    SupportMeshIntersectionReport mesh_intersections;
    SupportContainmentReport containment;
    SupportMemberClearanceReport member_clearance;
};

SupportQualityReport assess_support_quality(const IndexedMesh &mesh, const SupportPoints &points,
    const std::vector<Vec3f> &support_vertices, double allowed_penetration_mm);

// Calculate the normals for the selected points (from 'points' set) on the
// mesh. This will call squared distance for each point.
PointSet normals(const PointSet& points,
    const IndexedMesh& convert_mesh,
    double eps = 0.05,  // min distance from edges
    std::function<void()> throw_on_cancel = [](){},
    const std::vector<unsigned>& selected_points = {});

}} // namespace Slic3r::sla

#endif // INDEXEDMESH_H
