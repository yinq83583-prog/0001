#ifndef SLA_SUPPORTTREE_HPP
#define SLA_SUPPORTTREE_HPP

#include <math.h>
#include <vector>
#include <array>
#include <memory>
#include <Eigen/Geometry>

#include <libslic3r/Polygon.hpp>
#include <libslic3r/ExPolygon.hpp>
#include <libslic3r/TriangleMesh.hpp>

#include <libslic3r/SLA/Pad.hpp>
#include <libslic3r/SLA/IndexedMesh.hpp>
#include <libslic3r/SLA/SupportPoint.hpp>
#include <libslic3r/SLA/JobController.hpp>

namespace Slic3r {

class TriangleMesh;
class Model;
class ModelInstance;
class ModelObject;

namespace sla {

enum class PillarConnectionMode
{
    zigzag,
    cross,
    dynamic
};

struct SupportTreeConfig
{
    bool   enabled = true;
    bool   native_branching_tree = false;
    double max_weight_on_model_support = 10.;
    ExPolygons branching_bed; // actual common instance-local physical LCD footprint
    
    // Radius in mm of the pointing side of the head.
    double head_front_radius_mm = 0.2;

    // How much the pinhead has to penetrate the model surface
    double head_penetration_mm = 0.5;

    // Radius of the back side of the 3d arrow.
    double head_back_radius_mm = 0.5;

    double head_fallback_radius_mm = 0.25;

    // Width in mm from the back sphere center to the front sphere center.
    double head_width_mm = 1.0;

    // How to connect pillars
    PillarConnectionMode pillar_connection_mode = PillarConnectionMode::dynamic;
    // Opt-in crossbrace diameter. Original routing and pillar dimensions
    // are unchanged by the global setting; individual vertical keys can widen
    // a uniquely matched pillar after all original connections are built.
    int crossbrace_diameter_percent = 100;
    std::vector<CrossbraceWidthOverride> crossbrace_width_overrides;
    int native_pillar_style=0; // object-level automatic style, individual requests take precedence
    int native_head_shape=0; // object-level actual terminal shape, 0 native round
    std::vector<ManualCrossbraceLink> manual_crossbrace_links;
    std::vector<MiniSupportRequest> manual_mini_supports;
    std::vector<HeadWidthRequest> manual_head_widths;
    bool head_width_metadata_valid=true,head_widths_manual_contacts=true;
    bool mini_support_metadata_valid=true;
    std::vector<CrossbraceAxisKey> crossbrace_suppressions;

    // Only generate pillars that can be routed to ground
    bool ground_facing_only = false;

    // TODO: unimplemented at the moment. This coefficient will have an impact
    // when bridges and pillars are merged. The resulting pillar should be a bit
    // thicker than the ones merging into it. How much thicker? I don't know
    // but it will be derived from this value.
    double pillar_widening_factor = 0.5;

    // Radius in mm of the pillar base.
    double base_radius_mm = 2.0;

    // The height of the pillar base cone in mm.
    double base_height_mm = 1.0;

    // The default angle for connecting support sticks and junctions.
    double bridge_slope = M_PI/4;

    // The max length of a bridge in mm
    double max_bridge_length_mm = 10.0;

    // The max distance of a pillar to pillar link.
    double max_pillar_link_distance_mm = 10.0;

    // The elevation in Z direction upwards. This is the space between the pad
    // and the model object's bounding box bottom.
    double object_elevation_mm = 10;
    
    // The shortest distance between a pillar base perimeter from the model
    // body. This is only useful when elevation is set to zero.
    double pillar_base_safety_distance_mm = 0.5;
    
    unsigned max_bridges_on_pillar = 3;
    
    double head_fullwidth() const {
        return 2 * head_front_radius_mm + head_width_mm +
               2 * head_back_radius_mm - head_penetration_mm;
    }

    // /////////////////////////////////////////////////////////////////////////
    // Compile time configuration values (candidates for runtime)
    // /////////////////////////////////////////////////////////////////////////

    // The max Z angle for a normal at which it will get completely ignored.
    static const double constexpr normal_cutoff_angle = 150.0 * M_PI / 180.0;

    // The shortest distance of any support structure from the model surface
    static const double constexpr safety_distance_mm = 0.5;

    static const double constexpr max_solo_pillar_height_mm = 15.0;
    static const double constexpr max_dual_pillar_height_mm = 35.0;
    static const double constexpr optimizer_rel_score_diff = 1e-6;
    static const unsigned constexpr optimizer_max_iterations = 1000;
    static const unsigned constexpr pillar_cascade_neighbors = 3;
    
};

// TODO: Part of future refactor
//class SupportConfig {
//    std::optional<SupportTreeConfig> tree_cfg {std::in_place_t{}}; // fill up
//    std::optional<PadConfig>         pad_cfg;
//};

enum class MeshType { Support, Pad };

struct SupportableMesh
{
    IndexedMesh  emesh;
    SupportPoints pts;
    SupportTreeConfig cfg;
//    PadConfig     pad_cfg;

    explicit SupportableMesh(const indexed_triangle_set & trmsh,
                             const SupportPoints &sp,
                             const SupportTreeConfig &c)
        : emesh{trmsh}, pts{sp}, cfg{c}
    {}
    
    explicit SupportableMesh(const IndexedMesh   &em,
                             const SupportPoints &sp,
                             const SupportTreeConfig &c)
        : emesh{em}, pts{sp}, cfg{c}
    {}
};

// Structural display classes of actual native component faces, not
// inferred contact provenance or a replacement support mesh.
enum class SupportSolidClass : size_t { Head=0,Pillar,Bridge,AutomaticCrossbrace,ManualCrossbrace,TaperedBridge,Junction,Base,Anchor,Count };
constexpr size_t SupportSolidClassCount=size_t(SupportSolidClass::Count);
struct SupportSolidDisplay {
    std::array<indexed_triangle_set,SupportSolidClassCount> meshes;
    std::array<size_t,SupportSolidClassCount> components{};
    size_t source_faces=0,group_faces=0;
    bool evaluated=false,limited=false,complete_match=false;
};
/// The class containing mesh data for the generated supports.
class SupportTree
{
    JobController m_ctl;
public:
    using UPtr = std::unique_ptr<SupportTree>;
    
    static UPtr create(const SupportableMesh &input,
                       const JobController &ctl = {});

    virtual ~SupportTree() = default;

    virtual SupportMemberClearanceReport member_clearance_report() const { return {}; }
    virtual SupportMemberExactOverlap exact_component_overlap(size_t,size_t) const { return {}; }
    virtual SupportSolidDisplay support_solid_display() const {return {};}
    virtual PedestalSizeReport pedestal_size_report() const {return {};}
    virtual HeadWidthReport head_width_report() const {return {};}

    virtual const indexed_triangle_set &retrieve_mesh(MeshType meshtype) const = 0;
    // Exact native ordinary support mesh before any miniature members were appended.
    // nullptr means no verified snapshot; an empty nonnull mesh is a verified empty baseline.
    virtual const indexed_triangle_set* miniature_base_mesh() const {return nullptr;}

    /// Adding the "pad" under the supports.
    /// modelbase will be used according to the embed_object flag in PoolConfig.
    /// If set, the plate will be interpreted as the model's intrinsic pad. 
    /// Otherwise, the modelbase will be unified with the base plate calculated
    /// from the supports.
    virtual const indexed_triangle_set &add_pad(const ExPolygons &modelbase,
                                                const PadConfig & pcfg) = 0;

    virtual void remove_pad() = 0;
    
    std::vector<ExPolygons> slice(const std::vector<float> &,
                                  float closing_radius) const;
    
    void retrieve_full_mesh(indexed_triangle_set &outmesh) const;
    
    const JobController &ctl() const { return m_ctl; }
};

}

}

#endif // SLASUPPORTTREE_HPP
