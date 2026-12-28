#ifndef SLA_HOLLOWING_HPP
#define SLA_HOLLOWING_HPP

#include "libslic3r/Point.hpp"
#include <array>
#include <cstddef>
#include "libslic3r/libslic3r.h"
#include "libslic3r/ExPolygon.hpp"
#include <functional>
#include <memory>
#include <optional>
#include <libslic3r/TriangleMesh.hpp>
#include <libslic3r/SLA/JobController.hpp>
#include <utility>
#include <vector>

namespace Slic3r {

namespace sla {

struct HollowingConfig
{
    double min_thickness    = 2.;
    double quality          = 0.5;
    double closing_distance = 0.5;
    bool enabled = true;
    bool keep_largest_cavity = false; // opt-in, leave other regions solid
    bool lattice_enabled = false;      // opt-in open rectilinear internal reinforcement
    double lattice_pitch = 8.;
    double lattice_width = 1.5;
};

enum HollowingFlags { hfRemoveInsideTriangles = 0x1 };

// All data related to a generated mesh interior. Includes the 3D grid and mesh
// and various metadata. No need to manipulate from outside.
struct Interior;
struct InteriorDeleter { void operator()(Interior *p); };
using  InteriorPtr = std::unique_ptr<Interior, InteriorDeleter>;

indexed_triangle_set &      get_mesh(Interior &interior);
const indexed_triangle_set &get_mesh(const Interior &interior);

struct DrainHole
{
    Vec3f pos;
    Vec3f normal;
    float radius;
    float height;
    bool  failed = false;
    // Zero preserves the historical cylindrical geometry. Positive values
    // describe a convergent frustum's physical inner end radius.
    float end_radius = 0.f;
    // 0 keeps the historical 32-sided geometry and legacy analytic ray tests.
    // Explicit polygon profiles store a vertex phase in the local axis frame.
    unsigned polygon_sides = 0;
    float polygon_rotation_deg = 0.f;
    size_t effective_sides() const { return polygon_sides ? polygon_sides : steps; }
    bool tapered() const { return end_radius>0.f && end_radius<radius; }
    float inner_radius() const { return end_radius>0.f?end_radius:radius; }
    bool valid_taper() const;

    DrainHole()
        : pos(Vec3f::Zero()), normal(Vec3f::UnitZ()), radius(5.f), height(10.f)
    {}

    DrainHole(Vec3f p, Vec3f n, float r, float h, bool fl = false)
        : pos(p), normal(n), radius(r), height(h), failed(fl)
    {}

    bool operator==(const DrainHole &sp) const;
    
    bool operator!=(const DrainHole &sp) const { return !(sp == (*this)); }

    bool is_inside(const Vec3f& pt) const;
    bool matches_polygon_wall(const Vec3d& center, const Vec3f& face_normal) const;

    bool get_intersections(const Vec3f& s, const Vec3f& dir,
                           std::array<std::pair<float, Vec3d>, 2>& out) const;
    
    indexed_triangle_set to_mesh() const;
    
    template<class Archive> inline void serialize(Archive &ar)
    {
        ar(pos, normal, radius, height, failed, end_radius, polygon_sides, polygon_rotation_deg);
    }

    static constexpr size_t steps = 32;
};

using DrainHoles = std::vector<DrainHole>;
// Establish a physical regular polygon vertex phase when a hole is picked;
// transform a saved local polygon tangent into a new physical axis frame.
bool set_drain_polygon_profile(DrainHole& hole,const Transform3d& object_to_scene,unsigned sides,double rotation_deg);
std::optional<double> transformed_drain_polygon_phase(const DrainHole& hole,const Transform3d& transform,const Vec3d& physical_axis);

struct DrainPlugEntry {
    size_t hole_index=0;
    double radius_mm=0.,length_mm=0.,x_mm=0.,y_mm=0.;
    double tip_radius_mm=0.; // physical radius at the insertion-depth end
};
struct DrainPlugLayout {
    indexed_triangle_set mesh;
    std::vector<DrainPlugEntry> entries;
    double width_mm=0.,depth_mm=0.,height_mm=0.;
};
// Independent closed cylindrical test plugs for the saved physical hole sizes.
// No scaling of plugs to fit; rejects invalid selected holes or oversized layout.
std::optional<DrainPlugLayout> make_drain_plug_layout(const DrainHoles& holes,const std::vector<bool>& selected,
    double radial_clearance_mm,double max_length_mm,double available_width_mm,double available_depth_mm,
    bool match_taper=false);

// Exact original direction modes with world X/Y Euler tilt. mode 1 =
// surface inward normal, 2 = world -Z, 3 = world +Z; mode 0 remains
// the existing relative tilt/azimuth UI. Refuse directions outside the
// native verified inward 60-degree cone, rather than changing the axis.
struct DrainWorldDirection {
    Vec3d axis=Vec3d::Zero();
    double tilt_degrees=0.,azimuth_degrees=0.;
};
std::optional<DrainWorldDirection> drain_world_direction(const Vec3d& scene_outward_normal,int mode,double x_degrees,double y_degrees);

// World-space raycast result to the object-local representation persisted in 3MF.
// The hole axis points INTO the clicked surface. Diameter/depth are print mm.
std::optional<DrainHole> drain_hole_from_surface(const Transform3d &object_to_scene,
                                                const Vec3d &scene_position,
                                                const Vec3d &scene_outward_normal,
                                                double diameter, double depth,
                                                double tilt_degrees = 0., double azimuth_degrees = 0.,
                                                double end_diameter = 0.);

// Compute a bounded through-hole from the original physical model. Verify
// an entry/exit sequence along the center axis, and place the inward cap
// beyond all triangles that could intersect the entry-radius cylinder.
// A convergent taper lies inside that cylinder on the inward side; apply
// the requested inner diameter only after depth is verified. Returns no hole
// if surface, crossings, depth or tapered outer-cap clearance is invalid.
// The resulting physical profile uses the existing 3MF schema.
std::optional<DrainHole> through_drain_hole_from_surface(const TriangleMesh& local_mesh,
    const Transform3d& object_to_scene, const Vec3d& scene_position,
    const Vec3d& scene_outward_normal, double diameter,
    double tilt_degrees=0., double azimuth_degrees=0., double end_diameter=0.);

// Reorient selected existing object-level holes relative to the original
// surface in one physical instance. No partial edit: an invalid/off-surface
// selected anchor rejects the whole batch; unselected holes remain untouched.
std::optional<DrainHoles> reorient_drain_holes(const TriangleMesh& local_mesh,
    const Transform3d& object_to_scene, const DrainHoles& original,
    const std::vector<bool>& selected, double tilt_degrees, double azimuth_degrees);

// Explicit profile replacement for a selected batch. Manual physical dimensions,
// unchanged anchors and axes; convergent profiles require a verified original
// surface and a finite outward cap clearance for the selected physical instance. Zero inner diameter
// restores a cylinder. Reject the entire batch on invalid geometry or sizes.
std::optional<DrainHoles> edit_drain_hole_profiles(const TriangleMesh& local_mesh,
    const Transform3d& object_to_scene,const DrainHoles& original,
    const std::vector<bool>& selected,double entry_diameter,double inner_diameter,double depth);

class IndexedMesh;
// Required axial extension of a tapered cutter, accounting for the widening
// outer radius. No value if a finite bounded cap cannot clear the tangent
// plane at the saved anchor. Dimensions are physical print millimeters.
std::optional<double> tapered_drain_cap_extension(double entry_radius,double inner_radius,double depth,
    double inward_cosine,double anchor_outward_offset=0.);
std::optional<double> verified_tapered_drain_entry_extension(const IndexedMesh& surface,const DrainHole& hole);
// For a valid anchored oblique cylinder, extend the entry cap outward
// enough to clear the local tangent plane, retaining its inward endpoint.
// Imported/off-surface or extreme directions retain the historical default.
double drain_hole_entry_extension(const IndexedMesh& surface, const DrainHole& hole);

constexpr float HoleStickOutLength = 1.f;

InteriorPtr generate_interior(const TriangleMesh &mesh,
                              const HollowingConfig &  = {},
                              const JobController &ctl = {});

// Will do the hollowing
void hollow_mesh(TriangleMesh &mesh, const HollowingConfig &cfg, int flags = 0);

// Hollowing prepared in "interior", merge with original mesh
void hollow_mesh(TriangleMesh &mesh, const Interior &interior, int flags = 0);

void remove_inside_triangles(TriangleMesh &mesh, const Interior &interior,
                             const std::vector<bool> &exclude_mask = {});

double get_distance(const Vec3f &p, const Interior &interior);

template<class T>
FloatingOnly<T> get_distance(const Vec<3, T> &p, const Interior &interior)
{
    return get_distance(Vec3f(p.template cast<float>()), interior);
}

void cut_drainholes(std::vector<ExPolygons> & obj_slices,
                    const std::vector<float> &slicegrid,
                    float                     closing_radius,
                    const sla::DrainHoles &   holes,
                    std::function<void(void)> thr);

inline void swap_normals(indexed_triangle_set &its)
{
    for (auto &face : its.indices)
        std::swap(face(0), face(2));
}

} // namespace sla
} // namespace Slic3r

#endif // HOLLOWINGFILTER_H
