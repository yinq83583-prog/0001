#include "libslic3r/SLA/JobController.hpp"
#include <cassert>
#include <Eigen/Geometry>
#include "libslic3r/libslic3r.h"
#include <cmath>
#include <array>
#include "libslic3r/Point.hpp"
#include <cstddef>
#include <cstdlib>
#include "libslic3r/ExPolygon.hpp"
#include <algorithm>
#include "libslic3r/SLA/Concurrency.hpp"
#include <functional>
#include <limits>
#include <mutex>
#include <numeric>
#include <openvdb/openvdb.h>
#include <optional>

#include <libslic3r/OpenVDBUtils.hpp>
#include <libslic3r/Exception.hpp>
#include <map>
#include <libslic3r/TriangleMesh.hpp>
#include <libslic3r/TriangleMeshSlicer.hpp>
#include <libslic3r/SLA/Hollowing.hpp>
#include <libslic3r/SLA/IndexedMesh.hpp>
#include <libslic3r/ClipperUtils.hpp>
#include <libslic3r/QuadricEdgeCollapse.hpp>
#include <libslic3r/SLA/SupportTreeMesher.hpp>

#include <boost/log/trivial.hpp>

#include <libslic3r/I18N.hpp>
#include <utility>
#include <vector>
#include "libslic3r/BoundingBox.hpp"
#include "libslic3r/SLA/Pad.hpp"

//! macro used to mark string used at localization,
//! return same string
#define L(s) Slic3r::I18N::translate(s)

namespace Slic3r {
namespace sla {

struct Interior {
    indexed_triangle_set mesh;
    openvdb::FloatGrid::Ptr gridptr;
    mutable std::optional<openvdb::FloatGrid::ConstAccessor> accessor;

    double closing_distance = 0.;
    double thickness = 0.;
    double voxel_scale = 1.;
    double nb_in = 3.;  // narrow band width inwards
    double nb_out = 3.; // narrow band width outwards
    // Full narrow band is the sum of the two above values.

    void reset_accessor() const  // This resets the accessor and its cache
    // Not a thread safe call!
    {
        if (gridptr)
            accessor = gridptr->getConstAccessor();
    }
};

void InteriorDeleter::operator()(Interior *p)
{
    delete p;
}

indexed_triangle_set &get_mesh(Interior &interior)
{
    return interior.mesh;
}

const indexed_triangle_set &get_mesh(const Interior &interior)
{
    return interior.mesh;
}

static InteriorPtr generate_interior_verbose(const TriangleMesh & mesh,
                                             const JobController &ctl,
                                             double min_thickness,
                                             double voxel_scale,
                                             double closing_dist)
{
    double offset = voxel_scale * min_thickness;
    double D = voxel_scale * closing_dist;
    float  out_range = 0.1f * float(offset);
    float  in_range = 1.1f * float(offset + D);

    if (ctl.stopcondition()) return {};
    else ctl.statuscb(0, L("Hollowing"));

    auto gridptr = mesh_to_grid(mesh.its, {}, voxel_scale, out_range, in_range);

    assert(gridptr);

    if (!gridptr) {
        BOOST_LOG_TRIVIAL(error) << "Returned OpenVDB grid is NULL";
        return {};
    }

    if (ctl.stopcondition()) return {};
    else ctl.statuscb(30, L("Hollowing"));

    double iso_surface = D;
    auto   narrowb = double(in_range);
    gridptr = redistance_grid(*gridptr, -(offset + D), narrowb, narrowb);

    if (ctl.stopcondition()) return {};
    else ctl.statuscb(70, L("Hollowing"));

    double adaptivity = 0.;
    InteriorPtr interior = InteriorPtr{new Interior{}};

    interior->mesh = grid_to_mesh(*gridptr, iso_surface, adaptivity);
    interior->gridptr = gridptr;

    if (ctl.stopcondition()) return {};
    else ctl.statuscb(100, L("Hollowing"));

    interior->closing_distance = D;
    interior->thickness = offset;
    interior->voxel_scale = voxel_scale;
    interior->nb_in = narrowb;
    interior->nb_out = narrowb;

    return interior;
}

// Keep an actual closed cavity boundary, not a guessed XY projection.
// Generated VDB surfaces are expected to be consistently wound. An opposite
// winding component can bound a nested solid island; never fill it by
// treating every surface as a separate cavity. Refuse ambiguous topology.
static bool keep_largest_closed_cavity(Interior &interior,const JobController &ctl)
{
    if(interior.mesh.empty() || !interior.gridptr)return false;
    if(interior.mesh.indices.size()>2000000 || interior.mesh.vertices.size()>2000000)return false;
    // The regular lossless simplifier can leave zero-area collapsed faces
    // in its welded output. Clean only a verification copy; do not change a
    // single-cavity result or its original distance field.
    auto verified=interior.mesh;
    its_remove_degenerate_faces(verified);
    its_compactify_vertices(verified);
    auto parts=its_split(verified);
    if(parts.empty() || parts.size()>1024){BOOST_LOG_TRIVIAL(warning)<<"Main cavity: no or too many mesh components";return false;}
    auto closed_wound=[](const indexed_triangle_set& mesh) {
        if(mesh.empty())return false;
        for(const auto& v:mesh.vertices)if(!v.allFinite())return false;
        // Every undirected edge must have precisely two opposite incidences.
        std::map<std::pair<int,int>,std::pair<int,int>> edges;
        for(const auto& f:mesh.indices) {
            for(int k=0;k<3;++k)if(f[k]<0 || size_t(f[k])>=mesh.vertices.size())return false;
            if(f[0]==f[1] || f[1]==f[2] || f[2]==f[0])return false;
            for(int k=0;k<3;++k) {
                const int a=f[k],b=f[(k+1)%3];
                auto& count=edges[{std::min(a,b),std::max(a,b)}];
                if(++count.first>2)return false;
                count.second+=a<b?1:-1;
            }
        }
        for(const auto& edge:edges)if(edge.second.first!=2 || edge.second.second!=0)return false;
        return true;
    };
    const auto mesh_bounds=[](const indexed_triangle_set& mesh) {
        Vec3d lo=mesh.vertices.front().cast<double>(),hi=lo;
        for(const auto& v:mesh.vertices) {const Vec3d p=v.cast<double>();lo=lo.cwiseMin(p);hi=hi.cwiseMax(p);}
        return std::make_pair(lo,hi);
    };
    const double tolerance=2./interior.voxel_scale;
    auto same_boundary=[&](const indexed_triangle_set& first,const indexed_triangle_set& second) {
        if(first.empty() || second.empty())return false;
        const double a=double(its_volume(first)),b=double(its_volume(second));
        if(!std::isfinite(a) || !std::isfinite(b) || a*b<=0. ||
           std::abs(a-b)>std::max(.05,std::abs(a)*.10))return false;
        const auto x=mesh_bounds(first),y=mesh_bounds(second);
        return (x.first-y.first).cwiseAbs().maxCoeff()<=tolerance &&
               (x.second-y.second).cwiseAbs().maxCoeff()<=tolerance;
    };
    // If simplification created degenerate seams or disconnected fragments,
    // the original native isosurface can prove that there is exactly one
    // cavity and no physical change is needed. This fallback never chooses
    // between multiple raw cavities and never changes the ordinary mesh/SDF.
    auto verify_single_raw=[&]() {
        if(ctl.stopcondition())return false;
        auto raw=grid_to_mesh(*interior.gridptr,interior.closing_distance,0.);
        if(raw.empty() || raw.indices.size()>2000000 || raw.vertices.size()>2000000) {
            BOOST_LOG_TRIVIAL(warning)<<"Main cavity: original isosurface unavailable";return false;
        }
        its_merge_vertices(raw);its_remove_degenerate_faces(raw);its_compactify_vertices(raw);
        if(its_number_of_patches(raw)==1 && closed_wound(raw) && same_boundary(verified,raw))
            return true;
        BOOST_LOG_TRIVIAL(warning)<<"Main cavity: simplified boundary could not be verified as a single original closed isosurface";
        return false;
    };
    if(parts.size()==1) {
        const double volume=double(its_volume(parts.front()));
        if(closed_wound(parts.front()) && std::isfinite(volume) && std::abs(volume)>EPSILON)return true;
        return verify_single_raw();
    }
    size_t largest=0;double max_volume=0.,total_volume=0.;
    int sign=0;
    for(size_t i=0;i<parts.size();++i) {
        if(ctl.stopcondition())return false;
        if(!closed_wound(parts[i])){BOOST_LOG_TRIVIAL(warning)<<"Main cavity: disconnected boundary not closed and consistently wound, part="<<i;return verify_single_raw();}
        const double volume=its_volume(parts[i]);
        if(!std::isfinite(volume) || std::abs(volume)<=EPSILON)return verify_single_raw();
        const int current_sign=volume<0.?-1:1;
        if(sign && sign!=current_sign){BOOST_LOG_TRIVIAL(warning)<<"Main cavity: nested or oppositely wound boundary";return false;}
        sign=current_sign;total_volume+=std::abs(volume);
        if(std::abs(volume)>max_volume){largest=i;max_volume=std::abs(volume);}
    }
    if(ctl.stopcondition())return false;
    // Rebuild the SDF of the exact chosen native cavity at zero isovalue.
    // Its original mesh remains the authoritative boundary for both the
    // native 3D preview and the layer subtraction. The SDF is also replaced
    // so internal-triangle trimming cannot act on a filled-away cavity.
    auto outward=parts[largest];
    if(sign<0)swap_normals(outward);
    auto replacement=mesh_to_grid(outward,{},float(interior.voxel_scale),
        float(interior.nb_out),float(interior.nb_in));
    if(ctl.stopcondition() || !replacement)return false;
    auto check=grid_to_mesh(*replacement,0.,0.);
    if(ctl.stopcondition() || check.empty() || check.indices.size()>2000000 ||
       its_number_of_patches(check)!=1 || !closed_wound(check))return false;
    const double rebuilt_volume=std::abs(double(its_volume(check)));
    if(!std::isfinite(rebuilt_volume) || std::abs(rebuilt_volume-max_volume)>std::max(.05,max_volume*.10))
        return false;
    const auto expected=mesh_bounds(parts[largest]);
    // The grid must agree with the chosen cavity's location and scale to
    // within two native voxels, not merely have a similar volume.
    const auto actual=mesh_bounds(check);
    if((actual.first-expected.first).cwiseAbs().maxCoeff()>tolerance ||
       (actual.second-expected.second).cwiseAbs().maxCoeff()>tolerance)return false;
    interior.accessor.reset();
    interior.gridptr=std::move(replacement);
    interior.mesh=std::move(parts[largest]);
    interior.closing_distance=0.;
    BOOST_LOG_TRIVIAL(info)<<"Native SLA main cavity: retained one of "<<parts.size()
        <<", kept volume mm3="<<max_volume<<", filled cavity volume mm3="<<total_volume-max_volume;
    return true;
}

// A connected open 3D rectilinear lattice, not solid XY partitions.
// Long square struts in X, Y and Z are unioned in the native VDB pipeline;
// subtract that solid from the hollow cavity, never from the model exterior.
static bool add_internal_lattice(Interior &interior,const HollowingConfig& cfg,const JobController &ctl)
{
    const double pitch=cfg.lattice_pitch,width=cfg.lattice_width,scale=interior.voxel_scale;
    if(!std::isfinite(pitch) || !std::isfinite(width) || !std::isfinite(scale) ||
       pitch<6. || pitch>30. || width<1. || width>4. || width>pitch/3. ||
       scale<=0. || interior.mesh.empty() || !interior.gridptr ||
       interior.mesh.indices.size()>2000000 || interior.mesh.vertices.size()>2000000)return false;
    Vec3d low=interior.mesh.vertices.front().cast<double>(),high=low;
    for(const auto& v:interior.mesh.vertices) {
        if(!v.allFinite())return false;
        const Vec3d p=v.cast<double>();low=low.cwiseMin(p);high=high.cwiseMax(p);
    }
    const Vec3d extent=high-low;
    if(!extent.allFinite() || extent.minCoeff()<3.*width || extent.maxCoeff()>500. ||
       (extent.array()*scale).prod()>128000000.)return false;
    const double margin=width*.5+1./scale;
    std::array<std::vector<double>,3> lines;
    for(int axis=0;axis<3;++axis) {
        const double center=(low[axis]+high[axis])*.5;
        for(int k=-32;k<=32;++k) {
            const double at=center+double(k)*pitch;
            if(at>=low[axis]+margin && at<=high[axis]-margin)lines[axis].push_back(at);
        }
        if(lines[axis].empty() || lines[axis].size()>32)return false;
    }
    const size_t rods=lines[0].size()*lines[1].size()+lines[0].size()*lines[2].size()+lines[1].size()*lines[2].size();
    if(!rods || rods>128)return false;
    indexed_triangle_set skeleton;
    for(int axis=0;axis<3;++axis) {
        const int u=(axis+1)%3,v=(axis+2)%3;
        for(double a:lines[u])for(double b:lines[v]) {
            if(ctl.stopcondition())return false;
            Vec3d start=low,dim=Vec3d::Constant(width);
            start[axis]-=margin;dim[axis]=extent[axis]+2.*margin;
            start[u]=a-width*.5;start[v]=b-width*.5;
            auto box=its_make_cube(dim.x(),dim.y(),dim.z());
            for(auto& vertex:box.vertices)vertex+=start.cast<float>();
            its_merge(skeleton,box);
        }
    }
    // Native union of the actual rod meshes. Use the same physical voxel
    // scale and narrow bands as the hollowing SDF.
    const auto grid_lattice=mesh_to_grid(skeleton,{},float(scale),float(interior.nb_out),float(interior.nb_in));
    if(!grid_lattice || ctl.stopcondition())return false;
    auto cavity=redistance_grid(*interior.gridptr,interior.closing_distance,interior.nb_out,interior.nb_in);
    if(!cavity || ctl.stopcondition())return false;
    subtract_level_set_grid(*cavity,*grid_lattice);
    if(ctl.stopcondition())return false;
    cavity=redistance_grid(*cavity,0.,interior.nb_out,interior.nb_in);
    if(!cavity || ctl.stopcondition())return false;
    auto result=grid_to_mesh(*cavity,0.,0.);
    if(result.empty() || result.indices.size()>2000000 || result.vertices.size()>2000000)return false;
    its_merge_vertices(result);its_compactify_vertices(result);
    if(its_num_open_edges(result)!=0)return false;
    const double old_volume=double(its_volume(interior.mesh)),new_volume=double(its_volume(result));
    if(!std::isfinite(old_volume) || !std::isfinite(new_volume) || old_volume*new_volume<=0. ||
       std::abs(new_volume)<=EPSILON || std::abs(old_volume)-std::abs(new_volume)<=std::max(.01,std::abs(old_volume)*.0005))
        return false;
    // No external bars are added. Do not accept a rebuilt cavity extending
    // outside the original cavity's physical bounds beyond voxel tolerance.
    const double tolerance=2./scale;
    for(const auto& v:result.vertices) {
        if(!v.allFinite())return false;
        const Vec3d p=v.cast<double>();
        if((p.array()<(low.array()-tolerance)).any() || (p.array()>(high.array()+tolerance)).any())return false;
    }
    if(ctl.stopcondition())return false;
    interior.accessor.reset();interior.gridptr=std::move(cavity);
    interior.mesh=std::move(result);interior.closing_distance=0.;
    BOOST_LOG_TRIVIAL(info)<<"Native SLA internal lattice: rods="<<rods<<", pitch="<<pitch<<", width="<<width
        <<", added internal material mm3="<<std::abs(old_volume)-std::abs(new_volume);
    return true;
}

InteriorPtr generate_interior(const TriangleMesh &   mesh,
                              const HollowingConfig &hc,
                              const JobController &  ctl)
{
    static const double MIN_OVERSAMPL = 3.5;
    static const double MAX_OVERSAMPL = 8.;

    // I can't figure out how to increase the grid resolution through openvdb
    // API so the model will be scaled up before conversion and the result
    // scaled down. Voxels have a unit size. If I set voxelSize smaller, it
    // scales the whole geometry down, and doesn't increase the number of
    // voxels.
    //
    // max 8x upscale, min is native voxel size
    auto voxel_scale = MIN_OVERSAMPL + (MAX_OVERSAMPL - MIN_OVERSAMPL) * hc.quality;

    InteriorPtr interior =
        generate_interior_verbose(mesh, ctl, hc.min_thickness, voxel_scale,
                                  hc.closing_distance);

    if (interior && !interior->mesh.empty()) {

        // flip normals back...
        swap_normals(interior->mesh);

        // simplify mesh lossless
        float loss_less_max_error = 2*std::numeric_limits<float>::epsilon();
        its_quadric_edge_collapse(interior->mesh, 0U, &loss_less_max_error);

        its_compactify_vertices(interior->mesh);
        its_merge_vertices(interior->mesh);

        // flip normals back...
        swap_normals(interior->mesh);
    }
    if(hc.keep_largest_cavity) {
        if(ctl.stopcondition())return {};
        if(!interior || !keep_largest_closed_cavity(*interior,ctl)) {
            if(ctl.stopcondition())return {};
            throw Slic3r::SlicingError(L("Cannot isolate a verified main hollow cavity. Use all cavities or repair the model."));
        }
    }
    if(hc.lattice_enabled) {
        if(ctl.stopcondition())return {};
        if(!interior || !add_internal_lattice(*interior,hc,ctl)) {
            if(ctl.stopcondition())return {};
            throw Slic3r::SlicingError(L("Cannot build a verified internal lattice. Reduce the model or adjust the pitch and width."));
        }
    }

    return interior;
}

std::optional<double> tapered_drain_cap_extension(double entry_radius,double inner_radius,double depth,
    double inward_cosine,double anchor_outward_offset)
{
    if(!std::isfinite(entry_radius) || !std::isfinite(inner_radius) || !std::isfinite(depth) ||
       !std::isfinite(inward_cosine) || !std::isfinite(anchor_outward_offset) ||
       entry_radius<=0. || inner_radius<=0. || inner_radius>entry_radius || depth<=0. ||
       inward_cosine<.5-1.e-5 || inward_cosine>1.+1.e-5 || std::abs(anchor_outward_offset)>.21)
        return std::nullopt;
    const double cosine=std::clamp(inward_cosine,.5,1.);
    const double sine=std::sqrt(std::max(0.,1.-cosine*cosine));
    const double slope=(entry_radius-inner_radius)/depth;
    if(!std::isfinite(slope) || slope>1.+1.e-5)return std::nullopt;
    // The cap grows by slope*extension as it is moved outward.
    // min signed cap distance = offset + extension*cos - (radius+slope*extension)*sin.
    // Require the historical one axial millimeter clearance projected onto
    // the actual original tangent plane. If slope*tan(theta)>=1, a wider
    // cap would always intersect that plane: reject instead of guessing.
    const double denominator=cosine-slope*sine;
    if(denominator<=1.e-5)return std::nullopt;
    const double extension=std::max(double(HoleStickOutLength),
        (double(HoleStickOutLength)*cosine+entry_radius*sine-anchor_outward_offset)/denominator);
    const double outer_radius=entry_radius+slope*extension;
    if(!std::isfinite(extension) || extension>50. || !std::isfinite(outer_radius) || outer_radius>45.)
        return std::nullopt;
    return extension;
}

std::optional<DrainWorldDirection> drain_world_direction(const Vec3d& scene_outward_normal,int mode,double x_degrees,double y_degrees)
{
    if(!scene_outward_normal.allFinite()||scene_outward_normal.squaredNorm()<1e-12||
       mode<1||mode>3||!std::isfinite(x_degrees)||!std::isfinite(y_degrees)||
       std::abs(x_degrees)>80.||std::abs(y_degrees)>80.)return std::nullopt;
    const Vec3d inward=-scene_outward_normal.normalized();
    Vec3d base=inward;
    if(mode==2)base=-Vec3d::UnitZ();
    if(mode==3)base=Vec3d::UnitZ();
    // Three.js Euler XYZ with Z=0 rotates the vector by Y then X.
    const Eigen::AngleAxisd rx(x_degrees*PI/180.,Vec3d::UnitX()),ry(y_degrees*PI/180.,Vec3d::UnitY());
    const Vec3d axis=(rx*(ry*base)).normalized();
    if(!axis.allFinite())return std::nullopt;
    const double alignment=std::clamp(axis.dot(inward),-1.,1.);
    if(alignment<std::cos(PI/3.)-1e-10)return std::nullopt;
    Vec3d tangent=Vec3d::UnitX()-inward*inward.x();
    if(tangent.squaredNorm()<1e-8)tangent=Vec3d::UnitY()-inward*inward.y();
    tangent.normalize();
    const Vec3d bitangent=inward.cross(tangent);
    const double tilt=std::min(60.,std::acos(alignment)*180./PI);
    double azimuth=tilt<1e-7?0.:std::atan2(axis.dot(bitangent),axis.dot(tangent))*180./PI;
    if(azimuth<0.)azimuth+=360.;
    const double a=tilt*PI/180.,b=azimuth*PI/180.;
    const Vec3d reconstructed=std::cos(a)*inward+std::sin(a)*(std::cos(b)*tangent+std::sin(b)*bitangent);
    if((reconstructed-axis).norm()>1e-6)return std::nullopt;
    return DrainWorldDirection{axis,tilt,azimuth};
}

std::optional<DrainHole> drain_hole_from_surface(const Transform3d &object_to_scene,
                                                const Vec3d &scene_position,
                                                const Vec3d &scene_outward_normal,
                                                double diameter, double depth,
                                                double tilt_degrees, double azimuth_degrees,double end_diameter)
{
    if (!object_to_scene.matrix().allFinite() || !scene_position.allFinite() ||
        !scene_outward_normal.allFinite() || scene_outward_normal.squaredNorm() < 1e-12 ||
        std::abs(object_to_scene.linear().determinant()) < 1e-12 ||
        !std::isfinite(diameter) || diameter < 0.5 || diameter > 30. ||
        !std::isfinite(depth) || depth < 0.5 || depth > 100. ||
        !std::isfinite(tilt_degrees) || tilt_degrees < 0. || tilt_degrees > 60. ||
        !std::isfinite(azimuth_degrees) || azimuth_degrees < 0. || azimuth_degrees > 360. ||
        !std::isfinite(end_diameter) || end_diameter<0. ||
        (end_diameter>0. && (end_diameter<.5 || end_diameter>diameter || (diameter-end_diameter)*.5>depth)))
        return std::nullopt;

    const Vec3d pos = object_to_scene.inverse() * scene_position;
    // A surface normal is a covector: map world to local with A^T,
    // not A^-1, even when the instance is nonuniformly scaled.
    // The tilt is in the actual selected instance's physical scene, not
    // in the possibly nonuniformly scaled object coordinates. Azimuth 0
    // is projected scene X (scene Y if X is nearly parallel to the normal).
    const Vec3d inward=-scene_outward_normal.normalized();
    Vec3d tangent=Vec3d::UnitX()-inward*inward.x();
    if (tangent.squaredNorm()<1e-8) tangent=Vec3d::UnitY()-inward*inward.y();
    tangent.normalize();
    const Vec3d bitangent=inward.cross(tangent);
    const double tilt=tilt_degrees*PI/180., bearing=azimuth_degrees*PI/180.;
    const Vec3d axis=std::cos(tilt)*inward+std::sin(tilt)*(std::cos(bearing)*tangent+std::sin(bearing)*bitangent);
    // Stored hole axes use the same covector convention as surface normals.
    const Vec3d normal = object_to_scene.linear().transpose() * axis;
    if (!pos.allFinite() || !normal.allFinite() || normal.squaredNorm() < 1e-12)
        return std::nullopt;
    const Vec3f local_pos = pos.cast<float>();
    const Vec3f local_axis = normal.normalized().cast<float>();
    if (!local_pos.allFinite() || !local_axis.allFinite())
        return std::nullopt;
    DrainHole hole(local_pos, local_axis, float(diameter * 0.5), float(depth));
    if(end_diameter>0. && end_diameter<diameter) {
        hole.end_radius=float(end_diameter*.5);
        if(!tapered_drain_cap_extension(hole.radius,hole.end_radius,hole.height,std::cos(tilt)))return std::nullopt;
    }
    return hole;
}

std::optional<DrainHole> through_drain_hole_from_surface(const TriangleMesh& local_mesh,
    const Transform3d& object_to_scene, const Vec3d& scene_position,
    const Vec3d& scene_outward_normal, double diameter,
    double tilt_degrees, double azimuth_degrees,double end_diameter)
{
    // Determine depth using the conservative entry-radius cylinder. The
    // inward taper only narrows, so no part of it escapes this envelope.
    if(!std::isfinite(end_diameter) || end_diameter<0. ||
       (end_diameter>0. && (end_diameter<.5 || end_diameter>diameter)))return std::nullopt;
    auto hole=drain_hole_from_surface(object_to_scene,scene_position,scene_outward_normal,
                                     diameter,1.,tilt_degrees,azimuth_degrees);
    if (!hole || local_mesh.its.indices.empty() || local_mesh.its.indices.size()>3000000)
        return std::nullopt;
    TriangleMesh mesh=local_mesh;
    mesh.transform(object_to_scene,true);
    for (const auto& v:mesh.its.vertices)
        if (!v.allFinite()) return std::nullopt;
    for (const auto& f:mesh.its.indices)
        for (int k=0;k<3;++k)
            if (f[k]<0 || size_t(f[k])>=mesh.its.vertices.size()) return std::nullopt;
    const IndexedMesh surface(mesh);
    int face=-1;
    Vec3d closest=Vec3d::Zero();
    const double sqdist=surface.squared_distance(scene_position,face,closest);
    if (face<0 || !std::isfinite(sqdist) || sqdist>0.2*0.2)
        return std::nullopt;
    const Vec3d outward=surface.normal_by_face_id(face);
    if (!outward.allFinite() || outward.dot(scene_outward_normal.normalized())<.9)
        return std::nullopt;
    // Snap a near-surface picking error back to the verified original surface.
    hole=drain_hole_from_surface(object_to_scene,closest,outward,diameter,1.,tilt_degrees,azimuth_degrees);
    if (!hole) return std::nullopt;
    const Vec3d axis=(object_to_scene.linear().inverse().transpose()*hole->normal.cast<double>()).normalized();
    if (!axis.allFinite()) return std::nullopt;
    constexpr double start_offset=.25;
    const auto hits=surface.query_ray_hits(closest-start_offset*axis,axis);
    if (hits.empty() || hits.size()>10000) return std::nullopt;
    bool inside=false;
    int previous_sign=0;
    double previous=-1.,last_exit=0.;
    for (const auto& hit:hits) {
        if (!hit.is_hit() || !std::isfinite(hit.distance()) || hit.distance()<0.) return std::nullopt;
        const double dot=hit.normal().dot(axis);
        if (!std::isfinite(dot) || std::abs(dot)<1e-5) return std::nullopt;
        const int sign=dot>0.?1:-1;
        if (previous>=0. && std::abs(hit.distance()-previous)<1e-4) {
            if (sign!=previous_sign) return std::nullopt;
            continue; // shared triangle edges can return coincident hits
        }
        if (previous<0. && (sign!=-1 || std::abs(hit.distance()-start_offset)>.025))
            return std::nullopt;
        if ((sign>0)!=inside) return std::nullopt;
        inside=!inside;
        previous=hit.distance();
        previous_sign=sign;
        if (!inside) last_exit=previous-start_offset;
    }
    if (inside || !std::isfinite(last_exit) || last_exit<1e-4) return std::nullopt;

    // A center ray alone misses the far edge of an oblique bore. Each
    // triangle capable of reaching the cylinder's bounding square must
    // lie below the cap; its largest axial vertex coordinate is a
    // conservative bound on all points of that triangle. This also covers
    // disjoint shells along the chosen direction, without cutting other objects.
    const Vec3d tangent=axis.unitOrthogonal();
    const Vec3d bitangent=axis.cross(tangent);
    const double r=double(hole->radius)+.001;
    double farthest_projection=last_exit;
    for (const auto& f:mesh.its.indices) {
        double xmin=std::numeric_limits<double>::infinity(), ymin=xmin, xmax=-xmin, ymax=-xmin, depth=-xmin;
        for (int k=0;k<3;++k) {
            const Vec3d d=mesh.its.vertices[f[k]].cast<double>()-closest;
            const double x=d.dot(tangent),y=d.dot(bitangent);
            xmin=std::min(xmin,x); xmax=std::max(xmax,x);
            ymin=std::min(ymin,y); ymax=std::max(ymax,y);
            depth=std::max(depth,d.dot(axis));
        }
        if (xmin<=r && xmax>=-r && ymin<=r && ymax>=-r)
            farthest_projection=std::max(farthest_projection,depth);
    }
    const double depth=std::max(.5,farthest_projection+1.);
    // Never silently truncate a through-hole into a blind hole.
    if (!std::isfinite(depth) || depth>100.) return std::nullopt;
    hole->height=float(depth);
    if(end_diameter>0. && end_diameter<diameter) {
        // The inner radius is specified at the final verified cap, not a
        // guessed manual depth. Validate actual physical slope and widened
        // outer cap against the snapped original surface before saving.
        hole->end_radius=float(end_diameter*.5);
        if(!hole->valid_taper())return std::nullopt;
        DrainHole physical=*hole;
        physical.pos=(object_to_scene*hole->pos.cast<double>()).cast<float>();
        physical.normal=axis.cast<float>();
        if(!verified_tapered_drain_entry_extension(surface,physical))return std::nullopt;
    }
    return hole;
}

std::optional<DrainHoles> reorient_drain_holes(const TriangleMesh& local_mesh,
    const Transform3d& object_to_scene, const DrainHoles& original,
    const std::vector<bool>& selected, double tilt_degrees, double azimuth_degrees)
{
    if (original.size()!=selected.size() || std::none_of(selected.begin(),selected.end(),[](bool v){return v;}) ||
        !object_to_scene.matrix().allFinite() || std::abs(object_to_scene.linear().determinant())<1e-12 ||
        local_mesh.its.indices.empty() || local_mesh.its.indices.size()>3000000 ||
        !std::isfinite(tilt_degrees) || tilt_degrees<0. || tilt_degrees>60. ||
        !std::isfinite(azimuth_degrees) || azimuth_degrees<0. || azimuth_degrees>360.)
        return std::nullopt;
    // Keep the physical metric under nonuniform scale and correct the
    // winding of mirrored instances. Work from the pre-hole surface.
    TriangleMesh mesh=local_mesh;
    mesh.transform(object_to_scene,true);
    for (const auto& v:mesh.its.vertices)
        if (!v.allFinite()) return std::nullopt;
    for (const auto& f:mesh.its.indices)
        for (int k=0;k<3;++k)
            if (f[k]<0 || size_t(f[k])>=mesh.its.vertices.size()) return std::nullopt;
    const IndexedMesh surface(mesh);
    DrainHoles result=original;
    for (size_t i=0;i<original.size();++i) {
        if (!selected[i]) continue;
        const auto& hole=original[i];
        if(!hole.valid_taper())return std::nullopt;
        const Vec3d anchor=object_to_scene*hole.pos.cast<double>();
        if (!anchor.allFinite()) return std::nullopt;
        int face=-1;
        Vec3d closest=Vec3d::Zero();
        const double distance=surface.squared_distance(anchor,face,closest);
        if (face<0 || !std::isfinite(distance) || distance>0.2*0.2)
            return std::nullopt;
        const Vec3d outward=surface.normal_by_face_id(face);
        auto edited=drain_hole_from_surface(object_to_scene,anchor,outward,
            double(hole.radius)*2.,double(hole.height),tilt_degrees,azimuth_degrees,double(hole.end_radius)*2.);
        if (!edited) return std::nullopt;
        if(hole.tapered() && !tapered_drain_cap_extension(hole.radius,hole.end_radius,hole.height,
            std::cos(tilt_degrees*PI/180.),(anchor-closest).dot(outward)))return std::nullopt;
        // Do not silently move the original or change the hole dimensions,
        // including float rounding introduced by a round-trip transform.
        edited->pos=hole.pos;
        edited->radius=hole.radius;
        edited->height=hole.height;
        edited->end_radius=hole.end_radius;
        edited->polygon_sides=hole.polygon_sides;edited->polygon_rotation_deg=hole.polygon_rotation_deg;
        result[i]=*edited;
    }
    return result;
}

std::optional<DrainHoles> edit_drain_hole_profiles(const TriangleMesh& local_mesh,
    const Transform3d& object_to_scene,const DrainHoles& original,
    const std::vector<bool>& selected,double entry_diameter,double inner_diameter,double depth)
{
    if(original.size()!=selected.size() || std::none_of(selected.begin(),selected.end(),[](bool v){return v;}) ||
        !object_to_scene.matrix().allFinite() || std::abs(object_to_scene.linear().determinant())<1e-12 ||
        !std::isfinite(entry_diameter) || entry_diameter<.5 || entry_diameter>30. ||
        !std::isfinite(inner_diameter) || inner_diameter<0. || inner_diameter>entry_diameter ||
        (inner_diameter>0. && inner_diameter<.5) ||
        !std::isfinite(depth) || depth<.5 || depth>100. ||
        (inner_diameter>0. && (entry_diameter-inner_diameter)*.5>depth))
        return std::nullopt;
    const bool tapered=inner_diameter>0. && inner_diameter<entry_diameter;
    // Validate original anchors and calculate actual normals with the same
    // physical transform/winding correction as the existing reorientation.
    const auto normal_holes=reorient_drain_holes(local_mesh,object_to_scene,original,selected,0.,0.);
    if(!normal_holes)return std::nullopt;
    DrainHoles result=original;
    for(size_t i=0;i<original.size();++i) {
        if(!selected[i])continue;
        auto& h=result[i];
        const auto normal_matrix=object_to_scene.linear().inverse().transpose().eval();
        const Vec3d old_axis=normal_matrix*h.normal.cast<double>();
        const Vec3d expected_axis=normal_matrix*(*normal_holes)[i].normal.cast<double>();
        if(!old_axis.allFinite() || !expected_axis.allFinite() ||
            old_axis.squaredNorm()<1e-12 || expected_axis.squaredNorm()<1e-12)
            return std::nullopt;
        // Original anchor verification already allows <=0.2 mm picking
        // offset. Use its worst inward offset here; native slicing will
        // verify the exact physical tangent plane again.
        if(tapered && !tapered_drain_cap_extension(entry_diameter*.5,inner_diameter*.5,depth,
            old_axis.normalized().dot(expected_axis.normalized()),-.2))return std::nullopt;
        h.radius=float(entry_diameter*.5);
        h.end_radius=tapered?float(inner_diameter*.5):0.f;
        h.height=float(depth);
        h.failed=false;
        if(!h.valid_taper())return std::nullopt;
    }
    return result;
}

std::optional<double> verified_tapered_drain_entry_extension(const IndexedMesh& surface,const DrainHole& hole)
{
    if(!hole.tapered() || !hole.valid_taper() || !hole.pos.allFinite() ||
       !hole.normal.allFinite() || hole.normal.squaredNorm()<1e-12f)return std::nullopt;
    const Vec3d center=hole.pos.cast<double>();
    int face=-1;Vec3d closest=Vec3d::Zero();
    const double dist=surface.squared_distance(center,face,closest);
    if(face<0 || !std::isfinite(dist) || dist>.2*.2)return std::nullopt;
    const Vec3d outward=surface.normal_by_face_id(face);
    if(!outward.allFinite() || outward.squaredNorm()<1.e-12)return std::nullopt;
    const Vec3d n=outward.normalized();
    return tapered_drain_cap_extension(hole.radius,hole.end_radius,hole.height,
        -hole.normal.cast<double>().normalized().dot(n),(center-closest).dot(n));
}

double drain_hole_entry_extension(const IndexedMesh& surface,const DrainHole& hole)
{
    if (!hole.pos.allFinite() || !hole.normal.allFinite() || hole.normal.squaredNorm()<1e-12f ||
        !std::isfinite(hole.radius) || hole.radius<=0.f) return HoleStickOutLength;
    const Vec3d center=hole.pos.cast<double>();
    int face=-1;
    Vec3d closest=Vec3d::Zero();
    const double dist=surface.squared_distance(center,face,closest);
    if (face<0 || !std::isfinite(dist) || dist>0.2*0.2) return HoleStickOutLength;
    const Vec3d outward=surface.normal_by_face_id(face);
    const Vec3d axis=hole.normal.cast<double>().normalized();
    if (!outward.allFinite()) return HoleStickOutLength;
    const double cosine=-axis.dot(outward);
    // New tilt settings are limited to 60 degrees. Do not extrapolate
    // to an unbounded cylinder for an unrelated legacy/tangent direction.
    if (!std::isfinite(cosine) || cosine<0.5-1e-5 || cosine>0.99999)
        return HoleStickOutLength;
    const double sine=std::sqrt(std::max(0.,1.-cosine*cosine));
    return HoleStickOutLength+double(hole.radius)*sine/cosine;
}

indexed_triangle_set DrainHole::to_mesh() const
{
    if(!valid_taper())return {};
    auto r = double(radius);
    auto h = double(height);
    indexed_triangle_set hole = sla::cylinder(r, h, effective_sides());
    if (tapered() && valid_taper()) {
        for(auto& p:hole.vertices) {
            const float scale=1.f+(end_radius/radius-1.f)*(p.z()/height);
            p.x()*=scale;p.y()*=scale;
        }
    }
    if(polygon_sides){
        if(!normal.allFinite()||normal.squaredNorm()<1e-12f)return {};
        Eigen::Quaterniond q;q.setFromTwoVectors(Vec3d::UnitZ(),normal.cast<double>().normalized());
        const Eigen::AngleAxisd spin(double(polygon_rotation_deg)*PI/180.,Vec3d::UnitZ());
        for(auto& p:hole.vertices)p=(q*(spin*p.cast<double>())+pos.cast<double>()).cast<float>();
    } else {
        Eigen::Quaternionf q;q.setFromTwoVectors(Vec3f{0.f,0.f,1.f},normal);
        for(auto& p:hole.vertices)p=q*p+pos;
    }
    
    return hole;
}

// A regular polygon is specified by the physical direction of one vertex.
// The tangent is transformed as a vector; the axis is a normal. Their dot
// product remains zero even with non-uniform scale and reflection.
static std::optional<double> drain_vertex_phase(const Vec3d& axis,const Vec3d& direction)
{
    if(!axis.allFinite()||!direction.allFinite()||axis.squaredNorm()<1e-16||direction.squaredNorm()<1e-16)return std::nullopt;
    const Vec3d n=axis.normalized();
    const Vec3d t=direction-n*n.dot(direction);
    if(t.squaredNorm()<1e-16)return std::nullopt;
    Eigen::Quaterniond q;q.setFromTwoVectors(Vec3d::UnitZ(),n);
    const Vec3d local=q.conjugate()*t.normalized();
    if(!local.allFinite())return std::nullopt;
    return std::atan2(local.y(),local.x())*180./PI;
}

bool set_drain_polygon_profile(DrainHole& hole,const Transform3d& object_to_scene,unsigned sides,double rotation_deg)
{
    if(!hole.valid_taper()||!object_to_scene.matrix().allFinite()||std::abs(object_to_scene.linear().determinant())<1e-12||
        !std::isfinite(rotation_deg)||std::abs(rotation_deg)>360.||(sides&&(sides<6||sides>96))||(!sides&&rotation_deg!=0.))return false;
    if(!sides){hole.polygon_sides=0;hole.polygon_rotation_deg=0.f;return true;}
    const Vec3d axis=object_to_scene.linear().inverse().transpose()*hole.normal.cast<double>();
    if(!axis.allFinite()||axis.squaredNorm()<1e-16)return false;
    Eigen::Quaterniond q;q.setFromTwoVectors(Vec3d::UnitZ(),axis.normalized());
    const double phase=rotation_deg*PI/180.;
    const Vec3d tangent=q*Vec3d(std::cos(phase),std::sin(phase),0.);
    const auto local_phase=drain_vertex_phase(hole.normal.cast<double>(),object_to_scene.linear().inverse()*tangent);
    if(!local_phase)return false;
    hole.polygon_sides=sides;hole.polygon_rotation_deg=float(*local_phase);
    return hole.valid_taper();
}

std::optional<double> transformed_drain_polygon_phase(const DrainHole& hole,const Transform3d& transform,const Vec3d& physical_axis)
{
    if(!hole.valid_taper()||!transform.matrix().allFinite())return std::nullopt;
    if(!hole.polygon_sides)return 0.;
    if(!hole.normal.allFinite()||hole.normal.squaredNorm()<1e-12f)return std::nullopt;
    Eigen::Quaterniond q;q.setFromTwoVectors(Vec3d::UnitZ(),hole.normal.cast<double>().normalized());
    const double phase=double(hole.polygon_rotation_deg)*PI/180.;
    const Vec3d tangent=q*Vec3d(std::cos(phase),std::sin(phase),0.);
    return drain_vertex_phase(physical_axis,transform.linear()*tangent);
}

std::optional<DrainPlugLayout> make_drain_plug_layout(const DrainHoles& holes,const std::vector<bool>& selected,
    double clearance,double max_length,double available_width,double available_depth,bool match_taper)
{
    if (selected.size()!=holes.size() || !std::isfinite(clearance) || clearance<0. || clearance>1. ||
        !std::isfinite(max_length) || max_length<.2 || max_length>20. ||
        !std::isfinite(available_width) || !std::isfinite(available_depth) ||
        available_width<=0. || available_depth<=0. ||
        available_width>2000. || available_depth>2000.) return std::nullopt;
    DrainPlugLayout layout;
    for (size_t i=0;i<holes.size();++i) if (selected[i]) {
        const auto& h=holes[i];
        if (!h.pos.allFinite() || !h.normal.allFinite() || h.normal.squaredNorm()<1e-12f ||
            !std::isfinite(h.radius) || !std::isfinite(h.height) || h.radius<=0.f || h.radius>50.f ||
            h.height<.2f || h.height>100.f || h.failed || layout.entries.size()>=500) return std::nullopt;
        // Fit the maximum plug radius within the inscribed radius of the
        // actual native bore's polygon apothem, independent of relative facet rotation.
        if (!h.valid_taper()) return std::nullopt;
        const double length=std::min(max_length,double(h.height));
        const double facet=std::cos(PI/double(h.effective_sides()));
        const bool match=match_taper && h.tapered();
        // Wide base corresponds to the actual entry; the narrow tip is
        // evaluated at the requested insertion length, not the distant cap
        // when the user requests a shorter pin. Linear radial clearance is
        // conservative for every cross-section despite mating facet rotation.
        const double radius=(match?double(h.radius):double(h.inner_radius()))*facet-clearance;
        const double tip=(match?double(h.radius)+(double(h.inner_radius())-h.radius)*length/h.height:
            double(h.inner_radius()))*facet-clearance;
        if (radius<.1 || tip<.1 || tip>radius+1e-8) return std::nullopt;
        layout.entries.push_back({i,radius,length,0.,0.,tip});
    }
    if (layout.entries.empty()) return std::nullopt;
    std::stable_sort(layout.entries.begin(),layout.entries.end(),[](const auto& a,const auto& b){return a.radius_mm>b.radius_mm;});
    constexpr double gap=2.;
    double x=0.,y=0.,row=0.;
    for (auto& plug:layout.entries) {
        const double diameter=2.*plug.radius_mm;
        if (diameter>available_width || diameter>available_depth) return std::nullopt;
        if (x+diameter>available_width) {x=0.; y+=row+gap; row=0.;}
        if (y+diameter>available_depth) return std::nullopt;
        plug.x_mm=x+plug.radius_mm; plug.y_mm=y+plug.radius_mm;
        layout.width_mm=std::max(layout.width_mm,x+diameter);
        layout.depth_mm=std::max(layout.depth_mm,y+diameter);
        layout.height_mm=std::max(layout.height_mm,plug.length_mm);
        row=std::max(row,diameter);
        x+=diameter+gap;
        auto pin=sla::cylinder(plug.radius_mm,plug.length_mm,DrainHole::steps);
        if (pin.vertices.empty() || pin.indices.empty()) return std::nullopt;
        for (auto& v:pin.vertices) {
            const float scale=float(1.+(plug.tip_radius_mm/plug.radius_mm-1.)*double(v.z())/plug.length_mm);
            v.x()*=scale;v.y()*=scale;
            v+=Vec3f(float(plug.x_mm),float(plug.y_mm),0.f);
        }
        its_merge(layout.mesh,pin);
    }
    return layout;
}

bool DrainHole::valid_taper() const
{
    return std::isfinite(radius) && radius>0.f && std::isfinite(height) && height>0.f &&
        std::isfinite(polygon_rotation_deg) && std::abs(polygon_rotation_deg)<=360.f &&
        (polygon_sides?(polygon_sides>=6&&polygon_sides<=96):polygon_rotation_deg==0.f) &&
        std::isfinite(end_radius) && (end_radius==0.f ||
            (end_radius>=.25f && end_radius<=radius && radius-end_radius<=height+1e-5f));
}

bool DrainHole::operator==(const DrainHole &sp) const
{
    return (pos == sp.pos) && (normal == sp.normal) &&
            is_approx(radius, sp.radius) &&
            is_approx(height, sp.height) && is_approx(end_radius, sp.end_radius) &&
            polygon_sides==sp.polygon_sides && is_approx(polygon_rotation_deg,sp.polygon_rotation_deg);
}

bool DrainHole::is_inside(const Vec3f& pt) const
{
    if(!valid_taper())return false;
    if(polygon_sides){
        if(!pt.allFinite()||!normal.allFinite()||normal.squaredNorm()<1e-12f)return false;
        Eigen::Quaterniond q;q.setFromTwoVectors(Vec3d::UnitZ(),normal.cast<double>().normalized());
        const Vec3d p=q.conjugate()*(pt-pos).cast<double>();
        if(p.z()<=EPSILON||p.z()>height)return false;
        const double r=radius+(double(inner_radius())-radius)*p.z()/height;
        const double apothem=r*std::cos(PI/polygon_sides);
        for(unsigned i=0;i<polygon_sides;++i){
            const double a=double(polygon_rotation_deg)*PI/180.+2.*PI*(i+.5)/polygon_sides;
            if(std::cos(a)*p.x()+std::sin(a)*p.y()>=apothem)return false;
        }
        return true;
    }
    Eigen::Hyperplane<float, 3> plane(normal, pos);
    float dist = plane.signedDistance(pt);
    if (dist < float(EPSILON) || dist > height)
        return false;

    Eigen::ParametrizedLine<float, 3> axis(pos, normal);
    const float local_radius=tapered()?radius+(inner_radius()-radius)*dist/height:radius;
    if ( axis.squaredDistance(pt) < pow(local_radius, 2.f))
        return true;

    return false;
}


// Exact custom polygon side-plane test for the drilled mesh's trim mask.
// Retain wall faces by matching their physical facet position and normal.
bool DrainHole::matches_polygon_wall(const Vec3d& center,const Vec3f& face_normal) const
{
    if(!polygon_sides||!valid_taper()||!center.allFinite()||!face_normal.allFinite()||
        !normal.allFinite()||normal.squaredNorm()<1e-12f||face_normal.squaredNorm()<1e-12f)return false;
    Eigen::Quaterniond q;q.setFromTwoVectors(Vec3d::UnitZ(),normal.cast<double>().normalized());
    const Vec3d p=q.conjugate()*(center-pos.cast<double>());
    if(p.z()<-.01||p.z()>height+.01)return false;
    const Vec3d n=q.conjugate()*face_normal.cast<double>().normalized();
    const double facet=std::cos(PI/polygon_sides);
    const double k=(double(inner_radius())-radius)*facet/height;
    const double apothem=radius*facet+k*p.z();
    const double tolerance=std::max(.002,double(radius)*1e-4);
    bool matched=false;
    for(unsigned i=0;i<polygon_sides;++i){
        const double a=double(polygon_rotation_deg)*PI/180.+2.*PI*(i+.5)/polygon_sides;
        const Vec3d side(std::cos(a),std::sin(a),-k);
        const double distance=side.x()*p.x()+side.y()*p.y()-apothem;
        if(distance>tolerance)return false;
        if(std::abs(distance)<=tolerance&&std::abs(n.dot(side.normalized()))>.999)matched=true;
    }
    return matched;
}

// Given a line s+dir*t, find parameter t of intersections with the hole
// and the normal (points inside the hole). Outputs through out reference,
// returns true if two intersections were found.
bool DrainHole::get_intersections(const Vec3f& s, const Vec3f& dir,
                                  std::array<std::pair<float, Vec3d>, 2>& out)
                                  const
{
    assert(is_approx(normal.norm(), 1.f));
    if(!valid_taper())return false;
    const Eigen::ParametrizedLine<float, 3> ray(s, dir.normalized());

    for (size_t i=0; i<2; ++i)
        out[i] = std::make_pair(sla::IndexedMesh::hit_result::infty(), Vec3d::Zero());

    if(polygon_sides){
        if(!s.allFinite()||!dir.allFinite()||dir.squaredNorm()<1e-12f||!normal.allFinite()||normal.squaredNorm()<1e-12f)return false;
        Eigen::Quaterniond q;q.setFromTwoVectors(Vec3d::UnitZ(),normal.cast<double>().normalized());
        const Vec3d p=q.conjugate()*(s-pos).cast<double>();
        const Vec3d d=q.conjugate()*dir.cast<double>().normalized();
        double lo=-std::numeric_limits<double>::infinity(),hi=std::numeric_limits<double>::infinity();
        Vec3d nlo=Vec3d::Zero(),nhi=Vec3d::Zero();
        auto clip=[&](const Vec3d& n,double b){
            const double a=n.dot(d),c=b-n.dot(p);
            if(std::abs(a)<1e-12)return c>=-1e-9;
            const double t=c/a;
            if(a>0.&&t<hi){hi=t;nhi=-n.normalized();}
            if(a<0.&&t>lo){lo=t;nlo=-n.normalized();}
            return lo<=hi;
        };
        if(!clip(-Vec3d::UnitZ(),0.)||!clip(Vec3d::UnitZ(),height))return false;
        const double facet=std::cos(PI/polygon_sides);
        const double k=(double(inner_radius())-radius)*facet/height;
        for(unsigned i=0;i<polygon_sides;++i){
            const double a=double(polygon_rotation_deg)*PI/180.+2.*PI*(i+.5)/polygon_sides;
            if(!clip(Vec3d(std::cos(a),std::sin(a),-k),radius*facet))return false;
        }
        if(!std::isfinite(lo)||!std::isfinite(hi)||hi-lo<=1e-7)return false;
        // A line along a boundary is not a positive interior crossing.
        const Vec3d mid=p+d*((lo+hi)*.5);
        if(mid.z()<=1e-8||mid.z()>=height-1e-8)return false;
        for(unsigned i=0;i<polygon_sides;++i){
            const double a=double(polygon_rotation_deg)*PI/180.+2.*PI*(i+.5)/polygon_sides;
            if(std::cos(a)*mid.x()+std::sin(a)*mid.y()>=radius*facet+k*mid.z()-1e-8)return false;
        }
        out[0]={float(lo),q*nlo};out[1]={float(hi),q*nhi};return true;
    }

    if (tapered()) {
        if (!valid_taper() || !s.allFinite() || !dir.allFinite() || dir.squaredNorm()<1e-12f) return false;
        const Vec3d axis=normal.cast<double>().normalized();
        const Vec3d d=dir.cast<double>().normalized();
        const Vec3d p=(s-pos).cast<double>();
        const double z=p.dot(axis),dz=d.dot(axis),k=(double(end_radius)-radius)/height;
        const Vec3d radial=p-z*axis,dradial=d-dz*axis;
        const double r=radius+k*z;
        std::vector<std::pair<double,Vec3d>> hits;
        auto add=[&](double t,const Vec3d& n) {
            if (std::isfinite(t) && n.allFinite()) hits.emplace_back(t,n);
        };
        if (std::abs(dz)>1e-12) {
            for(int i=0;i<2;++i) {
                const double t=(double(i)*height-z)/dz;
                const double cap_r=i?end_radius:radius;
                if ((radial+t*dradial).squaredNorm()<=cap_r*cap_r+1e-8)
                    add(t,((i?-1.:1.)*axis).eval());
            }
        }
        const double A=dradial.squaredNorm()-k*k*dz*dz;
        const double B=2.*(radial.dot(dradial)-r*k*dz);
        const double C=radial.squaredNorm()-r*r;
        auto side=[&](double t) {
            const double h=z+t*dz;
            const Vec3d q=radial+t*dradial;
            if(h>1e-7 && h<height-1e-7 && q.squaredNorm()>1e-12)
                add(t,(-q.normalized()+k*axis).normalized());
        };
        if(std::abs(A)<1e-14) {
            if(std::abs(B)>1e-14)side(-C/B);
        } else {
            const double discriminant=B*B-4.*A*C;
            if(discriminant>1e-14) {
                const double root=std::sqrt(discriminant);
                side((-B-root)/(2.*A));side((-B+root)/(2.*A));
            }
        }
        std::sort(hits.begin(),hits.end(),[](const auto& a,const auto& b){return a.first<b.first;});
        hits.erase(std::unique(hits.begin(),hits.end(),[](const auto& a,const auto& b){return std::abs(a.first-b.first)<1e-6;}),hits.end());
        if(hits.size()!=2)return false;
        for(size_t i=0;i<2;++i)out[i]={float(hits[i].first),hits[i].second};
        return true;
    }

    const float sqr_radius = pow(radius, 2.f);

    // first check a bounding sphere of the hole:
    Vec3f center = pos+normal*height/2.f;
    float sqr_dist_limit = pow(height/2.f, 2.f) + sqr_radius ;
    if (ray.squaredDistance(center) > sqr_dist_limit)
        return false;

    // The line intersects the bounding sphere, look for intersections with
    // bases of the cylinder.

    size_t found = 0; // counts how many intersections were found
    Eigen::Hyperplane<float, 3> base;
    if (! is_approx(ray.direction().dot(normal), 0.f)) {
        for (size_t i=1; i<=1; --i) {
            Vec3f cylinder_center = pos+i*height*normal;
            if (i == 0) {
                // The hole base can be identical to mesh surface if it is flat
                // let's better move the base outward a bit
                cylinder_center -= EPSILON*normal;
            }
            base = Eigen::Hyperplane<float, 3>(normal, cylinder_center);
            Vec3f intersection = ray.intersectionPoint(base);
            // Only accept the point if it is inside the cylinder base.
            if ((cylinder_center-intersection).squaredNorm() < sqr_radius) {
                out[found].first = ray.intersectionParameter(base);
                out[found].second = (i==0 ? 1. : -1.) * normal.cast<double>();
                ++found;
            }
        }
    }
    else
    {
        // In case the line was perpendicular to the cylinder axis, previous
        // block was skipped, but base will later be assumed to be valid.
        base = Eigen::Hyperplane<float, 3>(normal, pos-EPSILON*normal);
    }

    // In case there is still an intersection to be found, check the wall
    if (found != 2 && ! is_approx(std::abs(ray.direction().dot(normal)), 1.f)) {
        // Project the ray onto the base plane
        Vec3f proj_origin = base.projection(ray.origin());
        Vec3f proj_dir = base.projection(ray.origin()+ray.direction())-proj_origin;
        // save how the parameter scales and normalize the projected direction
        float par_scale = proj_dir.norm();
        proj_dir = proj_dir/par_scale;
        Eigen::ParametrizedLine<float, 3> projected_ray(proj_origin, proj_dir);
        // Calculate point on the secant that's closest to the center
        // and its distance to the circle along the projected line
        Vec3f closest = projected_ray.projection(pos);
        float dist = sqrt((sqr_radius - (closest-pos).squaredNorm()));
        // Unproject both intersections on the original line and check
        // they are on the cylinder and not past it:
        for (int i=-1; i<=1 && found !=2; i+=2) {
            Vec3f isect = closest + i*dist * projected_ray.direction();
            Vec3f to_isect = isect-proj_origin;
            float par = to_isect.norm() / par_scale;
            if (to_isect.normalized().dot(proj_dir.normalized()) < 0.f)
                par *= -1.f;
            Vec3d hit_normal = (pos-isect).normalized().cast<double>();
            isect = ray.pointAt(par);
            // check that the intersection is between the base planes:
            float vert_dist = base.signedDistance(isect);
            if (vert_dist > 0.f && vert_dist < height) {
                out[found].first = par;
                out[found].second = hit_normal;
                ++found;
            }
        }
    }

    // If only one intersection was found, it is some corner case,
    // no intersection will be returned:
    if (found != 2)
        return false;

    // Sort the intersections:
    if (out[0].first > out[1].first)
        std::swap(out[0], out[1]);

    return true;
}

void cut_drainholes(std::vector<ExPolygons> & obj_slices,
                    const std::vector<float> &slicegrid,
                    float                     closing_radius,
                    const sla::DrainHoles &   holes,
                    std::function<void(void)> thr)
{
    TriangleMesh mesh;
    for (const sla::DrainHole &holept : holes)
        mesh.merge(TriangleMesh{holept.to_mesh()});
    
    if (mesh.empty()) return;
    
    std::vector<ExPolygons> hole_slices = slice_mesh_ex(mesh.its, slicegrid, closing_radius, thr);
    
    if (obj_slices.size() != hole_slices.size())
        BOOST_LOG_TRIVIAL(warning)
            << "Sliced object and drain-holes layer count does not match!";

    size_t until = std::min(obj_slices.size(), hole_slices.size());
    
    for (size_t i = 0; i < until; ++i)
        obj_slices[i] = diff_ex(obj_slices[i], hole_slices[i]);
}

void hollow_mesh(TriangleMesh &mesh, const HollowingConfig &cfg, int flags)
{
    InteriorPtr interior = generate_interior(mesh, cfg, JobController{});
    if (!interior) return;

    hollow_mesh(mesh, *interior, flags);
}

void hollow_mesh(TriangleMesh &mesh, const Interior &interior, int flags)
{
    if (mesh.empty() || interior.mesh.empty()) return;

    if (flags & hfRemoveInsideTriangles && interior.gridptr)
        remove_inside_triangles(mesh, interior);

    mesh.merge(TriangleMesh{interior.mesh});
}

// Get the distance of p to the interior's zero iso_surface. Interior should
// have its zero isosurface positioned at offset + closing_distance inwards form
// the model surface.
static double get_distance_raw(const Vec3f &p, const Interior &interior)
{
    assert(interior.gridptr);

    if (!interior.accessor) interior.reset_accessor();

    auto v       = (p * interior.voxel_scale).cast<double>();
    auto grididx = interior.gridptr->transform().worldToIndexCellCentered(
        {v.x(), v.y(), v.z()});

    return interior.accessor->getValue(grididx) ;
}

struct TriangleBubble { Vec3f center; double R; };

// Return the distance of bubble center to the interior boundary or NaN if the
// triangle is too big to be measured.
static double get_distance(const TriangleBubble &b, const Interior &interior)
{
    double R = b.R * interior.voxel_scale;
    double D = get_distance_raw(b.center, interior);

    return (D > 0. && R >= interior.nb_out) ||
           (D < 0. && R >= interior.nb_in)  ||
           ((D - R) < 0. && 2 * R > interior.thickness) ?
                std::nan("") :
                // FIXME: Adding interior.voxel_scale is a compromise supposed
                // to prevent the deletion of the triangles forming the interior
                // itself. This has a side effect that a small portion of the
                // bad triangles will still be visible.
                D - interior.closing_distance /*+ 2 * interior.voxel_scale*/;
}

double get_distance(const Vec3f &p, const Interior &interior)
{
    double d = get_distance_raw(p, interior) - interior.closing_distance;
    return d / interior.voxel_scale;
}

// A face that can be divided. Stores the indices into the original mesh if its
// part of that mesh and the vertices it consists of.
enum { NEW_FACE = -1};
struct DivFace {
    Vec3i32 indx;
    std::array<Vec3f, 3> verts;
    long faceid = NEW_FACE;
    long parent = NEW_FACE;
};

// Divide a face recursively and call visitor on all the sub-faces.
template<class Fn>
void divide_triangle(const DivFace &face, Fn &&visitor)
{
    std::array<Vec3f, 3> edges = {(face.verts[0] - face.verts[1]),
                                  (face.verts[1] - face.verts[2]),
                                  (face.verts[2] - face.verts[0])};

    std::array<size_t, 3> edgeidx = {0, 1, 2};

    std::sort(edgeidx.begin(), edgeidx.end(), [&edges](size_t e1, size_t e2) {
        return edges[e1].squaredNorm() > edges[e2].squaredNorm();
    });

    DivFace child1, child2;

    child1.parent   = face.faceid == NEW_FACE ? face.parent : face.faceid;
    child1.indx(0)  = -1;
    child1.indx(1)  = face.indx(edgeidx[1]);
    child1.indx(2)  = face.indx((edgeidx[1] + 1) % 3);
    child1.verts[0] = (face.verts[edgeidx[0]] + face.verts[(edgeidx[0] + 1) % 3]) / 2.;
    child1.verts[1] = face.verts[edgeidx[1]];
    child1.verts[2] = face.verts[(edgeidx[1] + 1) % 3];

    if (visitor(child1))
        divide_triangle(child1, std::forward<Fn>(visitor));

    child2.parent   = face.faceid == NEW_FACE ? face.parent : face.faceid;
    child2.indx(0)  = -1;
    child2.indx(1)  = face.indx(edgeidx[2]);
    child2.indx(2)  = face.indx((edgeidx[2] + 1) % 3);
    child2.verts[0] = child1.verts[0];
    child2.verts[1] = face.verts[edgeidx[2]];
    child2.verts[2] = face.verts[(edgeidx[2] + 1) % 3];

    if (visitor(child2))
        divide_triangle(child2, std::forward<Fn>(visitor));
}

void remove_inside_triangles(TriangleMesh &mesh, const Interior &interior,
                             const std::vector<bool> &exclude_mask)
{
    enum TrPos { posInside, posTouch, posOutside };

    auto &faces       = mesh.its.indices;
    auto &vertices    = mesh.its.vertices;
    auto bb           = mesh.bounding_box();

    bool use_exclude_mask = faces.size() == exclude_mask.size();
    auto is_excluded = [&exclude_mask, use_exclude_mask](size_t face_id) {
        return use_exclude_mask && exclude_mask[face_id];
    };

    // TODO: Parallel mode not working yet
    using exec_policy = ccr_seq;

    // Info about the needed modifications on the input mesh.
    struct MeshMods {

        // Just a thread safe wrapper for a vector of triangles.
        struct {
            std::vector<std::array<Vec3f, 3>> data;
            exec_policy::SpinningMutex        mutex;

            void emplace_back(const std::array<Vec3f, 3> &pts)
            {
                std::lock_guard lk{mutex};
                data.emplace_back(pts);
            }

            size_t size() const { return data.size(); }
            const std::array<Vec3f, 3>& operator[](size_t idx) const
            {
                return data[idx];
            }

        } new_triangles;

        // A vector of bool for all faces signaling if it needs to be removed
        // or not.
        std::vector<bool> to_remove;

        MeshMods(const TriangleMesh &mesh):
            to_remove(mesh.its.indices.size(), false) {}

        // Number of triangles that need to be removed.
        size_t to_remove_cnt() const
        {
            return std::accumulate(to_remove.begin(), to_remove.end(), size_t(0));
        }

    } mesh_mods{mesh};

    // Must return true if further division of the face is needed.
    auto divfn = [&interior, bb, &mesh_mods](const DivFace &f) {
        BoundingBoxf3 facebb { f.verts.begin(), f.verts.end() };

        // Face is certainly outside the cavity
        if (! facebb.intersects(bb) && f.faceid != NEW_FACE) {
            return false;
        }

        TriangleBubble bubble{facebb.center().cast<float>(), facebb.radius()};

        double D = get_distance(bubble, interior);
        double R = bubble.R * interior.voxel_scale;

        if (std::isnan(D)) // The distance cannot be measured, triangle too big
            return true;

        // Distance of the bubble wall to the interior wall. Negative if the
        // bubble is overlapping with the interior
        double bubble_distance = D - R;

        // The face is crossing the interior or inside, it must be removed and
        // parts of it re-added, that are outside the interior
        if (bubble_distance < 0.) {
            if (f.faceid != NEW_FACE)
                mesh_mods.to_remove[f.faceid] = true;

            if (f.parent != NEW_FACE) // Top parent needs to be removed as well
                mesh_mods.to_remove[f.parent] = true;

            // If the outside part is between the interior end the exterior
            // (inside the wall being invisible), no further division is needed.
            if ((R + D) < interior.thickness)
                return false;

            return true;
        } else if (f.faceid == NEW_FACE) {
            // New face completely outside needs to be re-added.
            mesh_mods.new_triangles.emplace_back(f.verts);
        }

        return false;
    };

    interior.reset_accessor();

    exec_policy::for_each(size_t(0), faces.size(), [&] (size_t face_idx) {
        const Vec3i32 &face = faces[face_idx];

        // If the triangle is excluded, we need to keep it.
        if (is_excluded(face_idx))
            return;

        std::array<Vec3f, 3> pts =
            { vertices[face(0)], vertices[face(1)], vertices[face(2)] };

        BoundingBoxf3 facebb { pts.begin(), pts.end() };

        // Face is certainly outside the cavity
        if (! facebb.intersects(bb)) return;

        DivFace df{face, pts, long(face_idx)};

        if (divfn(df))
            divide_triangle(df, divfn);

    }, exec_policy::max_concurreny());

    auto new_faces = reserve_vector<Vec3i32>(faces.size() +
                                           mesh_mods.new_triangles.size());

    for (size_t face_idx = 0; face_idx < faces.size(); ++face_idx) {
        if (!mesh_mods.to_remove[face_idx])
            new_faces.emplace_back(faces[face_idx]);
    }

    for(size_t i = 0; i < mesh_mods.new_triangles.size(); ++i) {
        size_t o = vertices.size();
        vertices.emplace_back(mesh_mods.new_triangles[i][0]);
        vertices.emplace_back(mesh_mods.new_triangles[i][1]);
        vertices.emplace_back(mesh_mods.new_triangles[i][2]);
        new_faces.emplace_back(int(o), int(o + 1), int(o + 2));
    }

    BOOST_LOG_TRIVIAL(info)
            << "Trimming: " << mesh_mods.to_remove_cnt() << " triangles removed";
    BOOST_LOG_TRIVIAL(info)
            << "Trimming: " << mesh_mods.new_triangles.size() << " triangles added";

    faces.swap(new_faces);
    new_faces = {};

    mesh = TriangleMesh{mesh.its};
    //FIXME do we want to repair the mesh? Are there duplicate vertices or flipped triangles?
}

}} // namespace Slic3r::sla
