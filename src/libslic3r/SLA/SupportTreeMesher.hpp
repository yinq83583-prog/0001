#ifndef SUPPORTTREEMESHER_HPP
#define SUPPORTTREEMESHER_HPP

#include "libslic3r/libslic3r.h"
#include "libslic3r/Point.hpp"

#include "libslic3r/SLA/SupportTreeBuilder.hpp"
#include "libslic3r/TriangleMesh.hpp"
#include <tuple>
#include <array>
#include <utility>
#include <cmath>
#include <cstddef>
#include <Eigen/Geometry>
//#include "libslic3r/SLA/Contour3D.hpp"

namespace Slic3r { namespace sla {

using Portion = std::tuple<double, double>;

inline Portion make_portion(double a, double b)
{
    return std::make_tuple(a, b);
}

indexed_triangle_set sphere(double  rho,
                            Portion portion = make_portion(0., 2. * PI),
                            double  fa      = (2. * PI / 360.));

// Down facing cylinder in Z direction with arguments:
// r: radius
// h: Height
// ssteps: how many edges will create the base circle
// sp: starting point
indexed_triangle_set cylinder(double       r,
                              double       h,
                              size_t       steps = 45,
                              const Vec3d &sp    = Vec3d::Zero());

indexed_triangle_set pinhead(double r_pin,
                             double r_back,
                             double length,
                             size_t steps = 45,int tip_shape=0);

indexed_triangle_set halfcone(double       baseheight,
                              double       r_bottom,
                              double       r_top,
                              const Vec3d &pt    = Vec3d::Zero(),
                              size_t       steps = 45);

inline indexed_triangle_set get_mesh(const Head &h, size_t steps)
{
    indexed_triangle_set mesh = pinhead(h.r_pin_mm, h.r_back_mm, h.width_mm, steps,h.tip_shape);

    for (auto& p : mesh.vertices) p.z() -= (h.fullwidth() - h.r_back_mm);

    using Quaternion = Eigen::Quaternion<float>;

    // We rotate the head to the specified direction. The head's pointing
    // side is facing upwards so this means that it would hold a support
    // point with a normal pointing straight down. This is the reason of
    // the -1 z coordinate
    auto quatern = Quaternion::FromTwoVectors(Vec3f{0.f, 0.f, -1.f},
                                              h.dir.cast<float>());

    Vec3f pos = h.pos.cast<float>();
    for (auto& p : mesh.vertices) p = quatern * p + pos;

    return mesh;
}

inline indexed_triangle_set get_mesh(const Pedestal &p, size_t steps);
inline indexed_triangle_set get_mesh(const Pillar &p, size_t steps)
{
    if(p.square){Pedestal section(p.endpoint(),p.height,p.bottom_radius(),p.r);section.square=true;return get_mesh(section,steps);}
    if(p.height > EPSILON) { // Endpoint is below the starting point
        // We just create a bridge geometry with the pillar parameters and
        // move the data.
        if(std::abs(p.bottom_radius()-p.r)>1.e-9)return halfcone(p.height,p.bottom_radius(),p.r,p.endpoint(),steps);
        return cylinder(p.r, p.height, steps, p.endpoint());
    }

    return {};
}

inline indexed_triangle_set get_mesh(const Pedestal &p, size_t steps)
{
    if(!p.square)return halfcone(p.height,p.r_bottom,p.r_top,p.pos,steps);
    // Exact original square cross-section convention: the nominal
    // diameter becomes the side length, not the circumscribed diameter.
    // Native base stays on its unique original pillar axis.
    if(!p.pos.allFinite()||!std::isfinite(p.height)||!std::isfinite(p.r_bottom)||!std::isfinite(p.r_top)||
       p.height<=EPSILON||p.r_bottom<=0.||p.r_top<=0.)return {};
    indexed_triangle_set mesh;mesh.vertices.reserve(8);mesh.indices.reserve(12);
    constexpr std::array<std::pair<int,int>,4> corners={{{-1,-1},{1,-1},{1,1},{-1,1}}};
    for(int ring=0;ring<2;++ring){
        const double radius=ring?p.r_top:p.r_bottom,z=ring?p.height:0.;
        for(const auto& corner:corners)mesh.vertices.emplace_back((p.pos+Vec3d(radius*corner.first,radius*corner.second,z)).cast<float>());
    }
    for(int i=0;i<4;++i){const int j=(i+1)%4;
        mesh.indices.emplace_back(i,j,4+j);mesh.indices.emplace_back(i,4+j,4+i);}
    mesh.indices.emplace_back(0,2,1);mesh.indices.emplace_back(0,3,2);
    mesh.indices.emplace_back(4,5,6);mesh.indices.emplace_back(4,6,7);
    return mesh;
}

inline indexed_triangle_set get_mesh(const Junction &j, size_t steps)
{
    indexed_triangle_set mesh = sphere(j.r, make_portion(0, PI), 2 *PI / steps);
    Vec3f pos = j.pos.cast<float>();
    for(auto& p : mesh.vertices) p += pos;
    return mesh;
}

inline indexed_triangle_set get_mesh(const Bridge &br, size_t steps)
{
    using Quaternion = Eigen::Quaternion<float>;
    Vec3d v = (br.endp - br.startp);
    Vec3d dir = v.normalized();
    double d = v.norm();

    indexed_triangle_set mesh = cylinder(br.r, d, steps);

    auto quater = Quaternion::FromTwoVectors(Vec3f{0.f, 0.f, 1.f},
                                             dir.cast<float>());

    Vec3f startp = br.startp.cast<float>();
    for(auto& p : mesh.vertices) p = quater * p + startp;

    return mesh;
}

inline indexed_triangle_set get_mesh(const DiffBridge &br, size_t steps)
{
    double h = br.get_length();
    indexed_triangle_set mesh = halfcone(h, br.r, br.end_r, Vec3d::Zero(), steps);

    using Quaternion = Eigen::Quaternion<float>;

    // We rotate the head to the specified direction. The head's pointing
    // side is facing upwards so this means that it would hold a support
    // point with a normal pointing straight down. This is the reason of
    // the -1 z coordinate
    auto quatern = Quaternion::FromTwoVectors(Vec3f{0.f, 0.f, 1.f},
                                              br.get_dir().cast<float>());

    Vec3f startp = br.startp.cast<float>();
    for(auto& p : mesh.vertices) p = quatern * p + startp;

    return mesh;
}

}} // namespace Slic3r::sla

#endif // SUPPORTTREEMESHER_HPP
