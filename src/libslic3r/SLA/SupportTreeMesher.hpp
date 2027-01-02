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
                             size_t steps = 45,int tip_shape=0,double connector_lower=0.,double connector_upper=0.);
std::array<double,2> head_connector_nominal_diameters(double r_pin,double r_back,double width,size_t steps=45);

indexed_triangle_set halfcone(double       baseheight,
                              double       r_bottom,
                              double       r_top,
                              const Vec3d &pt    = Vec3d::Zero(),
                              size_t       steps = 45);

inline indexed_triangle_set get_mesh(const Head &h, size_t steps)
{
    indexed_triangle_set mesh = pinhead(h.r_pin_mm, h.r_back_mm, h.width_mm, steps,h.tip_shape,h.connector_lower,h.connector_upper);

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

// Closed solid of the actual four-ring connecting section, without
// either spherical head cap. This is deliberately conservative for
// expanded-profile clearance: the whole connector, not only the delta.
inline indexed_triangle_set head_connector_solid(const Head& h,size_t steps=45)
{
    if((h.connector_lower<=0.&&h.connector_upper<=0.)||steps<3)return {};
    const auto actual=get_mesh(h,steps);if(actual.vertices.size()<4*steps)return {};
    const double distance=h.r_back_mm+h.r_pin_mm+h.width_mm;
    if(!std::isfinite(distance)||distance<=0.)return {};
    const double phi=PI/2.-std::acos((h.r_back_mm-h.r_pin_mm)/distance);
    const auto rear=sphere(h.r_back_mm,make_portion(0,PI/2.+phi),2.*PI/steps);
    if(rear.vertices.size()<steps||rear.vertices.size()+steps>actual.vertices.size()-2*steps)return {};
    const std::array<size_t,4> rings={rear.vertices.size()-steps,actual.vertices.size()-2*steps,actual.vertices.size()-steps,rear.vertices.size()};
    indexed_triangle_set solid;solid.vertices.reserve(4*steps);solid.indices.reserve(8*steps-4);
    for(size_t k=0;k<4;++k)for(size_t i=0;i<steps;++i)solid.vertices.push_back(actual.vertices[rings[k]+i]);
    for(size_t k=0;k<3;++k)for(size_t i=0;i<steps;++i){
        const size_t j=(i+1)%steps;
        const coord_t a=coord_t(k*steps+i),b=coord_t(k*steps+j),c=coord_t((k+1)*steps+i),d=coord_t((k+1)*steps+j);
        solid.indices.emplace_back(a,b,d);solid.indices.emplace_back(a,d,c);
    }
    for(size_t i=1;i+1<steps;++i){solid.indices.emplace_back(0,coord_t(i+1),coord_t(i));solid.indices.emplace_back(coord_t(3*steps),coord_t(3*steps+i),coord_t(3*steps+i+1));}
    return solid;
}

// Exact positive radial intervals of the new actual connector relative
// to the original native straight cone. Each interval is a closed
// annular polyhedral shell. Shared zero-width boundaries are snapped and
// welded by the verifier; unchanged intended original joints are not
// mistaken for newly added geometry.
inline std::vector<indexed_triangle_set> head_connector_added_solids(const Head& h,size_t steps=45)
{
    std::vector<indexed_triangle_set> out;
    const auto full=head_connector_solid(h,steps);
    if(full.vertices.size()!=4*steps)return out;
    const auto nominal=head_connector_nominal_diameters(h.r_pin_mm,h.r_back_mm,h.width_mm,steps);
    if(nominal[0]<=0.||nominal[1]<=0.)return out;
    const std::array<double,4> knots={0.,.15,.85,1.};
    const std::array<double,4> delta={0.,h.connector_lower>0.?h.connector_lower-nominal[0]:0.,
        h.connector_upper>0.?h.connector_upper-nominal[1]:0.,0.};
    const auto inner=[&](size_t ring,size_t i)->Vec3f{
        return float(1.-knots[ring])*full.vertices[i]+float(knots[ring])*full.vertices[3*steps+i];
    };
    for(size_t k=0;k<3;++k){
        const double d0=delta[k],d1=delta[k+1];
        if(d0<=1.e-7&&d1<=1.e-7)continue;
        double a=0.,b=1.;
        if(d0<0.)a=-d0/(d1-d0);
        if(d1<0.)b=d0/(d0-d1);
        if(!(b>a+1.e-7))continue;
        indexed_triangle_set shell;shell.vertices.reserve(4*steps);shell.indices.reserve(8*steps);
        for(size_t ring=0;ring<4;++ring){
            const double f=ring%2==0?a:b;
            const bool snap=std::abs((1.-f)*d0+f*d1)<=1.e-7;
            for(size_t i=0;i<steps;++i){
                const Vec3f in=float(1.-f)*inner(k,i)+float(f)*inner(k+1,i);
                if(ring>=2||snap)shell.vertices.push_back(in);
                else shell.vertices.push_back(float(1.-f)*full.vertices[k*steps+i]+float(f)*full.vertices[(k+1)*steps+i]);
            }
        }
        for(size_t i=0;i<steps;++i){
            const size_t j=(i+1)%steps;
            const coord_t a0=coord_t(i),a1=coord_t(j),b0=coord_t(steps+i),b1=coord_t(steps+j),
                c0=coord_t(2*steps+i),c1=coord_t(2*steps+j),d0=coord_t(3*steps+i),d1=coord_t(3*steps+j);
            shell.indices.emplace_back(a0,a1,b1);shell.indices.emplace_back(a0,b1,b0);
            shell.indices.emplace_back(c0,d1,c1);shell.indices.emplace_back(c0,d0,d1);
            shell.indices.emplace_back(a0,c0,c1);shell.indices.emplace_back(a0,c1,a1);
            shell.indices.emplace_back(b0,b1,d1);shell.indices.emplace_back(b0,d1,d0);
        }
        out.push_back(std::move(shell));
    }
    return out;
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
    if(p.boss_height>0.){
        // Original bottom-boss profile: full-width straight base to the
        // shoulder, first quarter of extra height to the boss diameter,
        // then taper to the actual lower shaft. One closed native mesh;
        // no stacked internal caps or duplicate contact faces.
        if(!p.pos.allFinite()||p.height<=EPSILON||p.boss_height<=EPSILON||p.r_bottom<=0.||
            p.boss_radius<=0.||p.boss_end_radius<=0.||!std::isfinite(p.total_height())||
            !std::isfinite(p.maximum_radius())||steps<3)return {};
        const size_t n=p.square?4:steps;
        constexpr std::array<std::pair<int,int>,4> corners={{{-1,-1},{1,-1},{1,1},{-1,1}}};
        const std::array<double,4> radii={p.r_bottom,p.r_bottom,p.boss_radius,p.boss_end_radius};
        const std::array<double,4> zs={0.,p.height,p.height+.25*p.boss_height,p.total_height()};
        indexed_triangle_set mesh;mesh.vertices.reserve(4*n);mesh.indices.reserve(8*n);
        for(size_t k=0;k<4;++k)for(size_t i=0;i<n;++i){
            const double angle=2.*PI*double(i)/double(n);
            const double x=p.square?double(corners[i].first):std::cos(angle);
            const double y=p.square?double(corners[i].second):std::sin(angle);
            mesh.vertices.emplace_back((p.pos+Vec3d(radii[k]*x,radii[k]*y,zs[k])).cast<float>());
        }
        for(size_t k=0;k<3;++k)for(size_t i=0;i<n;++i){
            const int a=int(k*n+i),b=int(k*n+(i+1)%n),c=int((k+1)*n+i),d=int((k+1)*n+(i+1)%n);
            mesh.indices.emplace_back(a,b,d);mesh.indices.emplace_back(a,d,c);
        }
        for(size_t i=1;i+1<n;++i){
            mesh.indices.emplace_back(0,int(i+1),int(i));
            mesh.indices.emplace_back(int(3*n),int(3*n+i),int(3*n+i+1));
        }
        return mesh;
    }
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
