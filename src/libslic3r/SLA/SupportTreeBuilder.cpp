#ifndef NOMINMAX
#define NOMINMAX
#endif

#include "libslic3r/SLA/SpatIndex.hpp"
#include "libslic3r/ExPolygon.hpp"
#include "libslic3r/SLA/Pad.hpp"
#include "libslic3r/libslic3r.h"
#include "libslic3r/MTUtils.hpp"
#include "libslic3r/Point.hpp"
#include "libslic3r/TriangleMesh.hpp"
#include <utility>
#include <mutex>
#include <cassert>
#include <cstddef>
#include <algorithm>
#include "libslic3r/BoundingBox.hpp"
#include "libslic3r/SLA/SupportTree.hpp"

#include <libslic3r/SLA/SupportTreeBuilder.hpp>
#include <libslic3r/SLA/SupportTreeBuildsteps.hpp>
#include <libslic3r/SLA/SupportTreeMesher.hpp>
#include "libslic3r/SLA/JobController.hpp"
//#include <libslic3r/SLA/Contour3D.hpp>

namespace Slic3r {
namespace sla {

Head::Head(double       r_big_mm,
           double       r_small_mm,
           double       length_mm,
           double       penetration,
           const Vec3d &direction,
           const Vec3d &offset)
    : dir(direction)
    , pos(offset)
    , r_back_mm(r_big_mm)
    , r_pin_mm(r_small_mm)
    , width_mm(length_mm)
    , penetration_mm(penetration)
{
}

Pad::Pad(const indexed_triangle_set &support_mesh,
         const ExPolygons &          model_contours,
         double                      ground_level,
         const PadConfig &           pcfg,
         ThrowOnCancel               thr)
    : cfg(pcfg)
    , zlevel(ground_level + pcfg.full_height() - pcfg.required_elevation())
{
    thr();
    
    ExPolygons sup_contours;
    
    float zstart = float(zlevel);
    float zend   = zstart + float(pcfg.full_height() + EPSILON);
    
    pad_blueprint(support_mesh, sup_contours, grid(zstart, zend, 0.1f), thr);
    create_pad(sup_contours, model_contours, tmesh, pcfg);
    
    Vec3f offs{.0f, .0f, float(zlevel)};
    for (auto &p : tmesh.vertices) p += offs;

    its_merge_vertices(tmesh);
}

const indexed_triangle_set &SupportTreeBuilder::add_pad(
    const ExPolygons &modelbase, const PadConfig &cfg)
{
    m_pad = Pad{merged_mesh(), modelbase, ground_level, cfg, ctl().cancelfn};
    return m_pad.tmesh;
}

SupportTreeBuilder::SupportTreeBuilder(SupportTreeBuilder &&o)
    : m_heads(std::move(o.m_heads))
    , m_head_indices{std::move(o.m_head_indices)}
    , m_pillars{std::move(o.m_pillars)}
    , m_bridges{std::move(o.m_bridges)}
    , m_crossbridges{std::move(o.m_crossbridges)}
    , m_pad{std::move(o.m_pad)}
    , m_completed_members{std::move(o.m_completed_members)}
    , m_completed_heads{std::move(o.m_completed_heads)}
    , m_completed_junctions{std::move(o.m_completed_junctions)}
    , m_completed_pedestals{std::move(o.m_completed_pedestals)}
    , m_completed_anchors{std::move(o.m_completed_anchors)}
    , m_member_metadata_ready{o.m_member_metadata_ready}
    , m_manual_links_requested{o.m_manual_links_requested}
    , m_manual_links_applied{o.m_manual_links_applied}
    , m_suppressions_requested{o.m_suppressions_requested}
    , m_suppressions_applied{o.m_suppressions_applied}
    , m_meshcache{std::move(o.m_meshcache)}
    , m_meshcache_valid{o.m_meshcache_valid}
    , m_meshcache_steps{o.m_meshcache_steps}
    , m_model_height{o.m_model_height}
    , ground_level{o.ground_level}
{}

SupportTreeBuilder::SupportTreeBuilder(const SupportTreeBuilder &o)
    : m_heads(o.m_heads)
    , m_head_indices{o.m_head_indices}
    , m_pillars{o.m_pillars}
    , m_bridges{o.m_bridges}
    , m_crossbridges{o.m_crossbridges}
    , m_pad{o.m_pad}
    , m_completed_members{o.m_completed_members}
    , m_completed_heads{o.m_completed_heads}
    , m_completed_junctions{o.m_completed_junctions}
    , m_completed_pedestals{o.m_completed_pedestals}
    , m_completed_anchors{o.m_completed_anchors}
    , m_member_metadata_ready{o.m_member_metadata_ready}
    , m_manual_links_requested{o.m_manual_links_requested}
    , m_manual_links_applied{o.m_manual_links_applied}
    , m_suppressions_requested{o.m_suppressions_requested}
    , m_suppressions_applied{o.m_suppressions_applied}
    , m_meshcache{o.m_meshcache}
    , m_meshcache_valid{o.m_meshcache_valid}
    , m_meshcache_steps{o.m_meshcache_steps}
    , m_model_height{o.m_model_height}
    , ground_level{o.ground_level}
{}

SupportTreeBuilder &SupportTreeBuilder::operator=(SupportTreeBuilder &&o)
{
    m_heads = std::move(o.m_heads);
    m_head_indices = std::move(o.m_head_indices);
    m_pillars = std::move(o.m_pillars);
    m_bridges = std::move(o.m_bridges);
    m_crossbridges = std::move(o.m_crossbridges);
    m_pad = std::move(o.m_pad);
    m_completed_members = std::move(o.m_completed_members);
    m_completed_heads = std::move(o.m_completed_heads);
    m_completed_junctions = std::move(o.m_completed_junctions);
    m_completed_pedestals = std::move(o.m_completed_pedestals);
    m_completed_anchors = std::move(o.m_completed_anchors);
    m_member_metadata_ready = o.m_member_metadata_ready;
    m_manual_links_requested=o.m_manual_links_requested;
    m_manual_links_applied=o.m_manual_links_applied;
    m_suppressions_requested=o.m_suppressions_requested;
    m_suppressions_applied=o.m_suppressions_applied;
    m_meshcache = std::move(o.m_meshcache);
    m_meshcache_valid = o.m_meshcache_valid;
    m_meshcache_steps = o.m_meshcache_steps;
    m_model_height = o.m_model_height;
    ground_level = o.ground_level;
    return *this;
}

SupportTreeBuilder &SupportTreeBuilder::operator=(const SupportTreeBuilder &o)
{
    m_heads = o.m_heads;
    m_head_indices = o.m_head_indices;
    m_pillars = o.m_pillars;
    m_bridges = o.m_bridges;
    m_crossbridges = o.m_crossbridges;
    m_pad = o.m_pad;
    m_completed_members = o.m_completed_members;
    m_completed_heads = o.m_completed_heads;
    m_completed_junctions = o.m_completed_junctions;
    m_completed_pedestals = o.m_completed_pedestals;
    m_completed_anchors = o.m_completed_anchors;
    m_member_metadata_ready = o.m_member_metadata_ready;
    m_manual_links_requested=o.m_manual_links_requested;
    m_manual_links_applied=o.m_manual_links_applied;
    m_suppressions_requested=o.m_suppressions_requested;
    m_suppressions_applied=o.m_suppressions_applied;
    m_meshcache = o.m_meshcache;
    m_meshcache_valid = o.m_meshcache_valid;
    m_meshcache_steps = o.m_meshcache_steps;
    m_model_height = o.m_model_height;
    ground_level = o.ground_level;
    return *this;
}

void SupportTreeBuilder::add_pillar_base(long pid, double baseheight, double radius)
{
    std::lock_guard<Mutex> lk(m_mutex);
    assert(pid >= 0 && size_t(pid) < m_pillars.size());
    Pillar& pll = m_pillars[size_t(pid)];
    m_pedestals.emplace_back(pll.endpt, std::min(baseheight, pll.height),
                             std::max(radius, pll.r), pll.r);

    m_pedestals.back().id = m_pedestals.size() - 1;
    m_meshcache_valid = false;
}

void SupportTreeBuilder::suppress_redundant_crossbraces(const std::vector<CrossbraceAxisKey>& requests)
{
    m_suppressions_requested=requests.size(); m_suppressions_applied=0;
    if (requests.empty() || requests.size()>64 || m_pillars.size()>50000 ||
        m_crossbridges.size()>250000 || ctl().stopcondition()) return;
    std::lock_guard<Mutex> lk(m_mutex);
    std::vector<SupportMember> actual;
    actual.reserve(m_pillars.size()+m_crossbridges.size());
    for (const auto& p:m_pillars)
        actual.push_back({p.startpoint(),p.endpoint(),p.height>EPSILON?p.r:0.,p.r,SupportMemberKind::Pillar});
    for (const auto& b:m_crossbridges)
        actual.push_back({b.startp,b.endp,b.r,b.r,b.manual_crossbrace?SupportMemberKind::ManualCrossbridge:SupportMemberKind::Crossbridge});
    const auto removed=plan_crossbrace_suppressions(actual,requests);
    if (removed.empty() || ctl().stopcondition()) return;
    // Routing is already complete. The returned indices only identify
    // actual redundant automatic crossbridges; never remove a pillar,
    // head, junction, load-bearing bridge or manual brace.
    for (auto it=removed.rbegin();it!=removed.rend();++it)
        m_crossbridges.erase(m_crossbridges.begin()+(*it-m_pillars.size()));
    m_suppressions_applied=removed.size();
    m_meshcache_valid=false;
}

const indexed_triangle_set &SupportTreeBuilder::merged_mesh(size_t steps) const
{
    if (m_meshcache_valid) return m_meshcache;
    
    indexed_triangle_set merged;
    
    for (auto &head : m_heads) {
        if (ctl().stopcondition()) break;
        if (head.is_valid()) its_merge(merged, get_mesh(head, steps));
    }
    
    for (auto &pill : m_pillars) {
        if (ctl().stopcondition()) break;
        its_merge(merged, get_mesh(pill, steps));
    }

    for (auto &pedest : m_pedestals) {
        if (ctl().stopcondition()) break;
        its_merge(merged, get_mesh(pedest, steps));
    }
    
    for (auto &j : m_junctions) {
        if (ctl().stopcondition()) break;
        its_merge(merged, get_mesh(j, steps));
    }

    for (auto &bs : m_bridges) {
        if (ctl().stopcondition()) break;
        its_merge(merged, get_mesh(bs, steps));
    }
    
    for (auto &bs : m_crossbridges) {
        if (ctl().stopcondition()) break;
        its_merge(merged, get_mesh(bs, steps));
    }

    for (auto &bs : m_diffbridges) {
        if (ctl().stopcondition()) break;
        its_merge(merged, get_mesh(bs, steps));
    }

    for (auto &anch : m_anchors) {
        if (ctl().stopcondition()) break;
        its_merge(merged, get_mesh(anch, steps));
    }

    if (ctl().stopcondition()) {
        // In case of failure we have to return an empty mesh
        m_meshcache = {};
        return m_meshcache;
    }
    
    m_meshcache = merged;
    
    // The mesh will be passed by const-pointer to TriangleMeshSlicer,
    // which will need this.
    its_merge_vertices(m_meshcache);
    
    BoundingBoxf3 bb = bounding_box(m_meshcache);
    m_model_height   = bb.max(Z) - bb.min(Z);

    m_meshcache_steps = steps;
    m_meshcache_valid = true;
    return m_meshcache;
}

double SupportTreeBuilder::full_height() const
{
    if (merged_mesh().indices.empty() && !pad().empty())
        return pad().cfg.full_height();
    
    double h = mesh_height();
    if (!pad().empty()) h += pad().cfg.required_elevation();
    return h;
}

const indexed_triangle_set &SupportTreeBuilder::merge_and_cleanup()
{
    // in case the mesh is not generated, it should be...
    auto &ret = merged_mesh(); 
    
    // Capture straight-member descriptors while their identities still
    // exist. Avoid trying to infer branches from the vertex-welded mesh.
    m_member_metadata_ready = m_meshcache_valid && !ctl().stopcondition();
    m_completed_members.clear();
    m_completed_heads.clear();
    m_completed_junctions.clear();
    m_completed_pedestals.clear();
    m_completed_anchors.clear();
    if (m_member_metadata_ready) {
        // Same components as merged_mesh(): invalid heads were not meshed.
        for (const auto& head : m_heads)
            if (head.is_valid()) m_completed_heads.push_back(head);
        m_completed_junctions=m_junctions;
        m_completed_pedestals=m_pedestals;
        m_completed_anchors=m_anchors;
        m_completed_members.reserve(m_pillars.size()+m_bridges.size()+m_crossbridges.size()+m_diffbridges.size());
        for (const auto& member : m_pillars)
            m_completed_members.push_back({member.startpoint(),member.endpoint(),
                member.height > EPSILON ? member.r : 0.,member.r,SupportMemberKind::Pillar});
        for (const auto& member : m_bridges)
            m_completed_members.push_back({member.startp,member.endp,member.r,member.r,SupportMemberKind::Bridge});
        for (const auto& member : m_crossbridges)
            m_completed_members.push_back({member.startp,member.endp,member.r,member.r,
                member.manual_crossbrace?SupportMemberKind::ManualCrossbridge:SupportMemberKind::Crossbridge});
        for (const auto& member : m_diffbridges)
            m_completed_members.push_back({member.startp,member.endp,member.r,member.end_r,SupportMemberKind::TaperedBridge});
    }

    // Doing clear() does not garantee to release the memory.
    m_heads = {};
    m_head_indices = {};
    m_pillars = {};
    m_junctions = {};
    m_bridges = {};
    
    return ret;
}

namespace {
// Recreate the original component with exactly the native mesher, physical
// endpoints, radii and facet resolution used by merged_mesh(). The welded
// mesh no longer retains identities, so keep the source descriptors.
indexed_triangle_set native_member_mesh(const SupportMember& m,size_t steps)
{
    switch(m.kind) {
    case SupportMemberKind::Pillar:
        return get_mesh(Pillar(m.end,(m.start-m.end).norm(),m.start_radius),steps);
    case SupportMemberKind::TaperedBridge:
        return get_mesh(DiffBridge(m.start,m.end,m.start_radius,m.end_radius),steps);
    default:
        return get_mesh(Bridge(m.start,m.end,m.start_radius),steps);
    }
}

SupportMemberMeshReview review_member_mesh_pairs(const std::vector<SupportMember>& members,size_t steps)
{
    SupportMemberMeshReview out;
    out.evaluated=true;out.members=members.size();
    if(steps<3 || steps>360 || members.size()>250000){out.limited=true;return out;}
    constexpr size_t sweep_limit=500000,mesh_pair_limit=1024,triangle_limit=1000000,containment_limit=200000;
    struct Bounds { size_t index; Vec3d lo,hi; };
    std::vector<Bounds> bounds;bounds.reserve(members.size());
    for(size_t i=0;i<members.size();++i) {
        const auto& m=members[i];
        const double len=(m.start-m.end).norm(),r=std::max(m.start_radius,m.end_radius);
        if(!m.start.allFinite() || !m.end.allFinite() || !std::isfinite(len) || len<=EPSILON ||
           !std::isfinite(m.start_radius) || !std::isfinite(m.end_radius) || m.start_radius<=0. || m.end_radius<=0. ||
           m.start.cwiseAbs().maxCoeff()>1.e6 || m.end.cwiseAbs().maxCoeff()>1.e6 || r>1.e5) {
            ++out.invalid_members;continue;
        }
        // Include a conservative margin for native float vertices and rotations.
        const double margin=1.e-5+2.e-6*(m.start.cwiseAbs().maxCoeff()+m.end.cwiseAbs().maxCoeff()+len+r);
        bounds.push_back({i,(m.start.cwiseMin(m.end).array()-r-margin).matrix(),
                            (m.start.cwiseMax(m.end).array()+r+margin).matrix()});
    }
    out.valid_members=bounds.size();
    std::sort(bounds.begin(),bounds.end(),[](const auto& a,const auto& b) {
        return a.lo.x()<b.lo.x() || (a.lo.x()==b.lo.x() && a.index<b.index);
    });
    auto tight_bounds=[](const indexed_triangle_set& mesh) {
        Eigen::AlignedBox<double,3> box;box.setEmpty();
        for(const auto& v:mesh.vertices)box.extend(v.cast<double>());
        return box;
    };
    for(size_t i=0;i<bounds.size();++i) {
        const auto& a=bounds[i];
        for(size_t j=i+1;j<bounds.size() && bounds[j].lo.x()<=a.hi.x();++j) {
            if(out.sweep_pairs>=sweep_limit){out.limited=true;return out;}
            ++out.sweep_pairs;
            const auto& b=bounds[j];
            if(a.hi.y()<b.lo.y() || b.hi.y()<a.lo.y() || a.hi.z()<b.lo.z() || b.hi.z()<a.lo.z())continue;
            if(out.reviewed_pairs>=mesh_pair_limit || out.triangle_candidates>=triangle_limit ||
               out.containment_queries>=containment_limit){out.limited=true;return out;}
            auto ma=native_member_mesh(members[a.index],steps),mb=native_member_mesh(members[b.index],steps);
            if(ma.indices.empty() || mb.indices.empty() || ma.vertices.empty() || mb.vertices.empty()) {
                ++out.uncertain_pairs;++out.reviewed_pairs;continue;
            }
            const auto ba=tight_bounds(ma),bb=tight_bounds(mb);
            const IndexedMesh index(ma);
            const auto surface=assess_support_mesh_intersections(index,{},mb,0.,triangle_limit-out.triangle_candidates);
            out.triangle_candidates+=surface.candidate_pairs;
            ++out.reviewed_pairs;
            if(surface.intersection_pairs) {
                ++out.surface_pairs;
                if(out.findings.size()<100)out.findings.push_back({a.index,b.index,surface.intersection_pairs,false});
            }
            if(surface.limited){out.limited=true;++out.uncertain_pairs;return out;}
            if(!surface.evaluated || surface.invalid_faces){++out.uncertain_pairs;continue;}
            if(!surface.intersection_pairs && (ba.contains(bb) || bb.contains(ba))) {
                // With no surface intersection, possible complete containment
                // is separately checked in both directions on the real vertices.
                const size_t left=containment_limit-out.containment_queries;
                const auto inside=assess_support_containment(index,{},mb,0.,left/2);
                const auto& x=inside.support_in_model;const auto& y=inside.model_in_support;
                out.containment_queries+=x.geometric_queries+y.geometric_queries;
                if(x.outside_tip || y.outside_tip) {
                    ++out.contained_pairs;
                    if(out.findings.size()<100)out.findings.push_back({a.index,b.index,0,true});
                }
                if(inside.reverse_unavailable || !x.evaluated || !y.evaluated || x.ambiguous || y.ambiguous ||
                   x.invalid || y.invalid || x.limited || y.limited)++out.uncertain_pairs;
                if(x.limited || y.limited){out.limited=true;return out;}
            }
        }
    }
    return out;
}
// Check actual native auxiliary component surfaces against every other tree
// component, including the straight members. The pad is a separate part.
// Do not repeat the straight/straight pair review or classify intended joints
// as failures. Bound memory, triangle work and containment queries explicitly.
SupportAuxiliaryMeshReview review_auxiliary_mesh_pairs(
    const std::vector<SupportMember>& straight,const std::vector<Head>& heads,
    const std::vector<Junction>& junctions,const std::vector<Pedestal>& pedestals,
    const std::vector<Anchor>& anchors,size_t steps)
{
    SupportAuxiliaryMeshReview result;
    auto& out=result.pairs;
    result.straight=straight.size(); result.heads=heads.size();
    result.junctions=junctions.size(); result.pedestals=pedestals.size(); result.anchors=anchors.size();
    out.members=straight.size()+heads.size()+junctions.size()+pedestals.size()+anchors.size();
    out.evaluated=true;
    if(out.members==straight.size())return result;
    constexpr size_t component_limit=512,face_limit=600000,sweep_limit=500000,
        pair_limit=1024,triangle_limit=1000000,containment_limit=200000;
    if(out.members>component_limit || steps<3 || steps>90){out.limited=true;return result;}
    struct Component {
        size_t source; indexed_triangle_set mesh; Eigen::AlignedBox<double,3> box;
        bool valid_faces=true;
    };
    std::vector<Component> components; components.reserve(out.members);
    size_t source=0;
    auto point_valid=[](const Vec3d& v) { return v.allFinite() && v.cwiseAbs().maxCoeff()<=1.e6; };
    auto radius_valid=[](double r) { return std::isfinite(r) && r>EPSILON && r<=1.e5; };
    auto head_valid=[&](const Head& h) {
        return point_valid(h.pos) && h.dir.allFinite() && std::abs(h.dir.norm()-1.)<1.e-3 &&
            radius_valid(h.r_pin_mm) && radius_valid(h.r_back_mm) &&
            std::isfinite(h.width_mm) && h.width_mm>=0. && h.width_mm<=1.e6 &&
            std::isfinite(h.penetration_mm) && std::abs(h.penetration_mm)<=1.e6;
    };
    auto append=[&](indexed_triangle_set mesh) {
        const size_t id=source++;
        if(mesh.vertices.empty() || mesh.indices.empty()) {++out.invalid_members;return true;}
        if(mesh.indices.size()>face_limit-result.mesh_triangles) {out.limited=true;return false;}
        Eigen::AlignedBox<double,3> box;box.setEmpty();
        for(const auto& v:mesh.vertices) {
            if(!v.allFinite()){++out.invalid_members;return true;}
            box.extend(v.cast<double>());
        }
        // Keep actual source vertices even if a native aggregate has a
        // degenerate face (e.g. a sphere seam). Such a component cannot be
        // trusted as a containment target. Its real vertices may still be
        // detected inside a different valid component.
        bool valid_faces=true;
        for(const auto& f:mesh.indices) {
            if((f.array()<0).any() || size_t(f.maxCoeff())>=mesh.vertices.size()) {
                ++out.invalid_members;return true;
            }
            const Vec3d a=mesh.vertices[size_t(f[0])].cast<double>();
            const Vec3d b=mesh.vertices[size_t(f[1])].cast<double>();
            const Vec3d c=mesh.vertices[size_t(f[2])].cast<double>();
            if((b-a).cross(c-a).squaredNorm()<=1.e-24)valid_faces=false;
        }
        result.mesh_triangles+=mesh.indices.size();
        components.push_back({id,std::move(mesh),box,valid_faces});
        ++out.valid_members;return true;
    };
    for(const auto& m:straight) {
        const double length=(m.start-m.end).norm();
        if(!append(point_valid(m.start) && point_valid(m.end) && std::isfinite(length) && length>EPSILON &&
            radius_valid(m.start_radius) && radius_valid(m.end_radius) ? native_member_mesh(m,steps):indexed_triangle_set{}))return result;
    }
    for(const auto& h:heads)
        if(!append(head_valid(h)?get_mesh(h,steps):indexed_triangle_set{}))return result;
    for(const auto& j:junctions)
        if(!append(point_valid(j.pos) && radius_valid(j.r)?get_mesh(j,steps):indexed_triangle_set{}))return result;
    for(const auto& p:pedestals)
        if(!append(point_valid(p.pos) && radius_valid(p.height) && radius_valid(p.r_top) && radius_valid(p.r_bottom)?
            get_mesh(p,steps):indexed_triangle_set{}))return result;
    for(const auto& a:anchors)
        if(!append(head_valid(a)?get_mesh(a,steps):indexed_triangle_set{}))return result;
    std::sort(components.begin(),components.end(),[](const auto& a,const auto& b) {
        return a.box.min().x()<b.box.min().x() || (a.box.min().x()==b.box.min().x() && a.source<b.source);
    });
    for(size_t i=0;i<components.size();++i) {
        const auto& a=components[i];
        for(size_t j=i+1;j<components.size() && components[j].box.min().x()<=a.box.max().x()+1.e-6;++j) {
            if(out.sweep_pairs>=sweep_limit){out.limited=true;return result;}
            ++out.sweep_pairs;
            const auto& b=components[j];
            if(a.source<straight.size() && b.source<straight.size())continue;
            if((a.box.max()-b.box.min()).minCoeff() < -1.e-6 ||
               (b.box.max()-a.box.min()).minCoeff() < -1.e-6)continue;
            if(out.reviewed_pairs>=pair_limit || out.triangle_candidates>=triangle_limit ||
               out.containment_queries>=containment_limit){out.limited=true;return result;}
            const IndexedMesh index(a.mesh);
            const auto surface=assess_support_mesh_intersections(index,{},b.mesh,0.,triangle_limit-out.triangle_candidates);
            out.triangle_candidates+=surface.candidate_pairs;++out.reviewed_pairs;
            if(surface.intersection_pairs) {
                ++out.surface_pairs;
                if(out.findings.size()<100)out.findings.push_back({a.source,b.source,surface.intersection_pairs,false});
            }
            if(surface.limited){out.limited=true;++out.uncertain_pairs;return result;}
            if(!surface.evaluated){++out.uncertain_pairs;continue;}
            bool uncertain=surface.invalid_faces || !a.valid_faces || !b.valid_faces;
            if(!surface.intersection_pairs &&
               ((a.valid_faces && a.box.contains(b.box)) || (b.valid_faces && b.box.contains(a.box)))) {
                const size_t left=containment_limit-out.containment_queries;
                if(left<2){out.limited=true;return result;}
                const auto inside=assess_support_containment(index,{},b.mesh,0.,left/2);
                const auto& x=inside.support_in_model;const auto& y=inside.model_in_support;
                out.containment_queries+=x.geometric_queries+y.geometric_queries;
                // A source vertex inside a valid target is a real risk even
                // if the source's own surface is degenerate. Never use its
                // unreliable reverse ray tests to assert a containment risk.
                if((a.valid_faces && a.box.contains(b.box) && x.outside_tip) ||
                   (b.valid_faces && b.box.contains(a.box) && y.outside_tip)) {
                    ++out.contained_pairs;
                    if(out.findings.size()<100)out.findings.push_back({a.source,b.source,0,true});
                }
                uncertain=uncertain || inside.reverse_unavailable || !x.evaluated || !y.evaluated ||
                    x.ambiguous || y.ambiguous || x.invalid || y.invalid || x.limited || y.limited;
                if(x.limited || y.limited){out.limited=true;++out.uncertain_pairs;return result;}
            }
            if(uncertain)++out.uncertain_pairs;
        }
    }
    return result;
}
} // namespace

SupportMemberClearanceReport SupportTreeBuilder::member_clearance_report() const
{
    if (!m_member_metadata_ready) return {};
    auto report=assess_support_member_clearance(m_completed_members);
    report.mesh_review=review_member_mesh_pairs(m_completed_members,m_meshcache_steps);
    report.auxiliary_mesh_review=review_auxiliary_mesh_pairs(m_completed_members,m_completed_heads,
        m_completed_junctions,m_completed_pedestals,m_completed_anchors,m_meshcache_steps);
    report.manual_links_requested=m_manual_links_requested;
    report.manual_links_applied=m_manual_links_applied;
    report.crossbrace_suppressions_requested=m_suppressions_requested;
    report.crossbrace_suppressions_applied=m_suppressions_applied;
    return report;
}

const indexed_triangle_set &SupportTreeBuilder::retrieve_mesh(MeshType meshtype) const
{
    switch(meshtype) {
    case MeshType::Support: return merged_mesh();
    case MeshType::Pad:     return pad().tmesh;
    }
    
    return m_meshcache;
}

}} // namespace Slic3r::sla
