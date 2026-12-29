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
#include <boost/log/trivial.hpp>
#include <map>
#include <set>
#include <memory>
#include <limits>
#include "libslic3r/BoundingBox.hpp"
#include "libslic3r/SLA/SupportTree.hpp"

#include <libslic3r/SLA/SupportTreeBuilder.hpp>
#include "libslic3r/MeshBoolean.hpp"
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
    , m_pillar_width_requested{o.m_pillar_width_requested}
    , m_pillar_width_applied{o.m_pillar_width_applied}
    , m_pillar_shape_requested{o.m_pillar_shape_requested}
    , m_pillar_shape_applied{o.m_pillar_shape_applied}
    , m_pillar_bottom_requested{o.m_pillar_bottom_requested}
    , m_pillar_bottom_applied{o.m_pillar_bottom_applied}
    , m_pillar_styles_requested{o.m_pillar_styles_requested}
    , m_pillar_styles_applied{o.m_pillar_styles_applied}
    , m_default_styles_requested{o.m_default_styles_requested}
    , m_default_styles_applied{o.m_default_styles_applied}
    , m_default_styles_excluded{o.m_default_styles_excluded}
    , m_default_styles_limited{o.m_default_styles_limited}
    , m_pedestal_sizes{std::move(o.m_pedestal_sizes)}
    , m_head_width_requested{o.m_head_width_requested}
    , m_head_width_applied{o.m_head_width_applied}
    , m_head_width_limited{o.m_head_width_limited}
    , m_head_width_blocked{o.m_head_width_blocked}
    , m_default_shape_requested{o.m_default_shape_requested}
    , m_default_shape_applied{o.m_default_shape_applied}
    , m_default_shape_excluded{o.m_default_shape_excluded}
    , m_default_shape_limited{o.m_default_shape_limited}
    , m_default_shape_blocked{o.m_default_shape_blocked}
    , m_meshcache{std::move(o.m_meshcache)}
    , m_miniature_base_mesh{std::move(o.m_miniature_base_mesh)}
    , m_meshcache_valid{o.m_meshcache_valid}
    , m_meshcache_steps{o.m_meshcache_steps}
    , m_solid_display_spans{o.m_solid_display_spans}
    , m_solid_display_verified{o.m_solid_display_verified}
    , m_solid_display_limited{o.m_solid_display_limited}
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
    , m_pillar_width_requested{o.m_pillar_width_requested}
    , m_pillar_width_applied{o.m_pillar_width_applied}
    , m_pillar_shape_requested{o.m_pillar_shape_requested}
    , m_pillar_shape_applied{o.m_pillar_shape_applied}
    , m_pillar_bottom_requested{o.m_pillar_bottom_requested}
    , m_pillar_bottom_applied{o.m_pillar_bottom_applied}
    , m_pillar_styles_requested{o.m_pillar_styles_requested}
    , m_pillar_styles_applied{o.m_pillar_styles_applied}
    , m_default_styles_requested{o.m_default_styles_requested}
    , m_default_styles_applied{o.m_default_styles_applied}
    , m_default_styles_excluded{o.m_default_styles_excluded}
    , m_default_styles_limited{o.m_default_styles_limited}
    , m_pedestal_sizes{o.m_pedestal_sizes}
    , m_head_width_requested{o.m_head_width_requested}
    , m_head_width_applied{o.m_head_width_applied}
    , m_head_width_limited{o.m_head_width_limited}
    , m_head_width_blocked{o.m_head_width_blocked}
    , m_default_shape_requested{o.m_default_shape_requested}
    , m_default_shape_applied{o.m_default_shape_applied}
    , m_default_shape_excluded{o.m_default_shape_excluded}
    , m_default_shape_limited{o.m_default_shape_limited}
    , m_default_shape_blocked{o.m_default_shape_blocked}
    , m_meshcache{o.m_meshcache}
    , m_miniature_base_mesh{o.m_miniature_base_mesh}
    , m_meshcache_valid{o.m_meshcache_valid}
    , m_meshcache_steps{o.m_meshcache_steps}
    , m_solid_display_spans{o.m_solid_display_spans}
    , m_solid_display_verified{o.m_solid_display_verified}
    , m_solid_display_limited{o.m_solid_display_limited}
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
    m_pillar_width_requested=o.m_pillar_width_requested;
    m_pillar_width_applied=o.m_pillar_width_applied;
    m_pillar_shape_requested=o.m_pillar_shape_requested;m_pillar_shape_applied=o.m_pillar_shape_applied;
    m_pillar_bottom_requested=o.m_pillar_bottom_requested;m_pillar_bottom_applied=o.m_pillar_bottom_applied;
    m_pillar_styles_requested=o.m_pillar_styles_requested;m_pillar_styles_applied=o.m_pillar_styles_applied;
    m_default_styles_requested=o.m_default_styles_requested;m_default_styles_applied=o.m_default_styles_applied;
    m_default_styles_excluded=o.m_default_styles_excluded;m_default_styles_limited=o.m_default_styles_limited;
    m_pedestal_sizes=std::move(o.m_pedestal_sizes);
    m_head_width_requested=o.m_head_width_requested;m_head_width_applied=o.m_head_width_applied;
    m_head_width_limited=o.m_head_width_limited;m_head_width_blocked=o.m_head_width_blocked;
    m_default_shape_requested=o.m_default_shape_requested;m_default_shape_applied=o.m_default_shape_applied;m_default_shape_excluded=o.m_default_shape_excluded;
    m_default_shape_limited=o.m_default_shape_limited;m_default_shape_blocked=o.m_default_shape_blocked;
    m_meshcache = std::move(o.m_meshcache);
    m_miniature_base_mesh=std::move(o.m_miniature_base_mesh);
    m_meshcache_valid = o.m_meshcache_valid;
    m_meshcache_steps = o.m_meshcache_steps;
    m_solid_display_spans=o.m_solid_display_spans;
    m_solid_display_verified=o.m_solid_display_verified;
    m_solid_display_limited=o.m_solid_display_limited;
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
    m_pillar_width_requested=o.m_pillar_width_requested;
    m_pillar_width_applied=o.m_pillar_width_applied;
    m_pillar_shape_requested=o.m_pillar_shape_requested;m_pillar_shape_applied=o.m_pillar_shape_applied;
    m_pillar_bottom_requested=o.m_pillar_bottom_requested;m_pillar_bottom_applied=o.m_pillar_bottom_applied;
    m_pillar_styles_requested=o.m_pillar_styles_requested;m_pillar_styles_applied=o.m_pillar_styles_applied;
    m_default_styles_requested=o.m_default_styles_requested;m_default_styles_applied=o.m_default_styles_applied;
    m_default_styles_excluded=o.m_default_styles_excluded;m_default_styles_limited=o.m_default_styles_limited;
    m_pedestal_sizes=o.m_pedestal_sizes;
    m_head_width_requested=o.m_head_width_requested;m_head_width_applied=o.m_head_width_applied;
    m_head_width_limited=o.m_head_width_limited;m_head_width_blocked=o.m_head_width_blocked;
    m_default_shape_requested=o.m_default_shape_requested;m_default_shape_applied=o.m_default_shape_applied;m_default_shape_excluded=o.m_default_shape_excluded;
    m_default_shape_limited=o.m_default_shape_limited;m_default_shape_blocked=o.m_default_shape_blocked;
    m_meshcache = o.m_meshcache;
    m_miniature_base_mesh=o.m_miniature_base_mesh;
    m_meshcache_valid = o.m_meshcache_valid;
    m_meshcache_steps = o.m_meshcache_steps;
    m_solid_display_spans=o.m_solid_display_spans;
    m_solid_display_verified=o.m_solid_display_verified;
    m_solid_display_limited=o.m_solid_display_limited;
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

void SupportTreeBuilder::apply_pillar_width_overrides(const IndexedMesh& model,
    const std::vector<CrossbraceWidthOverride>& requests,double safety_mm,int default_style)
{
    m_default_styles_requested=0;m_default_styles_applied=0;m_default_styles_excluded=0;m_default_styles_limited=false;
    if(default_style<0||default_style>3)default_style=0;
    m_pillar_width_requested=0;m_pillar_width_applied=0;m_pillar_bottom_requested=0;m_pillar_bottom_applied=0;m_pillar_styles_requested=0;m_pillar_styles_applied=0;
    for(const auto& req:requests)if(req.pillar_style>0)++m_pillar_styles_requested;
    for(const auto& req:requests)if(req.pillar_bottom_percent>0)++m_pillar_bottom_requested;
    for(const auto& req:requests)if(req.percent>0&&req.axis[0]==req.axis[3] && req.axis[1]==req.axis[4] && req.axis[2]<req.axis[5])
        ++m_pillar_width_requested;
    if(!m_pillar_width_requested&&!m_pillar_bottom_requested&&!m_pillar_styles_requested&&!default_style)return;
    if(requests.size()>64||m_pillars.size()+m_crossbridges.size()+m_bridges.size()+m_diffbridges.size()>50000){
        m_default_styles_limited=default_style!=0;return;
    }
    std::vector<SupportMember> actual;actual.reserve(m_pillars.size()+m_crossbridges.size()+m_bridges.size()+m_diffbridges.size());
    for(const auto& p:m_pillars)actual.push_back({p.startpoint(),p.endpoint(),p.r,p.r,SupportMemberKind::Pillar});
    for(const auto& p:m_bridges)actual.push_back({p.startp,p.endp,p.r,p.r,SupportMemberKind::Bridge});
    for(const auto& p:m_crossbridges)actual.push_back({p.startp,p.endp,p.r,p.r,
        p.manual_crossbrace?SupportMemberKind::ManualCrossbridge:SupportMemberKind::Crossbridge});
    for(const auto& p:m_diffbridges)actual.push_back({p.startp,p.endp,p.r,p.end_r,SupportMemberKind::TaperedBridge});
    // Reducing an existing vertical cylinder is a geometric subset, but
    // it may disconnect a joint attached to its original outer surface.
    // Review actual native component geometry, including heads and bases,
    // and keep every actual old intersecting connection.
    size_t shrink_faces=0,shrink_components=0,shrink_pairs=0;
    auto preserve_joints=[&](size_t index,double new_top,double new_bottom){
        const double radius=std::min(new_top,new_bottom);
        if(index>=m_pillars.size()||!std::isfinite(radius)||radius<=0.)return false;
        const auto& pillar=m_pillars[index];
        if(pillar.height<=EPSILON||new_top>pillar.r||new_bottom>pillar.bottom_radius()||
           (new_top>=pillar.r&&new_bottom>=pillar.bottom_radius()))return false;
        constexpr size_t steps=45;
        auto prep=[](indexed_triangle_set& mesh){
            if(mesh.vertices.empty()||mesh.indices.empty()||mesh.indices.size()>250000||
                std::any_of(mesh.vertices.begin(),mesh.vertices.end(),[](const Vec3f& v){return !v.allFinite();})||
                std::any_of(mesh.indices.begin(),mesh.indices.end(),[&](const Vec3i32& f){return f.minCoeff()<0||size_t(f.maxCoeff())>=mesh.vertices.size();}))return false;
            its_merge_vertices(mesh);its_remove_degenerate_faces(mesh);return !mesh.indices.empty();
        };
        Pillar candidate(pillar.endpoint(),pillar.height,new_top);candidate.lower_r=new_bottom;
        auto old_raw=get_mesh(pillar,steps),new_raw=get_mesh(candidate,steps);
        if(!prep(old_raw)||!prep(new_raw))return false;
        const TriangleMesh old_mesh(std::move(old_raw)),new_mesh(std::move(new_raw));const auto old_box=old_mesh.bounding_box();
        const IndexedMesh new_index(new_mesh.its);
        auto positive_volume=[](const TriangleMesh& a,const TriangleMesh& b)->std::optional<double>{
            try{
                auto result=MeshBoolean::sla_validated_boolean(a,b,MeshBoolean::SLABooleanOperation::Intersection);
                if(!result.valid)result=MeshBoolean::sla_exact_construction_intersection_volume(a,b);
                if(!result.valid||!std::isfinite(result.result_volume)||result.result_volume<0.)return {};
                return result.result_volume;
            }catch(const std::exception&){return {};}
        };
        auto inside=[](const IndexedMesh& mesh,const Vec3d& p){
            const Vec3d dirs[]={Vec3d(1.,.173,.291).normalized(),Vec3d(-.211,1.,.419).normalized()};
            for(const auto& dir:dirs){const auto hit=mesh.query_ray_hit(p,dir);
                if(!hit.is_hit()||!hit.is_valid()||!hit.is_inside()||!std::isfinite(hit.distance())||hit.distance()<.001||
                    !hit.normal().allFinite()||std::abs(hit.normal().dot(dir))<1.e-5)return false;}
            return true;
        };
        auto axis_witness=[&](const Vec3d& a,const Vec3d& b)->std::optional<Vec3d>{
            for(const auto& pair:std::array<std::pair<Vec3d,Vec3d>,2>{std::make_pair(a,b),std::make_pair(b,a)}){
                const auto& p=pair.first;const Vec3d d=pair.second-p;const double len=d.norm();
                if((p-pillar.endpoint()).head<2>().norm()<.0005&&p.z()>pillar.endpoint().z()+.001&&p.z()<pillar.startpoint().z()-.001&&len>1.e-5)
                    return p+d/len*std::min({radius*.2,.05,len*.2});
            }return {};
        };
        auto review=[&](const auto& component,std::optional<Vec3d> witness=std::nullopt){
            if(ctl().cancelfn)ctl().cancelfn();
            if(++shrink_components>10000)return false;
            auto raw=get_mesh(component,steps);if(raw.indices.size()>600000-shrink_faces||!prep(raw))return false;
            shrink_faces+=raw.indices.size();
            const TriangleMesh other(std::move(raw));const auto box=other.bounding_box();
            if((box.max.array()+1.e-5<old_box.min.array()).any()||(old_box.max.array()+1.e-5<box.min.array()).any())return true;
            if(++shrink_pairs>64)return false;
            const IndexedMesh other_index(other.its);
            // For known native axis-attached head/base/rod joints, a real
            // strictly interior witness in both actual meshes certifies
            // retained overlap even when an exact Boolean is unverified.
            if(witness&&inside(new_index,*witness)&&inside(other_index,*witness))return true;
            const auto before=positive_volume(old_mesh,other);
            if(!before)return false;
            const auto after=positive_volume(new_mesh,other);
            if(*before>1.e-7)return after&&*after>1.e-7;
            // Exact zero volume can still be surface contact. Use the
            // actual triangle SAT review, not just axis proximity.
            const SupportPoints no_tips;
            const auto old_contact=assess_support_mesh_intersections(other_index,no_tips,old_mesh.its,0.,100000);
            if(!old_contact.evaluated||old_contact.limited||old_contact.invalid_faces)return false;
            if(!old_contact.intersection_pairs)return true;
            if(after&&*after>1.e-7)return true;
            const auto new_contact=assess_support_mesh_intersections(other_index,no_tips,new_mesh.its,0.,100000);
            return new_contact.evaluated&&!new_contact.limited&&!new_contact.invalid_faces&&new_contact.intersection_pairs>0;
        };
        for(const auto& head:m_heads)if(head.is_valid()){
            std::optional<Vec3d> witness;
            if(pillar.starts_from_head&&head.id==pillar.start_junction_id&&
                (head.junction_point()-pillar.startpoint()).norm()<.001)
                witness=pillar.startpoint()-Vec3d(0,0,std::min(radius*.2,.05));
            if(!review(head,witness))return false;
        }
        for(size_t p=0;p<m_pillars.size();++p)if(p!=index&&!review(m_pillars[p]))return false;
        for(const auto& base:m_pedestals){
            std::optional<Vec3d> witness;
            if((base.pos-pillar.endpoint()).norm()<.0005&&base.height>.002)
                witness=base.pos+Vec3d(0,0,std::min(base.height,pillar.height)*.5);
            if(!review(base,witness))return false;
        }
        for(const auto& j:m_junctions){
            std::optional<Vec3d> witness;
            if((j.pos-pillar.endpoint()).head<2>().norm()<.0005&&j.pos.z()>pillar.endpoint().z()+.001&&j.pos.z()<pillar.startpoint().z()-.001)witness=j.pos;
            if(!review(j,witness))return false;
        }
        for(const auto& b:m_bridges)if(!review(b,axis_witness(b.startp,b.endp)))return false;
        for(const auto& b:m_crossbridges)if(!review(b,axis_witness(b.startp,b.endp)))return false;
        for(const auto& b:m_diffbridges)if(!review(b,axis_witness(b.startp,b.endp)))return false;
        for(const auto& a:m_anchors)if(!review(a))return false;
        return true;
    };
    for(const auto& req:requests) {
        if(ctl().cancelfn)ctl().cancelfn();
        if(req.percent==0||req.axis[0]!=req.axis[3] || req.axis[1]!=req.axis[4] || req.axis[2]>=req.axis[5])continue;
        size_t matched=m_pillars.size(),count=0;
        for(size_t i=0;i<m_pillars.size();++i)
            if(crossbrace_axis_key(actual[i].start,actual[i].end)==std::optional<CrossbraceAxisKey>{req.axis}){matched=i;++count;}
        if(count!=1 || req.percent<50 || req.percent>150)continue;
        if(req.percent==100){++m_pillar_width_applied;continue;}
        double radius=m_pillars[matched].r;
        if(req.percent<100){
            const double candidate=radius*req.percent/100.;
            if(preserve_joints(matched,candidate,candidate))radius=candidate;
        }else radius=clear_pillar_override_radius(model,actual,matched,req.percent,safety_mm);
        if(std::abs(radius-m_pillars[matched].r)>1.e-8) {
            m_pillars[matched].r=radius;
            actual[matched].start_radius=actual[matched].end_radius=radius;
            ++m_pillar_width_applied;m_meshcache_valid=false;
        }
    }
    // Original support style formulas on native vertical pillars. Resolve
    // physical axes and direct heads once, without persistent IDs for the
    // default style. Explicit geometry edits take precedence.
    std::map<CrossbraceAxisKey,std::vector<size_t>> keyed;
    std::map<long,const Head*> direct_heads;
    for(const auto& head:m_heads)if(head.is_valid()){
        auto [it,inserted]=direct_heads.emplace(head.id,&head);if(!inserted)it->second=nullptr;
    }
    for(size_t i=0;i<m_pillars.size();++i)if(const auto axis=crossbrace_axis_key(m_pillars[i].startpoint(),m_pillars[i].endpoint()))keyed[*axis].push_back(i);
    auto real_tip=[&](size_t index)->double{
        const auto& pillar=m_pillars[index];if(!pillar.starts_from_head)return 0.;
        const auto it=direct_heads.find(pillar.start_junction_id);
        if(it==direct_heads.end()||!it->second||!std::isfinite(it->second->r_pin_mm)||it->second->r_pin_mm<=1.e-6||
           (it->second->junction_point()-pillar.startpoint()).norm()>=.001)return 0.;
        return it->second->r_pin_mm;
    };
    auto apply_style=[&](size_t index,int style){
        if(ctl().cancelfn)ctl().cancelfn();
        if(style==1)return true;
        auto& pillar=m_pillars[index];const double nominal=pillar.r,tip=real_tip(index);
        if(tip<=0.)return false;
        const double upper=style==2?std::min(nominal,std::max(tip,nominal*.65)):std::min(nominal,tip);
        const double lower=style==2?pillar.bottom_radius():upper;
        if(upper<=0.||lower<=0.||upper>nominal||lower>pillar.bottom_radius())return false;
        if((upper>=nominal&&lower>=pillar.bottom_radius())||preserve_joints(index,upper,lower)){
            pillar.r=upper;pillar.lower_r=lower;actual[index].start_radius=upper;actual[index].end_radius=lower;
            m_meshcache_valid=false;return true;
        }
        return false;
    };
    std::set<CrossbraceAxisKey> individual;
    for(const auto& request:requests){
        if(request.percent||request.pillar_bottom_percent||request.pillar_style)individual.insert(request.axis);
        if(request.pillar_style<1||request.pillar_style>3||request.percent||request.pillar_bottom_percent)continue;
        const auto it=keyed.find(request.axis);
        if(it!=keyed.end()&&it->second.size()==1&&apply_style(it->second.front(),request.pillar_style))++m_pillar_styles_applied;
    }
    if(default_style){
        for(const auto& entry:keyed){
            if(entry.second.size()!=1||individual.count(entry.first)||real_tip(entry.second.front())<=0.){
                m_default_styles_excluded+=entry.second.size();continue;
            }
            ++m_default_styles_requested;
            if(apply_style(entry.second.front(),default_style))++m_default_styles_applied;
        }
        if(shrink_components>=10000||shrink_faces>=600000||shrink_pairs>=64)m_default_styles_limited=true;
    }
    // Taper is independent of the already regenerated top diameter.
    // Shrinking remains a true geometric subset; expansion must pass the
    // same existing-component prism and contact guard as square shafts.
    size_t expand_components=0,expand_faces=0,expand_pairs=0;
    for(const auto& request:requests){
        if(ctl().cancelfn)ctl().cancelfn();
        if(request.pillar_bottom_percent<50||request.pillar_bottom_percent>150)continue;
        size_t selected=m_pillars.size(),count=0;
        for(size_t i=0;i<m_pillars.size();++i)
            if(crossbrace_axis_key(m_pillars[i].startpoint(),m_pillars[i].endpoint())==std::optional<CrossbraceAxisKey>{request.axis}){selected=i;++count;}
        if(count!=1)continue;
        auto& pillar=m_pillars[selected];const double bottom=pillar.r*request.pillar_bottom_percent/100.;
        if(request.pillar_bottom_percent==100){++m_pillar_bottom_applied;continue;}
        bool base_sized=true;
        for(const auto& base:m_pedestals)if((base.pos-pillar.endpoint()).norm()<.0005&&bottom>base.r_bottom)base_sized=false;
        if(!base_sized)continue;
        const bool safe=bottom<pillar.r?preserve_joints(selected,pillar.r,bottom):
            verify_pillar_expanded_prism(model,selected,bottom,safety_mm,expand_components,expand_faces,expand_pairs);
        if(safe){pillar.lower_r=bottom;++m_pillar_bottom_applied;m_meshcache_valid=false;}
    }
}

bool SupportTreeBuilder::verify_pillar_expanded_prism(const IndexedMesh& model,size_t selected,double half_extent,double safety_mm,size_t& components,size_t& faces,size_t& near_pairs)
{
    if(selected>=m_pillars.size()||!std::isfinite(half_extent)||half_extent<=0.||!std::isfinite(safety_mm)||safety_mm<0.)return false;
    const auto& pillar=m_pillars[selected];
    if(pillar.height<=EPSILON||!pedestal_envelope_clear(model,pillar.endpoint(),half_extent,pillar.height,safety_mm))return false;
    constexpr size_t steps=45;
        // With the same actual side length, the new square contains the
        // old native round cylinder. Existing joints cannot be removed.
        // Every other physical component near the new padded square must
        // either be clear or already touch/intersect the actual old shaft.
        auto raw=get_mesh(pillar,steps);its_merge_vertices(raw);its_remove_degenerate_faces(raw);
        if(raw.indices.empty())return false;
        const TriangleMesh old_mesh(std::move(raw));const SupportPoints no_tips;
        auto review=[&](const auto& component){
            if(ctl().cancelfn)ctl().cancelfn();
            if(++components>10000)return false;
            auto mesh=get_mesh(component,steps);
            if(mesh.indices.empty()||mesh.vertices.empty()||mesh.indices.size()>1000000-faces)return false;
            faces+=mesh.indices.size();
            if(std::any_of(mesh.vertices.begin(),mesh.vertices.end(),[](const Vec3f& v){return !v.allFinite();})||
               std::any_of(mesh.indices.begin(),mesh.indices.end(),[&](const Vec3i32& f){return f.minCoeff()<0||size_t(f.maxCoeff())>=mesh.vertices.size();}))return false;
            const BoundingBoxf3 bb=bounding_box(mesh);const Vec3d lo=pillar.endpoint()-Vec3d::Constant(half_extent+safety_mm+.001),
                hi=pillar.startpoint()+Vec3d::Constant(half_extent+safety_mm+.001);
            if((bb.max.cast<double>().array()<lo.array()).any()||(bb.min.cast<double>().array()>hi.array()).any())return true;
            const IndexedMesh index(mesh);
            if(pedestal_envelope_clear(index,pillar.endpoint(),half_extent,pillar.height,safety_mm))return true;
            if(++near_pairs>64)return false;
            // Actual triangle surface contact is enough to establish an
            // already present native joint; disjoint uncertain pairs fail.
            const auto contact=assess_support_mesh_intersections(index,no_tips,old_mesh.its,0.,100000);
            if(contact.evaluated&&!contact.limited&&!contact.invalid_faces&&contact.intersection_pairs>0)return true;
            its_merge_vertices(mesh);its_remove_degenerate_faces(mesh);if(mesh.indices.empty())return false;
            try{
                const TriangleMesh other(std::move(mesh));
                auto overlap=MeshBoolean::sla_validated_boolean(old_mesh,other,MeshBoolean::SLABooleanOperation::Intersection);
                if(!overlap.valid)overlap=MeshBoolean::sla_exact_construction_intersection_volume(old_mesh,other);
                return overlap.valid&&std::isfinite(overlap.result_volume)&&overlap.result_volume>1.e-7;
            }catch(const std::exception&){return false;}
        };
        bool clear=true;
        for(const auto& head:m_heads)if(head.is_valid()&&!review(head)){clear=false;break;}
        if(clear)for(size_t i=0;i<m_pillars.size();++i)if(i!=selected&&!review(m_pillars[i])){clear=false;break;}
        if(clear)for(const auto& base:m_pedestals)if(!review(base)){clear=false;break;}
        if(clear)for(const auto& joint:m_junctions)if(!review(joint)){clear=false;break;}
        if(clear)for(const auto& bridge:m_bridges)if(!review(bridge)){clear=false;break;}
        if(clear)for(const auto& bridge:m_crossbridges)if(!review(bridge)){clear=false;break;}
        if(clear)for(const auto& bridge:m_diffbridges)if(!review(bridge)){clear=false;break;}
        if(clear)for(const auto& anchor:m_anchors)if(!review(anchor)){clear=false;break;}
    return clear;
}

void SupportTreeBuilder::apply_pillar_shape_overrides(const IndexedMesh& model,const std::vector<CrossbraceWidthOverride>& requests,double safety_mm)
{
    m_pillar_shape_requested=0;m_pillar_shape_applied=0;
    for(const auto& request:requests)if(request.pillar_shape==1)++m_pillar_shape_requested;
    if(!m_pillar_shape_requested||requests.size()>64||m_pillars.size()>50000||!std::isfinite(safety_mm)||safety_mm<0.)return;
    size_t components=0,faces=0,near_pairs=0;
    constexpr size_t steps=45;
    for(const auto& request:requests){
        if(request.pillar_shape!=1)continue;
        if(ctl().cancelfn)ctl().cancelfn();
        size_t selected=m_pillars.size(),matches=0;
        for(size_t i=0;i<m_pillars.size();++i)
            if(crossbrace_axis_key(m_pillars[i].startpoint(),m_pillars[i].endpoint())==std::optional<CrossbraceAxisKey>{request.axis}){selected=i;++matches;}
        if(matches!=1)continue;
        auto& pillar=m_pillars[selected];
        if(pillar.square||pillar.height<=EPSILON||pillar.r<=0.||!std::isfinite(pillar.r))continue;
        if(verify_pillar_expanded_prism(model,selected,std::max(pillar.r,pillar.bottom_radius()),safety_mm,components,faces,near_pairs)){
            pillar.square=true;++m_pillar_shape_applied;m_meshcache_valid=false;
        }
    }
}

void SupportTreeBuilder::apply_pedestal_size_overrides(const IndexedMesh& model,const std::vector<CrossbraceWidthOverride>& requests,const std::vector<MiniSupportRequest>& miniatures,double safety_mm)
{
    m_pedestal_sizes={};
    for(const auto& r:requests)if(r.base_diameter_percent||r.base_height_percent||r.boss_height_cmm)++m_pedestal_sizes.requested;
    if(requests.size()>64||m_pillars.size()>50000||m_pedestals.size()>50000){m_pedestal_sizes.limited=true;return;}
    using Key=std::array<int,3>;
    auto location_key=[](const Vec3d& p)->std::optional<Key>{
        if(!p.allFinite()||p.cwiseAbs().maxCoeff()>1.e6)return {};
        return Key{int(std::llround(p.x()*1000.)),int(std::llround(p.y()*1000.)),int(std::llround(p.z()*1000.))};
    };
    std::map<Key,std::vector<size_t>> pillars,bases;
    for(size_t i=0;i<m_pillars.size();++i)if(const auto k=location_key(m_pillars[i].endpoint()))pillars[*k].push_back(i);
    for(size_t i=0;i<m_pedestals.size();++i)if(const auto k=location_key(m_pedestals[i].pos))bases[*k].push_back(i);
    // For genuine enlargement only: review the actual native model and
    // real generated components, excluding solely the selected base and
    // its unique intended pillar. The whole proposed base is enclosed in
    // a conservative padded vertical bounding prism; uncertainty blocks it.
    size_t work_faces=0,work_components=0;
    auto enlargement_clear=[&](const Pedestal& base,size_t pillar_index,double radius,double height){
        if(!std::isfinite(safety_mm)||safety_mm<0.||miniatures.size()>64)return false;
        const Vec3d from=base.pos;
        if(!pedestal_envelope_clear(model,from,radius,height,safety_mm))return false;
        const double fuzz=1.e-5+4.*std::numeric_limits<float>::epsilon()*std::max({1.,from.cwiseAbs().maxCoeff(),radius,height,safety_mm});
        const double xy=radius+safety_mm+fuzz,z=safety_mm+fuzz;
        const Vec3d lo=from-Vec3d(xy,xy,z),hi=from+Vec3d(xy,xy,height+z);
        // The production merge_result invokes merged_mesh() at its
        // default 45-facet resolution after native base modification.
        // Review every actual component at that same resolution.
        constexpr size_t steps=45;
        auto component_clear=[&](const auto& component){
            if(ctl().cancelfn)ctl().cancelfn();
            if(++work_components>10000){m_pedestal_sizes.limited=true;return false;}
            const auto mesh=get_mesh(component,steps);
            if(mesh.indices.empty()||mesh.vertices.empty()||mesh.indices.size()>1000000-work_faces){
                m_pedestal_sizes.limited=true;return false;
            }
            work_faces+=mesh.indices.size();
            Vec3d mn=Vec3d::Constant(std::numeric_limits<double>::infinity()),mx=-mn;
            for(const Vec3f& v:mesh.vertices){
                if(!v.allFinite())return false;
                mn=mn.cwiseMin(v.cast<double>());mx=mx.cwiseMax(v.cast<double>());
            }
            if((mx.array()<lo.array()).any()||(mn.array()>hi.array()).any())return true;
            for(const auto& f:mesh.indices)for(int k=0;k<3;++k)if(f[k]<0||size_t(f[k])>=mesh.vertices.size())return false;
            const IndexedMesh other(mesh);
            return pedestal_envelope_clear(other,from,radius,height,safety_mm);
        };
        for(const auto& head:m_heads)if(head.is_valid()&&!component_clear(head))return false;
        for(size_t i=0;i<m_pillars.size();++i)if(i!=pillar_index&&!component_clear(m_pillars[i]))return false;
        for(const auto& other:m_pedestals)if(&other!=&base&&!component_clear(other))return false;
        for(const auto& joint:m_junctions)if(!component_clear(joint))return false;
        for(const auto& bridge:m_bridges)if(!component_clear(bridge))return false;
        for(const auto& bridge:m_crossbridges)if(!component_clear(bridge))return false;
        for(const auto& bridge:m_diffbridges)if(!component_clear(bridge))return false;
        for(const auto& anchor:m_anchors)if(!component_clear(anchor))return false;
        // Saved miniature supports are appended later. Review their actual
        // model-derived planned members using the same native meshers now.
        for(const auto& request:miniatures){
            const auto plan=plan_mini_support(model,request,ground_level);if(!plan)return false;
            for(const auto& member:plan->segments){
                if(member.kind==SupportMemberKind::Bridge){
                    if(!component_clear(Bridge(member.start,member.end,member.start_radius)))return false;
                }else if(!component_clear(DiffBridge(member.start,member.end,member.start_radius,member.end_radius)))return false;
            }
        }
        return true;
    };
    for(auto& base:m_pedestals){
        if(ctl().cancelfn)ctl().cancelfn();
        const auto k=location_key(base.pos);if(!k)continue;
        const auto pi=pillars.find(*k),bi=bases.find(*k);
        if(pi==pillars.end()||bi==bases.end()||pi->second.size()!=1||bi->second.size()!=1)continue;
        const auto& pillar=m_pillars[pi->second.front()];
        const auto axis=crossbrace_axis_key(pillar.startpoint(),pillar.endpoint());
        if(!axis||(*axis)[0]!=(*axis)[3]||(*axis)[1]!=(*axis)[4]||(*axis)[2]>=(*axis)[5]||
            (pillar.endpoint()-base.pos).norm()>.0005||!std::isfinite(base.height)||!std::isfinite(base.r_bottom)||
            !std::isfinite(base.r_top)||!std::isfinite(pillar.r)||base.height<.1||base.r_top<=0.||pillar.r<=0.||
            base.r_bottom<base.r_top||base.r_bottom<pillar.r)continue;
        PedestalSizeInspection info;
        info.axis=*axis;info.base=base.pos;info.nominal_diameter=2.*base.r_bottom;info.nominal_height=base.height;
        info.top_diameter=2.*base.r_top;info.pillar_diameter=2.*pillar.bottom_radius();
        const CrossbraceWidthOverride* requested=nullptr;size_t matches=0;
        for(const auto& r:requests)if(r.axis==*axis&&(r.base_diameter_percent||r.base_height_percent||r.boss_height_cmm)){requested=&r;++matches;}
        if(matches==1){
            const int diameter_percent=requested->base_diameter_percent?requested->base_diameter_percent:100;
            const int height_percent=requested->base_height_percent?requested->base_height_percent:100;
            if(diameter_percent<50||diameter_percent>150||height_percent<50||height_percent>150||
               requested->boss_height_cmm<0||requested->boss_height_cmm>1000||requested->boss_diameter_cmm<0||requested->boss_diameter_cmm>3000||
               (!requested->boss_height_cmm&&requested->boss_diameter_cmm))continue;
            const double radius=base.r_bottom*diameter_percent/100.;
            const double height=base.height*height_percent/100.;
            const double boss_height=requested->boss_height_cmm/100.;
            const double boss_radius=boss_height>0.?(requested->boss_diameter_cmm?requested->boss_diameter_cmm/200.:radius):0.;
            const double total=height+boss_height;
            const double shaft_radius=pillar.bottom_radius()+(pillar.r-pillar.bottom_radius())*std::clamp(total/pillar.height,0.,1.);
            const double shaft_mid=pillar.bottom_radius()+(pillar.r-pillar.bottom_radius())*std::clamp((height+.25*boss_height)/pillar.height,0.,1.);
            const double shaft_shoulder=pillar.bottom_radius()+(pillar.r-pillar.bottom_radius())*std::clamp(height/pillar.height,0.,1.);
            // Reductions remain a strict subset. Enlargement must pass
            // the actual model and every other generated/planned member
            // clearance review; never widen past an unverified neighbor or
            // extend beyond the selected physical pillar. No strength claim.
            // Square corners always receive the actual conservative
            // prism check even at unchanged nominal side or smaller size.
            const bool square=requested->base_shape==1;
            const bool reducing=!square&&boss_height==0.&&radius<=base.r_bottom&&height<=base.height;
            if(radius>=std::max(base.r_top,pillar.bottom_radius())&&height>=.1&&total<=pillar.height&&
                (boss_height==0.||(boss_height>=.1&&boss_radius>=std::max(.05,shaft_mid)&&radius>=shaft_shoulder&&shaft_radius>0.))&&
                (reducing||enlargement_clear(base,pi->second.front(),boss_height>0.?std::max({radius,boss_radius,shaft_radius}):radius,total))){
                base.r_bottom=radius;base.height=height;base.square=square;base.boss_height=boss_height;
                base.boss_radius=boss_radius;base.boss_end_radius=boss_height>0.?shaft_radius:0.;
                ++m_pedestal_sizes.applied;m_meshcache_valid=false;
            }
        }
        info.actual_diameter=2.*base.r_bottom;info.actual_height=base.height;info.actual_square=base.square;
        info.boss_height=base.boss_height;info.boss_diameter=2.*base.boss_radius;
        if(m_pedestal_sizes.bases.size()<500)m_pedestal_sizes.bases.push_back(info);
        else m_pedestal_sizes.limited=true;
    }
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
    std::vector<SupportSolidSpan> spans;bool limited=false;
    // Actual native face ranges. its_merge_vertices remaps only identical
    // vertices, preserving face sequence and physical coordinates.
    auto merge_component=[&](SupportSolidClass type,const indexed_triangle_set& component){
        const size_t begin=merged.indices.size();its_merge(merged,component);
        if(component.indices.empty()||limited)return;
        if(spans.size()>=10000||merged.indices.size()>500000||merged.indices.size()-begin!=component.indices.size()){limited=true;spans.clear();return;}
        spans.push_back({type,begin,component.indices.size()});
    };
    
    for (auto &head : m_heads) {
        if (ctl().stopcondition()) break;
        if (head.is_valid()) merge_component(SupportSolidClass::Head,get_mesh(head, steps));
    }
    
    for (auto &pill : m_pillars) {
        if (ctl().stopcondition()) break;
        merge_component(SupportSolidClass::Pillar,get_mesh(pill, steps));
    }

    for (auto &pedest : m_pedestals) {
        if (ctl().stopcondition()) break;
        merge_component(SupportSolidClass::Base,get_mesh(pedest, steps));
    }
    
    for (auto &j : m_junctions) {
        if (ctl().stopcondition()) break;
        merge_component(SupportSolidClass::Junction,get_mesh(j, steps));
    }

    for (auto &bs : m_bridges) {
        if (ctl().stopcondition()) break;
        merge_component(SupportSolidClass::Bridge,get_mesh(bs, steps));
    }
    
    for (auto &bs : m_crossbridges) {
        if (ctl().stopcondition()) break;
        merge_component(bs.manual_crossbrace?SupportSolidClass::ManualCrossbrace:SupportSolidClass::AutomaticCrossbrace,get_mesh(bs, steps));
    }

    for (auto &bs : m_diffbridges) {
        if (ctl().stopcondition()) break;
        merge_component(SupportSolidClass::TaperedBridge,get_mesh(bs, steps));
    }

    for (auto &anch : m_anchors) {
        if (ctl().stopcondition()) break;
        merge_component(SupportSolidClass::Anchor,get_mesh(anch, steps));
    }

    if (ctl().stopcondition()) {
        // In case of failure we have to return an empty mesh
        m_meshcache = {};
        m_solid_display_spans.clear();m_solid_display_verified=false;m_solid_display_limited=false;
        return m_meshcache;
    }
    
    m_meshcache = merged;
    
    // The mesh will be passed by const-pointer to TriangleMeshSlicer,
    // which will need this.
    const size_t before_weld_faces=m_meshcache.indices.size();
    its_merge_vertices(m_meshcache);
    m_solid_display_verified=!limited&&m_meshcache.indices.size()==before_weld_faces;
    m_solid_display_limited=limited;
    m_solid_display_spans=m_solid_display_verified?std::move(spans):std::vector<SupportSolidSpan>{};
    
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
        std::map<long,const Head*> unique_heads;
        for(const auto& head:m_completed_heads){
            auto [it,inserted]=unique_heads.emplace(head.id,&head);if(!inserted)it->second=nullptr;
        }
        for (const auto& member : m_pillars){
            double tip=0.;
            if(member.starts_from_head){
                const auto it=unique_heads.find(member.start_junction_id);
                if(it!=unique_heads.end()&&it->second&&std::isfinite(it->second->r_pin_mm)&&it->second->r_pin_mm>0.&&
                    (it->second->junction_point()-member.startpoint()).norm()<.001)tip=it->second->r_pin_mm;
            }
            m_completed_members.push_back({member.startpoint(),member.endpoint(),
                member.height > EPSILON ? member.r : 0.,member.bottom_radius(),SupportMemberKind::Pillar,member.square,tip});
        }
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
        {Pillar p(m.end,(m.start-m.end).norm(),m.start_radius);p.square=m.square;p.lower_r=m.end_radius;return get_mesh(p,steps);}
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
    constexpr size_t component_limit=10000,cache_face_limit=600000,face_work_limit=5000000,
        cache_component_limit=64,sweep_limit=500000,pair_limit=1024,triangle_limit=1000000,containment_limit=200000;
    if(out.members>component_limit || steps<3 || steps>90){out.limited=true;return result;}

    // Broad phase from conservative physical component envelopes. Building
    // every sphere/pinhead mesh first forced even distant sparse trees to
    // stop at 512 components. Only actual overlapping candidates are meshed.
    struct Bounds { size_t source; Vec3d lo,hi; };
    std::vector<Bounds> bounds;bounds.reserve(out.members);
    size_t source=0;
    auto point_valid=[](const Vec3d& v) { return v.allFinite() && v.cwiseAbs().maxCoeff()<=1.e6; };
    auto radius_valid=[](double r) { return std::isfinite(r) && r>EPSILON && r<=1.e5; };
    auto head_valid=[&](const Head& h) {
        return point_valid(h.pos) && h.dir.allFinite() && std::abs(h.dir.norm()-1.)<1.e-3 &&
            radius_valid(h.r_pin_mm) && radius_valid(h.r_back_mm) &&
            std::isfinite(h.width_mm) && h.width_mm>=0. && h.width_mm<=1.e6 &&
            std::isfinite(h.penetration_mm) && std::abs(h.penetration_mm)<=1.e6;
    };
    auto append_bounds=[&](bool valid,const Vec3d& a,const Vec3d& b,double radius) {
        const size_t id=source++;
        if(!valid || !a.allFinite() || !b.allFinite() || !std::isfinite(radius)) {
            ++out.invalid_members;return;
        }
        // Conservative float rotation/translation rounding and a little
        // extra margin for native facet closure. Not a collision assertion.
        const double margin=.0001+8.e-6*(a.cwiseAbs().maxCoeff()+b.cwiseAbs().maxCoeff()+(a-b).norm()+radius);
        bounds.push_back({id,(a.cwiseMin(b).array()-radius-margin).matrix(),
                            (a.cwiseMax(b).array()+radius+margin).matrix()});
    };
    for(const auto& m:straight) {
        const double length=(m.start-m.end).norm();
        append_bounds(point_valid(m.start) && point_valid(m.end) && std::isfinite(length) &&
            length>EPSILON && radius_valid(m.start_radius) && radius_valid(m.end_radius),
            m.start,m.end,std::max(m.start_radius,m.end_radius));
    }
    auto add_head=[&](const Head& h) {
        // Native pinhead axial extent before the direction rotation is
        // [-fullwidth, penetration] relative to its surface anchor.
        append_bounds(head_valid(h),h.pos+h.dir*h.fullwidth(),h.pos-h.dir*h.penetration_mm,
            std::max(h.r_pin_mm,h.r_back_mm));
    };
    for(const auto& h:heads)add_head(h);
    for(const auto& j:junctions)append_bounds(point_valid(j.pos)&&radius_valid(j.r),j.pos,j.pos,j.r);
    for(const auto& p:pedestals)append_bounds(point_valid(p.pos)&&radius_valid(p.height)&&radius_valid(p.r_top)&&radius_valid(p.r_bottom),
        p.pos,p.pos+Vec3d(0,0,p.total_height()),p.maximum_radius());
    for(const auto& a:anchors)add_head(a);
    out.valid_members=bounds.size();
    if(bounds.empty())return result;
    Vec3d lo=bounds.front().lo,hi=bounds.front().hi;
    for(const auto& b:bounds){lo=lo.cwiseMin(b.lo);hi=hi.cwiseMax(b.hi);}
    Eigen::Index axis=0;(hi-lo).maxCoeff(&axis);
    std::sort(bounds.begin(),bounds.end(),[axis](const auto& a,const auto& b) {
        return a.lo[axis]<b.lo[axis] || (a.lo[axis]==b.lo[axis] && a.source<b.source);
    });

    struct MeshData {
        indexed_triangle_set mesh;
        Eigen::AlignedBox<double,3> box;
        bool usable=false,valid_faces=true;
    };
    std::map<size_t,std::shared_ptr<MeshData>> cache;
    size_t cache_faces=0;
    std::vector<unsigned char> built(out.members,0);
    auto generate=[&](size_t id)->indexed_triangle_set {
        if(id<straight.size())return native_member_mesh(straight[id],steps);
        id-=straight.size();
        if(id<heads.size())return get_mesh(heads[id],steps);
        id-=heads.size();
        if(id<junctions.size())return get_mesh(junctions[id],steps);
        id-=junctions.size();
        if(id<pedestals.size())return get_mesh(pedestals[id],steps);
        return get_mesh(anchors[id-pedestals.size()],steps);
    };
    auto acquire=[&](size_t id)->std::shared_ptr<MeshData> {
        const auto prior=cache.find(id);
        if(prior!=cache.end())return prior->second;
        auto data=std::make_shared<MeshData>();
        data->mesh=generate(id);
        const auto& mesh=data->mesh;
        if(mesh.indices.size()>face_work_limit-result.mesh_triangles){out.limited=true;return {};}
        result.mesh_triangles+=mesh.indices.size();
        const bool first_time=!built[id];
        if(first_time){built[id]=1;++result.meshed_components;}
        data->box.setEmpty();
        data->usable=!mesh.vertices.empty() && !mesh.indices.empty();
        if(data->usable)for(const auto& v:mesh.vertices) {
            if(!v.allFinite()){data->usable=false;break;}
            data->box.extend(v.cast<double>());
        }
        if(data->usable)for(const auto& f:mesh.indices) {
            if((f.array()<0).any() || size_t(f.maxCoeff())>=mesh.vertices.size()) {
                data->usable=false;break;
            }
            const Vec3d a=mesh.vertices[size_t(f[0])].cast<double>();
            const Vec3d b=mesh.vertices[size_t(f[1])].cast<double>();
            const Vec3d c=mesh.vertices[size_t(f[2])].cast<double>();
            if((b-a).cross(c-a).squaredNorm()<=1.e-24)data->valid_faces=false;
        }
        if(first_time && !data->usable)++result.invalid_mesh_components;
        // Existing pair handles are shared_ptrs and remain alive if the
        // bounded cache is released before acquiring the second mesh.
        if(cache.size()>=cache_component_limit || mesh.indices.size()>cache_face_limit-cache_faces) {
            cache.clear();cache_faces=0;
        }
        if(mesh.indices.size()<=cache_face_limit) {
            cache.emplace(id,data);cache_faces+=mesh.indices.size();
        }
        return data;
    };
    for(size_t i=0;i<bounds.size();++i) {
        const auto& a=bounds[i];
        for(size_t j=i+1;j<bounds.size() && bounds[j].lo[axis]<=a.hi[axis];++j) {
            if(out.sweep_pairs>=sweep_limit){out.limited=true;return result;}
            ++out.sweep_pairs;
            const auto& b=bounds[j];
            if(a.source<straight.size() && b.source<straight.size())continue;
            if((a.hi-b.lo).minCoeff()<0. || (b.hi-a.lo).minCoeff()<0.)continue;
            if(out.reviewed_pairs>=pair_limit || out.triangle_candidates>=triangle_limit ||
               out.containment_queries>=containment_limit){out.limited=true;return result;}
            const auto ma=acquire(a.source),mb=acquire(b.source);
            if(!ma || !mb){out.limited=true;return result;}
            if(!ma->usable || !mb->usable){++out.reviewed_pairs;++out.uncertain_pairs;continue;}
            // Actual tight AABBs before triangle-level confirmation.
            if((ma->box.max()-mb->box.min()).minCoeff() < -1.e-6 ||
               (mb->box.max()-ma->box.min()).minCoeff() < -1.e-6)continue;
            const IndexedMesh index(ma->mesh);
            const auto surface=assess_support_mesh_intersections(index,{},mb->mesh,0.,triangle_limit-out.triangle_candidates);
            out.triangle_candidates+=surface.candidate_pairs;++out.reviewed_pairs;
            if(surface.intersection_pairs) {
                ++out.surface_pairs;
                if(out.findings.size()<100)out.findings.push_back({a.source,b.source,surface.intersection_pairs,false});
            }
            if(surface.limited){out.limited=true;++out.uncertain_pairs;return result;}
            if(!surface.evaluated){++out.uncertain_pairs;continue;}
            bool uncertain=surface.invalid_faces || !ma->valid_faces || !mb->valid_faces;
            const bool ab=ma->valid_faces && ma->box.contains(mb->box);
            const bool ba=mb->valid_faces && mb->box.contains(ma->box);
            if(!surface.intersection_pairs && (ab || ba)) {
                const size_t left=containment_limit-out.containment_queries;
                if(left<2){out.limited=true;return result;}
                const auto inside=assess_support_containment(index,{},mb->mesh,0.,left/2);
                const auto& x=inside.support_in_model;const auto& y=inside.model_in_support;
                out.containment_queries+=x.geometric_queries+y.geometric_queries;
                if((ab && x.outside_tip) || (ba && y.outside_tip)) {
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

SupportMemberExactOverlap exact_support_member_overlap(const SupportMember& first,const SupportMember& second,size_t mesh_steps)
{
    SupportMemberExactOverlap report;
    if(mesh_steps<3||mesh_steps>360){report.limited=true;return report;}
    auto valid=[](const SupportMember& m){
        const double len=(m.start-m.end).norm();
        if(!m.start.allFinite()||!m.end.allFinite()||!std::isfinite(len)||len<=EPSILON||
           !std::isfinite(m.start_radius)||!std::isfinite(m.end_radius)||m.start_radius<=0.||m.end_radius<=0.||
           m.start.cwiseAbs().maxCoeff()>1.e6||m.end.cwiseAbs().maxCoeff()>1.e6||std::max(m.start_radius,m.end_radius)>1.e5)return false;
        switch(m.kind){
        case SupportMemberKind::Pillar:return (m.start-m.end).head<2>().norm()<1.e-5;
        case SupportMemberKind::TaperedBridge:return true;
        case SupportMemberKind::Bridge:case SupportMemberKind::Crossbridge:case SupportMemberKind::ManualCrossbridge:
            return std::abs(m.start_radius-m.end_radius)<1.e-8;
        }
        return false;
    };
    if(!valid(first)||!valid(second))return report;
    const auto a=native_member_mesh(first,mesh_steps),b=native_member_mesh(second,mesh_steps);
    if(a.indices.empty()||b.indices.empty()||a.vertices.empty()||b.vertices.empty())return report;
    if(a.indices.size()>250000||b.indices.size()>250000-a.indices.size()||
       a.vertices.size()>500000||b.vertices.size()>500000){report.limited=true;return report;}
    const auto exact=MeshBoolean::sla_validated_boolean(TriangleMesh(a),TriangleMesh(b),MeshBoolean::SLABooleanOperation::Intersection);
    report.valid=exact.valid;report.empty=exact.empty;report.first_volume_mm3=exact.first_volume;
    report.second_volume_mm3=exact.second_volume;report.overlap_volume_mm3=exact.result_volume;
    return report;
}

SupportSolidDisplay SupportTreeBuilder::support_solid_display() const
{
    SupportSolidDisplay out;
    if(!m_member_metadata_ready||!m_meshcache_valid)return out;
    out.evaluated=true;out.source_faces=m_meshcache.indices.size();out.limited=m_solid_display_limited;
    if(!m_solid_display_verified||out.source_faces==0||m_solid_display_spans.empty())return out;
    const auto& source=m_meshcache;size_t cursor=0;
    auto fail=[&](){SupportSolidDisplay result;result.evaluated=true;result.source_faces=out.source_faces;return result;};
    for(const auto& span:m_solid_display_spans){
        const size_t bin=size_t(span.type);
        if(bin>=SupportSolidClassCount||span.begin!=cursor||span.count>source.indices.size()-cursor)return fail();
        auto& group=out.meshes[bin];
        for(size_t i=0;i<span.count;++i){
            const auto& face=source.indices[cursor++];
            if(face.minCoeff()<0||size_t(face.maxCoeff())>=source.vertices.size())return fail();
            const int index=int(group.vertices.size());
            for(int k=0;k<3;++k){const auto& p=source.vertices[size_t(face[k])];if(!p.allFinite())return fail();group.vertices.push_back(p);}
            group.indices.emplace_back(index,index+1,index+2);
        }
        ++out.components[bin];
    }
    if(cursor!=source.indices.size())return fail();
    out.group_faces=cursor;out.complete_match=true;return out;
}

SupportMemberExactOverlap SupportTreeBuilder::exact_component_overlap(size_t first,size_t second) const
{
    SupportMemberExactOverlap report;
    if(!m_member_metadata_ready||first==second)return report;
    const size_t total=m_completed_members.size()+m_completed_heads.size()+m_completed_junctions.size()+
        m_completed_pedestals.size()+m_completed_anchors.size();
    if(first>=total||second>=total)return report;
    if(total>10000||m_meshcache_steps<3||m_meshcache_steps>90){report.limited=true;return report;}
    if(first<m_completed_members.size()&&second<m_completed_members.size())
        return exact_support_member_overlap(m_completed_members[first],m_completed_members[second],m_meshcache_steps);
    auto point_valid=[](const Vec3d& v){return v.allFinite()&&v.cwiseAbs().maxCoeff()<=1.e6;};
    auto radius_valid=[](double r){return std::isfinite(r)&&r>EPSILON&&r<=1.e5;};
    auto head_valid=[&](const Head& h){
        return point_valid(h.pos)&&h.dir.allFinite()&&std::abs(h.dir.norm()-1.)<1.e-3&&
            radius_valid(h.r_pin_mm)&&radius_valid(h.r_back_mm)&&std::isfinite(h.width_mm)&&h.width_mm>=0.&&h.width_mm<=1.e6&&
            std::isfinite(h.penetration_mm)&&std::abs(h.penetration_mm)<=1.e6;
    };
    auto generate=[&](size_t id)->indexed_triangle_set{
        const size_t steps=m_meshcache_steps;
        if(id<m_completed_members.size()){
            const auto& m=m_completed_members[id];const double len=(m.end-m.start).norm();
            if(!point_valid(m.start)||!point_valid(m.end)||!radius_valid(m.start_radius)||!radius_valid(m.end_radius)||
               !std::isfinite(len)||len<=EPSILON)return {};
            return native_member_mesh(m,steps);
        }
        id-=m_completed_members.size();
        if(id<m_completed_heads.size()){const auto& h=m_completed_heads[id];return head_valid(h)?get_mesh(h,steps):indexed_triangle_set{};}
        id-=m_completed_heads.size();
        if(id<m_completed_junctions.size()){
            const auto& j=m_completed_junctions[id];return point_valid(j.pos)&&radius_valid(j.r)?get_mesh(j,steps):indexed_triangle_set{};
        }
        id-=m_completed_junctions.size();
        if(id<m_completed_pedestals.size()){
            const auto& p=m_completed_pedestals[id];
            return point_valid(p.pos)&&radius_valid(p.height)&&radius_valid(p.r_top)&&radius_valid(p.r_bottom)?get_mesh(p,steps):indexed_triangle_set{};
        }
        id-=m_completed_pedestals.size();
        const auto& a=m_completed_anchors[id];return head_valid(a)?get_mesh(a,steps):indexed_triangle_set{};
    };
    auto a=generate(first),b=generate(second);
    auto valid=[](const indexed_triangle_set& mesh){
        return !mesh.vertices.empty()&&!mesh.indices.empty()&&
            std::none_of(mesh.vertices.begin(),mesh.vertices.end(),[](const Vec3f& v){return !v.allFinite()||v.cwiseAbs().maxCoeff()>1.e7f;})&&
            std::none_of(mesh.indices.begin(),mesh.indices.end(),[&](const Vec3i32& f){return f.minCoeff()<0||size_t(f.maxCoeff())>=mesh.vertices.size();});
    };
    if(!valid(a)||!valid(b))return report;
    if(a.indices.size()>250000||b.indices.size()>250000-a.indices.size()||a.vertices.size()>500000||b.vertices.size()>500000){report.limited=true;return report;}
    // Match the actual merged mesh's exact coordinate welding, and remove
    // only index-degenerate triangles after welding. No hole filling,
    // approximate vertex relocation, orientation repair or source mutation.
    its_merge_vertices(a);its_merge_vertices(b);
    its_remove_degenerate_faces(a);its_remove_degenerate_faces(b);
    if(!valid(a)||!valid(b))return report;
    const TriangleMesh first_mesh(std::move(a)),second_mesh(std::move(b));
    auto exact=MeshBoolean::sla_validated_boolean(first_mesh,second_mesh,MeshBoolean::SLABooleanOperation::Intersection);
    if(!exact.valid)exact=MeshBoolean::sla_exact_construction_intersection_volume(first_mesh,second_mesh);
    report.valid=exact.valid;report.empty=exact.empty;report.first_volume_mm3=exact.first_volume;
    report.second_volume_mm3=exact.second_volume;report.overlap_volume_mm3=exact.result_volume;return report;
}

CrossbraceModelRepairReport propose_crossbrace_model_repairs(const TriangleMesh& model,const std::vector<SupportMember>& members,
    size_t mesh_steps,const std::vector<ManualCrossbraceLink>& manual,const std::vector<CrossbraceAxisKey>& existing,size_t pair_budget)
{
    CrossbraceModelRepairReport report;
    if(mesh_steps<3||mesh_steps>90||members.size()>500||manual.size()>32||existing.size()>64||
       model.its.indices.size()>250000||model.its.vertices.size()>500000){report.limited=true;return report;}
    if(model.empty()||std::any_of(model.its.vertices.begin(),model.its.vertices.end(),[](const Vec3f& v){return !v.allFinite()||v.cwiseAbs().maxCoeff()>1.e6f;})||
       std::any_of(model.its.indices.begin(),model.its.indices.end(),[&](const Vec3i32& f){return f.minCoeff()<0||size_t(f.maxCoeff())>=model.its.vertices.size();})){
        report.limited=true;return report;
    }
    const auto model_box=model.bounding_box();
    pair_budget=std::min(pair_budget,size_t(32));
    using PillarPair=std::array<int,4>;
    struct Candidate{CrossbraceAxisKey key;PillarPair pair;size_t index;double volume=0.;bool clear=false,positive=false,protected_member=false;};
    std::vector<Candidate> candidates;
    size_t spent=0;
    for(size_t i=0;i<members.size();++i){
        const auto& m=members[i];
        if(m.kind!=SupportMemberKind::Crossbridge||!m.start.allFinite()||!m.end.allFinite()||
           !std::isfinite(m.start_radius)||m.start_radius<=0.||m.start_radius>1e5||!std::isfinite(m.end_radius)||std::abs(m.start_radius-m.end_radius)>1.e-8)continue;
        const auto key=crossbrace_axis_key(m.start,m.end);
        if(!key||std::find(existing.begin(),existing.end(),*key)!=existing.end()||
           plan_crossbrace_suppressions(members,{*key}).empty())continue;
        ++report.eligible;
        Candidate c{*key,{(*key)[0],(*key)[1],(*key)[3],(*key)[4]},i};
        c.protected_member=std::any_of(manual.begin(),manual.end(),[&](const auto& link){return link.first==*key||link.second==*key;});
        const auto raw=native_member_mesh(m,mesh_steps);
        if(raw.vertices.empty()||raw.indices.empty()){++report.unverified;candidates.push_back(c);continue;}
        const TriangleMesh brace(raw);const auto box=brace.bounding_box();
        if((box.max.array()+1e-4<model_box.min.array()).any()||(model_box.max.array()+1e-4<box.min.array()).any()){
            c.clear=true;++report.separated;
        }else{
            const size_t faces=model.its.indices.size()+raw.indices.size();
            if(report.exact_attempts>=pair_budget||faces>1000000-spent){
                report.limited=true;++report.unverified;candidates.push_back(c);continue;
            }
            ++report.exact_attempts;spent+=faces;
            auto exact=MeshBoolean::sla_validated_boolean(model,brace,MeshBoolean::SLABooleanOperation::Intersection);
            if(!exact.valid)exact=MeshBoolean::sla_exact_construction_intersection_volume(model,brace);
            if(exact.valid&&std::isfinite(exact.result_volume)){
                if(exact.result_volume>1.e-6){c.positive=true;c.volume=exact.result_volume;++report.positive;}
                else if(exact.empty||exact.result_volume==0.){c.clear=true;++report.verified_zero;}
                else ++report.unverified;
            }else ++report.unverified;
        }
        candidates.push_back(c);
    }
    std::vector<CrossbraceAxisKey> planned;
    for(const auto& c:candidates){
        if(!c.positive)continue;
        if(c.protected_member){++report.protected_branches;continue;}
        // Keep a separately checked model-clear automatic link; the old
        // redundancy guard is also applied to the whole proposed set.
        const bool clear_alternative=std::any_of(candidates.begin(),candidates.end(),[&](const auto& other){
            return other.index!=c.index&&other.pair==c.pair&&other.clear;
        });
        if(!clear_alternative)continue;
        if(existing.size()+planned.size()>=64){report.limited=true;continue;}
        auto next=planned;next.push_back(c.key);
        if(plan_crossbrace_suppressions(members,next).size()!=next.size())continue;
        planned.swap(next);report.recommended.push_back({c.key,c.index,c.volume});
    }
    return report;
}

bool SupportTreeBuilder::verify_head_connector_expansion(const IndexedMesh& model,const Head& selected)
{
    auto reject=[&](const char* reason){BOOST_LOG_TRIVIAL(warning)<<"SLA connector expansion verification rejected: "<<reason;return false;};
    if(!m_member_metadata_ready||m_meshcache_steps!=45||m_completed_members.size()>5000||m_completed_heads.size()>2000)return reject("metadata or limits");
    const auto* source=model.get_triangle_mesh();if(!source||source->indices.empty())return reject("model unavailable");
    auto additions=head_connector_added_solids(selected,m_meshcache_steps);
    if(additions.empty())return reject("no verified positive interval");
    auto prepare=[](indexed_triangle_set& mesh){
        if(mesh.vertices.empty()||mesh.indices.empty()||
           std::any_of(mesh.vertices.begin(),mesh.vertices.end(),[](const Vec3f& v){return !v.allFinite();})||
           std::any_of(mesh.indices.begin(),mesh.indices.end(),[&](const Vec3i32& f){return f.minCoeff()<0||size_t(f.maxCoeff())>=mesh.vertices.size();}))return false;
        its_merge_vertices(mesh);its_remove_degenerate_faces(mesh);return !mesh.indices.empty();
    };
    size_t components=0,faces=0,near_pairs=0;
    const SupportPoints no_tips;
    // A directly routed head owns one native pillar. The original rear
    // sphere and its tangent cone physically overlap that pillar at the
    // original joint. Only exempt this exact identity, after validating
    // the real unchanged head mesh and true pillar mesh already touch.
    std::optional<size_t> intended_pillar;
    if(selected.pillar_id>=0&&size_t(selected.pillar_id)<m_completed_members.size()){
        const size_t index=size_t(selected.pillar_id);const auto& m=m_completed_members[index];
        size_t matching=0;
        for(const auto& candidate:m_completed_members)if(candidate.kind==SupportMemberKind::Pillar&&
            (candidate.start-selected.junction_point()).norm()<.001)++matching;
        if(m.kind==SupportMemberKind::Pillar&&matching==1&&(m.start-selected.junction_point()).norm()<.001){
            Head original=selected;original.connector_lower=original.connector_upper=0.;
            auto old_head=get_mesh(original,m_meshcache_steps),actual_pillar=native_member_mesh(m,m_meshcache_steps);
            if(prepare(old_head)&&prepare(actual_pillar)){
                const IndexedMesh other(actual_pillar);
                const auto contact=assess_support_mesh_intersections(other,no_tips,old_head,0.,100000);
                if(contact.evaluated&&!contact.limited&&!contact.invalid_faces&&contact.intersection_pairs>0)intended_pillar=index;
                else try{
                    const TriangleMesh first(std::move(old_head)),second(std::move(actual_pillar));
                    auto exact=MeshBoolean::sla_validated_boolean(first,second,MeshBoolean::SLABooleanOperation::Intersection);
                    if(!exact.valid)exact=MeshBoolean::sla_exact_construction_intersection_volume(first,second);
                    if(exact.valid&&std::isfinite(exact.result_volume)&&exact.result_volume>1.e-8)intended_pillar=index;
                }catch(const std::exception&){}
            }
        }
    }
    for(auto& raw:additions){
        if(!prepare(raw))return reject("invalid added shell");
        const double volume=its_volume(raw);if(!std::isfinite(volume)||std::abs(volume)<=1.e-10)return reject("nonpositive added volume");
        if(volume<0.)for(auto& f:raw.indices)std::swap(f[1],f[2]);
        const TriangleMesh added(std::move(raw));
        const auto box=added.bounding_box();
        auto clear=[&](const indexed_triangle_set& source_mesh,const char* kind){
            if(ctl().cancelfn)ctl().cancelfn();
            if(++components>10000||source_mesh.indices.empty()||source_mesh.vertices.empty()||source_mesh.indices.size()>1000000-faces)return reject("component mesh or limits");
            faces+=source_mesh.indices.size();
            if(std::any_of(source_mesh.vertices.begin(),source_mesh.vertices.end(),[](const Vec3f& v){return !v.allFinite();}))return reject("nonfinite component");
            const BoundingBoxf3 other_box=bounding_box(source_mesh);
            if((other_box.max.array()+1.e-5f<box.min.array()).any()||(box.max.array()+1.e-5f<other_box.min.array()).any())return true;
            if(++near_pairs>64||source_mesh.indices.size()>10000)return reject("nearby component budget");
            auto candidate=source_mesh;if(!prepare(candidate))return reject("invalid nearby component");
            const IndexedMesh index(candidate);
            const auto contact=assess_support_mesh_intersections(index,no_tips,added.its,0.,100000);
            if(!contact.evaluated||contact.limited||contact.invalid_faces||contact.intersection_pairs){
                BOOST_LOG_TRIVIAL(warning)<<"SLA connector added mesh contact: "<<kind<<" pairs="<<contact.intersection_pairs<<" invalid="<<contact.invalid_faces<<" evaluated="<<contact.evaluated<<" limited="<<contact.limited;
                return reject("new shell triangle contact or incomplete review");
            }
            try{
                const TriangleMesh other(std::move(candidate));
                auto exact=MeshBoolean::sla_validated_boolean(added,other,MeshBoolean::SLABooleanOperation::Intersection);
                if(!exact.valid)exact=MeshBoolean::sla_exact_construction_intersection_volume(added,other);
                if(!exact.valid||!std::isfinite(exact.result_volume)||exact.result_volume>1.e-9){
                    BOOST_LOG_TRIVIAL(warning)<<"SLA connector added shell intersection: "<<kind<<" valid="<<exact.valid<<" volume="<<exact.result_volume;
                    return reject("new solid intersection or unverified exact review");
                }
                return true;
            }catch(const std::exception&){return reject("exact intersection exception");}
        };
        // Check the newly added positive radial material itself, not the
        // original connecting cone, against every actual other component.
        if(!clear(*source,"model"))return false;
        for(size_t index=0;index<m_completed_members.size();++index){
            if(intended_pillar&&index==*intended_pillar)continue;
            if(!clear(native_member_mesh(m_completed_members[index],m_meshcache_steps),"unrelated straight member")){
                BOOST_LOG_TRIVIAL(warning)<<"SLA connector rejected member index="<<index<<" own pillar id="<<selected.pillar_id<<" verified own pillar="<<bool(intended_pillar);
                return false;
            }
        }
        for(const auto& h:m_completed_heads)if(h.id!=selected.id&&!clear(get_mesh(h,m_meshcache_steps),"other head"))return false;
        for(const auto& j:m_completed_junctions)if(!clear(get_mesh(j,m_meshcache_steps),"junction"))return false;
        for(const auto& b:m_completed_pedestals)if(!clear(get_mesh(b,m_meshcache_steps),"pedestal"))return false;
        for(const auto& a:m_completed_anchors)if(!clear(get_mesh(a,m_meshcache_steps),"anchor"))return false;
    }
    return true;
}

HeadWidthReport SupportTreeBuilder::head_width_report() const
{
    HeadWidthReport out;
    if(!m_member_metadata_ready)return out;
    out.requested=m_head_width_requested;out.applied=m_head_width_applied;
    out.limited=m_head_width_limited;out.blocked=m_head_width_blocked;
    out.default_shape_requested=m_default_shape_requested;out.default_shape_applied=m_default_shape_applied;out.default_shape_excluded=m_default_shape_excluded;
    out.default_shape_limited=m_default_shape_limited;out.default_shape_blocked=m_default_shape_blocked;
    for(const auto& h:m_completed_heads){
        if(!h.is_valid()||!h.pos.allFinite()||!h.dir.allFinite()||!std::isfinite(h.width_mm)||
            !std::isfinite(h.r_pin_mm)||!std::isfinite(h.r_back_mm)||!std::isfinite(h.penetration_mm))continue;
        if(out.heads.size()>=500){out.limited=true;break;}
        const auto max_d=head_connector_nominal_diameters(h.r_pin_mm,h.r_back_mm,h.width_mm,m_meshcache_steps);
        out.heads.push_back({size_t(h.id),h.pos,h.dir,h.width_mm,2.*h.r_pin_mm,2.*h.r_back_mm,h.penetration_mm,h.fullwidth(),h.tip_shape,
            h.connector_lower>0.?h.connector_lower:max_d[0],h.connector_upper>0.?h.connector_upper:max_d[1],max_d[0],max_d[1]});
    }
    return out;
}

SupportMemberClearanceReport SupportTreeBuilder::member_clearance_report() const
{
    if (!m_member_metadata_ready) return {};
    auto report=assess_support_member_clearance(m_completed_members);
    report.mesh_steps=m_meshcache_steps;
    report.mesh_review=review_member_mesh_pairs(m_completed_members,m_meshcache_steps);
    report.auxiliary_mesh_review=review_auxiliary_mesh_pairs(m_completed_members,m_completed_heads,
        m_completed_junctions,m_completed_pedestals,m_completed_anchors,m_meshcache_steps);
    report.manual_links_requested=m_manual_links_requested;
    report.manual_links_applied=m_manual_links_applied;
    report.crossbrace_suppressions_requested=m_suppressions_requested;
    report.crossbrace_suppressions_applied=m_suppressions_applied;
    report.pillar_width_overrides_requested=m_pillar_width_requested;
    report.pillar_width_overrides_applied=m_pillar_width_applied;
    report.pillar_shape_overrides_requested=m_pillar_shape_requested;report.pillar_shape_overrides_applied=m_pillar_shape_applied;
    report.pillar_bottom_overrides_requested=m_pillar_bottom_requested;report.pillar_bottom_overrides_applied=m_pillar_bottom_applied;
    report.pillar_styles_requested=m_pillar_styles_requested;report.pillar_styles_applied=m_pillar_styles_applied;
    report.default_styles_requested=m_default_styles_requested;report.default_styles_applied=m_default_styles_applied;report.default_styles_excluded=m_default_styles_excluded;report.default_styles_limited=m_default_styles_limited;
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
