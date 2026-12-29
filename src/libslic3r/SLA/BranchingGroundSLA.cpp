#include "BranchingGroundSLA.hpp"
#include "SupportTreeBuilder.hpp"
#include "IndexedMesh.hpp"
#include "libslic3r/BranchingTree/PointCloud.hpp"
#include "libslic3r/ClipperUtils.hpp"
#include <algorithm>
#include <cmath>
#include <optional>
#include <set>
#include <vector>

namespace Slic3r { namespace sla {
namespace {
using branchingtree::Node;
struct Rod {Vec3d a,b;double ar,br;};
struct Root {Vec3d top,base;double radius,base_radius;int leaf=-1;};
struct Joint {Vec3d p;double r;};
struct GroundRoute {Root root;std::optional<Rod> detour;};

// Topology comes from Prusa 2.9.7's native BranchingTree core. This adapter
// uses the existing native conservative full-envelope BVH checks and builds
// actual variable-radius rods, spherical junctions and bases, not preview
// geometry. Model-body anchors and detours are deliberately not faked.
class GroundBuilder final : public branchingtree::Builder {
    branchingtree::PointCloud& m_cloud;
    const IndexedMesh& m_mesh;
    const SupportTreeConfig& m_cfg;
    const ExPolygons& m_bed;
    const JobController& m_ctl;
    double m_ground;
    std::vector<bool> m_routed;
    bool m_failed=false;
    size_t m_route_attempts=0;
public:
    std::vector<Rod> rods;
    std::vector<Joint> joints;
    std::vector<Root> roots;
    size_t detours=0;
    GroundBuilder(branchingtree::PointCloud& cloud,const IndexedMesh& mesh,
        const SupportTreeConfig& cfg,const ExPolygons& bed,const JobController& ctl,
        double ground,size_t leaf_count)
        :m_cloud(cloud),m_mesh(mesh),m_cfg(cfg),m_bed(bed),m_ctl(ctl),m_ground(ground),m_routed(leaf_count,false){}
    double radius(const Node& n) const {
        // Same widening coefficient as the official adapter; weight is a
        // geometric route metric, not a load or strength calculation.
        return double(n.Rmin)+.05*m_cfg.pillar_widening_factor*double(n.weight);
    }
    bool is_valid() const override {return !m_failed&&!m_ctl.stopcondition();}
    bool clear(const Node& from,const Node& to) const {
        m_ctl.cancelfn();
        const Vec3d a=from.pos.cast<double>(),b=to.pos.cast<double>();
        const double ra=radius(from),rb=radius(to),maxr=std::max(ra,rb);
        if(!std::isfinite(ra)||!std::isfinite(rb)||ra<=0.||rb<=0.||
           !a.allFinite()||!b.allFinite()||a.z()<=b.z()+1.e-5||
           (a-b).norm()>m_cfg.max_bridge_length_mm+1.e-4||
           b.z()<m_ground+maxr)return false;
        return crossbrace_envelope_clear(m_mesh,a,b,maxr,m_cfg.safety_distance_mm);
    }
    bool add_bridge(const Node& a,const Node& b) override {return clear(a,b);}
    bool add_merger(const Node& a,const Node& b,const Node& m) override {return clear(a,m)&&clear(b,m);}
    bool add_mesh_bridge(const Node&,const Node&) override {return false;}
    bool bed_clear(const Vec3d& base,double r) const {
        const double p=r+m_cfg.pillar_base_safety_distance_mm;
        if(!std::isfinite(p)||p<=0.||p>100.||base.cwiseAbs().maxCoeff()>1.e6)return false;
        const Point l(scaled(base.x()-p),scaled(base.y()-p)),h(scaled(base.x()+p),scaled(base.y()+p));
        const Polygon square(Points{l,Point(h.x(),l.y()),h,Point(l.x(),h.y())});
        // The entire conservative square footprint must be in the real bed;
        // corner checks alone could miss an interior hole in a bed polygon.
        return diff_ex(ExPolygons{ExPolygon(square)},m_bed).empty();
    }
    std::optional<Root> check_pillar(const Node& node,int leaf) {
        m_ctl.cancelfn();
        if(++m_route_attempts>200000){m_failed=true;return {};}
        const Vec3d top=node.pos.cast<double>();
        const double r=radius(node),base_r=std::max(r,m_cfg.base_radius_mm);
        const Vec3d base(top.x(),top.y(),m_ground);
        if(!top.allFinite()||!std::isfinite(r)||r<=0.||r>100.||
           top.z()-m_ground<=m_cfg.base_height_mm||!bed_clear(base,base_r)||
           !crossbrace_envelope_clear(m_mesh,top,base,r,m_cfg.safety_distance_mm)||
           !pedestal_envelope_clear(m_mesh,base,base_r,m_cfg.base_height_mm,
                 m_cfg.pillar_base_safety_distance_mm))return {};
        for(const auto& old:roots)
            if((old.base-base).head<2>().norm()<old.base_radius+base_r)return {};
        return Root{top,base,r,base_r,leaf};
    }
    std::optional<GroundRoute> ground_route(const Node& from) {
        // Prefer a direct vertical pillar. Otherwise test an actual bounded
        // downwards slanted connection to an independently clear pedestal.
        // No speculative rod or junction is added to the native builder.
        if(auto direct=check_pillar(from,m_cloud.get_leaf_id(size_t(from.id))))return GroundRoute{*direct,{}};
        const double r=radius(from),slope=m_cfg.bridge_slope;
        if(!std::isfinite(r)||r<=0.||!from.pos.allFinite())return {};
        const double available=double(from.pos.z())-m_ground-std::max(m_cfg.base_height_mm,r)-.01;
        const double max_len=std::min(m_cfg.max_bridge_length_mm,available/std::cos(slope));
        if(!std::isfinite(max_len)||max_len<.5)return {};
        const size_t rings=std::min<size_t>(32,std::max<size_t>(1,size_t(std::ceil(max_len/.5))));
        constexpr size_t directions=16;
        for(size_t i=1;i<=rings&&is_valid();++i){
            const double length=max_len*double(i)/double(rings);
            for(size_t k=0;k<directions&&is_valid();++k){
                m_ctl.cancelfn();
                if(++m_route_attempts>200000){m_failed=true;return {};}
                const double angle=2.*PI*double(k)/double(directions);
                const Vec3d offset(length*std::sin(slope)*std::cos(angle),
                    length*std::sin(slope)*std::sin(angle),-length*std::cos(slope));
                Node away((from.pos.cast<double>()+offset).cast<float>(),from.Rmin);
                away.weight=from.weight+float(length);
                if(!clear(from,away))continue;
                if(auto root=check_pillar(away,-1)){
                    return GroundRoute{*root,Rod{from.pos.cast<double>(),away.pos.cast<double>(),r,radius(away)}};
                }
            }
        }
        return {};
    }
    bool add_ground_bridge(const Node& from,const Node&) override {
        m_ctl.cancelfn();
        const auto route=ground_route(from);
        if(!route)return false;
        // Earlier topology callbacks were provisional. Recheck every edge
        // at final radii, and retain nothing unless the entire root is valid.
        std::vector<Rod> local_rods;
        std::vector<Joint> local_joints;
        std::set<int> local_nodes,local_leafs;
        bool ok=true;
        branchingtree::traverse(m_cloud,size_t(from.id),[&](const Node& parent){
            m_ctl.cancelfn();
            if(!ok||!local_nodes.insert(parent.id).second){ok=false;return;}
            const int leaf=m_cloud.get_leaf_id(size_t(parent.id));
            if(leaf>=0&&(size_t(leaf)>=m_routed.size()||m_routed[size_t(leaf)]||!local_leafs.insert(leaf).second)){ok=false;return;}
            if(parent.left>=0||parent.right>=0)local_joints.push_back({parent.pos.cast<double>(),radius(parent)});
            for(int child:{parent.left,parent.right}){
                if(child<0)continue;
                const Node* n=m_cloud.find(size_t(child));
                if(!n||!clear(*n,parent)){ok=false;return;}
                local_rods.push_back({n->pos.cast<double>(),parent.pos.cast<double>(),radius(*n),radius(parent)});
            }
        });
        if(!ok||local_leafs.empty())return false;
        for(int i:local_leafs)m_routed[size_t(i)]=true;
        rods.insert(rods.end(),local_rods.begin(),local_rods.end());
        joints.insert(joints.end(),local_joints.begin(),local_joints.end());
        if(route->detour){
            rods.push_back(*route->detour);
            joints.push_back({route->root.top,route->root.radius});
            ++detours;
        }
        roots.push_back(route->root);
        return true;
    }
    void report_unroutable(const Node& from) override {
        Node floor(Vec3f(from.pos.x(),from.pos.y(),float(m_ground)));
        if(!add_ground_bridge(from,floor))m_failed=true;
    }
    bool complete() const {
        return is_valid()&&!roots.empty()&&std::all_of(m_routed.begin(),m_routed.end(),[](bool b){return b;});
    }
};
}

GroundBranchingResult build_ground_branching_supports(SupportTreeBuilder& builder,
    const IndexedMesh& model,const SupportTreeConfig& cfg,const ExPolygons& bed)
{
    GroundBranchingResult result;
    // Require a pre-routing builder. Never replace locally modified geometry
    // or turn a partial/failed routing plan into detached printable heads.
    if(bed.empty()||!std::isfinite(cfg.object_elevation_mm)||cfg.object_elevation_mm<=EPSILON||
       !std::isfinite(cfg.bridge_slope)||cfg.bridge_slope<=0.||cfg.bridge_slope>=PI/2.||
       !std::isfinite(cfg.max_bridge_length_mm)||cfg.max_bridge_length_mm<=0.||cfg.max_bridge_length_mm>100000.||
       !std::isfinite(cfg.pillar_base_safety_distance_mm)||cfg.pillar_base_safety_distance_mm<0.||
       !std::isfinite(builder.ground_level)||!std::isfinite(cfg.pillar_widening_factor)||
       cfg.pillar_widening_factor<0.||cfg.pillar_widening_factor>1.||
       !std::isfinite(cfg.base_radius_mm)||cfg.base_radius_mm<=0.||cfg.base_radius_mm>100.||
       !std::isfinite(cfg.base_height_mm)||cfg.base_height_mm<=0.||cfg.base_height_mm>100.||
       !builder.pillars().empty()||!builder.bridges().empty()||
       !builder.crossbridges().empty()||!builder.diffbridges().empty())return result;
    const auto* mesh=model.get_triangle_mesh();
    if(!mesh||mesh->indices.empty())return result;
    std::vector<Node> leafs,ground;
    std::vector<long> ids;
    for(const Head& head:builder.heads()){
        if(!head.is_valid())continue;
        const Vec3d pos=head.junction_point();
        if(!pos.allFinite()||!std::isfinite(head.r_back_mm)||head.r_back_mm<=0.||
           pos.z()<=builder.ground_level+head.r_back_mm||head.bridge_id>=0||
           head.pillar_id>=0||leafs.size()>=20000)return result;
        ids.push_back(head.id);
        leafs.emplace_back(pos.cast<float>(),float(head.r_back_mm));
        ground.emplace_back(Vec3f(float(pos.x()),float(pos.y()),float(builder.ground_level)));
    }
    result.heads=leafs.size();
    if(leafs.empty())return result;
    branchingtree::Properties props;
    props.ground_level(builder.ground_level).max_slope(cfg.bridge_slope)
        .max_branch_length(cfg.max_bridge_length_mm).bed_shape(bed);
    branchingtree::PointCloud cloud({},std::move(ground),std::move(leafs),props);
    GroundBuilder plan(cloud,model,cfg,bed,builder.ctl(),builder.ground_level,ids.size());
    branchingtree::build_tree(cloud,plan);
    if(!plan.complete())return result;
    builder.ctl().cancelfn();
    // All model/bed routes are now checked. Native mutation takes place only
    // here; an unrouteable candidate leaves the previous builder unchanged.
    for(const Rod& rod:plan.rods)builder.add_diffbridge(rod.a,rod.b,rod.ar,rod.br);
    for(const Joint& joint:plan.joints)builder.add_junction(joint.p,joint.r);
    for(const Root& root:plan.roots){
        const double h=root.top.z()-root.base.z();
        const long pillar=root.leaf>=0&&std::abs(builder.head(unsigned(ids[size_t(root.leaf)])).r_back_mm-root.radius)<1.e-6
            ?builder.add_pillar(ids[size_t(root.leaf)],h):builder.add_pillar(root.base,h,root.radius);
        builder.add_pillar_base(pillar,cfg.base_height_mm,root.base_radius);
    }
    result.complete=true;result.branches=plan.rods.size();result.junctions=plan.joints.size();result.pillars=plan.roots.size();result.detours=plan.detours;
    return result;
}
}}
