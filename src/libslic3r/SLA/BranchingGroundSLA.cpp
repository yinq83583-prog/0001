#include "BranchingGroundSLA.hpp"
#include "SupportTreeBuilder.hpp"
#include "SupportTreeMesher.hpp"
#include "IndexedMesh.hpp"
#include "libslic3r/BranchingTree/PointCloud.hpp"
#include "libslic3r/ClipperUtils.hpp"
#include <algorithm>
#include <array>
#include <boost/log/trivial.hpp>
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
// Exact linear triangle subdivision for intersection review only. The
// native conical robe uses long triangles; an actual intersection confined
// to the intended tip can otherwise be marked outside merely because the
// other vertex of its long triangle is far away. Never expand the contact
// envelope or alter the printable mesh: every original triangle is
// partitioned into coplanar child triangles, which are all reviewed.
// A bounded refinement failure rejects the candidate, never skips a face.
indexed_triangle_set refine_anchor_review_mesh(const indexed_triangle_set& input,double max_edge)
{
    indexed_triangle_set output;
    if(!std::isfinite(max_edge)||max_edge<=0.)return output;
    constexpr size_t face_limit=200000;
    using Tri=std::array<Vec3f,3>;
    const double edge_sq=max_edge*max_edge;
    std::vector<std::pair<Tri,unsigned>> work;
    for(const auto& face:input.indices){
        if(face.minCoeff()<0||size_t(face.maxCoeff())>=input.vertices.size())return {};
        work.emplace_back(Tri{input.vertices[size_t(face[0])],input.vertices[size_t(face[1])],input.vertices[size_t(face[2])]},0u);
        while(!work.empty()){
            const auto item=work.back();work.pop_back();
            const auto& q=item.first;
            if(!q[0].allFinite()||!q[1].allFinite()||!q[2].allFinite())return {};
            const double longest=std::max({double((q[0]-q[1]).squaredNorm()),
                double((q[1]-q[2]).squaredNorm()),double((q[2]-q[0]).squaredNorm())});
            if(longest>edge_sq){
                if(item.second>=8||output.indices.size()+work.size()+4>face_limit)return {};
                const Vec3f ab=(q[0]+q[1])*.5f,bc=(q[1]+q[2])*.5f,ca=(q[2]+q[0])*.5f;
                const unsigned depth=item.second+1;
                work.emplace_back(Tri{q[0],ab,ca},depth);
                work.emplace_back(Tri{ab,q[1],bc},depth);
                work.emplace_back(Tri{ca,bc,q[2]},depth);
                work.emplace_back(Tri{ab,bc,ca},depth);
            }else{
                if(output.indices.size()>=face_limit)return {};
                const int i=int(output.vertices.size());
                output.vertices.insert(output.vertices.end(),q.begin(),q.end());
                output.indices.emplace_back(i,i+1,i+2);
            }
        }
    }
    const size_t planned_faces=output.indices.size();
    its_merge_vertices(output);
    its_remove_degenerate_faces(output);
    if(output.indices.size()!=planned_faces)return {};
    return output;
}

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
    size_t m_route_attempts=0,m_anchor_attempts=0;
    std::array<size_t,11> m_anchor_rejections{};
    std::optional<double> m_model_weight_limit;
public:
    std::vector<Rod> rods;
    std::vector<Joint> joints;
    std::vector<Root> roots;
    size_t detours=0;
    std::vector<Anchor> anchors;
    GroundBuilder(branchingtree::PointCloud& cloud,const IndexedMesh& mesh,
        const SupportTreeConfig& cfg,const ExPolygons& bed,const JobController& ctl,
        double ground,size_t leaf_count,std::optional<double> model_weight_limit)
        :m_cloud(cloud),m_mesh(mesh),m_cfg(cfg),m_bed(bed),m_ctl(ctl),m_ground(ground),
         m_routed(leaf_count,false),m_model_weight_limit(model_weight_limit){}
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
    bool add_bridge(const Node& a,const Node& b) override {
        const unsigned occupied=unsigned(b.left>=0)+unsigned(b.right>=0);
        return occupied<m_cfg.max_bridges_on_pillar&&clear(a,b);
    }
    bool add_merger(const Node& a,const Node& b,const Node& m) override {
        return m_cfg.max_bridges_on_pillar>=2&&clear(a,m)&&clear(b,m);
    }
    bool model_anchor_enabled() const {
        return m_model_weight_limit.has_value()&&!m_cfg.ground_facing_only;
    }
    bool add_mesh_bridge(const Node& from,const Node& to) override {
        const auto reject=[this](size_t reason){++m_anchor_rejections[reason];return false;};
        if(!is_valid()||!model_anchor_enabled()||!std::isfinite(from.weight)||
           from.weight<0.f||double(from.weight)>*m_model_weight_limit)return reject(0);
        m_ctl.cancelfn();
        if(++m_anchor_attempts>256)return reject(1);
        // The hint is not an assumed contact: recover its real face and
        // physical normal, and only accept a sufficiently upward-facing patch.
        int face=-1;Vec3d contact;
        const double sq=m_mesh.squared_distance(to.pos.cast<double>(),face,contact);
        if(face<0||!std::isfinite(sq)||sq>1.e-6||!contact.allFinite())return reject(2);
        Vec3d n=m_mesh.normal_by_face_id(face);
        if(!n.allFinite()||n.norm()<1.e-8)return reject(3);
        n.normalize();
        if(n.z()<.5)return reject(3);
        const double r=radius(from),pin=m_cfg.head_front_radius_mm,penetr=m_cfg.head_penetration_mm,
            width=m_cfg.head_width_mm;
        if(!std::isfinite(r)||r<=0.||r>100.||!std::isfinite(pin)||pin<=0.||pin>r||
           !std::isfinite(width)||width<0.||!std::isfinite(penetr)||penetr<=0.)return reject(4);
        for(const Anchor& old:anchors)
            if((old.pos-contact).norm()<2.*std::max(old.r_back_mm,r))return reject(4);
        Anchor anchor(r,pin,width,penetr,n,contact);
        const Vec3d junction=anchor.junction_point(),begin=from.pos.cast<double>();
        // The actual body-to-junction connector is independently checked;
        // only the small intended anchor tip may touch the model.
        const Vec3d delta=begin-junction;
        if(delta.z()<=1.e-5||std::atan2(delta.head<2>().norm(),delta.z())>m_cfg.bridge_slope+1.e-5)return reject(5);
        Node target(junction.cast<float>(),float(r));
        if(!clear(from,target))return reject(6);
        auto mesh=get_mesh(anchor,45);its_merge_vertices(mesh);its_remove_degenerate_faces(mesh);
        if(mesh.indices.empty()||mesh.vertices.empty())return reject(7);
        const SupportPoints tip{SupportPoint(contact.cast<float>(),float(pin))};
        // Match the real anchor's surfaces without classifying the entire
        // long native robe triangle as if it were the contact intersection.
        const auto review=refine_anchor_review_mesh(mesh,std::clamp(pin*.75,.05,.15));
        if(review.indices.empty()||review.vertices.empty())return reject(7);
        const auto surface=assess_support_mesh_intersections(m_mesh,tip,review,penetr,100000);
        if(!surface.evaluated||surface.limited||surface.invalid_faces||
           surface.reviewed_faces!=surface.support_faces||!surface.near_tip_pairs||surface.outside_tip_pairs){
            if(m_anchor_rejections[8]==0)BOOST_LOG_TRIVIAL(warning)<<"Branch anchor surface review: evaluated="<<surface.evaluated<<" invalid="<<surface.invalid_faces<<" near="<<surface.near_tip_pairs<<" outside="<<surface.outside_tip_pairs<<" reviewed="<<surface.reviewed_faces<<" faces="<<surface.support_faces<<" limited="<<surface.limited;
            return reject(8);
        }
        const auto solid=assess_support_containment(m_mesh,tip,review,penetr,100000);
        const auto clean=[](const SupportContainmentDirection& v) {
            return v.evaluated&&!v.limited&&!v.invalid&&!v.ambiguous&&!v.outside_tip&&v.reviewed==v.vertices;
        };
        if(solid.reverse_unavailable||!clean(solid.support_in_model)||!clean(solid.model_in_support)){
            if(m_anchor_rejections[9]==0)BOOST_LOG_TRIVIAL(warning)<<"Branch anchor containment review: support near="<<solid.support_in_model.near_tip<<" outside="<<solid.support_in_model.outside_tip<<" ambiguous="<<solid.support_in_model.ambiguous<<" invalid="<<solid.support_in_model.invalid<<" reverse outside="<<solid.model_in_support.outside_tip<<" ambiguous="<<solid.model_in_support.ambiguous<<" invalid="<<solid.model_in_support.invalid<<" unavailable="<<solid.reverse_unavailable;
            return reject(9);
        }
        if(!add_subtree(from))return reject(10);
        rods.push_back({begin,junction,r,r});
        anchors.push_back(anchor);
        return true;
    }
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
    bool add_subtree(const Node& from) {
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
        return true;
    }
    bool add_ground_bridge(const Node& from,const Node&) override {
        m_ctl.cancelfn();
        const auto route=ground_route(from);
        if(!route||!add_subtree(from))return false;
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
        if(add_ground_bridge(from,floor))return;
        if(model_anchor_enabled()&&is_valid()){
            const auto hit=m_mesh.query_ray_hit(from.pos.cast<double>(),Vec3d(0.,0.,-1.));
            if(hit.is_hit()&&!hit.is_inside()&&hit.position().allFinite()){
                Node candidate(hit.position().cast<float>());
                if(add_mesh_bridge(from,candidate))return;
            }
        }
        m_failed=true;
    }
    bool complete() const {
        const bool ok=is_valid()&&(!roots.empty()||!anchors.empty())&&std::all_of(m_routed.begin(),m_routed.end(),[](bool b){return b;});
        if(!ok&&model_anchor_enabled()){
            BOOST_LOG_TRIVIAL(warning)<<"Branch anchor plan failed attempts="<<m_anchor_attempts<<" weight="<<m_anchor_rejections[0]<<" budget="<<m_anchor_rejections[1]<<" face="<<m_anchor_rejections[2]<<" normal="<<m_anchor_rejections[3]<<" dimensions="<<m_anchor_rejections[4]<<" angle="<<m_anchor_rejections[5]<<" rod="<<m_anchor_rejections[6]<<" empty="<<m_anchor_rejections[7]<<" surface="<<m_anchor_rejections[8]<<" containment="<<m_anchor_rejections[9]<<" topology="<<m_anchor_rejections[10];
        }
        return ok;
    }
};
}

static GroundBranchingResult build_branching_impl(SupportTreeBuilder& builder,
    const IndexedMesh& model,const SupportTreeConfig& cfg,const ExPolygons& bed,
    std::optional<double> model_weight_limit,bool sample_model_surface)
{
    GroundBranchingResult result;
    // Require a pre-routing builder. Never replace locally modified geometry
    // or turn a partial/failed routing plan into detached printable heads.
    if((model_weight_limit&&(!std::isfinite(*model_weight_limit)||*model_weight_limit<0.))||
       bed.empty()||!std::isfinite(cfg.object_elevation_mm)||cfg.object_elevation_mm<0.||
       !std::isfinite(cfg.bridge_slope)||cfg.bridge_slope<=0.||cfg.bridge_slope>=PI/2.||
       !std::isfinite(cfg.max_bridge_length_mm)||cfg.max_bridge_length_mm<=0.||cfg.max_bridge_length_mm>100000.||
       !std::isfinite(cfg.pillar_base_safety_distance_mm)||cfg.pillar_base_safety_distance_mm<0.||cfg.max_bridges_on_pillar>50||
       !std::isfinite(builder.ground_level)||!std::isfinite(cfg.pillar_widening_factor)||
       cfg.pillar_widening_factor<0.||cfg.pillar_widening_factor>1.||
       !std::isfinite(cfg.base_radius_mm)||cfg.base_radius_mm<=0.||cfg.base_radius_mm>100.||
       !std::isfinite(cfg.base_height_mm)||cfg.base_height_mm<=0.||cfg.base_height_mm>100.||
       !builder.pillars().empty()||!builder.bridges().empty()||
       !builder.crossbridges().empty()||!builder.diffbridges().empty())return result;
    const auto* mesh=model.get_triangle_mesh();
    if(!mesh||mesh->indices.empty())return result;
    // In embedded-pad/zero-elevation mode, use the native physical pad
    // offset ground plane, not a guessed Z=0 or the raw model minimum.
    // Each pedestal remains subject to the actual full-gap BVH checks.
    if(cfg.object_elevation_mm<EPSILON&&
       std::abs(builder.ground_level-model.ground_level())>1.e-6)return result;
    std::vector<Node> leafs,ground;
    std::vector<long> ids;
    std::set<long> unique_ids;
    for(const Head& head:builder.heads()){
        if(!head.is_valid())continue;
        // A malformed pre-routed head must not produce a detached support.
        // Normal native placement may tilt the pinhead, but its direction
        // is unit length and its contact must be on the real model surface.
        if(!head.pos.allFinite()||!head.dir.allFinite()||std::abs(head.dir.norm()-1.)>1.e-5||
           !std::isfinite(head.r_pin_mm)||head.r_pin_mm<=0.||!std::isfinite(head.width_mm)||head.width_mm<0.||
           !std::isfinite(head.penetration_mm)||head.penetration_mm<0.||!unique_ids.insert(head.id).second)return result;
        const double contact_distance_sq=model.squared_distance(head.pos);
        if(!std::isfinite(contact_distance_sq)||contact_distance_sq>.0004)return result;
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
    // Direct-ray mode is also a real bounded fallback strategy: keep the
    // native ground/leaf topology, and allow actual model anchors only
    // when the ground route cannot be made. Mixed surface sampling remains
    // the default and is not required to merge every pair of contacts.
    auto mesh_points=sample_model_surface&&model_weight_limit&&!cfg.ground_facing_only?
        branchingtree::sample_mesh(*mesh,props.sampling_radius()):std::vector<Node>{};
    branchingtree::PointCloud cloud(std::move(mesh_points),std::move(ground),std::move(leafs),props);
    GroundBuilder plan(cloud,model,cfg,bed,builder.ctl(),builder.ground_level,ids.size(),model_weight_limit);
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
    for(const Anchor& anchor:plan.anchors)builder.add_anchor(anchor);
    result.complete=true;result.branches=plan.rods.size();result.junctions=plan.joints.size();result.pillars=plan.roots.size();result.detours=plan.detours;result.anchors=plan.anchors.size();
    return result;
}
GroundBranchingResult build_ground_branching_supports(SupportTreeBuilder& builder,
    const IndexedMesh& model,const SupportTreeConfig& cfg,const ExPolygons& bed)
{
    return build_branching_impl(builder,model,cfg,bed,{},false);
}
GroundBranchingResult build_branching_supports(SupportTreeBuilder& builder,
    const IndexedMesh& model,const SupportTreeConfig& cfg,const ExPolygons& bed,double max_weight_on_model,bool sample_model_surface)
{
    return build_branching_impl(builder,model,cfg,bed,max_weight_on_model,sample_model_surface);
}
}}
