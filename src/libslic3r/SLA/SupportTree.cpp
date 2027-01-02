/**
 * In this file we will implement the automatic SLA support tree generation.
 *
 */

#include "libslic3r/TriangleMesh.hpp"
#include "libslic3r/ExPolygon.hpp"
#include "libslic3r/libslic3r.h"
#include <algorithm>
#include <cstddef>
#include <iterator>
#include <numeric>
#include <libslic3r/SLA/SupportTree.hpp>
#include <libslic3r/SLA/SupportTreeBuilder.hpp>
#include <libslic3r/SLA/SupportTreeBuildsteps.hpp>
#include <libslic3r/SLA/SupportTreeMesher.hpp>

#include <libslic3r/TriangleMeshSlicer.hpp>

#include <libnest2d/optimizers/nlopt/genetic.hpp>
#include <libnest2d/optimizers/nlopt/subplex.hpp>
#include <boost/log/trivial.hpp>
#include <vector>
#include <utility>
#include <map>
#include <set>
#include <tuple>
#include <cmath>
#include "libslic3r/Exception.hpp"
#include "libslic3r/BoundingBox.hpp"
#include "libslic3r/ExtrusionEntity.hpp"
#include "libslic3r/SLA/IndexedMesh.hpp"
#include "libslic3r/SLA/JobController.hpp"

//! macro used to mark string used at localization,
//! return same string
#define L(s) Slic3r::I18N::translate(s)

namespace Slic3r {
namespace sla {

void SupportTree::retrieve_full_mesh(indexed_triangle_set &outmesh) const {
    its_merge(outmesh, retrieve_mesh(MeshType::Support));
    its_merge(outmesh, retrieve_mesh(MeshType::Pad));
}

std::vector<ExPolygons> SupportTree::slice(const std::vector<float> &grid,
                                           float                     cr) const
{
    const indexed_triangle_set &sup_mesh = retrieve_mesh(MeshType::Support);
    const indexed_triangle_set &pad_mesh = retrieve_mesh(MeshType::Pad);

    using Slices = std::vector<ExPolygons>;
    auto slices = reserve_vector<Slices>(2);

    if (!sup_mesh.empty()) {
        slices.emplace_back();
        slices.back() = slice_mesh_ex(sup_mesh, grid, cr, ctl().cancelfn);
    }

    if (!pad_mesh.empty()) {
        slices.emplace_back();

        auto bb = bounding_box(pad_mesh);
        auto maxzit = std::upper_bound(grid.begin(), grid.end(), bb.max.z());
        
        auto cap = grid.end() - maxzit;
        auto padgrid = reserve_vector<float>(size_t(cap > 0 ? cap : 0));
        std::copy(grid.begin(), maxzit, std::back_inserter(padgrid));

        slices.back() = slice_mesh_ex(pad_mesh, padgrid, cr, ctl().cancelfn);
    }

    size_t len = grid.size();
    for (const Slices &slv : slices) { len = std::min(len, slv.size()); }

    // Either the support or the pad or both has to be non empty
    if (slices.empty()) return {};

    Slices &mrg = slices.front();

    for (auto it = std::next(slices.begin()); it != slices.end(); ++it) {
        for (size_t i = 0; i < len; ++i) {
            Slices &slv = *it;
            std::copy(slv[i].begin(), slv[i].end(), std::back_inserter(mrg[i]));
            slv[i] = {}; // clear and delete
        }
    }

    return mrg;
}

SupportTree::UPtr SupportTree::create(const SupportableMesh &sm,
                                      const JobController &  ctl)
{
    auto build=[&](const SupportableMesh& input){
        auto builder=make_unique<SupportTreeBuilder>();builder->m_ctl=ctl;
        if(input.cfg.enabled){
            SupportTreeBuildsteps::execute(*builder,input);
            builder->merge_and_cleanup();
        }else builder->ground_level=input.emesh.ground_level();
        return builder;
    };
    // Object-level terminal shape affects regenerated automatic heads too.
    // First obtain the fully verified original tree including individually
    // saved contact settings, then compare a new complete candidate.
    if(sm.cfg.enabled&&sm.cfg.native_head_shape!=0){
        auto original_cfg=sm.cfg;original_cfg.native_head_shape=0;
        const SupportableMesh original_input(sm.emesh,sm.pts,original_cfg);
        auto original_tree=SupportTree::create(original_input,ctl);
        auto* original=dynamic_cast<SupportTreeBuilder*>(original_tree.get());
        if(!original)return original_tree;
        const auto& oldheads=original->actual_completed_heads();
        const auto old_report=original->head_width_report();
        std::set<long> excluded;
        bool unique=true;
        for(const auto& req:sm.cfg.manual_head_widths){
            const Head* found=nullptr;size_t count=0;
            for(const auto& h:oldheads)if((h.pos-req.contact).norm()<.005){found=&h;++count;}
            if(count!=1||!found||!excluded.insert(found->id).second){unique=false;break;}
        }
        const size_t requested=oldheads.size()-excluded.size();
        const auto* source=sm.emesh.get_triangle_mesh();
        const bool limited=oldheads.size()>500||sm.pts.size()>2000||!source||source->indices.size()>250000;
        auto reject=[&]()->SupportTree::UPtr{original->set_default_head_shape_result(requested,0,excluded.size(),limited,true);return std::move(original_tree);};
        const bool conflict=!sm.cfg.crossbrace_width_overrides.empty()||!sm.cfg.crossbrace_suppressions.empty()||
            !sm.cfg.manual_crossbrace_links.empty()||!sm.cfg.manual_mini_supports.empty();
        if(limited||conflict||!unique||!sm.cfg.head_width_metadata_valid||old_report.blocked||old_report.requested!=old_report.applied||
           sm.cfg.native_head_shape<1||sm.cfg.native_head_shape>4)return reject();
        if(!requested){original->set_default_head_shape_result(0,0,excluded.size(),false,false);return original_tree;}
        std::unique_ptr<SupportTreeBuilder> changed;
        try{changed=build(sm);}catch(const SlicingError&){return reject();}
        if(ctl.cancelfn)ctl.cancelfn();
        const auto& next_heads=changed->actual_completed_heads();
        if(oldheads.size()!=next_heads.size()||changed->retrieve_mesh(MeshType::Support).indices.empty())return reject();
        std::map<long,const Head*> actual;
        for(const auto& h:next_heads)if(!actual.emplace(h.id,&h).second)return reject();
        for(const auto& old:oldheads){
            const auto it=actual.find(old.id);if(it==actual.end())return reject();
            const auto& next=*it->second;const bool individual=excluded.count(old.id)!=0;
            const int shape=individual?old.tip_shape:sm.cfg.native_head_shape;
            if(next.tip_shape!=shape||!next.pos.isApprox(old.pos,1.e-7)||!next.dir.isApprox(old.dir,1.e-6)||
                std::abs(next.r_pin_mm-old.r_pin_mm)>1.e-7||std::abs(next.r_back_mm-old.r_back_mm)>1.e-7||
                std::abs(next.width_mm-old.width_mm)>1.e-6||std::abs(next.penetration_mm-old.penetration_mm)>1.e-7||
                next.connector_lower!=old.connector_lower||next.connector_upper!=old.connector_upper)return reject();
            if(individual)continue;
            const auto proposed=pinhead(next.r_pin_mm,next.r_back_mm,next.width_mm,45,shape);
            const auto round=pinhead(next.r_pin_mm,next.r_back_mm,next.width_mm,45,0);
            if(proposed.vertices.size()!=round.vertices.size()||proposed.vertices.empty()||proposed.indices.empty()||
                std::abs(its_volume(proposed)-its_volume(round))<1.e-8)return reject();
            if(shape>=3){
                if(proposed.vertices.size()<46||!proposed.vertices.back().isApprox(round.vertices.back(),1.e-6))return reject();
                const float z=proposed.vertices.back().z();float radius=0.f;
                for(size_t i=proposed.vertices.size()-46;i+1<proposed.vertices.size();++i){
                    if(std::abs(proposed.vertices[i].z()-z)>1.e-6f)return reject();
                    radius=std::max(radius,proposed.vertices[i].head<2>().norm());
                }
                if(radius<=1.e-7f)return reject();
                for(const auto& other:oldheads)if(other.id!=old.id&&(other.pos-next.pos).norm()<2.*(next.r_pin_mm+other.r_pin_mm))return reject();
            }
        }
        // Verify the real routed straight members did not change. Reject
        // ambiguous physical axes rather than guessing a correspondence.
        const auto& old_members=original->actual_completed_members();const auto& new_members=changed->actual_completed_members();
        if(old_members.size()!=new_members.size())return reject();
        using Row=std::tuple<CrossbraceAxisKey,int,bool,double,double,Vec3d,Vec3d>;
        auto rows=[](const std::vector<SupportMember>& values)->std::optional<std::vector<Row>>{
            std::vector<Row> result;result.reserve(values.size());
            for(const auto& m:values){
                const auto key=crossbrace_axis_key(m.start,m.end);if(!key||!std::isfinite(m.start_radius)||!std::isfinite(m.end_radius))return {};
                result.emplace_back(*key,int(m.kind),m.square,m.start_radius,m.end_radius,m.start,m.end);
            }
            std::sort(result.begin(),result.end(),[](const Row& a,const Row& b){
                return std::tie(std::get<0>(a),std::get<1>(a),std::get<2>(a),std::get<3>(a),std::get<4>(a))<
                       std::tie(std::get<0>(b),std::get<1>(b),std::get<2>(b),std::get<3>(b),std::get<4>(b));});
            return result;
        };
        const auto before=rows(old_members),after=rows(new_members);if(!before||!after)return reject();
        for(size_t i=0;i<before->size();++i){
            const auto& a=(*before)[i];const auto& b=(*after)[i];
            if(std::get<0>(a)!=std::get<0>(b)||std::get<1>(a)!=std::get<1>(b)||std::get<2>(a)!=std::get<2>(b)||
               std::abs(std::get<3>(a)-std::get<3>(b))>1.e-7||std::abs(std::get<4>(a)-std::get<4>(b))>1.e-7||
               !std::get<5>(a).isApprox(std::get<5>(b),1.e-7)||!std::get<6>(a).isApprox(std::get<6>(b),1.e-7))return reject();
        }
        if(ctl.cancelfn)ctl.cancelfn();
        const auto before_review=assess_support_mesh_intersections(sm.emesh,sm.pts,original->retrieve_mesh(MeshType::Support),sm.cfg.head_penetration_mm);
        const auto after_review=assess_support_mesh_intersections(sm.emesh,sm.pts,changed->retrieve_mesh(MeshType::Support),sm.cfg.head_penetration_mm);
        if(!before_review.evaluated||!after_review.evaluated||before_review.limited||after_review.limited||
           after_review.invalid_faces>before_review.invalid_faces||after_review.outside_tip_pairs>before_review.outside_tip_pairs)return reject();
        changed->set_head_width_result(old_report.requested,old_report.applied,old_report.limited,old_report.blocked);
        changed->set_default_head_shape_result(requested,requested,excluded.size(),false,false);
        return changed;
    }
    const size_t requested=sm.cfg.manual_head_widths.size();
    if(!requested||!sm.cfg.enabled)return build(sm);
    auto cfg=sm.cfg;cfg.manual_head_widths.clear();
    const SupportableMesh baseline_input(sm.emesh,sm.pts,cfg);
    auto baseline=build(baseline_input);
    if(ctl.cancelfn)ctl.cancelfn();
    const auto* source=sm.emesh.get_triangle_mesh();
    const bool limited=requested>32||sm.pts.size()>2000||!source||source->indices.size()>250000;
    // Axis-keyed manual rods/bases and miniatures may depend on the
    // existing head route. Preserve them rather than silently invalidating
    // their identities. This native edit is for independent manual contacts.
    const bool conflict=!sm.cfg.crossbrace_width_overrides.empty()||!sm.cfg.crossbrace_suppressions.empty()||
        !sm.cfg.manual_crossbrace_links.empty()||!sm.cfg.manual_mini_supports.empty();
    auto reject=[&](){baseline->set_head_width_result(requested,0,limited,true);return std::move(baseline);};
    if(limited||conflict||!sm.cfg.head_width_metadata_valid||!sm.cfg.head_widths_manual_contacts)return reject();
    const auto& oldheads=baseline->actual_completed_heads();
    std::map<long,HeadWidthRequest> desired;
    for(const auto& r:sm.cfg.manual_head_widths){
        auto diameter_valid=[](double d){return std::isfinite(d)&&(d==0.||(d>=.1&&d<=10.));};
        if(!r.contact.allFinite()||!std::isfinite(r.width)||r.tip_shape<0||r.tip_shape>4||
           !diameter_valid(r.connector_lower)||!diameter_valid(r.connector_upper)||
           !((r.width>=0.&&r.width<=5.)||(r.width==-1.&&(r.tip_shape>0||r.connector_lower>0.||r.connector_upper>0.))))return reject();
        const Head* match=nullptr;size_t count=0;
        for(const auto& h:oldheads)if((h.pos-r.contact).norm()<.005){match=&h;++count;}
        if(count!=1||!desired.emplace(match->id,r).second)return reject();
        if(r.connector_lower>0.||r.connector_upper>0.){
            const auto limit=head_connector_nominal_diameters(match->r_pin_mm,match->r_back_mm,r.width<0.?match->width_mm:r.width,45);
            if(r.connector_lower>1.5*limit[0]+1.e-6||r.connector_upper>1.5*limit[1]+1.e-6)return reject();
        }
    }

    // Validate a complete reroute. The current normal routing remains the
    // exact baseline; a blocked or partially applied request discards the
    // entire modified support tree and retains that original result.
    std::unique_ptr<SupportTreeBuilder> changed;
    try{changed=build(sm);}catch(const SlicingError&){return reject();}
    if(ctl.cancelfn)ctl.cancelfn();
    const auto& newheads=changed->actual_completed_heads();
    if(oldheads.size()!=newheads.size()||changed->retrieve_mesh(MeshType::Support).indices.empty())return reject();
    std::map<long,const Head*> actual;
    for(const auto& h:newheads)if(!actual.emplace(h.id,&h).second)return reject();
    for(const auto& old:oldheads){
        const auto found=actual.find(old.id);
        if(found==actual.end())return reject();
        const auto& next=*found->second;const auto wanted=desired.find(old.id);
        if(wanted!=desired.end()&&(wanted->second.connector_lower>0.||wanted->second.connector_upper>0.)){
            const auto max_d=head_connector_nominal_diameters(next.r_pin_mm,next.r_back_mm,next.width_mm,45);
            if(next.connector_lower>1.5*max_d[0]+1.e-6||next.connector_upper>1.5*max_d[1]+1.e-6)return reject();
            const auto selected=pinhead(next.r_pin_mm,next.r_back_mm,next.width_mm,45,next.tip_shape,next.connector_lower,next.connector_upper);
            const auto old_profile=pinhead(next.r_pin_mm,next.r_back_mm,next.width_mm,45,next.tip_shape);
            if(selected.indices.empty()||selected.vertices.size()!=old_profile.vertices.size()+90)return reject();
            if((next.connector_lower>max_d[0]+1.e-6||next.connector_upper>max_d[1]+1.e-6)&&!changed->verify_head_connector_expansion(sm.emesh,next)){
                BOOST_LOG_TRIVIAL(warning)<<"SLA connector expansion kept the original tree after added-solid review";return reject();
            }
        }
        if(wanted!=desired.end()&&wanted->second.tip_shape>=2){
            // Validate the actual native profile rather than trusting metadata
            // if an unusually short/degenerate cap cannot realize it.
            const auto selected=pinhead(next.r_pin_mm,next.r_back_mm,next.width_mm,45,next.tip_shape);
            const auto round=pinhead(next.r_pin_mm,next.r_back_mm,next.width_mm,45,0);
            if(selected.vertices.size()!=round.vertices.size()||selected.indices.empty()||
               selected.vertices.empty()||std::abs(its_volume(selected)-its_volume(round))<1.e-8)return reject();
            if(next.tip_shape>=3){
                if(selected.vertices.size()<46||!selected.vertices.back().isApprox(round.vertices.back(),1.e-6))return reject();
                const float z=selected.vertices.back().z();float radius=0.f;
                for(size_t i=selected.vertices.size()-46;i+1<selected.vertices.size();++i){
                    if(std::abs(selected.vertices[i].z()-z)>1.e-6f)return reject();
                    radius=std::max(radius,selected.vertices[i].head<2>().norm());
                }
                if(radius<=1.e-7f)return reject();
                // The small flat contact is allowed only in the intended
                // contact neighborhood, never overlapping another manual tip.
                for(const auto& other:oldheads)if(other.id!=old.id&&
                    (other.pos-next.pos).norm()<2.*(next.r_pin_mm+other.r_pin_mm))return reject();
            }
        }
        if(!old.pos.isApprox(next.pos,1e-7)||std::abs(old.r_pin_mm-next.r_pin_mm)>1e-7||
            std::abs(old.r_back_mm-next.r_back_mm)>1e-7||std::abs(old.penetration_mm-next.penetration_mm)>1e-7||
            (wanted==desired.end()?std::abs(old.width_mm-next.width_mm)>1e-6||!old.dir.isApprox(next.dir,1e-6)||next.tip_shape!=old.tip_shape||next.connector_lower!=old.connector_lower||next.connector_upper!=old.connector_upper
                                  :next.tip_shape!=wanted->second.tip_shape||next.connector_lower!=wanted->second.connector_lower||next.connector_upper!=wanted->second.connector_upper||
                                   (wanted->second.width<0.?std::abs(old.width_mm-next.width_mm)>1e-6||!old.dir.isApprox(next.dir,1e-6):
                                       std::abs(wanted->second.width-next.width_mm)>1e-6)))return reject();
    }
    // Compare actual whole-tree model intersection findings as well as
    // the native routed head identities. Reject incomplete review or any
    // increased outside-tip/invalid triangle count; this is screening,
    // not an engineering strength or exact solid clearance proof.
    if(ctl.cancelfn)ctl.cancelfn();
    const auto before_review=assess_support_mesh_intersections(sm.emesh,sm.pts,baseline->retrieve_mesh(MeshType::Support),sm.cfg.head_penetration_mm);
    const auto after_review=assess_support_mesh_intersections(sm.emesh,sm.pts,changed->retrieve_mesh(MeshType::Support),sm.cfg.head_penetration_mm);
    if(!before_review.evaluated||!after_review.evaluated||before_review.limited||after_review.limited||
        after_review.invalid_faces>before_review.invalid_faces||after_review.outside_tip_pairs>before_review.outside_tip_pairs)return reject();
    changed->set_head_width_result(requested,requested,false,false);
    return changed;
}

}} // namespace Slic3r::sla
