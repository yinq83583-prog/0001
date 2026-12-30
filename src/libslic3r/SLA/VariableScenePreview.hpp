#pragma once
// Actual physical variable-Z meshes for bounded interactive analysis display.
// Sampled historical slabs are shown as their true thickness, never stretched
// between omitted layers. Current paths use the existing neutral vector data.
#include "libslic3r/SLA/VariableWorkspaceState.hpp"
#include "libslic3r/Tesselate.hpp"
#include <array>
#include <limits>
#include <optional>

namespace Slic3r::sla {
enum class VariablePreviewRole { Model, Support, Pad, Contour, Fill, CrossFill, ShortFill };
enum class VariablePreviewColor { Component, Thickness, Exposure, FillPower, FillSpeed };
struct VariablePreviewTriangle {
    std::array<Vec3d,3> points;
    VariablePreviewRole role=VariablePreviewRole::Model;
    size_t layer=0;
    bool historical=false;
    std::optional<double> scalar;
};
struct VariablePreviewSegment {
    Vec3d a=Vec3d::Zero(),b=Vec3d::Zero();
    VariablePreviewRole role=VariablePreviewRole::Contour;
    std::optional<double> power_reference,speed_reference;
};
struct VariablePreviewTravel {Vec3d a=Vec3d::Zero(),b=Vec3d::Zero();size_t after_scan=0;};
struct VariablePreviewBounds {
    Vec3d low=Vec3d::Constant(std::numeric_limits<double>::infinity()),
          high=Vec3d::Constant(-std::numeric_limits<double>::infinity());
    bool valid() const {return low.allFinite()&&high.allFinite()&&(high.array()>=low.array()).all();}
    void add(const Vec3d& v){
        if(!v.allFinite())throw SlicingError("Invalid variable SLA preview coordinate.");
        low=low.cwiseMin(v);high=high.cwiseMax(v);
    }
};
struct VariablePreviewScene {
    std::vector<VariablePreviewTriangle> triangles;
    std::vector<VariablePreviewSegment> paths;
    std::vector<VariablePreviewTravel> travel;
    std::vector<size_t> displayed_layers;
    size_t history_total=0,visible_paths=0;
    double z_mm=0.;
};
inline VariablePreviewBounds variable_preview_bounds(const VariableSLAStack& stack)
{
    if(stack.sections.size()!=stack.schedule.layers.size()||stack.sections.empty())
        throw SlicingError("Incomplete variable SLA preview geometry.");
    VariablePreviewBounds bounds;
    for(size_t i=0;i<stack.sections.size();++i)
        for(const auto& p:stack.sections[i].merged)for(const auto& q:p.contour.points){
            const double x=unscaled<double>(q.x()),y=unscaled<double>(q.y());
            bounds.add(Vec3d(x,y,0.));bounds.add(Vec3d(x,y,stack.schedule.total_height_mm));
        }
    if(!bounds.valid())throw SlicingError("Empty variable SLA preview geometry.");
    return bounds;
}
inline std::optional<double> variable_preview_scalar(const VariableSLALayer& l,VariablePreviewColor mode,
    const std::vector<VariableProcessProfile>& profiles,const VariableLayerOverride* override=nullptr)
{
    if(mode==VariablePreviewColor::Component)return {};
    if(mode==VariablePreviewColor::Thickness)return l.height_mm;
    if(override){const auto idx=mode==VariablePreviewColor::Exposure?0:mode==VariablePreviewColor::FillPower?1:2;if(override->values[idx])return override->values[idx];}
    const int height=variable_process_height_um(l.height_mm);
    const auto p=std::find_if(profiles.begin(),profiles.end(),[&](const auto& v){
        return v.adhesion==l.adhesion&&variable_process_height_um(v.height_mm)==height;});
    if(p==profiles.end())return {};
    if(mode==VariablePreviewColor::Exposure)return p->exposure_seconds;
    if(mode==VariablePreviewColor::FillPower)return p->fill_power_percent;
    return p->fill_speed_mm_s;
}
inline VariablePreviewScene variable_preview_scene(const VariableSLAStack& stack,size_t selected,const VariableLaserOptions& vector,
    bool history,size_t history_limit,VariablePreviewColor color,const std::vector<VariableProcessProfile>& profiles,
    size_t triangle_limit=200000)
{
    if(stack.sections.size()!=stack.schedule.layers.size()||selected>=stack.sections.size()||history_limit==0||
       history_limit>100||triangle_limit==0||triangle_limit>300000||profiles.size()>300)
        throw SlicingError("Invalid variable SLA preview selection or display budget.");
    VariablePreviewScene out;out.history_total=history?selected:0;out.z_mm=stack.schedule.layers[selected].top_mm;
    if(history&&selected){
        const size_t count=std::min(selected,history_limit);
        for(size_t i=0;i<count;++i)out.displayed_layers.push_back(i*selected/count);
    }
    out.displayed_layers.push_back(selected);
    for(const auto idx:out.displayed_layers){
        const auto& layer=stack.schedule.layers[idx];const auto& row=stack.sections[idx];
        const auto scalar=variable_preview_scalar(layer,color,profiles,variable_override_at(vector.overrides,idx));
        auto add=[&](const std::array<Vec3d,3>& vertices,VariablePreviewRole type){
            if(out.triangles.size()>=triangle_limit)throw SlicingError("Variable SLA 3D preview exceeds display triangle budget; reduce history.");
            for(const auto& v:vertices)if(!v.allFinite())throw SlicingError("Invalid variable SLA preview facet.");
            out.triangles.push_back({vertices,type,idx,idx!=selected,scalar});
        };
        auto component=[&](const ExPolygons& polygons,VariablePreviewRole type){
            if(polygons.empty())return;
            size_t points=0;
            for(const auto& p:polygons){points+=p.contour.points.size();for(const auto& hole:p.holes)points+=hole.points.size();}
            if(points>(triangle_limit-out.triangles.size())/2)
                throw SlicingError("Variable SLA 3D preview exceeds display triangle budget; reduce history.");
            const auto cap=triangulate_expolygons_3d(polygons,layer.top_mm);
            if(cap.size()%3)throw SlicingError("Invalid variable SLA preview triangulation.");
            for(size_t i=0;i<cap.size();i+=3)add({cap[i],cap[i+1],cap[i+2]},type);
            auto sides=[&](const Polygon& polygon){
                for(size_t i=0;i<polygon.points.size();++i){
                    const auto& a=polygon.points[i];const auto& b=polygon.points[(i+1)%polygon.points.size()];
                    const Vec3d a0(unscaled<double>(a.x()),unscaled<double>(a.y()),layer.bottom_mm),
                                b0(unscaled<double>(b.x()),unscaled<double>(b.y()),layer.bottom_mm),
                                a1(a0.x(),a0.y(),layer.top_mm),b1(b0.x(),b0.y(),layer.top_mm);
                    add({a0,b0,b1},type);add({a0,b1,a1},type);
                }
            };
            for(const auto& p:polygons){sides(p.contour);for(const auto& hole:p.holes)sides(hole);}
        };
        component(row.model,VariablePreviewRole::Model);component(row.support,VariablePreviewRole::Support);component(row.pad,VariablePreviewRole::Pad);
    }
    const auto plan=variable_laser_layer(stack,selected,vector);
    std::array<std::optional<double>,5> base{};
    const auto& selected_slab=stack.schedule.layers[selected];
    const int selected_height=variable_process_height_um(selected_slab.height_mm);
    const auto base_profile=std::find_if(profiles.begin(),profiles.end(),[&](const auto& p){return p.adhesion==selected_slab.adhesion&&variable_process_height_um(p.height_mm)==selected_height;});
    if(base_profile!=profiles.end())base={base_profile->exposure_seconds,base_profile->fill_power_percent,base_profile->fill_speed_mm_s,base_profile->contour_power_percent,base_profile->contour_speed_mm_s};
    if(const auto* r=variable_override_at(vector.overrides,selected))for(size_t i=0;i<base.size();++i)if(r->values[i])base[i]=r->values[i];
    const auto class_refs=vector.short_threshold_mm>0.?resolve_variable_segment_references(base,selected_slab.adhesion,vector.segment_profiles):std::array<std::optional<double>,4>{base[1],base[2],base[1],base[2]};

    const double z=stack.schedule.layers[selected].sample_mm;
    const size_t unique_paths=plan.contours.size()+plan.hatches.size();
    if(unique_paths&&plan.geometry_passes>200000/unique_paths)throw SlicingError("Repeated layer path preview exceeds display budget.");
    out.paths.reserve(unique_paths*plan.geometry_passes);
    for(size_t pass=0;pass<plan.geometry_passes;++pass){
    for(const auto& v:plan.contours)out.paths.push_back({Vec3d(v.start.x(),v.start.y(),z),Vec3d(v.end.x(),v.end.y(),z),VariablePreviewRole::Contour,base[3],base[4]});
    for(size_t i=0;i<plan.hatches.size();++i){
        const auto& v=plan.hatches[i];
        const auto role=plan.is_short_fill(v)?VariablePreviewRole::ShortFill:
            plan.grid&&i>=plan.grid_primary_segments?VariablePreviewRole::CrossFill:VariablePreviewRole::Fill;
        const size_t k=role==VariablePreviewRole::ShortFill?0:2;
        out.paths.push_back({Vec3d(v.start.x(),v.start.y(),z),Vec3d(v.end.x(),v.end.y(),z),role,class_refs[k],class_refs[k+1]});
    }
    }
    for(size_t i=1;i<out.paths.size();++i)if((out.paths[i].a-out.paths[i-1].b).norm()>1.e-9)
        out.travel.push_back({out.paths[i-1].b,out.paths[i].a,i});
    return out;
}
inline size_t variable_preview_visible_paths(size_t count,int permille)
{
    if(permille<0||permille>1000||count>200000)
        throw SlicingError("Invalid variable SLA path playback selection.");
    return count*size_t(permille)/1000;
}
}
