#pragma once
// Neutral endpoint connections between already ordered geometric scan segments.
// No initial/home/end motion, cross-layer motion, hardware instructions or
// claims about controller timing. On/off delay is an explicit per-run assumption.
#include "libslic3r/SLAPrint.hpp"
#include "libslic3r/SLA/VariableLayerPlan.hpp"
#include <array>
#include <optional>
namespace Slic3r::sla {
struct VariableTravelReference {
    std::optional<double> speed_mm_s,jump_seconds,start_seconds,stop_seconds;
};
inline void validate_variable_travel_reference(const VariableTravelReference& r)
{
    const auto valid=[](const std::optional<double>& v,double low,double high){return !v||(std::isfinite(*v)&&*v>=low&&*v<=high);};
    if(!valid(r.speed_mm_s,.001,100000.)||!valid(r.jump_seconds,0.,86400.)||
       !valid(r.start_seconds,0.,86400.)||!valid(r.stop_seconds,0.,86400.))
        throw SlicingError("Invalid explicit neutral travel or delay reference.");
}
inline std::optional<VariableTravelReference> parse_variable_travel_reference(const std::string& text)
{
    if(text.find_first_not_of(" \t\r\n")==std::string::npos)return {};
    if(text.size()>4096)throw SlicingError("Travel reference exceeds text limit.");
    std::string row=text;std::replace(row.begin(),row.end(),',',' ');std::istringstream in(row);in.imbue(std::locale::classic());
    VariableTravelReference r;std::array<std::optional<double>*,4> fields{&r.speed_mm_s,&r.jump_seconds,&r.start_seconds,&r.stop_seconds};
    std::string token,extra;
    for(auto f:fields){
        if(!(in>>token))throw SlicingError("Travel reference requires speed, jump, start and stop values or hyphens.");
        if(token=="-")continue;
        std::istringstream n(token);n.imbue(std::locale::classic());double v;if(!(n>>v)||(n>>extra))throw SlicingError("Invalid travel reference number.");*f=v;
    }
    if(in>>extra)throw SlicingError("Unexpected travel reference field.");
    validate_variable_travel_reference(r);return r;
}
struct VariableNeutralGap {Vec2d from=Vec2d::Zero(),to=Vec2d::Zero();size_t after=0;double length_mm=0.;};
struct VariableTravelGeometry {
    size_t unique_scan_segments=0,passes=1,gaps=0,runs=0;
    double weighted_gap_mm=0.;
    std::vector<VariableNeutralGap> within_pass;
    std::optional<VariableNeutralGap> repeat_gap;
};
inline VariableTravelGeometry variable_neutral_travel(const SLALaserVectorPlan& plan,bool retain_geometry=true)
{
    VariableTravelGeometry out;out.unique_scan_segments=plan.contours.size()+plan.hatches.size();out.passes=plan.geometry_passes;
    if(!out.passes||out.passes>100||out.unique_scan_segments>2000000)throw SlicingError("Neutral travel analysis exceeds planning budget.");
    if(!out.unique_scan_segments)return out;
    auto seg=[&](size_t i)->const SLALaserVectorSegment&{return i<plan.contours.size()?plan.contours[i]:plan.hatches[i-plan.contours.size()];};
    auto gap=[](const Vec2d& a,const Vec2d& b,size_t after)->std::optional<VariableNeutralGap>{
        if(!a.allFinite()||!b.allFinite())throw SlicingError("Invalid neutral travel coordinate.");
        const double length=(b-a).norm();if(!std::isfinite(length))throw SlicingError("Invalid neutral travel length.");
        if(length<=1.e-9)return {};return VariableNeutralGap{a,b,after,length};
    };
    size_t count=0;double length=0.;
    for(size_t i=1;i<out.unique_scan_segments;++i)if(auto g=gap(seg(i-1).end,seg(i).start,i)){
        ++count;length+=g->length_mm;if(retain_geometry)out.within_pass.push_back(*g);
    }
    out.gaps=count*out.passes;out.runs=(count+1)*out.passes;out.weighted_gap_mm=length*double(out.passes);
    if(out.passes>1){if(auto g=gap(seg(out.unique_scan_segments-1).end,seg(0).start,out.unique_scan_segments)){
        out.gaps+=out.passes-1;out.weighted_gap_mm+=g->length_mm*double(out.passes-1);if(retain_geometry)out.repeat_gap=*g;
    }}
    if(!std::isfinite(out.weighted_gap_mm))throw SlicingError("Invalid weighted neutral travel length.");
    return out;
}
struct VariableTravelTiming {
    bool enabled=false;
    size_t gaps=0,runs=0,missing=0;
    double weighted_gap_mm=0.,known_seconds=0.;
    std::array<std::optional<double>,4> phases{};
    std::optional<double> configured_sum;
};
inline VariableTravelTiming variable_neutral_travel_timing(const SLALaserVectorPlan& plan,const std::optional<VariableTravelReference>& ref)
{
    const auto g=variable_neutral_travel(plan,false);VariableTravelTiming timing;
    timing.enabled=bool(ref);timing.weighted_gap_mm=g.weighted_gap_mm;timing.gaps=g.gaps;timing.runs=g.runs;
    if(!ref)return timing;
    validate_variable_travel_reference(*ref);
    auto multiply=[](size_t n,const std::optional<double>& v)->std::optional<double>{if(!n)return 0.;if(!v)return {};return double(n)* *v;};
    if(g.weighted_gap_mm==0.)timing.phases[0]=0.;
    else if(ref->speed_mm_s)timing.phases[0]=g.weighted_gap_mm/ *ref->speed_mm_s;
    timing.phases[1]=multiply(g.gaps,ref->jump_seconds);
    timing.phases[2]=multiply(g.runs,ref->start_seconds);timing.phases[3]=multiply(g.runs,ref->stop_seconds);
    for(const auto& t:timing.phases){if(t){if(!std::isfinite(*t)||*t<0.)throw SlicingError("Invalid neutral travel time.");timing.known_seconds+=*t;}else ++timing.missing;}
    if(!timing.missing)timing.configured_sum=timing.known_seconds;
    return timing;
}
}
