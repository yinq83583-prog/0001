#pragma once
// User-entered per-height process metadata, offline only. No defaults for
// power, exposure or speed; no device control or calibrated material claim.
#include "libslic3r/SLA/VariableLaserVector.hpp"
#include <map>

namespace Slic3r::sla {
struct VariableProcessProfile {
    bool adhesion=false;
    double height_mm=0.,exposure_seconds=0.,fill_power_percent=0.,fill_speed_mm_s=0.,
           contour_power_percent=0.,contour_speed_mm_s=0.;
};
enum class VariableProcessStatus { Missing, ZeroPower, ExplicitUncalibrated, Partial };
struct VariableProcessRow {
    size_t layer=0;
    VariableSLALayer slab{};
    VariableProcessStatus status=VariableProcessStatus::Missing;
    std::optional<VariableProcessProfile> profile;
    std::array<std::optional<double>,5> references{};
    size_t override_first=0,override_last=0,geometry_passes=1;
    bool reference_complete=false;
    std::array<std::optional<double>,4> segment_references{};
    size_t short_segments=0,regular_segments=0;
    double weighted_short_mm=0.,weighted_regular_mm=0.;
    std::optional<double> short_scan_seconds,regular_scan_seconds,contour_scan_seconds;
    std::optional<double> scan_only_seconds;
    VariableTravelTiming travel;
};
struct VariableProcessReport {
    std::vector<VariableProcessRow> layers;
    size_t missing=0,zero_power=0,explicit_rows=0,partial=0,overridden=0;
    bool has_overrides=false,has_segment_profiles=false,has_travel_reference=false;
    size_t travel_gaps=0,travel_runs=0,missing_travel_phases=0;
    double weighted_travel_mm=0.,known_travel_seconds=0.;
    size_t short_segments=0,regular_segments=0;
    double known_short_scan_seconds=0.,known_regular_scan_seconds=0.,weighted_short_mm=0.,weighted_regular_mm=0.;
    double known_scan_only_seconds=0.;
    std::string csv() const
    {
        std::ostringstream out;out.imbue(std::locale::classic());out<<std::fixed<<std::setprecision(6);
        out<<"layer,bottom_mm,top_mm,sample_mm,height_mm,role,profile_status,exposure_seconds,fill_power_percent,fill_speed_mm_s,contour_power_percent,contour_speed_mm_s,scan_only_seconds,planning_only";
        if(has_overrides)out<<",range_first,range_last,geometry_passes";
        if(has_segment_profiles)out<<",short_segments,regular_segments,weighted_short_mm,weighted_regular_mm,short_power,short_speed,regular_power,regular_speed,short_scan_s,regular_scan_s,contour_scan_s";
        if(has_travel_reference)out<<",neutral_gaps,neutral_runs,weighted_travel_mm,travel_s,jump_s,start_delay_s,stop_delay_s,missing_travel_phases,known_travel_s,configured_travel_sum_s";out<<'\n';
        for(const auto& row:layers){
            const auto& l=row.slab;
            out<<row.layer+1<<','<<l.bottom_mm<<','<<l.top_mm<<','<<l.sample_mm<<','<<l.height_mm<<','<<(l.adhesion?"adhesion":"normal")<<','
               <<(row.status==VariableProcessStatus::Missing?"missing":row.status==VariableProcessStatus::Partial?"partial":row.status==VariableProcessStatus::ZeroPower?"zero_power":"explicit_uncalibrated")<<',';
            for(const auto& v:row.references){if(v)out<<*v;out<<',';}
            if(row.scan_only_seconds)out<<*row.scan_only_seconds;
            out<<",1";if(has_overrides){out<<',';if(row.override_first)out<<row.override_first;out<<',';if(row.override_last)out<<row.override_last;out<<','<<row.geometry_passes;}
            if(has_segment_profiles){out<<','<<row.short_segments<<','<<row.regular_segments<<','<<row.weighted_short_mm<<','<<row.weighted_regular_mm;
                for(const auto& v:row.segment_references){out<<',';if(v)out<<*v;}
                for(const auto& v:{row.short_scan_seconds,row.regular_scan_seconds,row.contour_scan_seconds}){out<<',';if(v)out<<*v;}}
            if(has_travel_reference){out<<','<<row.travel.gaps<<','<<row.travel.runs<<','<<row.travel.weighted_gap_mm;
                for(const auto& v:row.travel.phases){out<<',';if(v)out<<*v;}
                out<<','<<row.travel.missing<<','<<row.travel.known_seconds<<',';if(row.travel.configured_sum)out<<*row.travel.configured_sum;}
            out<<'\n';
        }return out.str();
    }
};
inline int variable_process_height_um(double height)
{
    if(!std::isfinite(height)||height<.000999999||height>.150001)
        throw SlicingError("Invalid variable process profile thickness.");
    const auto um=int(std::lround(height*1000.));
    if(std::abs(height*1000.-um)>1e-5)throw SlicingError("Variable process profile must match an actual micron-grid layer thickness.");
    return um;
}
inline void validate_variable_process(const VariableProcessProfile& p)
{
    variable_process_height_um(p.height_mm);
    const auto range=[](double x,double min,double max){return std::isfinite(x)&&x>=min&&x<=max;};
    if(!range(p.exposure_seconds,0.,600.)||!range(p.fill_power_percent,0.,100.)||
       !range(p.contour_power_percent,0.,100.)||!range(p.fill_speed_mm_s,.001,10000.)||
       !range(p.contour_speed_mm_s,.001,10000.))
        throw SlicingError("Invalid explicitly supplied variable process metadata.");
}
inline std::vector<VariableProcessProfile> parse_variable_process_profiles(const std::string& text)
{
    std::vector<VariableProcessProfile> profiles;
    if(text.size()>65536)throw SlicingError("Variable process metadata text exceeds input limit.");
    std::istringstream lines(text);lines.imbue(std::locale::classic());std::string line;
    while(std::getline(lines,line)){
        if(line.find_first_not_of(" \t\r")==std::string::npos)continue;
        std::replace(line.begin(),line.end(),',',' ');std::istringstream input(line);input.imbue(std::locale::classic());
        std::string role,extra;VariableProcessProfile p;
        if(!(input>>role>>p.height_mm>>p.exposure_seconds>>p.fill_power_percent>>p.fill_speed_mm_s>>p.contour_power_percent>>p.contour_speed_mm_s)
           ||(input>>extra)||profiles.size()>=300||(role!="A"&&role!="N"))
            throw SlicingError("Invalid variable process row; use A or N and six explicitly supplied numeric fields.");
        p.adhesion=role=="A";validate_variable_process(p);
        if(std::any_of(profiles.begin(),profiles.end(),[&](const auto& current){return current.adhesion==p.adhesion&&variable_process_height_um(current.height_mm)==variable_process_height_um(p.height_mm);}))
            throw SlicingError("Duplicate variable process role and thickness.");
        profiles.push_back(p);
    }
    return profiles;
}
inline VariableProcessReport inspect_variable_process(const VariableSLAStack& stack,const VariableLaserOptions& vectors,
    const std::vector<VariableProcessProfile>& profiles,const std::function<bool(size_t,size_t)>& progress={})
{
    if(stack.sections.empty()||stack.sections.size()!=stack.schedule.layers.size()||stack.sections.size()>12000||profiles.size()>300)
        throw SlicingError("Incomplete or oversized variable process geometry.");
    using Key=std::pair<bool,int>;std::map<Key,VariableProcessProfile> map;
    for(const auto& p:profiles){validate_variable_process(p);
        if(!map.emplace(Key{p.adhesion,variable_process_height_um(p.height_mm)},p).second)
            throw SlicingError("Duplicate variable process role and thickness.");}
    validate_variable_overrides(vectors.overrides,stack.sections.size());
    validate_variable_segment_profiles(vectors.segment_profiles);
    VariableProcessReport report;report.has_overrides=!vectors.overrides.empty();report.has_segment_profiles=!vectors.segment_profiles.empty()&&vectors.short_threshold_mm>0.;report.has_travel_reference=bool(vectors.travel_reference);report.layers.reserve(stack.sections.size());
    size_t segments=0;constexpr size_t limit=2000000;
    for(size_t i=0;i<stack.sections.size();++i){
        if(progress&&!progress(i,stack.sections.size()))throw SlicingError("Variable process review canceled.");
        const auto& l=stack.schedule.layers[i];VariableProcessRow row;row.layer=i;row.slab=l;
        const auto p=map.find(Key{l.adhesion,variable_process_height_um(l.height_mm)});
        if(p!=map.end()){
            const auto& b=p->second;row.references={b.exposure_seconds,b.fill_power_percent,b.fill_speed_mm_s,b.contour_power_percent,b.contour_speed_mm_s};
        }
        row.geometry_passes=i==0?vectors.first_layer_passes:1;
        if(const auto* r=variable_override_at(vectors.overrides,i)){
            row.override_first=r->first;row.override_last=r->last;++report.overridden;
            if(r->passes)row.geometry_passes=*r->passes;
            for(size_t k=0;k<row.references.size();++k)if(r->values[k])row.references[k]=r->values[k];
        }
        const size_t supplied=std::count_if(row.references.begin(),row.references.end(),[](const auto& v){return bool(v);});
        if(supplied==row.references.size()){
            row.profile=VariableProcessProfile{l.adhesion,l.height_mm,*row.references[0],*row.references[1],*row.references[2],*row.references[3],*row.references[4]};
        }
        std::optional<SLALaserVectorPlan> owned_plan;
        auto get_plan=[&]()->const SLALaserVectorPlan&{
            if(!owned_plan){auto plan=variable_laser_layer(stack,i,vectors);
                const size_t n=plan.contours.size()+plan.hatches.size();
                if(n>limit-segments)throw SlicingError("Variable process vector analysis exceeds segment budget.");segments+=n;
                owned_plan.emplace(std::move(plan));}
            return *owned_plan;
        };
        bool any=supplied>0,zero=false;
        if(report.has_segment_profiles){
            const auto& plan=get_plan();
            row.segment_references=resolve_variable_segment_references(row.references,l.adhesion,vectors.segment_profiles);
            any=any||std::any_of(row.segment_references.begin(),row.segment_references.end(),[](const auto& v){return bool(v);});
            row.short_segments=plan.short_fill_segments;row.regular_segments=plan.hatches.size()-plan.short_fill_segments;
            row.weighted_short_mm=plan.weighted_short_fill_length_mm();
            row.weighted_regular_mm=std::max(0.,plan.weighted_fill_length_mm()-row.weighted_short_mm);
            auto phase=[](double length,const std::optional<double>& speed)->std::optional<double>{
                if(length<=0.)return 0.;if(!speed)return {};const double time=length/ *speed;
                if(!std::isfinite(time)||time<0.)throw SlicingError("Invalid segment-class time estimate.");return time;
            };
            row.short_scan_seconds=phase(row.weighted_short_mm,row.segment_references[1]);
            row.regular_scan_seconds=phase(row.weighted_regular_mm,row.segment_references[3]);
            row.contour_scan_seconds=phase(plan.weighted_contour_length_mm(),row.references[4]);
            if(any&&row.short_scan_seconds&&row.regular_scan_seconds&&row.contour_scan_seconds)
                row.scan_only_seconds=*row.short_scan_seconds+*row.regular_scan_seconds+*row.contour_scan_seconds;
            const bool short_ref=!row.short_segments||(row.segment_references[0]&&row.segment_references[1]);
            const bool regular_ref=!row.regular_segments||(row.segment_references[2]&&row.segment_references[3]);
            const bool contour_ref=plan.contours.empty()||(row.references[3]&&row.references[4]);
            row.reference_complete=bool(row.references[0])&&short_ref&&regular_ref&&contour_ref;
            zero=(row.short_segments&&row.segment_references[0]&&*row.segment_references[0]==0.)||
                 (row.regular_segments&&row.segment_references[2]&&*row.segment_references[2]==0.)||
                 (!plan.contours.empty()&&row.references[3]&&*row.references[3]==0.);
            report.short_segments+=row.short_segments;report.regular_segments+=row.regular_segments;
            report.weighted_short_mm+=row.weighted_short_mm;report.weighted_regular_mm+=row.weighted_regular_mm;
            if(row.short_scan_seconds)report.known_short_scan_seconds+=*row.short_scan_seconds;
            if(row.regular_scan_seconds)report.known_regular_scan_seconds+=*row.regular_scan_seconds;
        }else{
            row.reference_complete=bool(row.profile);
            zero=row.profile&&(row.profile->fill_power_percent==0.||row.profile->contour_power_percent==0.);
            if(row.references[2]&&row.references[4]){
                const auto& plan=get_plan();
                const double seconds=plan.weighted_contour_length_mm()/ *row.references[4]+plan.weighted_fill_length_mm()/ *row.references[2];
                if(!std::isfinite(seconds)||seconds<0.)throw SlicingError("Invalid variable process path estimate.");row.scan_only_seconds=seconds;
            }
        }
        if(row.reference_complete){row.status=zero?VariableProcessStatus::ZeroPower:VariableProcessStatus::ExplicitUncalibrated;if(zero)++report.zero_power;else ++report.explicit_rows;}
        else{++report.missing;if(any){row.status=VariableProcessStatus::Partial;++report.partial;}}
        if(row.scan_only_seconds)report.known_scan_only_seconds+=*row.scan_only_seconds;
        if(report.has_travel_reference){row.travel=variable_neutral_travel_timing(get_plan(),vectors.travel_reference);
            report.travel_gaps+=row.travel.gaps;report.travel_runs+=row.travel.runs;report.weighted_travel_mm+=row.travel.weighted_gap_mm;
            report.known_travel_seconds+=row.travel.known_seconds;report.missing_travel_phases+=row.travel.missing;}
        report.layers.push_back(std::move(row));
    }
    if(progress&&!progress(stack.sections.size(),stack.sections.size()))throw SlicingError("Variable process review canceled.");
    return report;
}
}
