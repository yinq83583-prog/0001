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
    std::optional<double> scan_only_seconds;
};
struct VariableProcessReport {
    std::vector<VariableProcessRow> layers;
    size_t missing=0,zero_power=0,explicit_rows=0,partial=0,overridden=0;
    bool has_overrides=false;
    double known_scan_only_seconds=0.;
    std::string csv() const
    {
        std::ostringstream out;out.imbue(std::locale::classic());out<<std::fixed<<std::setprecision(6);
        out<<"layer,bottom_mm,top_mm,sample_mm,height_mm,role,profile_status,exposure_seconds,fill_power_percent,fill_speed_mm_s,contour_power_percent,contour_speed_mm_s,scan_only_seconds,planning_only";
        if(has_overrides)out<<",range_first,range_last,geometry_passes";out<<'\n';
        for(const auto& row:layers){
            const auto& l=row.slab;
            out<<row.layer+1<<','<<l.bottom_mm<<','<<l.top_mm<<','<<l.sample_mm<<','<<l.height_mm<<','<<(l.adhesion?"adhesion":"normal")<<','
               <<(row.status==VariableProcessStatus::Missing?"missing":row.status==VariableProcessStatus::Partial?"partial":row.status==VariableProcessStatus::ZeroPower?"zero_power":"explicit_uncalibrated")<<',';
            for(const auto& v:row.references){if(v)out<<*v;out<<',';}
            if(row.scan_only_seconds)out<<*row.scan_only_seconds;
            out<<",1";if(has_overrides){out<<',';if(row.override_first)out<<row.override_first;out<<',';if(row.override_last)out<<row.override_last;out<<','<<row.geometry_passes;}out<<'\n';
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
    VariableProcessReport report;report.has_overrides=!vectors.overrides.empty();report.layers.reserve(stack.sections.size());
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
            row.status=*row.references[1]==0.||*row.references[3]==0.?VariableProcessStatus::ZeroPower:VariableProcessStatus::ExplicitUncalibrated;
            if(row.status==VariableProcessStatus::ZeroPower)++report.zero_power;else ++report.explicit_rows;
        }else{
            ++report.missing;
            if(supplied){row.status=VariableProcessStatus::Partial;++report.partial;}
        }
        if(row.references[2]&&row.references[4]){
            const auto plan=variable_laser_layer(stack,i,vectors);
            const size_t n=plan.contours.size()+plan.hatches.size();if(n>limit-segments)throw SlicingError("Variable process vector analysis exceeds segment budget.");
            segments+=n;
            const double seconds=plan.weighted_contour_length_mm()/ *row.references[4]+plan.weighted_fill_length_mm()/ *row.references[2];
            if(!std::isfinite(seconds)||seconds<0.)throw SlicingError("Invalid variable process path estimate.");
            row.scan_only_seconds=seconds;report.known_scan_only_seconds+=seconds;
        }
        report.layers.push_back(std::move(row));
    }
    if(progress&&!progress(stack.sections.size(),stack.sections.size()))throw SlicingError("Variable process review canceled.");
    return report;
}
}
