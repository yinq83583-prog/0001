#pragma once
// Actual neutral planning statistics. Recorded CSV bytes/lines refer only to
// uncompressed per-layer neutral vector CSV payloads, not a device job/ZIP size.
#include "libslic3r/SLA/VariableOfflinePlan.hpp"
namespace Slic3r::sla {
struct VariableWorkLayer {
    size_t layer=0,contours=0,short_fill=0,regular_fill=0,passes=1,scan_visits=0,travel_gaps=0,runs=0;
    size_t csv_lines=0,csv_bytes=0,missing_auxiliary=0,missing_travel=0,missing_mechanisms=0;
    double z_mm=0.,height_mm=0.,merged_area_mm2=0.,weighted_contour_mm=0.,weighted_short_mm=0.,weighted_regular_mm=0.,weighted_travel_mm=0.;
    bool input_complete=false,travel_assumed=false,process_complete=false;
    std::optional<double> scan_seconds,configured_phase_seconds;
    double known_auxiliary_seconds=0.,known_travel_seconds=0.,known_mechanism_seconds=0.,known_phase_seconds=0.;
};
struct VariableWorkStatistics {
    std::vector<VariableWorkLayer> layers;
    size_t contours=0,short_fill=0,regular_fill=0,scan_visits=0,travel_gaps=0,runs=0,csv_lines=0,csv_bytes=0,complete_layers=0,incomplete_layers=0;
    size_t missing_auxiliary=0,missing_travel=0,missing_mechanisms=0,peak_area_layer=0,peak_known_time_layer=0;
    bool travel_assumed=false;
    double model_volume_mm3=0.,support_volume_mm3=0.,pad_volume_mm3=0.,merged_volume_mm3=0.,total_height_mm=0.,
        peak_area_mm2=0.,peak_known_time_seconds=0.,weighted_contour_mm=0.,weighted_short_mm=0.,weighted_regular_mm=0.,weighted_travel_mm=0.,
        known_scan_seconds=0.,known_auxiliary_seconds=0.,known_travel_seconds=0.,known_mechanism_seconds=0.,known_phase_seconds=0.;
    std::string csv()const{
        std::ostringstream out;out.imbue(std::locale::classic());out<<std::fixed<<std::setprecision(6)
            <<"layer,sample_z_mm,height_mm,merged_area_mm2,unique_contours,unique_short_fill,unique_regular_fill,passes,weighted_scan_visits,neutral_travel_gaps,neutral_runs,weighted_contour_mm,weighted_short_fill_mm,weighted_regular_fill_mm,weighted_travel_mm,neutral_vector_csv_lines,neutral_vector_csv_bytes,reference_complete,auxiliary_missing,travel_assumed,travel_missing,mechanism_missing,scan_only_s,known_aux_s,known_travel_s,known_mechanism_s_subset_of_aux,known_phase_s,configured_phase_sum_s,planning_only\n";
        for(const auto& r:layers){
            out<<r.layer<<','<<r.z_mm<<','<<r.height_mm<<','<<r.merged_area_mm2<<','<<r.contours<<','<<r.short_fill<<','<<r.regular_fill<<','<<r.passes<<','<<r.scan_visits
               <<','<<r.travel_gaps<<','<<r.runs<<','<<r.weighted_contour_mm<<','<<r.weighted_short_mm<<','<<r.weighted_regular_mm<<','<<r.weighted_travel_mm<<','<<r.csv_lines<<','<<r.csv_bytes
               <<','<<int(r.process_complete)<<','<<r.missing_auxiliary<<','<<int(r.travel_assumed)<<','<<r.missing_travel<<','<<r.missing_mechanisms<<',';
            if(r.scan_seconds)out<<*r.scan_seconds;
            out<<','<<r.known_auxiliary_seconds<<',';
            if(r.travel_assumed)out<<r.known_travel_seconds;
            out<<','<<r.known_mechanism_seconds<<','<<r.known_phase_seconds<<',';
            if(r.configured_phase_seconds)out<<*r.configured_phase_seconds;
            out<<",1\n";
        }return out.str();
    }
};
inline VariableWorkStatistics inspect_variable_work_statistics(const VariableSLAStack& stack,const VariableLaserOptions& vectors,
    const std::vector<VariableProcessProfile>& profiles,const std::vector<VariableAuxiliaryProfile>& auxiliary,
    const std::vector<VariableMechanismRule>& mechanisms={},const std::function<bool(size_t,size_t)>& progress={})
{
    const size_t count=stack.sections.size();if(count==0||count>12000)throw SlicingError("Incomplete variable work statistics geometry.");
    const auto reference=inspect_variable_offline_plan(stack,vectors,profiles,auxiliary,[&](size_t i,size_t){return !progress||progress(i,2*count);},mechanisms);
    VariableWorkStatistics result;result.layers.reserve(count);result.travel_assumed=bool(vectors.travel_reference);
    result.total_height_mm=stack.schedule.total_height_mm;result.model_volume_mm3=stack.model_volume_mm3;result.support_volume_mm3=stack.support_volume_mm3;
    result.pad_volume_mm3=stack.pad_volume_mm3;result.merged_volume_mm3=stack.merged_volume_mm3;
    size_t unique_total=0;constexpr size_t max_segments=2000000,max_csv_bytes=500ULL*1024*1024;
    for(size_t i=0;i<count;++i){
        if(progress&&!progress(count+i,2*count))throw SlicingError("Variable work statistics canceled.");
        const auto& r=reference.process.layers[i];const auto& phase=reference.rows[i];const auto plan=variable_laser_layer(stack,i,vectors);
        const size_t n=plan.contours.size()+plan.hatches.size();
        if(n>max_segments-unique_total)throw SlicingError("Variable work statistics exceeds segment limit.");unique_total+=n;
        const auto travel=variable_neutral_travel(plan,false);
        const auto raw=plan.csv();if(raw.size()>max_csv_bytes-result.csv_bytes)throw SlicingError("Neutral vector CSV statistics exceeds byte limit.");
        VariableWorkLayer v;v.layer=i+1;v.z_mm=r.slab.sample_mm;v.height_mm=r.slab.height_mm;v.merged_area_mm2=stack.sections[i].merged_area_mm2;
        v.contours=plan.contours.size();v.short_fill=plan.short_fill_segments;v.regular_fill=plan.hatches.size()-plan.short_fill_segments;
        v.passes=plan.geometry_passes;v.scan_visits=n*v.passes;v.travel_gaps=travel.gaps;v.runs=travel.runs;
        v.weighted_contour_mm=plan.weighted_contour_length_mm();v.weighted_short_mm=plan.weighted_short_fill_length_mm();
        v.weighted_regular_mm=std::max(0.,plan.weighted_fill_length_mm()-v.weighted_short_mm);v.weighted_travel_mm=travel.weighted_gap_mm;
        v.csv_bytes=raw.size();v.csv_lines=size_t(std::count(raw.begin(),raw.end(),'\n'))+(!raw.empty()&&raw.back()!='\n'?1:0);
        v.process_complete=r.reference_complete;v.travel_assumed=r.travel.enabled;v.missing_auxiliary=phase.missing_auxiliary;v.missing_travel=r.travel.missing;
        v.missing_mechanisms=phase.missing_mechanism_events;v.scan_seconds=r.scan_only_seconds;v.known_auxiliary_seconds=phase.known_auxiliary_seconds;
        v.known_travel_seconds=r.travel.known_seconds;v.known_mechanism_seconds=phase.known_mechanism_seconds;
        v.configured_phase_seconds=phase.configured_phase_sum_seconds;v.input_complete=bool(v.configured_phase_seconds);
        v.known_phase_seconds=(v.scan_seconds?*v.scan_seconds:0.)+v.known_auxiliary_seconds+v.known_travel_seconds;
        result.contours+=v.contours;result.short_fill+=v.short_fill;result.regular_fill+=v.regular_fill;result.scan_visits+=v.scan_visits;
        result.travel_gaps+=v.travel_gaps;result.runs+=v.runs;result.csv_lines+=v.csv_lines;result.csv_bytes+=v.csv_bytes;
        result.weighted_contour_mm+=v.weighted_contour_mm;result.weighted_short_mm+=v.weighted_short_mm;result.weighted_regular_mm+=v.weighted_regular_mm;result.weighted_travel_mm+=v.weighted_travel_mm;
        result.missing_auxiliary+=v.missing_auxiliary;result.missing_travel+=v.missing_travel;result.missing_mechanisms+=v.missing_mechanisms;
        if(v.input_complete)++result.complete_layers;else ++result.incomplete_layers;
        if(v.scan_seconds)result.known_scan_seconds+=*v.scan_seconds;
        result.known_auxiliary_seconds+=v.known_auxiliary_seconds;result.known_travel_seconds+=v.known_travel_seconds;
        result.known_mechanism_seconds+=v.known_mechanism_seconds;result.known_phase_seconds+=v.known_phase_seconds;
        if(i==0||v.merged_area_mm2>result.peak_area_mm2){result.peak_area_mm2=v.merged_area_mm2;result.peak_area_layer=v.layer;}
        if(i==0||v.known_phase_seconds>result.peak_known_time_seconds){result.peak_known_time_seconds=v.known_phase_seconds;result.peak_known_time_layer=v.layer;}
        result.layers.push_back(v);
    }
    if(progress&&!progress(2*count,2*count))throw SlicingError("Variable work statistics canceled.");
    return result;
}
}
