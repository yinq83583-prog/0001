#pragma once
// Explicit user-supplied auxiliary-time assumptions and neutral geometry
// planning. No hardware actions, device commands or calibrated settings.
#include "libslic3r/SLA/VariableProcessProfile.hpp"
#include "libslic3r/SLA/VariableMechanismSchedule.hpp"
#include <nlohmann/json.hpp>
#include <array>

namespace Slic3r::sla {
struct VariableAuxiliaryProfile {
    bool adhesion=false;
    std::optional<double> up_distance_mm,up_speed_mm_s,down_distance_mm,down_speed_mm_s;
    std::optional<double> wait_seconds,level_seconds,recoat_seconds,pump_seconds;
    std::optional<size_t> pump_every;
};
inline void validate_variable_auxiliary(const VariableAuxiliaryProfile& p)
{
    auto valid=[](const std::optional<double>& v,double low,double high){
        return !v||(std::isfinite(*v)&&*v>=low&&*v<=high);
    };
    if(!valid(p.up_distance_mm,0.,10000.)||!valid(p.down_distance_mm,0.,10000.)||
       !valid(p.up_speed_mm_s,.001,100000.)||!valid(p.down_speed_mm_s,.001,100000.)||
       !valid(p.wait_seconds,0.,86400.)||!valid(p.level_seconds,0.,86400.)||
       !valid(p.recoat_seconds,0.,86400.)||!valid(p.pump_seconds,0.,86400.)||
       (p.pump_every&&(*p.pump_every==0||*p.pump_every>12000)))
        throw SlicingError("Invalid explicitly supplied auxiliary timing assumption.");
}
inline std::vector<VariableAuxiliaryProfile> parse_variable_auxiliary_profiles(const std::string& text)
{
    if(text.size()>8192)throw SlicingError("Auxiliary timing text exceeds limit.");
    std::vector<VariableAuxiliaryProfile> rows;std::istringstream lines(text);lines.imbue(std::locale::classic());std::string line;
    auto number=[](const std::string& token)->std::optional<double>{
        if(token=="-")return {};
        std::istringstream stream(token);stream.imbue(std::locale::classic());double value=0.;std::string extra;
        if(!(stream>>value)||(stream>>extra)||!std::isfinite(value))throw SlicingError("Invalid auxiliary timing numeric value.");
        return value;
    };
    while(std::getline(lines,line)){
        if(line.find_first_not_of(" \t\r")==std::string::npos)continue;
        std::replace(line.begin(),line.end(),',',' ');std::istringstream input(line);input.imbue(std::locale::classic());
        std::string role,extra;std::array<std::string,9> tokens;
        if(!(input>>role)||(role!="A"&&role!="N"))throw SlicingError("Auxiliary timing role must be A or N.");
        for(auto& t:tokens)if(!(input>>t))throw SlicingError("Auxiliary timing row requires nine values or hyphens.");
        if(input>>extra)throw SlicingError("Unexpected auxiliary timing field.");
        VariableAuxiliaryProfile p;p.adhesion=role=="A";
        p.up_distance_mm=number(tokens[0]);p.up_speed_mm_s=number(tokens[1]);p.down_distance_mm=number(tokens[2]);p.down_speed_mm_s=number(tokens[3]);
        p.wait_seconds=number(tokens[4]);p.level_seconds=number(tokens[5]);p.recoat_seconds=number(tokens[6]);p.pump_seconds=number(tokens[7]);
        if(const auto interval=number(tokens[8])){
            if(*interval<1.||*interval>12000.||std::floor(*interval)!=*interval)throw SlicingError("Auxiliary pump interval must be a positive integer.");
            p.pump_every=size_t(*interval);
        }
        validate_variable_auxiliary(p);
        if(std::any_of(rows.begin(),rows.end(),[&](const auto& r){return r.adhesion==p.adhesion;}))throw SlicingError("Duplicate auxiliary timing role.");
        rows.push_back(p);
    }return rows;
}

struct VariableOfflineRow {
    std::array<std::optional<double>,6> auxiliary_seconds{};
    double known_auxiliary_seconds=0.;
    size_t missing_auxiliary=0;
    std::optional<double> configured_phase_sum_seconds;
    std::vector<VariableMechanismEvent> mechanisms;
    double known_mechanism_seconds=0.;size_t scheduled_mechanism_events=0,missing_mechanism_events=0,temperature_references=0;
};
struct VariableOfflineReport {
    VariableProcessReport process;
    std::vector<VariableOfflineRow> rows;
    size_t complete_input_layers=0,missing_input_layers=0,missing_auxiliary_phases=0;
    double known_auxiliary_seconds=0.,known_phase_seconds=0.,known_mechanism_seconds=0.;
    size_t scheduled_mechanism_events=0,missing_mechanism_events=0,temperature_references=0;
};
inline std::optional<double> variable_offline_travel(const std::optional<double>& distance,const std::optional<double>& speed)
{
    if(!distance)return {};
    if(*distance==0.)return 0.; // explicitly disabled, not inferred
    if(!speed)return {};
    return *distance / *speed;
}
inline VariableOfflineRow variable_offline_row(const VariableProcessRow& process,const VariableAuxiliaryProfile* p,const std::vector<VariableMechanismRule>& mechanisms={})
{
    VariableOfflineRow row;
    if(p){
        row.auxiliary_seconds[0]=variable_offline_travel(p->up_distance_mm,p->up_speed_mm_s);
        row.auxiliary_seconds[1]=variable_offline_travel(p->down_distance_mm,p->down_speed_mm_s);
        row.auxiliary_seconds[2]=p->wait_seconds;row.auxiliary_seconds[3]=p->level_seconds;
        row.auxiliary_seconds[4]=p->recoat_seconds;
        // Explicit zero disables the phase. Otherwise the supplied interval
        // counts from physical layer one, not a firmware-specific threshold.
        if(p->pump_seconds){
            if(*p->pump_seconds==0.)row.auxiliary_seconds[5]=0.;
            else if(p->pump_every)row.auxiliary_seconds[5]=process.layer%*p->pump_every==0?*p->pump_seconds:0.;
        }
    }
    row.mechanisms=variable_mechanism_events(process.layer,mechanisms);
    std::array<const VariableMechanismEvent*,6> replaced{};
    for(const auto& event:row.mechanisms){
        if(!event.timed){if(event.scheduled&&event.reference)++row.temperature_references;continue;}
        if(event.scheduled)++row.scheduled_mechanism_events;
        if(!event.configured_seconds)++row.missing_mechanism_events;
        row.known_mechanism_seconds+=event.known_seconds;
        if(event.legacy_slot>=0){
            const size_t slot=size_t(event.legacy_slot);if(slot>=replaced.size()||replaced[slot])throw SlicingError("Ambiguous mechanism replacement.");
            replaced[slot]=&event;row.auxiliary_seconds[slot]=event.configured_seconds;
        }else{
            row.known_auxiliary_seconds+=event.known_seconds;if(!event.configured_seconds)++row.missing_auxiliary;
        }
    }
    for(size_t i=0;i<row.auxiliary_seconds.size();++i){
        const auto& v=row.auxiliary_seconds[i];
        // Replaced base phase is counted exactly once, retaining known partial
        // subphases even when the complete scheduled duration is unknown.
        if(replaced[i]){row.known_auxiliary_seconds+=replaced[i]->known_seconds;if(!v)++row.missing_auxiliary;continue;}
        if(v){if(!std::isfinite(*v)||*v<0.)throw SlicingError("Invalid auxiliary timing estimate.");row.known_auxiliary_seconds+=*v;}
        else ++row.missing_auxiliary;
    }
    if(row.missing_auxiliary==0&&process.reference_complete&&process.scan_only_seconds&&(!process.travel.enabled||process.travel.configured_sum))row.configured_phase_sum_seconds=row.known_auxiliary_seconds+*process.scan_only_seconds+(process.travel.configured_sum?*process.travel.configured_sum:0.);
    return row;
}
inline VariableOfflineReport inspect_variable_offline_plan(const VariableSLAStack& stack,const VariableLaserOptions& vectors,
    const std::vector<VariableProcessProfile>& profiles,const std::vector<VariableAuxiliaryProfile>& aux,
    const std::function<bool(size_t,size_t)>& progress={},const std::vector<VariableMechanismRule>& mechanisms={})
{
    if(aux.size()>2)throw SlicingError("Too many auxiliary timing roles.");
    validate_variable_mechanisms(mechanisms,stack.sections.size());
    const VariableAuxiliaryProfile* roles[2]{nullptr,nullptr};
    for(const auto& p:aux){validate_variable_auxiliary(p);auto& role=roles[p.adhesion?1:0];if(role)throw SlicingError("Duplicate auxiliary timing role.");role=&p;}
    VariableOfflineReport report;
    report.process=inspect_variable_process(stack,vectors,profiles,progress);
    report.rows.reserve(report.process.layers.size());
    for(const auto& layer:report.process.layers){
        auto row=variable_offline_row(layer,roles[layer.slab.adhesion?1:0],mechanisms);
        report.known_mechanism_seconds+=row.known_mechanism_seconds;report.scheduled_mechanism_events+=row.scheduled_mechanism_events;report.missing_mechanism_events+=row.missing_mechanism_events;report.temperature_references+=row.temperature_references;
        report.known_auxiliary_seconds+=row.known_auxiliary_seconds;report.missing_auxiliary_phases+=row.missing_auxiliary;
        if(row.configured_phase_sum_seconds)++report.complete_input_layers;else ++report.missing_input_layers;
        report.rows.emplace_back(std::move(row));
    }
    report.known_phase_seconds=report.process.known_scan_only_seconds+report.known_auxiliary_seconds+report.process.known_travel_seconds;
    return report;
}

inline std::string export_variable_offline_json(const VariableSLAStack& stack,const VariableLaserOptions& vectors,
    const std::vector<VariableProcessProfile>& profiles,const std::vector<VariableAuxiliaryProfile>& aux,
    const std::function<bool(size_t,size_t)>& progress={},const std::vector<VariableMechanismRule>& mechanisms={})
{
    const size_t count=stack.sections.size();
    if(count==0||count>12000)throw SlicingError("Incomplete variable offline plan geometry.");
    auto review_progress=[&](size_t i,size_t){return !progress||progress(i,2*count);};
    const auto report=inspect_variable_offline_plan(stack,vectors,profiles,aux,review_progress,mechanisms);
    auto optional=[](const std::optional<double>& v){return v?nlohmann::json(*v):nlohmann::json(nullptr);};
    nlohmann::json timing=nlohmann::json::array();
    for(const auto& p:aux)timing.push_back({{"role",p.adhesion?"adhesion":"normal"},
        {"up_distance_mm",optional(p.up_distance_mm)},{"up_speed_mm_s",optional(p.up_speed_mm_s)},
        {"down_distance_mm",optional(p.down_distance_mm)},{"down_speed_mm_s",optional(p.down_speed_mm_s)},
        {"wait_s",optional(p.wait_seconds)},{"level_s",optional(p.level_seconds)},{"recoat_s",optional(p.recoat_seconds)},
        {"pump_s",optional(p.pump_seconds)},{"pump_every",p.pump_every?nlohmann::json(*p.pump_every):nlohmann::json(nullptr)}});
    nlohmann::json override_rows=nlohmann::json::array();
    for(const auto& r:vectors.overrides){nlohmann::json refs=nlohmann::json::array();for(const auto& v:r.values)refs.push_back(optional(v));override_rows.push_back({{"first",r.first},{"last",r.last},{"passes",r.passes?nlohmann::json(*r.passes):nlohmann::json(nullptr)},{"reference_fields",refs}});}
    nlohmann::json segment_rows=nlohmann::json::array();
    for(const auto& r:vectors.segment_profiles){nlohmann::json v=nlohmann::json::array();for(const auto& item:r.values)v.push_back(optional(item));segment_rows.push_back({{"role",r.adhesion?"adhesion":"normal"},{"short_power_speed_regular_power_speed",v}});}
    nlohmann::json travel_reference=nullptr;
    if(vectors.travel_reference){const auto& r=*vectors.travel_reference;travel_reference={{"speed_mm_s",optional(r.speed_mm_s)},{"jump_s_per_gap",optional(r.jump_seconds)},{"start_s_per_run",optional(r.start_seconds)},{"stop_s_per_run",optional(r.stop_seconds)}};}
    nlohmann::json mechanism_rows=nlohmann::json::array();
    for(const auto& r:mechanisms)mechanism_rows.push_back({{"kind",r.kind},{"first",r.first},{"last",r.last},{"interval",r.interval},
        {"wait_s",optional(r.wait_seconds)},{"distance_mm",optional(r.distance_mm)},{"speed_mm_s",optional(r.speed_mm_s)},{"reference",optional(r.reference)}});
    const nlohmann::json root={
        {"schema","entropy.variable_sla.offline_plan.v1"},{"planningOnly",true},{"notPrinterJob",true},
        {"note","Explicit input assumptions and actual neutral geometry only. Not calibrated; incomplete phases remain null. No device commands; no real acceleration, sensor delays or actual print duration."},
        {"geometry",{{"total_height_mm",stack.schedule.total_height_mm},{"model_volume_mm3",stack.model_volume_mm3},
            {"support_volume_mm3",stack.support_volume_mm3},{"pad_volume_mm3",stack.pad_volume_mm3},{"merged_volume_mm3",stack.merged_volume_mm3},
            {"peak_area_mm2",stack.peak_area_mm2}}},
        {"vector_settings",{{"spacing_mm",vectors.spacing_mm},{"angle_degrees",vectors.angle_degrees},{"concentric",vectors.concentric},
            {"grid",vectors.grid},{"alternate",vectors.alternate},{"density_percent",vectors.density_percent},{"contour_passes",vectors.contour_passes},
            {"contour_gap_mm",vectors.contour_gap_mm},{"short_threshold_mm",vectors.short_threshold_mm},{"first_layer_passes",vectors.first_layer_passes}}},
        {"auxiliary_assumptions",timing},{"physical_layer_overrides",override_rows},{"segment_class_references",segment_rows},{"segment_class_enabled",report.process.has_segment_profiles},{"travel_reference",travel_reference},{"mechanism_rules",mechanism_rows},
        {"summary",{{"layers",count},{"explicit_process_layers",report.process.explicit_rows+report.process.zero_power},{"zero_power_layers",report.process.zero_power},
            {"missing_process_layers",report.process.missing},{"partial_process_layers",report.process.partial},{"overridden_layers",report.process.overridden},{"complete_input_layers",report.complete_input_layers},{"missing_input_layers",report.missing_input_layers},
            {"missing_auxiliary_phases",report.missing_auxiliary_phases},{"known_scan_only_s",report.process.known_scan_only_seconds},
            {"short_segments",report.process.short_segments},{"regular_segments",report.process.regular_segments},{"weighted_short_mm",report.process.weighted_short_mm},{"weighted_regular_mm",report.process.weighted_regular_mm},{"known_short_scan_s",report.process.known_short_scan_seconds},{"known_regular_scan_s",report.process.known_regular_scan_seconds},{"travel_reference_enabled",report.process.has_travel_reference},{"neutral_gaps",report.process.has_travel_reference?nlohmann::json(report.process.travel_gaps):nlohmann::json(nullptr)},{"neutral_runs",report.process.has_travel_reference?nlohmann::json(report.process.travel_runs):nlohmann::json(nullptr)},{"weighted_travel_mm",report.process.has_travel_reference?nlohmann::json(report.process.weighted_travel_mm):nlohmann::json(nullptr)},{"missing_travel_phases",report.process.has_travel_reference?nlohmann::json(report.process.missing_travel_phases):nlohmann::json(nullptr)},{"known_travel_s",report.process.has_travel_reference?nlohmann::json(report.process.known_travel_seconds):nlohmann::json(nullptr)},{"scheduled_mechanism_events",report.scheduled_mechanism_events},{"missing_mechanism_events",report.missing_mechanism_events},{"temperature_references",report.temperature_references},{"known_mechanism_s_subset_of_aux",report.known_mechanism_seconds},{"known_auxiliary_s",report.known_auxiliary_seconds},{"known_configured_phase_sum_s",report.known_phase_seconds}}}
    };
    std::string output=root.dump();output.pop_back();output+=",\"layers\":[";
    constexpr size_t byte_limit=150ULL*1024*1024,segment_limit=2000000;size_t segments=0;
    for(size_t i=0;i<count;++i){
        if(progress&&!progress(count+i,2*count))throw SlicingError("Variable offline plan export canceled.");
        const auto& process=report.process.layers[i];const auto& auxrow=report.rows[i];const auto& layer=process.slab;const auto& section=stack.sections[i];
        const auto plan=variable_laser_layer(stack,i,vectors);const size_t work=plan.contours.size()+plan.hatches.size();
        if(work>segment_limit-segments)throw SlicingError("Variable offline JSON exceeds vector segment budget.");segments+=work;
        nlohmann::json metadata=nullptr;
        if(std::any_of(process.references.begin(),process.references.end(),[](const auto& v){return bool(v);})){
            metadata={{"exposure_s",optional(process.references[0])},{"fill_power_percent",optional(process.references[1])},
                {"fill_speed_mm_s",optional(process.references[2])},{"contour_power_percent",optional(process.references[3])},{"contour_speed_mm_s",optional(process.references[4])}};
        }
        nlohmann::json contour=nlohmann::json::array(),fill=nlohmann::json::array(),fill_classes=nlohmann::json::array();
        auto segment=[](const SLALaserVectorSegment& v){return nlohmann::json::array({v.start.x(),v.start.y(),v.end.x(),v.end.y()});};
        for(const auto& v:plan.contours)contour.push_back(segment(v));
        for(const auto& v:plan.hatches){fill.push_back(segment(v));if(report.process.has_segment_profiles)fill_classes.push_back(plan.is_short_fill(v)?"short":"regular");}
        const auto gaps=variable_neutral_travel(plan);
        auto gap_json=[](const VariableNeutralGap& g){return nlohmann::json{{"after_scan",g.after},{"xy",{g.from.x(),g.from.y(),g.to.x(),g.to.y()}},{"length_mm",g.length_mm}};};
        nlohmann::json within=nlohmann::json::array();for(const auto& g:gaps.within_pass)within.push_back(gap_json(g));
        const auto& travel=process.travel;
        nlohmann::json mechanism_events=nlohmann::json::array();
        for(const auto& e:auxrow.mechanisms)mechanism_events.push_back({{"kind",e.kind},{"first",e.first},{"last",e.last},{"interval",e.interval},
            {"scheduled",e.scheduled},{"is_timing_phase",e.timed},{"legacy_slot_replaced",e.legacy_slot>=0?nlohmann::json(e.legacy_slot):nlohmann::json(nullptr)},
            {"reference",optional(e.reference)},{"wait_s",optional(e.wait_seconds)},{"distance_mm",optional(e.distance_mm)},{"speed_mm_s",optional(e.speed_mm_s)},
            {"movement_s",optional(e.movement_seconds)},{"configured_s",optional(e.configured_seconds)},{"known_s",e.known_seconds}});
        const nlohmann::json row={
            {"layer",i+1},{"bottom_mm",layer.bottom_mm},{"top_mm",layer.top_mm},{"sample_z_mm",layer.sample_mm},{"height_mm",layer.height_mm},
            {"role",layer.adhesion?"adhesion":"normal"},{"manual_zone",layer.manual},
            {"area_mm2",{{"model",section.model_area_mm2},{"support",section.support_area_mm2},{"pad",section.pad_area_mm2},{"merged",section.merged_area_mm2}}},
            {"profile_status",process.status==VariableProcessStatus::Missing?"missing":process.status==VariableProcessStatus::Partial?"partial":process.status==VariableProcessStatus::ZeroPower?"zero_power":"explicit_uncalibrated"},
            {"process_reference",metadata},{"segment_reference",!report.process.has_segment_profiles?nlohmann::json(nullptr):nlohmann::json{
                {"short",{{"power_percent",optional(process.segment_references[0])},{"speed_mm_s",optional(process.segment_references[1])},{"segments",process.short_segments},{"weighted_mm",process.weighted_short_mm},{"scan_s",optional(process.short_scan_seconds)}}},
                {"regular",{{"power_percent",optional(process.segment_references[2])},{"speed_mm_s",optional(process.segment_references[3])},{"segments",process.regular_segments},{"weighted_mm",process.weighted_regular_mm},{"scan_s",optional(process.regular_scan_seconds)}}},
                {"contour_scan_s",optional(process.contour_scan_seconds)}}},{"range_first",process.override_first?nlohmann::json(process.override_first):nlohmann::json(nullptr)},{"range_last",process.override_last?nlohmann::json(process.override_last):nlohmann::json(nullptr)},{"scan_only_s",optional(process.scan_only_seconds)},
            {"auxiliary_s",{{"up",optional(auxrow.auxiliary_seconds[0])},{"down",optional(auxrow.auxiliary_seconds[1])},{"wait",optional(auxrow.auxiliary_seconds[2])},
                 {"liquid_level",optional(auxrow.auxiliary_seconds[3])},{"recoat",optional(auxrow.auxiliary_seconds[4])},{"pump",optional(auxrow.auxiliary_seconds[5])}}},
            {"non_printing_moves",{{"note","Endpoint gaps inside one layer; no home, machine or cross-layer motion. Repeated within-pass gaps and between-pass gap count by physical passes."},
                {"within_pass",within},{"between_passes",gaps.repeat_gap?gap_json(*gaps.repeat_gap):nlohmann::json(nullptr)},
                {"weighted_gap_count",gaps.gaps},{"assumed_contiguous_runs",gaps.runs},{"weighted_gap_mm",gaps.weighted_gap_mm},
                {"timing",travel.enabled?nlohmann::json{{"movement_s",optional(travel.phases[0])},{"jump_delay_s",optional(travel.phases[1])},{"start_delay_s",optional(travel.phases[2])},{"stop_delay_s",optional(travel.phases[3])},{"missing_phases",travel.missing},{"known_s",travel.known_seconds},{"configured_sum_s",optional(travel.configured_sum)}}:nlohmann::json(nullptr)}}},
            {"mechanism_events",mechanism_events},{"known_mechanism_s_subset_of_aux",auxrow.known_mechanism_seconds},{"missing_mechanism_events",auxrow.missing_mechanism_events},{"missing_auxiliary_phases",auxrow.missing_auxiliary},{"known_auxiliary_s",auxrow.known_auxiliary_seconds},{"configured_phase_sum_s",optional(auxrow.configured_phase_sum_seconds)},
            {"neutral_vectors",{{"xy_unit","mm"},{"contour_segments",contour},{"fill_segments",fill},{"fill_classes",fill_classes},{"geometry_passes",plan.geometry_passes},
               {"weighted_contour_length_mm",plan.weighted_contour_length_mm()},{"weighted_fill_length_mm",plan.weighted_fill_length_mm()},
               {"grid_primary_segments",plan.grid_primary_segments},{"effective_spacing_mm",plan.spacing_mm},{"angle_degrees",plan.angle_degrees}}}
        };
        const auto bytes=row.dump();
        if(output.size()>byte_limit-3||bytes.size()>byte_limit-output.size()-3)throw SlicingError("Variable offline JSON exceeds output budget.");
        if(i)output+=',';output+=bytes;
    }
    if(progress&&!progress(2*count,2*count))throw SlicingError("Variable offline plan export canceled.");
    output+="]}";return output;
}
}
