#pragma once
// Versioned, plate-local, inert analysis metadata. Never fed into LCD/FDM
// printer configuration, machine commands or calibrated process defaults.
#include "libslic3r/SLA/VariableOfflinePlan.hpp"
#include <nlohmann/json.hpp>
#include <limits>

namespace Slic3r::sla {
struct VariableWorkspaceState {
    VariableSLAOptions layers;
    VariableLaserOptions vectors;
    std::string profiles; // exact user-entered, validated offline reference rows
    std::string mechanism_reference; // explicit auxiliary physical layer scheduling
    std::string travel_reference; // explicit neutral travel and delay assumptions
    std::string segment_profiles; // explicit short and regular scan class references
    std::string overrides; // explicit physical layer ranges
    std::string auxiliary; // explicit auxiliary timing assumptions, never device commands
};
inline constexpr size_t variable_workspace_max_bytes=131072;
inline void validate_variable_workspace(const VariableWorkspaceState& s)
{
    const auto& l=s.layers;const auto& v=s.vectors;
    const int lo=variable_sla_height_um(l.min_mm),hi=variable_sla_height_um(l.max_mm),
              base=variable_sla_height_um(l.base_mm),first=variable_sla_height_um(l.first_mm);
    const auto range=[](double x,double a,double b){return std::isfinite(x)&&x>=a&&x<=b;};
    if(lo>hi||base<lo||base>hi||first<lo||first>hi||!range(l.quality,0.,1.)||
       l.adhesion_layers>100||l.smoothing_radius>16||l.zones.size()>100)
        throw SlicingError("Invalid variable SLA workspace layer options.");
    std::vector<std::pair<int64_t,int64_t>> bounds;
    for(const auto& z:l.zones){
        const auto b=variable_sla_z_um(z.bottom_mm),t=variable_sla_z_um(z.top_mm);
        const int h=variable_sla_height_um(z.height_mm);
        if(b>=t||h<lo||h>hi||b<first+int64_t(l.adhesion_layers>0?l.adhesion_layers-1:0)*base)
            throw SlicingError("Invalid variable SLA workspace manual zone.");
        bounds.emplace_back(b,t);
    }
    std::sort(bounds.begin(),bounds.end());
    for(size_t i=1;i<bounds.size();++i)if(bounds[i].first<bounds[i-1].second)
        throw SlicingError("Overlapping variable SLA workspace zones.");
    if(!range(v.spacing_mm,.005,5.)||!range(v.angle_degrees,0.,179.999999999)||
       !range(v.contour_gap_mm,.01,3.)||!range(v.density_percent,5.,100.)||!range(v.short_threshold_mm,0.,100.)||
       v.contour_passes>10||v.first_layer_passes<1||v.first_layer_passes>10||
       (v.concentric&&(v.grid||v.alternate))||(v.grid&&v.alternate))
        throw SlicingError("Invalid variable SLA workspace vector options.");
    parse_variable_process_profiles(s.profiles);parse_variable_auxiliary_profiles(s.auxiliary);parse_variable_overrides(s.overrides);
    parse_variable_segment_profiles(s.segment_profiles);parse_variable_travel_reference(s.travel_reference);parse_variable_mechanisms(s.mechanism_reference);
}
inline std::string encode_variable_workspace(const VariableWorkspaceState& s)
{
    validate_variable_workspace(s);
    const auto& l=s.layers;const auto& v=s.vectors;
    nlohmann::json zones=nlohmann::json::array();
    for(const auto& z:l.zones)zones.push_back({z.bottom_mm,z.top_mm,z.height_mm});
    const nlohmann::json j={
        {"version",6},
        {"layers",{ {"min",l.min_mm},{"max",l.max_mm},{"base",l.base_mm},{"first",l.first_mm},
                    {"quality",l.quality},{"adhesion",l.adhesion_layers},{"smooth",l.smoothing_radius},
                    {"keep",l.keep_minimum},{"zones",zones}}},
        {"vectors",{{"spacing",v.spacing_mm},{"angle",v.angle_degrees},{"contour_gap",v.contour_gap_mm},
                    {"density",v.density_percent},{"short",v.short_threshold_mm},{"contour_passes",v.contour_passes},
                    {"first_passes",v.first_layer_passes},{"alternate",v.alternate},{"concentric",v.concentric},{"grid",v.grid}}},
        {"profiles",s.profiles},{"auxiliary",s.auxiliary},{"overrides",s.overrides},{"segment_profiles",s.segment_profiles},{"travel_reference",s.travel_reference},{"mechanism_reference",s.mechanism_reference}
    };
    const auto out=j.dump();
    if(out.size()>variable_workspace_max_bytes)throw SlicingError("Variable SLA workspace metadata exceeds size limit.");
    return out;
}
inline VariableWorkspaceState decode_variable_workspace(const std::string& text)
{
    if(text.empty())return {};
    if(text.size()>variable_workspace_max_bytes)throw SlicingError("Variable SLA workspace metadata exceeds size limit.");
    try{
        const auto j=nlohmann::json::parse(text);
        if(!j.is_object()||!j.at("version").is_number_integer())throw SlicingError("Unsupported variable SLA workspace metadata version.");
        const int version=j.at("version").get<int>();
        if((version<1||version>6)||j.size()!=(version==1?4:version==2?5:version==3?6:version==4?7:version==5?8:9))throw SlicingError("Unsupported variable SLA workspace metadata version.");
        const auto& a=j.at("layers");const auto& b=j.at("vectors");
        if(!a.is_object()||a.size()!=9||!b.is_object()||b.size()!=10)
            throw SlicingError("Invalid variable SLA workspace metadata fields.");
        auto number=[](const nlohmann::json& j){if(!j.is_number())throw SlicingError("Invalid variable SLA workspace number.");return j.get<double>();};
        auto count=[](const nlohmann::json& j){
            if(!j.is_number_integer())throw SlicingError("Invalid variable SLA workspace integer.");
            const double d=j.get<double>();if(!std::isfinite(d)||d<0.||d>10000.)throw SlicingError("Invalid variable SLA workspace integer.");
            return size_t(d);
        };
        auto boolean=[](const nlohmann::json& j){if(!j.is_boolean())throw SlicingError("Invalid variable SLA workspace flag.");return j.get<bool>();};
        VariableWorkspaceState s;auto& l=s.layers;auto& v=s.vectors;
        l.min_mm=number(a.at("min"));l.max_mm=number(a.at("max"));l.base_mm=number(a.at("base"));l.first_mm=number(a.at("first"));
        l.quality=number(a.at("quality"));l.adhesion_layers=count(a.at("adhesion"));l.smoothing_radius=count(a.at("smooth"));l.keep_minimum=boolean(a.at("keep"));
        const auto& zones=a.at("zones");if(!zones.is_array()||zones.size()>100)throw SlicingError("Invalid variable SLA workspace zones.");
        for(const auto& z:zones){if(!z.is_array()||z.size()!=3)throw SlicingError("Invalid variable SLA workspace zone.");
            l.zones.push_back({number(z.at(0)),number(z.at(1)),number(z.at(2))});}
        v.spacing_mm=number(b.at("spacing"));v.angle_degrees=number(b.at("angle"));v.contour_gap_mm=number(b.at("contour_gap"));
        v.density_percent=number(b.at("density"));v.short_threshold_mm=number(b.at("short"));v.contour_passes=count(b.at("contour_passes"));
        v.first_layer_passes=count(b.at("first_passes"));v.alternate=boolean(b.at("alternate"));v.concentric=boolean(b.at("concentric"));v.grid=boolean(b.at("grid"));
        if(!j.at("profiles").is_string())throw SlicingError("Invalid variable SLA workspace profile metadata.");
        s.profiles=j.at("profiles").get<std::string>();
        if(version>=2){if(!j.at("auxiliary").is_string())throw SlicingError("Invalid variable SLA workspace auxiliary metadata.");s.auxiliary=j.at("auxiliary").get<std::string>();}
        if(version>=3){if(!j.at("overrides").is_string())throw SlicingError("Invalid variable SLA physical layer override metadata.");s.overrides=j.at("overrides").get<std::string>();v.overrides=parse_variable_overrides(s.overrides);}
        if(version>=4){if(!j.at("segment_profiles").is_string())throw SlicingError("Invalid variable SLA segment reference metadata.");s.segment_profiles=j.at("segment_profiles").get<std::string>();v.segment_profiles=parse_variable_segment_profiles(s.segment_profiles);}
        if(version>=5){if(!j.at("travel_reference").is_string())throw SlicingError("Invalid variable SLA travel reference metadata.");s.travel_reference=j.at("travel_reference").get<std::string>();v.travel_reference=parse_variable_travel_reference(s.travel_reference);}
        if(version>=6){if(!j.at("mechanism_reference").is_string())throw SlicingError("Invalid variable SLA mechanism reference metadata.");s.mechanism_reference=j.at("mechanism_reference").get<std::string>();}
        validate_variable_workspace(s);return s;
    }catch(const nlohmann::json::exception&){throw SlicingError("Invalid variable SLA workspace JSON.");}
}
inline bool valid_variable_workspace(const std::string& text)
{
    if(text.empty())return true;
    try{(void)decode_variable_workspace(text);return true;}catch(const std::exception&){return false;}
}
}
