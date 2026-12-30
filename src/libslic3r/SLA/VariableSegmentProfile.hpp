#pragma once
// Neutral segment-class reference overrides, no calibrated machine actions.
#include "libslic3r/SLA/VariableLayerOverrides.hpp"
namespace Slic3r::sla {
struct VariableSegmentProfile {
    bool adhesion=false;
    // short power/speed, regular (at or above threshold) power/speed
    std::array<std::optional<double>,4> values{};
};
inline void validate_variable_segment_profiles(const std::vector<VariableSegmentProfile>& rows)
{
    if(rows.size()>2)throw SlicingError("Too many segment reference roles.");
    bool seen[2]{};
    for(const auto& r:rows){
        if(seen[r.adhesion?1:0])throw SlicingError("Duplicate segment reference role.");
        seen[r.adhesion?1:0]=true;bool any=false;
        for(size_t i=0;i<4;++i)if(r.values[i]){
            any=true;const auto v=*r.values[i];const bool speed=i==1||i==3;
            if(!std::isfinite(v)||v<(speed?.001:0.)||v>(speed?10000.:100.))
                throw SlicingError("Invalid explicit segment-class reference.");
        }
        if(!any)throw SlicingError("Empty segment reference role.");
    }
}
inline std::vector<VariableSegmentProfile> parse_variable_segment_profiles(const std::string& text)
{
    if(text.size()>4096)throw SlicingError("Segment-class reference text exceeds limit.");
    std::vector<VariableSegmentProfile> rows;std::istringstream lines(text);lines.imbue(std::locale::classic());std::string line;
    while(std::getline(lines,line)){
        if(line.find_first_not_of(" \t\r")==std::string::npos)continue;
        std::replace(line.begin(),line.end(),',',' ');std::istringstream input(line);input.imbue(std::locale::classic());
        std::string role,token,extra;if(!(input>>role)||(role!="A"&&role!="N"))throw SlicingError("Segment role must be A or N.");
        VariableSegmentProfile r;r.adhesion=role=="A";
        for(auto& v:r.values){
            if(!(input>>token))throw SlicingError("Segment reference row requires four numbers or hyphens.");
            if(token=="-")continue;std::istringstream number(token);number.imbue(std::locale::classic());double value;
            if(!(number>>value)||(number>>extra))throw SlicingError("Invalid segment reference number.");v=value;
        }
        if(input>>extra)throw SlicingError("Unexpected segment reference field.");
        rows.push_back(r);
    }
    validate_variable_segment_profiles(rows);return rows;
}
inline std::array<std::optional<double>,4> resolve_variable_segment_references(
    const std::array<std::optional<double>,5>& base,bool adhesion,const std::vector<VariableSegmentProfile>& profiles)
{
    std::array<std::optional<double>,4> out{base[1],base[2],base[1],base[2]};
    for(const auto& p:profiles)if(p.adhesion==adhesion)
        for(size_t i=0;i<4;++i)if(p.values[i])out[i]=p.values[i];
    return out;
}
}
