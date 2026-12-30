#pragma once
// Explicit one-based physical layer ranges for neutral planning, not firmware
// or device commands. '-' inherits the role/thickness base value, or unknown.
#include "libslic3r/SLA/VariableLayerPlan.hpp"
#include <array>
#include <optional>
namespace Slic3r::sla {
struct VariableLayerOverride {
    size_t first=1,last=1;
    std::optional<size_t> passes;
    // exposure seconds, fill power, fill speed, contour power, contour speed
    std::array<std::optional<double>,5> values{};
};
inline void validate_variable_overrides(const std::vector<VariableLayerOverride>& rows,size_t actual_count=12000)
{
    if(rows.size()>300)throw SlicingError("Too many physical layer override ranges.");
    size_t end=0;
    for(const auto& r:rows){
        if(r.first<1||r.last<r.first||r.last>actual_count||r.first<=end||
           (r.passes&&(*r.passes<1||*r.passes>100)))
            throw SlicingError("Invalid, overlapping or out-of-stack physical layer override range.");
        end=r.last;
        bool any=bool(r.passes);
        for(size_t i=0;i<r.values.size();++i)if(r.values[i]){
            any=true;const double v=*r.values[i];const double low=(i==2||i==4)?.001:0.;
            const double high=i==0?600.:(i==2||i==4)?10000.:100.;
            if(!std::isfinite(v)||v<low||v>high)throw SlicingError("Invalid explicitly supplied layer override reference.");
        }
        if(!any)throw SlicingError("Empty physical layer override range.");
    }
}
inline std::vector<VariableLayerOverride> parse_variable_overrides(const std::string& text)
{
    if(text.size()>32768)throw SlicingError("Physical layer overrides exceed text limit.");
    std::vector<VariableLayerOverride> rows;std::istringstream stream(text);stream.imbue(std::locale::classic());std::string line;
    auto parse=[](const std::string& t)->std::optional<double>{
        if(t=="-")return {};
        std::istringstream s(t);s.imbue(std::locale::classic());double v=0.;std::string extra;
        if(!(s>>v)||(s>>extra)||!std::isfinite(v))throw SlicingError("Invalid physical layer override number.");
        return v;
    };
    auto count=[](const std::optional<double>& v,size_t max)->size_t{
        if(!v||*v<1.||*v>double(max)||std::floor(*v)!=*v)throw SlicingError("Physical layer index or pass count must be an integer.");
        return size_t(*v);
    };
    while(std::getline(stream,line)){
        if(line.find_first_not_of(" \t\r")==std::string::npos)continue;
        std::replace(line.begin(),line.end(),',',' ');std::istringstream row(line);row.imbue(std::locale::classic());
        std::array<std::string,8> tokens;std::string extra;
        for(auto& t:tokens)if(!(row>>t))throw SlicingError("Override row requires first, last, passes and five references or hyphens.");
        if(row>>extra)throw SlicingError("Unexpected physical layer override field.");
        VariableLayerOverride r;r.first=count(parse(tokens[0]),12000);r.last=count(parse(tokens[1]),12000);
        if(const auto p=parse(tokens[2]))r.passes=count(p,100);
        for(size_t i=0;i<5;++i)r.values[i]=parse(tokens[i+3]);
        rows.push_back(r);if(rows.size()>300)throw SlicingError("Too many physical layer override ranges.");
    }
    std::sort(rows.begin(),rows.end(),[](const auto& a,const auto& b){return a.first<b.first;});
    validate_variable_overrides(rows);return rows;
}
inline const VariableLayerOverride* variable_override_at(const std::vector<VariableLayerOverride>& rows,size_t zero_based)
{
    const size_t n=zero_based+1;
    const auto it=std::lower_bound(rows.begin(),rows.end(),n,[](const auto& r,size_t index){return r.last<index;});
    return it!=rows.end()&&it->first<=n?&*it:nullptr;
}
}
