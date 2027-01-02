#pragma once
// Explicit offline timing/event references for auxiliary mechanisms. Not
// device commands, factory constants, motion sequences or measured hardware.
#include "libslic3r/SLA/VariableLayerPlan.hpp"
#include <array>
#include <map>
#include <optional>
namespace Slic3r::sla {
struct VariableMechanismKind {
    const char* key;
    int legacy_slot; // replaces this old auxiliary phase on covered layers
    bool movement,temperature,pump;
};
inline constexpr VariableMechanismKind variable_mechanism_kinds[]={
    {"Z_UP",0,true,false,false},{"Z_DOWN",1,true,false,false},
    {"LAYER_WAIT",2,false,false,false},{"LIQUID_LEVEL",3,false,false,false},
    {"SCRAPER",4,true,false,false},{"PUMP",5,false,false,true},
    {"DETACH_DOWN",-1,true,false,false},{"DETACH_UP",-1,true,false,false},
    {"CALIBRATION",-1,true,false,false},{"RESIN_TEMP",-1,false,true,false}
};
inline const VariableMechanismKind* variable_mechanism_kind(const std::string& key)
{
    for(const auto& k:variable_mechanism_kinds)if(key==k.key)return &k;return nullptr;
}
struct VariableMechanismRule{
    std::string kind;
    size_t first=1,last=1,interval=1;
    std::optional<double> wait_seconds,distance_mm,speed_mm_s,reference;
};
inline void validate_variable_mechanisms(const std::vector<VariableMechanismRule>& rules,size_t layers=12000)
{
    if(rules.size()>200)throw SlicingError("Too many auxiliary mechanism reference ranges.");
    std::map<std::string,size_t> ends;
    auto valid=[](const std::optional<double>& v,double lo,double hi){return !v||(std::isfinite(*v)&&*v>=lo&&*v<=hi);};
    for(const auto& r:rules){
        const auto* kind=variable_mechanism_kind(r.kind);
        if(!kind||r.first<1||r.last<r.first||r.last>layers||r.interval<1||r.interval>12000||r.first<=ends[r.kind])
            throw SlicingError("Invalid, overlapping or out-of-stack auxiliary mechanism range.");
        ends[r.kind]=r.last;
        if(!valid(r.wait_seconds,0.,86400.)||!valid(r.distance_mm,0.,10000.)||!valid(r.speed_mm_s,.001,100000.)||
           (!kind->movement&&(r.distance_mm||r.speed_mm_s))||
           (kind->temperature&&(r.wait_seconds||!valid(r.reference,-100.,500.)))||
           (kind->pump&&!valid(r.reference,0.,100.))||(!kind->temperature&&!kind->pump&&r.reference))
            throw SlicingError("Invalid explicit auxiliary mechanism reference fields.");
    }
}
inline std::vector<VariableMechanismRule> parse_variable_mechanisms(const std::string& text)
{
    if(text.size()>32768)throw SlicingError("Auxiliary mechanism reference exceeds text limit.");
    std::vector<VariableMechanismRule> rows;std::istringstream in(text);in.imbue(std::locale::classic());std::string line;
    auto number=[](const std::string& token)->std::optional<double>{
        if(token=="-")return{};std::istringstream s(token);s.imbue(std::locale::classic());double v;std::string extra;
        if(!(s>>v)||(s>>extra)||!std::isfinite(v))throw SlicingError("Invalid auxiliary reference number.");return v;
    };
    auto index=[](const std::optional<double>& v){
        if(!v||*v<1.||*v>12000.||std::floor(*v)!=*v)throw SlicingError("Auxiliary physical index or interval must be an integer.");return size_t(*v);
    };
    while(std::getline(in,line)){
        if(line.find_first_not_of(" \t\r")==std::string::npos)continue;
        std::replace(line.begin(),line.end(),',',' ');std::istringstream row(line);row.imbue(std::locale::classic());
        std::array<std::string,8> t;std::string extra;for(auto& v:t)if(!(row>>v))throw SlicingError("Auxiliary rule requires kind, first, last, interval, wait, distance, speed and reference.");
        if(row>>extra)throw SlicingError("Unexpected auxiliary mechanism field.");
        VariableMechanismRule r;r.kind=t[0];r.first=index(number(t[1]));r.last=index(number(t[2]));r.interval=index(number(t[3]));
        r.wait_seconds=number(t[4]);r.distance_mm=number(t[5]);r.speed_mm_s=number(t[6]);r.reference=number(t[7]);rows.push_back(r);
        if(rows.size()>200)throw SlicingError("Too many auxiliary mechanism reference ranges.");
    }
    std::sort(rows.begin(),rows.end(),[](const auto& a,const auto& b){return a.kind!=b.kind?a.kind<b.kind:a.first<b.first;});
    validate_variable_mechanisms(rows);return rows;
}
struct VariableMechanismEvent{
    std::string kind;
    size_t first=0,last=0,interval=0;
    int legacy_slot=-1;
    bool scheduled=false,timed=true;
    std::optional<double> reference,wait_seconds,distance_mm,speed_mm_s,movement_seconds,configured_seconds;
    double known_seconds=0.;
};
inline std::vector<VariableMechanismEvent> variable_mechanism_events(size_t zero_based,const std::vector<VariableMechanismRule>& rules)
{
    const size_t n=zero_based+1;std::vector<VariableMechanismEvent> out;
    for(const auto& r:rules){
        if(n<r.first||n>r.last)continue;
        const auto* k=variable_mechanism_kind(r.kind);if(!k)throw SlicingError("Unknown auxiliary mechanism kind.");
        VariableMechanismEvent e;e.kind=r.kind;e.first=r.first;e.last=r.last;e.interval=r.interval;e.legacy_slot=k->legacy_slot;
        e.scheduled=(n-r.first)%r.interval==0;e.timed=!k->temperature;
        e.reference=r.reference;e.wait_seconds=r.wait_seconds;e.distance_mm=r.distance_mm;e.speed_mm_s=r.speed_mm_s;
        if(e.timed){
            if(!e.scheduled){e.configured_seconds=0.;e.movement_seconds=0.;}
            else{
                if(!k->movement)e.movement_seconds=0.;
                else if(r.distance_mm){
                    if(*r.distance_mm==0.)e.movement_seconds=0.;
                    else if(r.speed_mm_s)e.movement_seconds=*r.distance_mm/ *r.speed_mm_s;
                }
                if(e.movement_seconds)e.known_seconds+=*e.movement_seconds;
                if(r.wait_seconds)e.known_seconds+=*r.wait_seconds;
                if(e.movement_seconds&&r.wait_seconds)e.configured_seconds=e.known_seconds;
                if(!std::isfinite(e.known_seconds)||e.known_seconds<0.)throw SlicingError("Invalid mechanism timing estimate.");
            }
        }
        out.push_back(std::move(e));
    }
    return out;
}
}
