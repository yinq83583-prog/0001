#pragma once
// Local, inert GnomeSlic factory reference metadata. Do not apply these
// values to native LCD settings, send them to a controller, or infer units,
// enum meanings, limits or a verified device identity from a CFG.
#include "libslic3r/Format/ArcSlaConfig.hpp"
#include <nlohmann/json.hpp>
#include <algorithm>
#include <cmath>
#include <locale>
#include <map>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace Slic3r::sla {
struct LaserMachineFieldDefinition { const char* key;const char* group;const char* label;bool numeric; };
inline constexpr LaserMachineFieldDefinition laser_machine_fields[] = {
    {"language","general","Language",false},
    {"firstlayerscanningspeed","scan","First layer scanning speed",true},
    {"buildareax","platform","Build area X",true},
    {"buildareay","platform","Build area Y",true},
    {"buildareaz","platform","Build area Z",true},
    {"linespacing","scan","Line spacing",true},
    {"firstlayerexposuretime","scan","First layer exposure time",true},
    {"zrisedistance","zaxis","Z rise distance",true},
    {"zrisespeed","zaxis","Z rise speed",true},
    {"zdropspeed","zaxis","Z drop speed",true},
    {"zmaxdistance","zaxis","Z maximum travel",true},
    {"zendrisedistance","zaxis","Z final rise distance",true},
    {"resintemperature","general","Resin temperature",true},
    {"scrapermovespeed","scraper","Scraper move speed",true},
    {"scrapermovedistance","scraper","Scraper move distance",true},
    {"fdetachmovedownspeed","detach","Front detach down speed",true},
    {"bdetachmovedownspeed","detach","Back detach down speed",true},
    {"fscanwaittime","scan","Front scan wait time",true},
    {"scanningspeed","scan","Scanning speed",true},
    {"bscanwaittime","scan","Back scan wait time",true},
    {"detachmoveupspeed","detach","Detach up speed",true},
    {"detachmovedistance","detach","Detach distance",true},
    {"enablescraper","scraper","Scraper enable raw value",false},
    {"enabledetach","detach","Detach enable raw value",false},
    {"enableretraction","detach","Retraction enable raw value",false},
    {"layerThickness","layer","Layer thickness",true},
    {"repeatlayer1","layer","Repeat start layer",true},
    {"repeatlayer2","layer","Repeat end layer",true},
    {"repeattimes","layer","Repeat count",true},
    {"infillscanspeed","scan","Infill scanning speed",true},
    {"wallscanspeed","scan","Wall scanning speed",true},
    {"infilllaserpower","scan","Infill laser power",true},
    {"walllaserpower","scan","Wall laser power",true},
    {"finfillscanspeed","scan","First layer infill scan speed",true},
    {"fwallscanspeed","scan","First layer wall scan speed",true},
    {"finfilllaserpower","scan","First layer infill power",true},
    {"fwalllaserpower","scan","First layer wall power",true},
    {"xianduanlong","scan","Scan segment length threshold",true},
    {"infillchangespeed","scan","Infill changed speed",true},
    {"infillchangepower","scan","Infill changed power",true},
    {"dir","general","Original model path reference",false},
    {"Calibrationinterval","calibration","Calibration interval",true},
    {"Pumpingenable","pump","Pump enable raw value",false},
    {"Pumpinginterval","pump","Pump interval",true},
    {"Pumpingtime","pump","Pump time",true},
    {"calibrateenable","calibration","Calibration enable raw value",false},
    {"calibratelayers","calibration","Calibration layers",true},
    {"calibrationspeed","calibration","Calibration speed",true},
    {"calibrationwaittime","calibration","Calibration wait",true},
    {"detachmovedownspeed","detach","Detach down speed",true},
    {"exposuretime","scan","Exposure time",true},
    {"pumppower","pump","Pump power",true},
    {"scraperwaittime","scraper","Scraper waiting time",true},
    {"scraperworklayer","scraper","Scraper working layer",true},
    {"zwaitingtimeperlayer","zaxis","Z waiting time per layer",true},
    {"cinfillpower","layer","Changed-layer infill power",true},
    {"clayer1","layer","Changed-layer start",true},
    {"clayer2","layer","Changed-layer end",true},
    {"clayerThickness","layer","Changed layer thickness",true},
    {"cwallspower","layer","Changed-layer wall power",true},
    {"flaserpower","scan","First layer laser power",true},
    {"fscanspeed","scan","First layer scan speed reference",true},
    {"laserdelayoff","delay","Laser switch-off delay",true},
    {"laserdelayon","delay","Laser switch-on delay",true},
    {"layerThicknessenable","layer","Layer thickness enable raw value",false},
    {"zdropdistance","zaxis","Z drop distance",true},
    {"jumpdelay","delay","Travel jump delay",true},
    {"laserdelayenable","delay","Laser delay enable raw value",false},
    {"Scrapertomodeldistance1","scraper","Scraper-to-model distance 1",true},
    {"Scrapertomodeldistance2","scraper","Scraper-to-model distance 2",true},
    {"scraperworkheight","scraper","Scraper working height",true}
};
static_assert(sizeof(laser_machine_fields)/sizeof(laser_machine_fields[0])==71);
using LaserMachineKey=std::pair<std::string,std::string>;
struct LaserMachineValue {std::optional<std::string> reference,current;};
struct LaserMachineProfile {
    std::string name;
    std::map<LaserMachineKey,LaserMachineValue> fields;
};
struct LaserMachineBank {std::vector<LaserMachineProfile> profiles;size_t active=0;};
inline const LaserMachineFieldDefinition* laser_machine_definition(const LaserMachineKey& k)
{
    if(k.first!="default")return nullptr;
    for(const auto& f:laser_machine_fields)if(k.second==f.key)return &f;
    return nullptr;
}
inline bool laser_machine_key_valid(const std::string& s)
{
    return !s.empty()&&s.size()<=128&&std::all_of(s.begin(),s.end(),[](unsigned char c){
        return (c>='a'&&c<='z')||(c>='A'&&c<='Z')||(c>='0'&&c<='9')||c=='_'||c=='-'||c=='.';});
}
inline bool laser_machine_text_valid(const std::string& s,size_t maximum)
{
    return s.size()<=maximum&&s.find_first_of("\r\n")==std::string::npos&&s.find('\0')==std::string::npos;
}
inline bool laser_machine_number_valid(const std::string& s)
{
    if(s.empty()||s.size()>48)return false;
    std::istringstream in(s);in.imbue(std::locale::classic());double d=0.;std::string extra;
    return bool(in>>d)&&!(in>>extra)&&std::isfinite(d);
}
inline LaserMachineProfile empty_laser_machine_profile(std::string name)
{
    LaserMachineProfile p;p.name=std::move(name);
    for(const auto& def:laser_machine_fields)p.fields.emplace(LaserMachineKey{"default",def.key},LaserMachineValue{});
    return p;
}
inline void validate_laser_machine_profile(const LaserMachineProfile& p)
{
    if(p.name.empty()||!laser_machine_text_valid(p.name,128)||p.fields.size()<71||p.fields.size()>512)
        throw std::runtime_error("Invalid laser machine profile name or field count.");
    for(const auto& d:laser_machine_fields)if(!p.fields.count({"default",d.key}))
        throw std::runtime_error("Incomplete laser machine reference schema.");
    for(const auto& row:p.fields){
        if(!laser_machine_key_valid(row.first.first)||!laser_machine_key_valid(row.first.second))throw std::runtime_error("Invalid laser machine field key.");
        const auto& v=row.second;
        if((v.reference&&!laser_machine_text_valid(*v.reference,4096))||(v.current&&!laser_machine_text_valid(*v.current,4096)))
            throw std::runtime_error("Invalid laser machine reference value.");
        const auto* d=laser_machine_definition(row.first);
        if(!d&&v.current!=v.reference)throw std::runtime_error("Unknown original configuration fields are read-only.");
        // An opaque source value is retained verbatim even when not numeric;
        // changing that field requires explicit finite numeric text.
        if(d&&d->numeric&&v.current&&v.current!=v.reference&&!laser_machine_number_valid(*v.current))
            throw std::runtime_error("Edited numeric reference must be a finite number.");
    }
}
inline LaserMachineProfile import_laser_machine_profile(const ArcFactoryCfgInspection& source,std::string name)
{
    if(source.duplicate_keys)throw std::runtime_error("Ambiguous duplicate source CFG keys.");
    auto p=empty_laser_machine_profile(std::move(name));
    std::map<LaserMachineKey,bool> seen;
    for(const auto& field:source.settings){
        LaserMachineKey k{field.section,field.key};
        if(!seen.emplace(k,true).second)throw std::runtime_error("Ambiguous duplicate source CFG keys.");
        p.fields[k]={field.value,field.value};
    }
    validate_laser_machine_profile(p);return p;
}
inline void edit_laser_machine_reference(LaserMachineProfile& p,const LaserMachineKey& key,std::optional<std::string> value)
{
    const auto* def=laser_machine_definition(key);
    if(!def||!p.fields.count(key))throw std::runtime_error("Unknown original configuration fields are read-only.");
    if(value&&(!laser_machine_text_valid(*value,4096)||(def->numeric&&!laser_machine_number_valid(*value))))
        throw std::runtime_error("Invalid explicit edited reference value.");
    p.fields.at(key).current=std::move(value);
}
inline void restore_laser_machine_reference(LaserMachineProfile& p)
{
    for(auto& row:p.fields)row.second.current=row.second.reference;
    validate_laser_machine_profile(p);
}
inline nlohmann::json laser_machine_profile_json(const LaserMachineProfile& p)
{
    validate_laser_machine_profile(p);
    nlohmann::json rows=nlohmann::json::array();
    for(const auto& row:p.fields){
        auto opt=[](const std::optional<std::string>& v){return v?nlohmann::json(*v):nlohmann::json(nullptr);};
        rows.push_back({{"section",row.first.first},{"key",row.first.second},
            {"reference",opt(row.second.reference)},{"current",opt(row.second.current)}});
    }
    return {{"name",p.name},{"fields",rows}};
}
inline LaserMachineProfile laser_machine_profile_from_json(const nlohmann::json& j)
{
    if(!j.is_object()||j.size()!=2||!j.at("name").is_string()||!j.at("fields").is_array()||j.at("fields").size()>512)
        throw std::runtime_error("Invalid laser machine profile JSON.");
    LaserMachineProfile p;p.name=j.at("name").get<std::string>();
    auto opt=[](const nlohmann::json& v)->std::optional<std::string>{
        if(v.is_null())return {};if(!v.is_string())throw std::runtime_error("Invalid laser machine profile value.");
        return v.get<std::string>();
    };
    for(const auto& row:j.at("fields")){
        if(!row.is_object()||row.size()!=4||!row.at("section").is_string()||!row.at("key").is_string())throw std::runtime_error("Invalid laser machine field JSON.");
        LaserMachineKey k{row.at("section").get<std::string>(),row.at("key").get<std::string>()};
        if(!p.fields.emplace(k,LaserMachineValue{opt(row.at("reference")),opt(row.at("current"))}).second)
            throw std::runtime_error("Duplicate laser machine profile field.");
    }
    validate_laser_machine_profile(p);return p;
}
inline constexpr size_t laser_machine_bank_limit=512*1024;
inline std::string encode_laser_machine_bank(const LaserMachineBank& bank)
{
    if(bank.profiles.empty()||bank.profiles.size()>16||bank.active>=bank.profiles.size())
        throw std::runtime_error("Invalid laser machine profile bank.");
    nlohmann::json profiles=nlohmann::json::array();std::map<std::string,bool> names;
    for(const auto& p:bank.profiles){
        if(!names.emplace(p.name,true).second)throw std::runtime_error("Duplicate laser machine profile name.");
        profiles.push_back(laser_machine_profile_json(p));
    }
    nlohmann::json j={{"schema","entropy.laser_machine.reference.v1"},{"planningOnly",true},{"active",bank.active},{"profiles",profiles}};
    const auto bytes=j.dump();if(bytes.size()>laser_machine_bank_limit)throw std::runtime_error("Laser machine reference bank exceeds size limit.");return bytes;
}
inline LaserMachineBank decode_laser_machine_bank(const std::string& bytes)
{
    if(bytes.empty())return {};
    if(bytes.size()>laser_machine_bank_limit)throw std::runtime_error("Laser machine reference bank exceeds size limit.");
    const auto j=nlohmann::json::parse(bytes);
    if(!j.is_object()||j.size()!=4||j.at("schema")!="entropy.laser_machine.reference.v1"||j.at("planningOnly")!=true||
       !j.at("active").is_number_unsigned()||!j.at("profiles").is_array()||j.at("profiles").size()>16)
        throw std::runtime_error("Invalid laser machine reference bank schema.");
    LaserMachineBank b;b.active=j.at("active").get<size_t>();
    for(const auto& p:j.at("profiles"))b.profiles.push_back(laser_machine_profile_from_json(p));
    (void)encode_laser_machine_bank(b);return b;
}
}
