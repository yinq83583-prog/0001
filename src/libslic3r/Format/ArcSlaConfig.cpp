#include "ArcSlaConfig.hpp"
#include <algorithm>
#include <charconv>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <map>
#include <set>
#include <stdexcept>
#include <string_view>
#include <utility>

namespace Slic3r {
namespace {
constexpr uint64_t max_file=1024*1024;
constexpr size_t max_lines=10000,max_line=16384,max_fields=128;
void require(bool v,const char* msg){if(!v)throw std::runtime_error(msg);}
bool space(char c){return c==' '||c=='\t'||c=='\r';}
std::string_view trim(std::string_view s){while(!s.empty()&&space(s.front()))s.remove_prefix(1);while(!s.empty()&&space(s.back()))s.remove_suffix(1);return s;}
std::string_view next(std::string_view& s){s=trim(s);size_t n=0;while(n<s.size()&&!space(s[n]))++n;auto result=s.substr(0,n);s.remove_prefix(n);return result;}
bool ascii_key(std::string_view s){
    return !s.empty()&&s.size()<=128&&std::all_of(s.begin(),s.end(),[](unsigned char c){return (c>='A'&&c<='Z')||(c>='a'&&c<='z')||(c>='0'&&c<='9')||c=='_'||c=='-'||c=='.';});
}
bool ascii_record(std::string_view s){return std::all_of(s.begin(),s.end(),[](unsigned char c){return c=='\t'||(c>=32&&c<127);});}
bool tag(std::string_view s){
    return s.size()>=2&&s.size()<=8&&s[0]=='M'&&std::all_of(s.begin()+1,s.end(),[](char c){return c>='0'&&c<='9';});
}
bool numeric(std::string_view s,double& value){
    s=trim(s);if(!s.empty()&&s.front()=='+')s.remove_prefix(1);
    if(s.empty()||s.size()>48)return false;
    auto r=std::from_chars(s.data(),s.data()+s.size(),value,std::chars_format::general);
    return r.ec==std::errc()&&r.ptr==s.data()+s.size()&&std::isfinite(value);
}
template<class Consume> void read_source(const std::string& filename,uint64_t& size,size_t& lines,Consume&& consume){
    const auto path=std::filesystem::u8path(filename);size=std::filesystem::file_size(path);
    const auto stamp=std::filesystem::last_write_time(path);
    require(size>0&&size<=max_file,"ARC configuration is empty or exceeds inspection limit.");
    std::ifstream in(path,std::ios::binary);require(bool(in),"Cannot open ARC configuration.");
    uint64_t consumed=0;std::string line;
    while(std::getline(in,line)){
        consumed+=line.size()+(in.eof()?0:1);++lines;
        require(lines<=max_lines&&line.size()<=max_line&&consumed<=size,"ARC configuration exceeds record limit.");
        std::string_view v=line;
        if(lines==1&&v.size()>=3&&v.substr(0,3)=="\xef\xbb\xbf")v.remove_prefix(3);
        require(v.find('\0')==std::string_view::npos,"ARC configuration contains binary data.");
        consume(trim(v),lines);
    }
    require(!in.bad()&&consumed==size&&std::filesystem::file_size(path)==size&&
        std::filesystem::last_write_time(path)==stamp,"ARC configuration changed or could not be completely read.");
}
}

ArcFactoryCfgInspection inspect_arc_factory_cfg(const std::string& filename)
{
    ArcFactoryCfgInspection report;std::string section;
    std::set<std::pair<std::string,std::string>> seen;
    read_source(filename,report.file_size,report.lines,[&](std::string_view v,size_t line){
        if(v.empty()||v.front()==';'||v.front()=='#')return;
        if(v.front()=='['){
            require(v.back()==']'&&v.size()>2,"Invalid ARC factory CFG section.");
            const auto name=trim(v.substr(1,v.size()-2));require(ascii_key(name),"Invalid ARC factory CFG section name.");
            section=std::string(name);return;
        }
        const size_t at=v.find('=');require(at!=std::string_view::npos&&!section.empty(),"ARC factory CFG assignment is missing section or equals sign.");
        const auto key=trim(v.substr(0,at)),value=trim(v.substr(at+1));
        require(ascii_key(key)&&value.size()<=4096,"Invalid ARC factory CFG key or value length.");
        auto pair=std::make_pair(section,std::string(key));
        if(!seen.insert(pair).second)++report.duplicate_keys;
        report.settings.push_back({section,std::string(key),std::string(value),line});
    });
    require(!report.settings.empty(),"No ARC factory CFG settings found.");
    return report;
}

ArcControllerInspection inspect_arc_controller_config(const std::string& filename)
{
    ArcControllerInspection report;std::set<std::string> tags;
    read_source(filename,report.file_size,report.lines,[&](std::string_view v,size_t line){
        const size_t semi=v.find(';');
        if(semi!=std::string_view::npos){
            const auto comment=v.substr(semi+1);
            if(std::any_of(comment.begin(),comment.end(),[](unsigned char c){return c>=128;}))report.non_ascii_comments=true;
        }
        v=trim(v.substr(0,semi));
        if(v.empty())return;
        require(ascii_record(v),"ARC controller record is not ASCII; comments are not decoded.");
        require(!report.terminal_marker,"ARC controller record follows the expected final M1000 marker.");
        const auto code=next(v);require(tag(code),"Invalid ARC controller configuration record framing.");
        ArcControllerRecord record;record.tag=std::string(code);record.line=line;
        if(!tags.insert(record.tag).second)++report.duplicate_tags;
        std::set<char> fields;
        while(!v.empty()){
            const auto field=next(v);if(field.empty())break;
            require(field.front()>='A'&&field.front()<='Z'&&field.size()<=128&&record.fields.size()<max_fields,
                "Invalid or excessive ARC controller parameter fields.");
            const auto key=field.front();
            if(!fields.insert(key).second)++report.duplicate_fields;
            record.fields.push_back({key,std::string(field.substr(1))});
        }
        if(code=="M1000"){
            require(record.fields.empty(),"Unexpected fields on ARC M1000 final marker.");
            report.terminal_marker=true;
        }
        report.records.push_back(std::move(record));
    });
    require(!report.records.empty()&&report.terminal_marker,"ARC controller configuration lacks the observed final M1000 marker.");
    return report;
}

std::vector<ArcSourceComparison> compare_arc_build_area(const ArcFactoryCfgInspection& factory,
    const ArcControllerInspection& controller)
{
    std::vector<ArcSourceComparison> result;
    const char* keys[]={"buildareax","buildareay","buildareaz"};
    const char axes[]={'X','Y','Z'};
    for(size_t i=0;i<3;++i) {
        ArcSourceComparison row;row.cfg_key=keys[i];row.controller_tag="M606";row.field=axes[i];
        size_t found_cfg=0,found_board=0,found_records=0;
        for(const auto& setting:factory.settings)
            if(setting.section=="default"&&setting.key==row.cfg_key){++found_cfg;row.cfg_value=setting.value;}
        for(const auto& record:controller.records)if(record.tag==row.controller_tag){
            ++found_records;
            for(const auto& field:record.fields)if(field.key==row.field){++found_board;row.controller_value=field.value;}
        }
        if(found_cfg!=1||found_board!=1||found_records!=1){
            if(found_cfg!=1)row.cfg_value.clear();if(found_board!=1||found_records!=1)row.controller_value.clear();
        } else {
            double a=0.,b=0.;
            if(!numeric(row.cfg_value,a)||!numeric(row.controller_value,b))row.match=ArcSourceMatch::NonNumeric;
            else row.match=a==b?ArcSourceMatch::NumericallyEqual:ArcSourceMatch::NumericallyDifferent;
        }
        result.push_back(std::move(row));
    }
    return result;
}
} // namespace Slic3r
