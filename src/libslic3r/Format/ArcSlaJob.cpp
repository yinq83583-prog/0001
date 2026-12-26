#include "ArcSlaJob.hpp"
#include <algorithm>
#include <charconv>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string_view>
#include <system_error>
#include <utility>

namespace Slic3r {
namespace {
constexpr uint64_t max_file=256ull*1024*1024,max_lines=5000000,max_first_records=500000;
constexpr size_t max_layers=20000,max_line=4096,max_groups=4096,max_tags=256;
constexpr uint64_t max_preview_bytes=32ull*1024*1024,max_preview_records=200000;
void hash_byte(uint64_t& hash,unsigned char ch){hash^=ch;hash*=1099511628211ULL;}
void require(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
bool whitespace(char c){return c==' '||c=='\t'||c=='\r';}
std::string_view trim(std::string_view s){while(!s.empty()&&whitespace(s.front()))s.remove_prefix(1);while(!s.empty()&&whitespace(s.back()))s.remove_suffix(1);return s;}
std::string_view next_token(std::string_view& s){s=trim(s);size_t n=0;while(n<s.size()&&!whitespace(s[n]))++n;auto token=s.substr(0,n);s.remove_prefix(n);return token;}
bool digits(std::string_view s){return !s.empty()&&std::all_of(s.begin(),s.end(),[](char c){return c>='0'&&c<='9';});}
uint32_t integer(std::string_view s){
    uint32_t value=0;require(digits(s)&&s.size()<=10,"Invalid legacy SLA layer number.");
    const auto result=std::from_chars(s.data(),s.data()+s.size(),value);
    require(result.ec==std::errc()&&result.ptr==s.data()+s.size(),"Invalid legacy SLA layer number.");return value;
}
double coordinate(std::string_view s){
    if(!s.empty()&&s.front()=='+')s.remove_prefix(1);
    double value=0.;require(!s.empty()&&s.size()<=48,"Invalid legacy SLA XY value.");
    const auto result=std::from_chars(s.data(),s.data()+s.size(),value,std::chars_format::general);
    require(result.ec==std::errc()&&result.ptr==s.data()+s.size()&&std::isfinite(value)&&std::abs(value)<=1000000.,"Invalid legacy SLA XY value.");
    return value;
}
void increment(std::map<std::string,uint64_t>& counts,std::string_view name){
    require(!name.empty()&&name.size()<=64,"Invalid legacy SLA record label.");
    auto it=counts.find(std::string(name));
    if(it==counts.end()){require(counts.size()<max_tags,"Too many distinct legacy SLA record labels.");counts.emplace(std::string(name),1);}
    else ++it->second;
}
struct XY {
    bool g1=false;
    double x=0.,y=0.;
    bool operator==(const XY& other) const{return g1==other.g1&&x==other.x&&y==other.y;}
};
}
ArcSlaJobInspection inspect_arc_sla_job(const std::string& filename,const std::function<bool(uint64_t,uint64_t)>& progress)
{
    const auto path=std::filesystem::u8path(filename);
    ArcSlaJobInspection report;
    report.file_size=std::filesystem::file_size(path);
    const auto stamp=std::filesystem::last_write_time(path);report.modified=stamp;
    require(report.file_size>0&&report.file_size<=max_file,"Legacy SLA job is empty or exceeds inspection limit.");
    std::ifstream in(path,std::ios::binary);require(bool(in),"Cannot open legacy SLA job.");
    std::string line;uint64_t consumed=0,first_count=0;
    std::vector<std::vector<XY>> first_paths;
    size_t first_index=size_t(-1);
    auto canceled=[&]{return progress&&!progress(std::min(consumed,report.file_size),report.file_size);};
    if(canceled()){report.canceled=true;return report;}
    while(std::getline(in,line)) {
        const uint64_t start=consumed;const bool newline=!in.eof();
        consumed+=line.size()+(newline?1:0);++report.lines;
        require(report.lines<=max_lines&&line.size()<=max_line&&consumed<=report.file_size,"Legacy SLA file exceeds line or byte limit.");
        std::string_view v=line;
        if(report.lines==1&&v.size()>=3&&v.substr(0,3)=="\xef\xbb\xbf")v.remove_prefix(3);
        v=trim(v);
        require(std::all_of(v.begin(),v.end(),[](unsigned char ch){return ch=='\t'||(ch>=32&&ch<127);}),"Invalid non-ASCII legacy SLA job record.");
        if(v.substr(0,7)==";LAYER:"){
            const auto num=integer(trim(v.substr(7)));
            require(report.declared_layers&&num==report.layers.size()+1&&num<=report.declared_layers,"Legacy SLA layer markers are missing, duplicated or out of order.");
            require(report.layers.size()<max_layers,"Legacy SLA layer count exceeds limit.");
            if(!report.layers.empty())report.layers.back().end_offset=start;
            report.layers.push_back({num,0,0,0});report.layers.back().start_offset=start;first_index=size_t(-1);
        }else if(v.substr(0,6)==";TYPE:"){
            require(!report.layers.empty(),"Legacy SLA path type precedes the first layer.");
            const auto type=trim(v.substr(6));
            increment(report.type_counts,type);++report.layers.back().type_groups;
            if(report.layers.size()==1){
                require(report.first_groups.size()<max_groups,"Too many first-layer type groups.");
                report.first_groups.push_back({std::string(type),0,0,false});
                first_paths.emplace_back();first_index=first_paths.size()-1;
            }
        }else if(!v.empty()&&v.front()!=';'){
            v=trim(v.substr(0,v.find(';')));
            auto code=next_token(v);
            require(code.size()>=2&&code.size()<=8&&(code.front()=='G'||code.front()=='M')&&digits(code.substr(1)),"Unsupported legacy SLA command framing.");
            increment(report.command_counts,code);++report.commands;
            if(code=="G5") {
                while(!v.empty()){
                    const auto token=next_token(v);if(token.empty())break;
                    if(token.front()=='L'){
                        require(report.layers.empty()&&!report.declared_layers,"Duplicate or late legacy SLA layer declaration.");
                        report.declared_layers=integer(token.substr(1));
                        require(report.declared_layers>0&&report.declared_layers<=max_layers,"Legacy SLA declared layer count exceeds limit.");
                    }
                }
            }else if(code=="G0"||code=="G1"){
                bool has_x=false,has_y=false;double x=0.,y=0.;
                while(!v.empty()){
                    const auto token=next_token(v);if(token.empty())break;
                    if(token.front()=='X'){require(!has_x,"Duplicate legacy SLA X record.");has_x=true;x=coordinate(token.substr(1));}
                    else if(token.front()=='Y'){require(!has_y,"Duplicate legacy SLA Y record.");has_y=true;y=coordinate(token.substr(1));}
                }
                if(has_x&&has_y){
                    if(report.layers.empty())++report.unlayered_xy_records;
                    else{
                        ++report.layer_xy_records;++report.layers.back().xy_records;
                        if(!report.has_xy){report.min_x=report.max_x=x;report.min_y=report.max_y=y;report.has_xy=true;}
                        else{report.min_x=std::min(report.min_x,x);report.max_x=std::max(report.max_x,x);report.min_y=std::min(report.min_y,y);report.max_y=std::max(report.max_y,y);}
                        if(report.layers.size()==1&&first_index!=size_t(-1)){
                            require(first_count<max_first_records,"First-layer path comparison exceeds record budget.");++first_count;
                            first_paths[first_index].push_back({code=="G1",x,y});++report.first_groups[first_index].xy_records;
                        }
                    }
                }else if(has_x||has_y){
                    ++report.partial_xy_records;if(!report.layers.empty())++report.layers.back().partial_xy_records;
                }
            }
        }
        if(!report.layers.empty()){
            auto& hash=report.layers.back().fingerprint;
            for(unsigned char c:line)hash_byte(hash,c);if(newline)hash_byte(hash,'\n');
        }
        if((report.lines&65535)==0&&canceled()){report.canceled=true;return report;}
    }
    if(!report.layers.empty())report.layers.back().end_offset=consumed;
    require(!in.bad()&&consumed==report.file_size&&std::filesystem::file_size(path)==report.file_size&&
        std::filesystem::last_write_time(path)==stamp,"Legacy SLA job changed or could not be fully read.");
    require(report.declared_layers&&report.layers.size()==report.declared_layers&&report.has_xy,"Incomplete legacy SLA layer framing or no explicit layer XY records.");
    std::map<std::string,size_t> previous;
    for(size_t i=0;i<report.first_groups.size();++i){
        auto& group=report.first_groups[i];const auto it=previous.find(group.type);
        if(it!=previous.end()){
            group.previous_group=it->second+1;
            group.same_ordered_xy=!first_paths[i].empty()&&first_paths[i]==first_paths[it->second];
        }
        previous[group.type]=i;
    }
    if(canceled())report.canceled=true;
    return report;
}
ArcSlaLayerPath read_arc_sla_layer(const std::string& filename,const ArcSlaJobInspection& inspected,size_t layer)
{
    require(!inspected.canceled&&inspected.layers.size()==inspected.declared_layers&&layer<inspected.layers.size(),
        "Reinspect the complete legacy SLA job before selecting a layer.");
    const auto path=std::filesystem::u8path(filename);
    require(std::filesystem::file_size(path)==inspected.file_size&&std::filesystem::last_write_time(path)==inspected.modified,
        "Legacy SLA source changed. Inspect it again.");
    const auto& expected=inspected.layers[layer];
    require(expected.layer==layer+1&&expected.start_offset<expected.end_offset&&expected.end_offset<=inspected.file_size&&
        expected.end_offset-expected.start_offset<=max_preview_bytes&&expected.xy_records<=max_preview_records,
        "Legacy SLA layer exceeds the bounded preview limit.");
    const size_t length=size_t(expected.end_offset-expected.start_offset);
    std::ifstream source(path,std::ios::binary);require(bool(source),"Cannot open legacy SLA job.");
    source.seekg(std::streamoff(expected.start_offset));
    std::string bytes(length,'\0');source.read(bytes.data(),std::streamsize(length));
    require(source&&size_t(source.gcount())==length&&std::filesystem::file_size(path)==inspected.file_size&&
        std::filesystem::last_write_time(path)==inspected.modified,"Legacy SLA layer could not be read unchanged.");
    uint64_t hash=14695981039346656037ULL;for(unsigned char c:bytes)hash_byte(hash,c);
    // Change fingerprint, not a vendor authentication or safety checksum.
    require(hash==expected.fingerprint,"Legacy SLA layer fingerprint changed. Inspect it again.");
    ArcSlaLayerPath result;result.layer=expected.layer;result.records.reserve(size_t(expected.xy_records));
    std::istringstream input(bytes);std::string line;bool first=true,previous=false;size_t group=0;
    while(std::getline(input,line)){
        std::string_view v=trim(line);require(line.size()<=max_line,"Invalid legacy SLA preview line.");
        if(first){
            require(v.substr(0,7)==";LAYER:"&&integer(trim(v.substr(7)))==expected.layer,"Legacy SLA preview layer header changed.");
            first=false;continue;
        }
        if(v.substr(0,7)==";LAYER:")throw std::runtime_error("Unexpected layer marker in legacy SLA preview.");
        if(v.substr(0,6)==";TYPE:"){
            require(result.groups.size()<max_groups,"Legacy SLA layer has too many type groups for preview.");
            result.groups.emplace_back(trim(v.substr(6)));group=result.groups.size();continue;
        }
        if(v.empty()||v.front()==';')continue;
        v=trim(v.substr(0,v.find(';')));const auto code=next_token(v);
        if(code!="G0"&&code!="G1"){previous=false;continue;}
        bool has_x=false,has_y=false;double x=0.,y=0.;
        while(!v.empty()){
            const auto token=next_token(v);if(token.empty())break;
            if(token.front()=='X'){require(!has_x,"Duplicate legacy SLA X record.");has_x=true;x=coordinate(token.substr(1));}
            else if(token.front()=='Y'){require(!has_y,"Duplicate legacy SLA Y record.");has_y=true;y=coordinate(token.substr(1));}
        }
        if(has_x&&has_y){
            require(result.records.size()<max_preview_records,"Legacy SLA layer exceeds preview record limit.");
            result.records.push_back({x,y,group,code=="G1",previous});previous=true;
        }else{
            if(has_x||has_y)++result.partial_xy_records;
            previous=false; // do not reconstruct missing coordinates or unknown motion
        }
    }
    require(!first&&!input.bad()&&result.records.size()==expected.xy_records&&
        result.partial_xy_records==expected.partial_xy_records&&result.groups.size()==expected.type_groups,
        "Legacy SLA original layer records disagree with inspection.");
    return result;
}
} // namespace Slic3r
