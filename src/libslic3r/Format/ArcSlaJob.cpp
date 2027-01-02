#include "ArcSlaJob.hpp"
#include <algorithm>
#include <charconv>
#include <cctype>
#include <cstdio>
#include <iterator>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string_view>
#include <system_error>
#include <utility>
#include <iomanip>
#include <locale>
#include <random>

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
void record_raw_reference(ArcSlaJobInspection& report,const std::string& kind,const std::string& value)
{
    if(value.empty()||value.size()>100){report.raw_reference_counts_limited=true;return;}
    auto& values=report.raw_reference_counts[kind];
    auto it=values.find(value);
    if(it!=values.end())++it->second;
    else if(values.size()<256)values.emplace(value,1);
    else report.raw_reference_counts_limited=true;
}
void record_statistics(ArcSlaLayerInfo& layer,bool g1,double x,double y,bool previous,double px,double py){
    if(g1)++layer.g1_records;else ++layer.g0_records;
    if(!layer.has_xy){layer.has_xy=true;layer.min_x=layer.max_x=x;layer.min_y=layer.max_y=y;}
    else{layer.min_x=std::min(layer.min_x,x);layer.max_x=std::max(layer.max_x,x);layer.min_y=std::min(layer.min_y,y);layer.max_y=std::max(layer.max_y,y);}
    if(previous){
        const double distance=std::hypot(x-px,y-py);
        ++layer.connected_segments;layer.raw_trace_length+=distance;layer.max_raw_step=std::max(layer.max_raw_step,distance);
    }else ++layer.trace_runs;
}
bool same_statistics(const ArcSlaLayerInfo& a,const ArcSlaLayerInfo& b){
    return a.g0_records==b.g0_records&&a.g1_records==b.g1_records&&a.connected_segments==b.connected_segments&&a.trace_runs==b.trace_runs&&
        a.has_xy==b.has_xy&&a.min_x==b.min_x&&a.min_y==b.min_y&&a.max_x==b.max_x&&a.max_y==b.max_y&&
        a.raw_trace_length==b.raw_trace_length&&a.max_raw_step==b.max_raw_step;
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
    std::string line;uint64_t consumed=0,first_count=0,last_nonblank=0;
    std::vector<std::vector<XY>> first_paths;
    size_t first_index=size_t(-1),group_index=0,previous_group_index=0;std::string active_label;
    bool previous_xy=false;double previous_x=0.,previous_y=0.;
    auto canceled=[&]{return progress&&!progress(std::min(consumed,report.file_size),report.file_size);};
    if(canceled()){report.canceled=true;return report;}
    while(std::getline(in,line)) {
        const uint64_t start=consumed;const bool newline=!in.eof();
        consumed+=line.size()+(newline?1:0);++report.lines;
        require(report.lines<=max_lines&&line.size()<=max_line&&consumed<=report.file_size,"Legacy SLA file exceeds line or byte limit.");
        std::string_view v=line;
        if(report.lines==1&&v.size()>=3&&v.substr(0,3)=="\xef\xbb\xbf")v.remove_prefix(3);
        v=trim(v);
        if(!v.empty())last_nonblank=report.lines;
        require(std::all_of(v.begin(),v.end(),[](unsigned char ch){return ch=='\t'||(ch>=32&&ch<127);}),"Invalid non-ASCII legacy SLA job record.");
        if(v.substr(0,7)==";LAYER:"){
            const auto num=integer(trim(v.substr(7)));
            require(report.declared_layers&&num==report.layers.size()+1&&num<=report.declared_layers,"Legacy SLA layer markers are missing, duplicated or out of order.");
            require(report.layers.size()<max_layers,"Legacy SLA layer count exceeds limit.");
            if(!report.layers.empty())report.layers.back().end_offset=start;
            report.layers.push_back({num,0,0,0});report.layers.back().start_offset=start;first_index=size_t(-1);previous_xy=false;active_label.clear();group_index=0;previous_group_index=0;
        }else if(v.substr(0,6)==";TYPE:"){
            require(!report.layers.empty(),"Legacy SLA path type precedes the first layer.");
            const auto type=trim(v.substr(6));
            increment(report.type_counts,type);++report.layers.back().type_groups;
            active_label=std::string(type);++group_index;++report.label_traces[active_label].groups;
            if(report.layers.size()==1){
                require(report.first_groups.size()<max_groups,"Too many first-layer type groups.");
                report.first_groups.push_back({std::string(type),0,0,false});
                first_paths.emplace_back();first_index=first_paths.size()-1;
            }
        }else if(!v.empty()&&v.front()!=';'){
            const bool exact_reference_terminal=v=="G100";
            v=trim(v.substr(0,v.find(';')));
            auto code=next_token(v);
            require(code.size()>=2&&code.size()<=8&&(code.front()=='G'||code.front()=='M')&&digits(code.substr(1)),"Unsupported legacy SLA command framing.");
            increment(report.command_counts,code);++report.commands;
            if(code=="G100"){
                ++report.observed_terminal_tags;
                if(exact_reference_terminal&&trim(v).empty()&&report.declared_layers&&report.layers.size()==report.declared_layers){
                    report.observed_terminal_line=report.lines;report.observed_terminal_line_terminated=newline;
                }
            }
            if(code!="G0"&&code!="G1")previous_xy=false;
            if(code=="G5") {
                while(!v.empty()){
                    const auto token=next_token(v);if(token.empty())break;
                    if(token.front()=='H')record_raw_reference(report,report.layers.empty()?"G5 H (header)":"G5 H (layer)",std::string(token));
                    if(token.front()=='L'){
                        require(report.layers.empty()&&!report.declared_layers,"Duplicate or late legacy SLA layer declaration.");
                        report.declared_layers=integer(token.substr(1));
                        require(report.declared_layers>0&&report.declared_layers<=max_layers,"Legacy SLA declared layer count exceeds limit.");
                    }
                }
            }else if(code=="G0"||code=="G1"){
                bool has_x=false,has_y=false;double x=0.,y=0.;std::string ef;
                while(!v.empty()){
                    const auto token=next_token(v);if(token.empty())break;
                    if(token.front()=='X'){require(!has_x,"Duplicate legacy SLA X record.");has_x=true;x=coordinate(token.substr(1));}
                    else if(token.front()=='Y'){require(!has_y,"Duplicate legacy SLA Y record.");has_y=true;y=coordinate(token.substr(1));}
                    else if(token.front()=='E'||token.front()=='F'){if(ef.size()<101){if(!ef.empty())ef+=' ';ef+=token;}}
                }
                if(has_x&&has_y){
                    if(!ef.empty())record_raw_reference(report,code=="G0"?"G0 XY E/F":"G1 XY E/F",ef);
                    if(report.layers.empty())++report.unlayered_xy_records;
                    else{
                        ++report.layer_xy_records;++report.layers.back().xy_records;
                        record_statistics(report.layers.back(),code=="G1",x,y,previous_xy,previous_x,previous_y);
                        auto& label=active_label.empty()?report.unlabeled_trace:report.label_traces[active_label];
                        if(label.last_layer!=report.layers.back().layer){
                            label.last_layer=report.layers.back().layer;++label.layers_with_xy;
                            if(active_label.empty())++label.groups;
                        }
                        ++label.trace.xy_records;
                        const bool within=previous_xy&&previous_group_index==group_index;
                        if(previous_xy&&!within)++label.incoming_boundary_segments;
                        record_statistics(label.trace,code=="G1",x,y,within,previous_x,previous_y);
                        previous_group_index=group_index;
                        previous_xy=true;previous_x=x;previous_y=y;
                        if(!report.has_xy){report.min_x=report.max_x=x;report.min_y=report.max_y=y;report.has_xy=true;}
                        else{report.min_x=std::min(report.min_x,x);report.max_x=std::max(report.max_x,x);report.min_y=std::min(report.min_y,y);report.max_y=std::max(report.max_y,y);}
                        if(report.layers.size()==1&&first_index!=size_t(-1)){
                            require(first_count<max_first_records,"First-layer path comparison exceeds record budget.");++first_count;
                            first_paths[first_index].push_back({code=="G1",x,y});++report.first_groups[first_index].xy_records;
                        }
                    }
                }else{
                    previous_xy=false;
                    if(has_x||has_y){++report.partial_xy_records;if(!report.layers.empty())++report.layers.back().partial_xy_records;}
                }
            }
        }
        for(unsigned char ch:line)hash_byte(report.file_fingerprint,ch);if(newline)hash_byte(report.file_fingerprint,'\n');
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
    report.observed_terminal_at_end=report.observed_terminal_tags==1&&report.observed_terminal_line!=0&&
        report.observed_terminal_line==last_nonblank&&report.observed_terminal_line_terminated;
    double longest=0.;
    for(const auto& l:report.layers){
        report.total_connected_segments+=l.connected_segments;report.total_raw_trace_length+=l.raw_trace_length;
        if(l.raw_trace_length>longest){longest=l.raw_trace_length;report.longest_trace_layer=l.layer;}
    }
    uint64_t grouped_xy=report.unlabeled_trace.trace.xy_records;
    uint64_t grouped_segments=report.unlabeled_trace.trace.connected_segments+report.unlabeled_trace.incoming_boundary_segments;
    for(const auto& [name,label]:report.label_traces){grouped_xy+=label.trace.xy_records;grouped_segments+=label.trace.connected_segments+label.incoming_boundary_segments;
        require(label.groups==report.type_counts.at(name),"Legacy SLA label group count disagrees with inspection.");}
    require(grouped_xy==report.layer_xy_records&&grouped_segments==report.total_connected_segments,
        "Legacy SLA label totals disagree with original layers.");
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
    ArcSlaLayerInfo statistics;double px=0.,py=0.;
    for(const auto& record:result.records){record_statistics(statistics,record.g1,record.x,record.y,record.connected_to_previous,px,py);px=record.x;py=record.y;}
    require(!first&&!input.bad()&&result.records.size()==expected.xy_records&&
        result.partial_xy_records==expected.partial_xy_records&&result.groups.size()==expected.type_groups&&same_statistics(statistics,expected),
        "Legacy SLA original layer records disagree with inspection.");
    return result;
}
ArcSlaGroupTraceSummary summarize_arc_sla_layer_group(const ArcSlaLayerPath& path,size_t selected_group)
{
    require(selected_group<=path.groups.size(),"Invalid original ARC group selection.");
    ArcSlaGroupTraceSummary out;out.visible.layer=path.layer;
    for(size_t i=0;i<path.records.size();++i){
        const auto& record=path.records[i];
        require(record.group<=path.groups.size()&&std::isfinite(record.x)&&std::isfinite(record.y),"Invalid original ARC group record.");
        if(selected_group&&record.group!=selected_group)continue;
        ++out.visible.xy_records;
        const bool incoming=i&&record.connected_to_previous;
        const bool hidden_source=incoming&&selected_group&&path.records[i-1].group!=selected_group;
        if(hidden_source)++out.excluded_incoming_segments;
        const bool connected=incoming&&!hidden_source;
        const double px=connected?path.records[i-1].x:0.,py=connected?path.records[i-1].y:0.;
        record_statistics(out.visible,record.g1,record.x,record.y,connected,px,py);
    }
    return out;
}
std::string arc_sla_layer_statistics_csv(const ArcSlaJobInspection& inspected)
{
    require(!inspected.canceled&&inspected.declared_layers&&inspected.layers.size()==inspected.declared_layers,"Inspect the complete legacy SLA job first.");
    std::ostringstream out;out.imbue(std::locale::classic());out<<std::setprecision(17);
    out<<"layer,explicit_xy,g0_xy,g1_xy,partial_xy,type_groups,trace_runs,connected_segments,raw_trace_length,raw_max_step,raw_min_x,raw_min_y,raw_max_x,raw_max_y\n";
    for(const auto& l:inspected.layers){
        out<<l.layer<<','<<l.xy_records<<','<<l.g0_records<<','<<l.g1_records<<','<<l.partial_xy_records<<','<<l.type_groups<<','<<
            l.trace_runs<<','<<l.connected_segments<<','<<l.raw_trace_length<<','<<l.max_raw_step<<',';
        if(l.has_xy)out<<l.min_x<<','<<l.min_y<<','<<l.max_x<<','<<l.max_y;
        else out<<",,,";
        out<<'\n';
    }
    return out.str();
}
bool save_arc_sla_layer_statistics_csv(const std::string& source,const ArcSlaJobInspection& inspected,const std::string& destination,
    const std::function<bool(uint64_t,uint64_t)>& progress)
{
    const auto target=std::filesystem::u8path(destination);auto ext=target.extension().string();
    std::transform(ext.begin(),ext.end(),ext.begin(),[](unsigned char c){return char(std::tolower(c));});
    require(ext==".csv"&&!std::filesystem::exists(target),"Choose a new offline statistics CSV filename.");
    const auto current=inspect_arc_sla_job(source,progress);
    if(current.canceled)return false;
    require(!inspected.canceled&&current.file_size==inspected.file_size&&current.modified==inspected.modified&&
        current.file_fingerprint==inspected.file_fingerprint&&current.layers.size()==inspected.layers.size(),"Legacy SLA source changed. Inspect again.");
    const auto bytes=arc_sla_layer_statistics_csv(current);
    struct Temporary {
        std::filesystem::path file;
        ~Temporary(){std::error_code ec;std::filesystem::remove(file,ec);}
    };
    std::random_device random;
    std::ostringstream name;name<<".arc-stats-"<<std::hex<<random()<<"-"<<random()<<"-"<<random()<<".tmp";
    Temporary temp{target.parent_path()/std::filesystem::u8path(name.str())};
    require(!std::filesystem::exists(temp.file),"Cannot create a new statistics temporary file.");
    std::ofstream out(temp.file,std::ios::binary);require(bool(out),"Cannot write original layer statistics.");
    out.write(bytes.data(),std::streamsize(bytes.size()));out.close();require(bool(out),"Cannot finish original layer statistics.");
    std::ifstream check(temp.file,std::ios::binary);std::string actual((std::istreambuf_iterator<char>(check)),std::istreambuf_iterator<char>());
    require(check.eof()||!check.bad(),"Cannot verify statistics CSV.");check.close();
    require(actual==bytes,"Original layer statistics CSV mismatch.");
    const auto path=std::filesystem::u8path(source);
    require(std::filesystem::file_size(path)==current.file_size&&std::filesystem::last_write_time(path)==current.modified,
        "Legacy SLA source changed. Inspect again.");
    require(!std::filesystem::exists(target),"Choose a new offline statistics CSV filename.");
#ifdef _WIN32
    require(::_wrename(temp.file.c_str(),target.c_str())==0,"Cannot safely create statistics CSV. Existing files are not overwritten.");
#else
    std::filesystem::create_hard_link(temp.file,target);
#endif
    return true;
}
ArcSlaJobComparison compare_arc_sla_jobs(const std::string& reference,const std::string& variant,
    const std::function<bool(uint64_t,uint64_t)>& progress)
{
    ArcSlaJobComparison out;
    auto stage=[&](uint64_t offset,uint64_t done,uint64_t total){
        return !progress||progress(offset+(total?std::min(done,total)*1000/total:0),3000);
    };
    out.reference=inspect_arc_sla_job(reference,[&](uint64_t d,uint64_t t){return stage(0,d,t);});
    if(out.reference.canceled){out.canceled=true;return out;}
    out.variant=inspect_arc_sla_job(variant,[&](uint64_t d,uint64_t t){return stage(1000,d,t);});
    if(out.variant.canceled){out.canceled=true;return out;}
    out.comparable_layers=out.reference.declared_layers==out.variant.declared_layers;
    if(out.comparable_layers){
        const auto n=out.reference.layers.size();
        for(size_t i=0;i<n;++i){
            if(!stage(2000,i,n)){out.canceled=true;return out;}
            // Parse and verify the original byte window for both sources even when counts differ.
            const auto a=read_arc_sla_layer(reference,out.reference,i);
            const auto b=read_arc_sla_layer(variant,out.variant,i);
            if(a.partial_xy_records||b.partial_xy_records){++out.incomplete_xy_layers;continue;}
            const bool same=a.groups==b.groups&&
                a.records.size()==b.records.size()&&std::equal(a.records.begin(),a.records.end(),b.records.begin(),
                    [](const auto& x,const auto& y){return x.x==y.x&&x.y==y.y&&x.group==y.group&&
                        x.g1==y.g1&&x.connected_to_previous==y.connected_to_previous;});
            if(same)++out.equal_xy_layers;
            else{++out.different_xy_layers;if(!out.first_different_layer)out.first_different_layer=i+1;}
        }
    }
    if(!stage(2000,1,1))out.canceled=true;
    return out;
}
} // namespace Slic3r
