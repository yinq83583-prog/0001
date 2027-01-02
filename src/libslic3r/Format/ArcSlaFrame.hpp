#pragma once
// Template-bound ARC lexical framing. Source control lines remain literal.
// No assertion of device semantics, compatibility, or calibrated coordinates.
#include "ArcSlaJob.hpp"
#include "ArcSlaDraft.hpp"
#include <algorithm>
#include <array>
#include <charconv>
#include <fstream>
#include <string_view>
namespace Slic3r {
struct ArcFrameXY {
    bool valid=false,g1=false;
    std::string reference_suffix;
    double x=0.,y=0.;
};
inline std::string_view arc_frame_text(std::string_view s){
    while(!s.empty()&&(s.back()=='\n'||s.back()=='\r'))s.remove_suffix(1);
    return s;
}
inline double arc_frame_decimal(std::string_view s){
    double v=0.;const auto r=std::from_chars(s.data(),s.data()+s.size(),v,std::chars_format::general);
    if(s.empty()||r.ec!=std::errc()||r.ptr!=s.data()+s.size()||!std::isfinite(v)||std::abs(v)>1000000.)
        throw std::runtime_error("Unsupported numeric token in original ARC frame.");
    return v;
}
inline ArcFrameXY arc_frame_xy(std::string_view s){
    s=arc_frame_text(s);ArcFrameXY out;
    if(s.rfind("G0 X",0)!=0&&s.rfind("G1 X",0)!=0)return out;
    std::istringstream in{std::string(s)};in.imbue(std::locale::classic());std::string g,x,y,e,f,other;
    if(!(in>>g>>x>>y)||x.size()<2||y.size()<2||x.front()!='X'||y.front()!='Y')throw std::runtime_error("Unsupported ARC XY template record.");
    out.g1=g=="G1";out.x=arc_frame_decimal(std::string_view(x).substr(1));out.y=arc_frame_decimal(std::string_view(y).substr(1));out.valid=true;
    if(in>>e){
        if(!(in>>f)||e.size()<2||f.size()<2||e.front()!='E'||f.front()!='F'||(in>>other))
            throw std::runtime_error("Unsupported ARC template E/F syntax.");
        arc_frame_decimal(std::string_view(e).substr(1));arc_frame_decimal(std::string_view(f).substr(1));
        const auto pos=s.find(" E");if(pos==std::string_view::npos||s.substr(pos)!=(" "+e+" "+f))
            throw std::runtime_error("Unsupported ARC template token spacing.");
        out.reference_suffix=std::string(s.substr(pos));
    }
    return out;
}
struct ArcFrameGroup {
    std::string label, start_reference, first_scan_reference, original, separator, label_line,newline;
    size_t raw_xy=0;
};
struct ArcFrameLayer {
    std::string prefix,suffix;std::optional<double> raw_z;
    std::vector<ArcFrameGroup> groups;
    size_t xy_records=0;
    std::string reconstruct_original()const{std::string out=prefix;for(const auto& g:groups)out+=g.original+g.separator;out+=suffix;return out;}
};
inline ArcFrameLayer parse_arc_frame_layer(const std::string& bytes,uint32_t physical_index)
{
    if(bytes.empty()||bytes.size()>32ULL*1024*1024)throw std::runtime_error("ARC frame layer exceeds inspection budget.");
    std::vector<std::string_view> lines;std::string_view whole(bytes);
    size_t pos=0;while(pos<whole.size()){const auto end=whole.find('\n',pos);const auto n=end==std::string_view::npos?whole.size()-pos:end-pos+1;
        lines.push_back(whole.substr(pos,n));pos+=n;}
    if(lines.empty()||arc_frame_text(lines[0])!=(";LAYER:"+std::to_string(physical_index)))throw std::runtime_error("Unsupported ARC frame layer marker.");
    size_t first=lines.size(),last=0;std::vector<size_t> labels;ArcFrameLayer layer;
    for(size_t i=1;i<lines.size();++i){
        const auto text=arc_frame_text(lines[i]);
        if(arc_frame_xy(lines[i]).valid){first=std::min(first,i);last=i;++layer.xy_records;}
        if(text.rfind(";TYPE:",0)==0)labels.push_back(i);
    }
    if(first==lines.size()||labels.empty()||labels.front()!=first+1||labels.back()>last||labels.size()>4096)
        throw std::runtime_error("Original ARC frame requires typed scan groups with explicit starts.");
    auto append=[](std::string& out,std::string_view line){out.append(line.data(),line.size());};
    for(size_t i=0;i<first;++i){append(layer.prefix,lines[i]);const auto text=arc_frame_text(lines[i]);if(text.rfind("G0 F",0)==0){
        const auto z=text.find(" Z");if(z!=std::string_view::npos){const auto value=text.substr(z+2);layer.raw_z=arc_frame_decimal(value);}
    }}
    for(size_t i=last+1;i<lines.size();++i)append(layer.suffix,lines[i]);
    for(size_t k=0;k<labels.size();++k){
        const size_t at=labels[k],begin=at-1,limit=k+1<labels.size()?labels[k+1]-1:last+1;
        if(at+1>=limit||begin<first)throw std::runtime_error("Empty or overlapping ARC template group.");
        ArcFrameGroup group;group.label=std::string(arc_frame_text(lines[at]).substr(6));group.label_line=std::string(lines[at]);
        if(group.label!="WALL-INNER"&&group.label!="WALL-OUTER"&&group.label!="FILL")throw std::runtime_error("Unsupported original ARC path label.");
        const auto first_record=arc_frame_xy(lines[begin]);const auto first_scan=arc_frame_xy(lines[at+1]);
        if(!first_record.valid||first_record.g1||!first_scan.valid||!first_scan.g1)
            throw std::runtime_error("Unsupported ARC template start/first scan arrangement.");
        group.start_reference=first_record.reference_suffix;group.first_scan_reference=first_scan.reference_suffix;
        group.newline=lines[begin].size()>=2&&lines[begin].substr(lines[begin].size()-2)=="\r\n"?"\r\n":"\n";
        append(group.original,lines[begin]);append(group.original,lines[at]);group.raw_xy=1;
        bool separator=false;
        for(size_t i=at+1;i<limit;++i){
            const auto r=arc_frame_xy(lines[i]);if(r.valid){
                if(separator||(i!=at+1&&!r.reference_suffix.empty()))throw std::runtime_error("Unverified ARC interleaved reference or stage pattern.");
                append(group.original,lines[i]);++group.raw_xy;
            }else{
                if(separator||arc_frame_text(lines[i])!="G6 Y"||i+1!=limit)
                    throw std::runtime_error("Unverified ARC command inside geometry block.");
                separator=true;append(group.separator,lines[i]);
            }
        }
        layer.groups.push_back(std::move(group));
    }
    size_t records=0;for(const auto& g:layer.groups)records+=g.raw_xy;
    if(records!=layer.xy_records||layer.reconstruct_original()!=bytes)throw std::runtime_error("ARC source frame roundtrip mismatch.");
    return layer;
}
inline uint64_t arc_frame_hash(uint64_t h,std::string_view bytes){for(unsigned char c:bytes){h^=c;h*=1099511628211ULL;}return h;}
inline std::string read_arc_frame_window(const std::string& filename,const ArcSlaJobInspection& inspected,uint64_t start,uint64_t end)
{
    const auto p=std::filesystem::u8path(filename);
    if(end<start||end>inspected.file_size||end-start>32ULL*1024*1024||
       std::filesystem::file_size(p)!=inspected.file_size||std::filesystem::last_write_time(p)!=inspected.modified)
        throw std::runtime_error("Original ARC template changed or window exceeds inspection budget.");
    std::ifstream in(p,std::ios::binary);in.seekg(std::streamoff(start));std::string bytes(size_t(end-start),'\0');
    if(!in||!in.read(bytes.data(),std::streamsize(bytes.size())))throw std::runtime_error("Cannot read original ARC frame window.");
    return bytes;
}
inline ArcFrameLayer inspect_arc_frame_layer(const std::string& filename,const ArcSlaJobInspection& inspected,size_t index)
{
    if(inspected.canceled||index>=inspected.layers.size())throw std::runtime_error("Invalid original frame selection.");
    const auto& src=inspected.layers[index];const auto bytes=read_arc_frame_window(filename,inspected,src.start_offset,src.end_offset);
    if(arc_frame_hash(14695981039346656037ULL,bytes)!=src.fingerprint)throw std::runtime_error("Original ARC frame fingerprint changed.");
    const auto result=parse_arc_frame_layer(bytes,src.layer);
    if(result.xy_records!=src.xy_records)throw std::runtime_error("Original ARC frame XY count disagrees with inspection.");
    return result;
}
struct ArcFrameDraftGroup {std::string label;std::vector<std::array<double,4>> segments;};
inline std::string recompose_arc_frame_layer(const ArcFrameLayer& frame,const std::vector<ArcFrameDraftGroup>& target,
    const ArcDraftConfig& config,double top_mm,double z_offset)
{
    validate_arc_draft_config(config);
    if(!frame.raw_z||!std::isfinite(top_mm)||!std::isfinite(z_offset)||
       std::abs(*frame.raw_z-(top_mm+z_offset))>0.000500001)
        throw std::runtime_error("ARC template raw Z does not match the explicit physical layer schedule.");
    if(target.size()!=frame.groups.size())throw std::runtime_error("ARC template geometry group count does not match native layer.");
    auto raw=[&](double x,double y){
        const double rx=x*config.scale+config.offset_x,ry=y*config.scale+config.offset_y;
        if(!std::isfinite(rx)||!std::isfinite(ry)||rx<0.||ry<0.||rx>config.width||ry>config.height)
            throw std::runtime_error("Native ARC template geometry exceeds explicit raw bounds.");
        const auto ix=std::llround(rx*1000.),iy=std::llround(ry*1000.);
        if(ix/1000.>config.width||iy/1000.>config.height)throw std::runtime_error("Rounded ARC template coordinate exceeds raw bounds.");
        return std::make_pair(ix,iy);
    };
    std::ostringstream out;out.imbue(std::locale::classic());out<<std::fixed<<std::setprecision(3)<<frame.prefix;
    size_t visits=0;
    for(size_t i=0;i<target.size();++i){
        const auto& src=frame.groups[i];const auto& dst=target[i];
        if(src.label!=dst.label||dst.segments.empty())throw std::runtime_error("ARC template geometry group order does not match native layer.");
        for(size_t k=0;k<dst.segments.size();++k){
            if(++visits>100000)throw std::runtime_error("ARC frame scan visits exceed per-layer budget.");
            const auto& s=dst.segments[k];const auto a=raw(s[0],s[1]),b=raw(s[2],s[3]);
            if(a==b)throw std::runtime_error("ARC template candidate contains a collapsed raw-precision segment; only offline scan draft supports this.");
            out<<"G0 X"<<a.first/1000.<<" Y"<<a.second/1000.;
            if(k==0)out<<src.start_reference;
            out<<src.newline;if(k==0)out<<src.label_line;
            out<<"G1 X"<<b.first/1000.<<" Y"<<b.second/1000.;
            if(k==0)out<<src.first_scan_reference;
            out<<src.newline;
        }
        out<<src.separator;
    }
    out<<frame.suffix;return out.str();
}
inline bool arc_frame_controls_equal(const ArcFrameLayer& a,const ArcFrameLayer& b){
    if(a.prefix!=b.prefix||a.suffix!=b.suffix||a.groups.size()!=b.groups.size())return false;
    for(size_t i=0;i<a.groups.size();++i){
        const auto& x=a.groups[i];const auto& y=b.groups[i];
        if(x.label_line!=y.label_line||x.start_reference!=y.start_reference||x.first_scan_reference!=y.first_scan_reference||x.separator!=y.separator)return false;
    }return true;
}

inline bool arc_frame_geometry_equal(const ArcFrameLayer& generated,const std::vector<ArcFrameDraftGroup>& target,const ArcDraftConfig& config)
{
    if(generated.groups.size()!=target.size())return false;
    for(size_t i=0;i<target.size();++i){
        const auto& g=generated.groups[i];const auto& expected=target[i];if(g.label!=expected.label)return false;
        size_t record=0;std::istringstream lines(g.original);std::string line;
        while(std::getline(lines,line)){
            const auto p=arc_frame_xy(line);if(!p.valid)continue;
            if(record>=2*expected.segments.size()||p.g1!=bool(record%2))return false;
            const auto& s=expected.segments[record/2];const size_t index=record%2?2:0;
            const auto x=std::llround((s[index]*config.scale+config.offset_x)*1000.);
            const auto y=std::llround((s[index+1]*config.scale+config.offset_y)*1000.);
            if(std::llround(p.x*1000.)!=x||std::llround(p.y*1000.)!=y)return false;
            ++record;
        }
        if(record!=2*expected.segments.size())return false;
    }return true;
}

}
