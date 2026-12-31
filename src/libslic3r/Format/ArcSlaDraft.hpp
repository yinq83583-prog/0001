#pragma once
// Offline ARC lexical scan draft. Never a complete printer job: no machine
// initialization, calibration, Z/auxiliary controls or terminal record emitted.
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <limits>
#include <locale>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>
#include <utility>
namespace Slic3r {
struct ArcDraftRawPair {unsigned e=0,f=1;bool operator==(const ArcDraftRawPair& b)const{return e==b.e&&f==b.f;}};
struct ArcDraftConfig {
    double scale=1.,offset_x=0.,offset_y=0.,width=130.,height=130.;
    // Explicit reference tokens, not calibrated power or speed units.
    ArcDraftRawPair first{40,1000},contour{20,500},fill{30,1000};
    std::optional<ArcDraftRawPair> short_fill;
};
enum class ArcDraftRole { Contour, Fill, ShortFill };
struct ArcDraftLayerEvidence {size_t visits=0,xy_records=0,groups=0,collapsed_visits=0;uint64_t digest=14695981039346656037ULL;double top_mm=0.,height_mm=0.;};
inline void arc_draft_hash_record(uint64_t& hash,int64_t x,int64_t y,bool g1,size_t group)
{
    for(uint64_t v:{static_cast<uint64_t>(x),static_cast<uint64_t>(y),uint64_t(g1),static_cast<uint64_t>(group)})
        for(unsigned i=0;i<8;++i){hash^=(v>>(8*i))&255;hash*=1099511628211ULL;}
}
inline void validate_arc_draft_config(const ArcDraftConfig& c)
{
    if(!std::isfinite(c.scale)||c.scale<=0.||c.scale>1000.||!std::isfinite(c.offset_x)||!std::isfinite(c.offset_y)||
       !std::isfinite(c.width)||!std::isfinite(c.height)||c.width<=0.||c.height<=0.||c.width>1000000.||c.height>1000000.)
        throw std::runtime_error("Invalid explicit ARC raw coordinate mapping.");
    auto valid=[](const ArcDraftRawPair& p){return p.e<=1000000&&p.f>0&&p.f<=1000000;};
    if(!valid(c.first)||!valid(c.contour)||!valid(c.fill)||(c.short_fill&&!valid(*c.short_fill)))
        throw std::runtime_error("Invalid explicit ARC E/F reference tokens.");
}
class ArcScanDraftWriter {
    ArcDraftConfig m_config;size_t m_expected=0,m_visits=0;
    std::ostringstream m_out;std::vector<ArcDraftLayerEvidence> m_layers;
    bool m_contour=false,m_have_group=false,m_finished=false;
    std::optional<ArcDraftRawPair> m_pair;
    std::pair<int64_t,int64_t> raw(double x,double y)const {
        const double rx=x*m_config.scale+m_config.offset_x,ry=y*m_config.scale+m_config.offset_y;
        if(!std::isfinite(rx)||!std::isfinite(ry)||rx<0.||ry<0.||rx>m_config.width||ry>m_config.height)
            throw std::runtime_error("ARC draft geometry exceeds explicit raw coordinate bounds.");
        const auto ix=std::llround(rx*1000.),iy=std::llround(ry*1000.);
        if(double(ix)/1000.>m_config.width||double(iy)/1000.>m_config.height)
            throw std::runtime_error("Rounded ARC raw coordinate exceeds explicit bounds.");
        return {ix,iy};
    }
    void record(std::pair<int64_t,int64_t> p,bool g1,const std::optional<ArcDraftRawPair>& pair={}){
        m_out<<(g1?"G1 X":"G0 X")<<double(p.first)/1000.<<" Y"<<double(p.second)/1000.;
        if(pair)m_out<<" E"<<pair->e<<" F"<<pair->f;
        m_out<<'\n';auto& row=m_layers.back();++row.xy_records;
        arc_draft_hash_record(row.digest,p.first,p.second,g1,row.groups);
    }
public:
    ArcScanDraftWriter(size_t layers,const ArcDraftConfig& config):m_config(config),m_expected(layers){
        validate_arc_draft_config(config);
        if(!layers||layers>12000)throw std::runtime_error("Invalid ARC draft layer count.");
        m_out.imbue(std::locale::classic());m_out<<";ENTROPY_OFFLINE_SCAN_DRAFT_ONLY_NOT_A_PRINTER_JOB\nG5 L"<<layers<<'\n'<<std::fixed<<std::setprecision(3);
    }
    void begin_layer(double top,double thickness){
        if(m_finished||m_layers.size()>=m_expected||!std::isfinite(top)||!std::isfinite(thickness)||top<=0.||thickness<=0.||
           (!m_layers.empty()&&top<=m_layers.back().top_mm))
            throw std::runtime_error("Invalid ARC draft physical layer schedule.");
        ArcDraftLayerEvidence row;row.top_mm=top;row.height_mm=thickness;m_layers.push_back(row);
        m_out<<";LAYER:"<<m_layers.size()<<'\n';begin_pass();
    }
    void begin_pass(){m_have_group=false;m_pair.reset();}
    void add(double x0,double y0,double x1,double y1,ArcDraftRole role){
        if(m_finished||m_layers.empty()||m_visits>=1000000||m_layers.back().visits>=100000)
            throw std::runtime_error("ARC draft scan budget exceeded.");
        const auto a=raw(x0,y0),b=raw(x1,y1);
        if(a==b)++m_layers.back().collapsed_visits; // retained for audit, never silently omitted
        const bool contour=role==ArcDraftRole::Contour;
        if(!m_have_group||m_contour!=contour){
            if(m_layers.back().groups>=4096)throw std::runtime_error("ARC draft group budget exceeded.");
            m_have_group=true;m_contour=contour;m_pair.reset();++m_layers.back().groups;
            m_out<<(contour?";TYPE:WALL-OUTER\n":";TYPE:FILL\n");
        }
        const auto p=m_layers.size()==1?m_config.first:contour?m_config.contour:
            role==ArcDraftRole::ShortFill&&m_config.short_fill?*m_config.short_fill:m_config.fill;
        // Every neutral segment starts independently. Never bridge gaps or holes.
        record(a,false);record(b,true,(!m_pair||!(*m_pair==p))?std::optional<ArcDraftRawPair>(p):std::nullopt);
        m_pair=p;++m_visits;++m_layers.back().visits;
    }
    std::string finish(){
        if(m_finished||m_layers.size()!=m_expected||!m_visits)throw std::runtime_error("Incomplete ARC offline scan draft.");
        m_finished=true;m_out<<";END_OFFLINE_SCAN_DRAFT_NO_DEVICE_TERMINAL\n";
        auto text=m_out.str();if(text.size()>150ULL*1024*1024)throw std::runtime_error("ARC draft payload exceeds byte budget.");
        return text;
    }
    size_t visits()const{return m_visits;}
    const std::vector<ArcDraftLayerEvidence>& layers()const{return m_layers;}
};
}
