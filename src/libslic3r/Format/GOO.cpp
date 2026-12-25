#include "GOO.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <fstream>
#include <stdexcept>

namespace Slic3r {
namespace {
constexpr size_t header_size=195477,layer_definition_size=70,footer_size=11;
constexpr uint64_t max_pixels=120000000,max_payload=256000000,max_work=1000000000ULL;
constexpr uint32_t max_layers=20000;
constexpr std::array<uint8_t,8> magic={7,0,0,0,0x44,0x4c,0x50,0};
void require(bool ok,const char* reason){if(!ok)throw std::runtime_error(reason);}
uint16_t be16(const uint8_t* p){return uint16_t(uint16_t(p[0])<<8|p[1]);}
uint32_t be32(const uint8_t* p){return uint32_t(p[0])<<24|uint32_t(p[1])<<16|uint32_t(p[2])<<8|uint32_t(p[3]);}
float befloat(const uint8_t* p){
    static_assert(sizeof(float)==4);
    const uint32_t bits=be32(p);float value;std::memcpy(&value,&bits,sizeof(value));return value;
}
bool delimiter(const uint8_t* p){return p[0]==13 && p[1]==10;}
void read_exact(std::ifstream& in,uint8_t* dest,size_t bytes){
    in.read(reinterpret_cast<char*>(dest),std::streamsize(bytes));
    require(in && size_t(in.gcount())==bytes,"Truncated GOO file.");
}
std::string fixed_string(const uint8_t* p,size_t n) {
    std::string result;
    for(size_t i=0;i<n && p[i];++i)
        result.push_back(p[i]>=32 && p[i]<127?char(p[i]):'?');
    return result;
}
void inspect_rle(const std::vector<uint8_t>& payload,uint64_t expected,GooLayerInfo& info,std::vector<uint8_t>* pixels) {
    require(payload.size()>=3 && payload.front()==0x55,"Invalid GOO layer magic or size.");
    const size_t end=payload.size()-1;
    unsigned sum=0;
    for(size_t i=1;i<end;++i)sum=(sum+payload[i])&255;
    require(payload.back()==uint8_t(255-sum),"GOO layer checksum mismatch.");
    info.checksum=payload.back();info.black=info.gray=info.white=0;
    size_t i=1;uint64_t written=0;int color=0;
    if(pixels){pixels->clear();pixels->reserve(size_t(expected));}
    auto byte=[&](){require(i<end,"Truncated GOO RLE chunk.");return unsigned(payload[i++]);};
    while(i<end) {
        const unsigned tag=byte(),type=tag>>6,len=(tag>>4)&3,nibble=tag&15;
        uint64_t run=0;
        if(type==2) {
            color+=(tag&32)?-int(nibble):int(nibble);
            require(color>=0 && color<=255,"GOO differential grayscale value out of range.");
            run=(tag&16)?byte():1;
        } else {
            color=type==0?0:(type==3?255:int(byte()));
            require(type!=1 || (color>0 && color<255),"Invalid GOO explicit grayscale chunk.");
            uint64_t high=0;
            for(unsigned k=0;k<len;++k)high=(high<<8)|byte();
            run=(high<<4)|nibble;
        }
        require(run>0 && written<=expected && run<=expected-written,"GOO layer RLE exceeds image bounds or has a zero run.");
        written+=run;
        if(color==0)info.black+=run;else if(color==255)info.white+=run;else info.gray+=run;
        if(pixels)pixels->insert(pixels->end(),size_t(run),uint8_t(color));
    }
    require(written==expected,"GOO layer RLE does not fill image.");
}
GooLayerInfo parse_definition(const std::array<uint8_t,layer_definition_size>& d,const GooInspection& result) {
    require(be16(d.data())<=1 && be16(d.data()+62)<=255 && delimiter(d.data()+64),"Invalid GOO layer definition.");
    for(size_t off=2;off<62;off+=4) {
        const float x=befloat(d.data()+off);
        require(std::isfinite(x) && x>=0.f,"Invalid GOO layer numeric field.");
    }
    GooLayerInfo info;
    info.z=befloat(d.data()+6);info.exposure=befloat(d.data()+10);
    info.encoded_size=be32(d.data()+66);
    require(info.z<=result.platform_z+.01f && info.encoded_size>=3 &&
        info.encoded_size<=max_payload &&
        uint64_t(info.encoded_size)<=uint64_t(result.width)*result.height*5+2,
        "GOO layer position or encoded length out of bounds.");
    return info;
}
} // namespace

GooInspection inspect_goo_file(const std::string& path,const std::function<bool(size_t,size_t)>& progress)
{
    const auto filename=std::filesystem::u8path(path);
    GooInspection result;
    result.file_size=std::filesystem::file_size(filename);
    result.modified=std::filesystem::last_write_time(filename);
    require(result.file_size>=header_size+layer_definition_size+3+2+footer_size,"GOO file is too short.");
    require(result.file_size<=max_work,"GOO archive exceeds the inspection work limit.");
    std::ifstream in(filename,std::ios::binary);require(bool(in),"Cannot open GOO file.");
    std::vector<uint8_t> header(header_size);read_exact(in,header.data(),header.size());
    result.version=fixed_string(header.data(),4);
    require(result.version=="V3.0" && std::equal(magic.begin(),magic.end(),header.begin()+4),
        "Unsupported GOO version or invalid file magic.");
    require(delimiter(header.data()+27106) && delimiter(header.data()+195308),"Invalid GOO preview delimiter.");
    require(be32(header.data()+195470)==header_size && header[195474]==1,
        "Only canonical GOO V3.0 8-bit grayscale layout is supported.");
    result.machine=fixed_string(header.data()+92,32);
    result.declared_layers=be32(header.data()+195310);
    result.width=be16(header.data()+195314);result.height=be16(header.data()+195316);
    require(header[195318]<=1 && header[195319]<=1 && header[195340]<=1 && header[195445]<=1,
        "Invalid GOO header flags.");
    result.mirror_x=header[195318]!=0;result.mirror_y=header[195319]!=0;
    result.platform_x=befloat(header.data()+195320);result.platform_y=befloat(header.data()+195324);
    result.platform_z=befloat(header.data()+195328);result.layer_height=befloat(header.data()+195332);
    const uint64_t expected=uint64_t(result.width)*result.height;
    require(expected>0 && expected<=max_pixels && result.declared_layers>0 && result.declared_layers<=max_layers &&
        uint64_t(result.declared_layers)*(layer_definition_size+5)+header_size+footer_size<=result.file_size,
        "GOO image or layer count exceeds limits.");
    for(size_t off:{195320u,195324u,195328u,195332u})
        require(std::isfinite(befloat(header.data()+off)) && befloat(header.data()+off)>0.f,"Invalid GOO platform or layer height.");
    for(size_t off:{195336u,195341u,195345u,195349u,195353u,195357u,195361u,195365u,195369u,
        195377u,195381u,195385u,195389u,195393u,195397u,195401u,195405u,195409u,195413u,195417u,
        195421u,195425u,195429u,195433u,195437u,195450u,195454u,195458u})
        require(std::isfinite(befloat(header.data()+off)) && befloat(header.data()+off)>=0.f,"Invalid GOO header numeric field.");
    require(be16(header.data()+195441)<=255 && be16(header.data()+195443)<=255,"Invalid GOO light PWM.");
    result.layers.reserve(result.declared_layers);
    uint64_t position=header_size;
    for(size_t n=0;n<result.declared_layers;++n) {
        if(progress && !progress(n,result.declared_layers)){result.canceled=true;return result;}
        require(position<=result.file_size && result.file_size-position>=layer_definition_size+footer_size,"Truncated GOO layer header.");
        std::array<uint8_t,layer_definition_size> d{};read_exact(in,d.data(),d.size());position+=d.size();
        auto info=parse_definition(d,result);
        if(!result.layers.empty())require(info.z+1.e-6f>=result.layers.back().z,"GOO layer Z is not ordered.");
        info.offset=position;
        require(result.file_size-position>=uint64_t(info.encoded_size)+2+footer_size,"Truncated GOO layer payload.");
        std::vector<uint8_t> data(info.encoded_size);read_exact(in,data.data(),data.size());
        std::array<uint8_t,2> separator{};read_exact(in,separator.data(),2);
        require(delimiter(separator.data()),"Invalid GOO layer delimiter.");
        inspect_rle(data,expected,info,nullptr);
        position+=data.size()+2;
        result.black+=info.black;result.gray+=info.gray;result.white+=info.white;
        result.layers.push_back(info);
    }
    require(result.file_size-position==footer_size,"Invalid GOO footer length or trailing bytes.");
    std::array<uint8_t,footer_size> footer{};read_exact(in,footer.data(),footer.size());
    require(std::equal(magic.begin(),magic.end(),footer.begin()+3),"Invalid GOO footer magic.");
    require(std::filesystem::file_size(filename)==result.file_size && std::filesystem::last_write_time(filename)==result.modified,
        "GOO file changed during inspection.");
    if(progress && !progress(result.layers.size(),result.declared_layers))result.canceled=true;
    return result;
}

GooLayerImage read_goo_layer(const std::string& path,const GooInspection& result,size_t index)
{
    const auto filename=std::filesystem::u8path(path);
    require(!result.canceled && result.layers.size()==result.declared_layers && index<result.layers.size(),"GOO inspection is incomplete or layer number is invalid.");
    require(std::filesystem::file_size(filename)==result.file_size && std::filesystem::last_write_time(filename)==result.modified,"GOO file changed after inspection.");
    const auto& old=result.layers[index];
    std::ifstream in(filename,std::ios::binary);require(bool(in),"Cannot open GOO file.");
    require(old.offset>=header_size+layer_definition_size && old.offset<result.file_size,"Invalid GOO layer offset.");
    in.seekg(std::streamoff(old.offset-layer_definition_size));require(bool(in),"Cannot seek GOO layer.");
    std::array<uint8_t,layer_definition_size> d{};read_exact(in,d.data(),d.size());
    auto info=parse_definition(d,result);
    require(info.encoded_size==old.encoded_size && info.z==old.z && info.exposure==old.exposure,"GOO layer metadata changed.");
    std::vector<uint8_t> data(info.encoded_size);read_exact(in,data.data(),data.size());
    std::array<uint8_t,2> separator{};read_exact(in,separator.data(),2);require(delimiter(separator.data()),"Invalid GOO layer delimiter.");
    GooLayerImage image;image.width=result.width;image.height=result.height;
    inspect_rle(data,uint64_t(image.width)*image.height,info,&image.pixels);
    require(info.checksum==old.checksum && info.black==old.black && info.gray==old.gray && info.white==old.white,
        "GOO layer changed after inspection.");
    return image;
}
} // namespace Slic3r
