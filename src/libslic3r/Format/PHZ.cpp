#include "PHZ.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <fstream>
#include <stdexcept>
namespace Slic3r {
namespace {
constexpr uint32_t phz_magic=0x9fda83ae;
constexpr size_t header_size=216,layer_record_size=36,preview_record_size=32;
constexpr uint64_t max_pixels=120000000,max_file=1000000000ULL,max_payload=256000000,max_decoded=256ULL*1024*1024*1024;
constexpr uint32_t max_layers=20000;
void require(bool ok,const char* message){if(!ok)throw std::runtime_error(message);}
uint16_t le16(const uint8_t* p){return uint16_t(p[0])|uint16_t(uint16_t(p[1])<<8);}
uint32_t le32(const uint8_t* p){return uint32_t(p[0])|(uint32_t(p[1])<<8)|(uint32_t(p[2])<<16)|(uint32_t(p[3])<<24);}
float lefloat(const uint8_t* p){const uint32_t bits=le32(p);float f;std::memcpy(&f,&bits,4);return f;}
void read_at(std::ifstream& in,uint64_t offset,uint8_t* data,size_t size,uint64_t limit){
    require(offset<=limit && uint64_t(size)<=limit-offset,"PHZ section exceeds file bounds.");
    in.seekg(std::streamoff(offset));require(bool(in),"Cannot seek PHZ data.");
    in.read(reinterpret_cast<char*>(data),std::streamsize(size));
    require(in && size_t(in.gcount())==size,"Truncated PHZ section.");
}
struct PhzSectionRange {uint64_t a,b;bool layer=false;};
void add_range(std::vector<PhzSectionRange>& ranges,uint64_t offset,uint64_t size,uint64_t file,bool layer=false){
    require(size && offset<=file && size<=file-offset,"PHZ offset or size exceeds file bounds.");
    ranges.push_back({offset,offset+size,layer});
}
void verify_ranges(std::vector<PhzSectionRange>& ranges) {
    std::sort(ranges.begin(),ranges.end(),[](const auto& a,const auto& b){return a.a<b.a||(a.a==b.a&&a.b<b.b);});
    for(size_t i=1;i<ranges.size();++i){
        const auto& a=ranges[i-1];const auto& b=ranges[i];
        if(a.b>b.a)require(a.layer && b.layer && a.a==b.a && a.b==b.b,"PHZ metadata or payload ranges overlap.");
    }
}
void decode_runs(const std::vector<uint8_t>& data,uint64_t expected,PhzLayerInfo& info,std::vector<uint8_t>* pixels) {
    info.black=info.gray=info.white=0;
    uint64_t fingerprint=14695981039346656037ULL;
    // Only a change fingerprint, not a manufacturer stored checksum.
    for(uint8_t b:data){fingerprint^=b;fingerprint*=1099511628211ULL;}
    info.fingerprint=fingerprint;
    if(pixels){pixels->clear();pixels->reserve(size_t(expected));}
    bool has_color=false;uint8_t color=0;uint64_t written=0;
    for(uint8_t code:data) {
        uint64_t repeat=1;
        if(code&0x80) {
            has_color=true;
            // PHZ uses the low bit of its seven-bit value when expanding
            // brightness; actual decoder treats values >=252 as full white.
            const unsigned expanded=((code&127)<<1)|(code&1);
            color=expanded>=252?255:uint8_t(expanded);
        }else {
            require(has_color && code>0,"PHZ run has no preceding color or is empty.");
            repeat=code;
        }
        require(written<=expected && repeat<=expected-written,"PHZ run exceeds image bounds.");
        written+=repeat;
        if(!color)info.black+=repeat;else if(color==255)info.white+=repeat;else info.gray+=repeat;
        if(pixels)pixels->insert(pixels->end(),size_t(repeat),color);
    }
    require(written==expected,"PHZ RLE does not fill the complete image.");
}
PhzLayerInfo layer_record(std::ifstream& in,const PhzInspection& result,size_t index){
    std::array<uint8_t,layer_record_size> d{};
    read_at(in,uint64_t(result.layer_table)+index*d.size(),d.data(),d.size(),result.file_size);
    PhzLayerInfo info;info.z=lefloat(d.data());info.exposure=lefloat(d.data()+4);info.light_off=lefloat(d.data()+8);
    info.offset=le32(d.data()+12);info.size=le32(d.data()+16);
    require(le32(d.data()+20)==0,"Paged PHZ layer records are not supported.");
    require(std::isfinite(info.z)&&info.z>=0&&info.z<=result.platform_z+.01f&&
        std::isfinite(info.exposure)&&info.exposure>=0&&std::isfinite(info.light_off)&&info.light_off>=0,
        "Invalid PHZ layer height or timing.");
    require(info.size>0 && info.size<=max_payload && uint64_t(info.size)<=uint64_t(result.width)*result.height &&
        info.offset<=result.file_size && uint64_t(info.size)<=result.file_size-info.offset,"Invalid PHZ layer payload range.");
    return info;
}
void verify_preview(std::ifstream& in,uint64_t offset,uint64_t file,std::vector<PhzSectionRange>& ranges){
    if(!offset)return;
    std::array<uint8_t,preview_record_size> header{};
    read_at(in,offset,header.data(),header.size(),file);
    add_range(ranges,offset,header.size(),file);
    const uint64_t pixels=uint64_t(le32(header.data()))*le32(header.data()+4);
    const uint64_t data_offset=le32(header.data()+8),size=le32(header.data()+12);
    require(pixels>0 && pixels<=4000000 && size>0 && size%2==0 && size<=pixels*4,"Invalid PHZ thumbnail dimensions or length.");
    add_range(ranges,data_offset,size,file);
    std::vector<uint8_t> data(static_cast<size_t>(size));read_at(in,data_offset,data.data(),data.size(),file);
    uint64_t written=0;
    for(size_t i=0;i<data.size();){
        const uint16_t tag=le16(data.data()+i);i+=2;uint64_t count=1;
        if(tag&32){
            require(i+2<=data.size(),"Truncated PHZ thumbnail run.");
            const uint16_t run=le16(data.data()+i);i+=2;
            require((run&0xf000)==0x3000,"Invalid PHZ thumbnail run prefix.");
            count+=run&0xfff;
        }
        require(written<=pixels && count<=pixels-written,"PHZ thumbnail pixel overrun.");
        written+=count;
    }
    require(written==pixels,"PHZ thumbnail pixel count mismatch.");
}
}
PhzInspection inspect_phz_v2(const std::string& filename,const std::function<bool(size_t,size_t)>& progress)
{
    const auto path=std::filesystem::u8path(filename);
    PhzInspection r;r.file_size=std::filesystem::file_size(path);r.modified=std::filesystem::last_write_time(path);
    require(r.file_size>=header_size+layer_record_size+1&&r.file_size<=max_file,"PHZ file size exceeds inspection limit.");
    std::ifstream in(path,std::ios::binary);require(bool(in),"Cannot open PHZ file.");
    std::array<uint8_t,header_size> h{};read_at(in,0,h.data(),h.size(),r.file_size);
    require(le32(h.data())==phz_magic&&le32(h.data()+4)==2,"Only PHZ version 2 is supported.");
    require(le32(h.data()+88)==0,"Encrypted PHZ files are not supported.");
    require(le32(h.data()+56)==1&&le32(h.data()+52)<=1&&le16(h.data()+60)<=255&&le16(h.data()+62)<=255,
        "Invalid or unsupported PHZ image flags.");
    r.width=le32(h.data()+24);r.height=le32(h.data()+28);r.layer_table=le32(h.data()+36);r.layer_count=le32(h.data()+40);
    r.mirrored=le32(h.data()+52)!=0;
    r.layer_height=lefloat(h.data()+8);r.platform_x=lefloat(h.data()+76);r.platform_y=lefloat(h.data()+80);r.platform_z=lefloat(h.data()+84);
    for(float d:{r.layer_height,r.platform_x,r.platform_y,r.platform_z})require(std::isfinite(d)&&d>0.f,"Invalid PHZ physical dimensions.");
    for(size_t off:{12u,16u,72u,92u,96u,108u,112u,116u,120u,124u,128u,132u,136u})
        require(std::isfinite(lefloat(h.data()+off))&&lefloat(h.data()+off)>=0.f,"Invalid PHZ physical metadata.");
    require(le32(h.data()+20)<=r.layer_count && le32(h.data()+100)<=r.layer_count,"Invalid PHZ bottom layer count.");
    const uint64_t pixels=uint64_t(r.width)*r.height;
    require(pixels>0&&pixels<=max_pixels&&r.layer_count>0&&r.layer_count<=max_layers&&pixels<=max_decoded/r.layer_count,
        "PHZ image resolution or layer count exceeds limits.");
    std::vector<PhzSectionRange> ranges;ranges.reserve(size_t(r.layer_count)+8);
    add_range(ranges,0,header_size,r.file_size);
    add_range(ranges,r.layer_table,uint64_t(r.layer_count)*layer_record_size,r.file_size);
    const auto name_offset=le32(h.data()+144),name_size=le32(h.data()+148);
    if(name_offset||name_size) {
        require(name_offset&&name_size&&name_size<=1024,"Invalid PHZ machine name range.");
        add_range(ranges,name_offset,name_size,r.file_size);
        std::vector<uint8_t> name(name_size);read_at(in,name_offset,name.data(),name.size(),r.file_size);
        for(uint8_t c:name)require(c>=32&&c<127,"Unsupported PHZ machine name encoding.");
        r.machine.assign(name.begin(),name.end());
    }
    for(size_t field:{32u,44u})if(const auto offset=le32(h.data()+field)){
        verify_preview(in,offset,r.file_size,ranges);++r.previews;
    }
    uint64_t work=0;std::vector<PhzLayerInfo> records;records.reserve(r.layer_count);
    for(size_t i=0;i<r.layer_count;++i) {
        auto layer=layer_record(in,r,i);
        if(!records.empty())require(layer.z+1.e-6f>=records.back().z,"PHZ layer Z is not ordered.");
        work+=layer.size;require(work<=max_file,"PHZ total encoded inspection work limit exceeded.");
        add_range(ranges,layer.offset,layer.size,r.file_size,true);records.push_back(layer);
    }
    verify_ranges(ranges);r.layers.reserve(r.layer_count);
    for(size_t i=0;i<records.size();++i) {
        if(progress&&!progress(i,records.size())){r.canceled=true;return r;}
        auto layer=records[i];
        std::vector<uint8_t> bytes(layer.size);read_at(in,layer.offset,bytes.data(),bytes.size(),r.file_size);
        decode_runs(bytes,pixels,layer,nullptr);r.black+=layer.black;r.gray+=layer.gray;r.white+=layer.white;r.layers.push_back(layer);
    }
    require(std::filesystem::file_size(path)==r.file_size&&std::filesystem::last_write_time(path)==r.modified,"PHZ file changed during inspection.");
    if(progress&&!progress(records.size(),records.size()))r.canceled=true;
    return r;
}
PhzLayerImage read_phz_v2_layer(const std::string& filename,const PhzInspection& r,size_t index)
{
    const auto path=std::filesystem::u8path(filename);
    require(!r.canceled&&r.layers.size()==r.layer_count&&index<r.layers.size(),"Incomplete PHZ inspection or invalid layer.");
    require(std::filesystem::file_size(path)==r.file_size&&std::filesystem::last_write_time(path)==r.modified,"PHZ file changed after inspection.");
    std::ifstream in(path,std::ios::binary);require(bool(in),"Cannot open PHZ file.");
    auto layer=layer_record(in,r,index);const auto& old=r.layers[index];
    require(layer.offset==old.offset&&layer.size==old.size&&layer.z==old.z&&layer.exposure==old.exposure&&layer.light_off==old.light_off,
        "PHZ layer record changed.");
    std::vector<uint8_t> bytes(layer.size);read_at(in,layer.offset,bytes.data(),bytes.size(),r.file_size);
    PhzLayerImage image;image.width=r.width;image.height=r.height;
    decode_runs(bytes,uint64_t(r.width)*r.height,layer,&image.pixels);
    require(layer.fingerprint==old.fingerprint&&layer.black==old.black&&layer.gray==old.gray&&layer.white==old.white,
        "PHZ exposure data changed after inspection.");
    return image;
}
} // namespace Slic3r
