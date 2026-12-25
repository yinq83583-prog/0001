#include "CTB.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <fstream>
#include <stdexcept>
namespace Slic3r {
namespace {
constexpr uint32_t ctb_magic=0x12fd0086;
constexpr size_t header_size=112,layer_record_size=36,preview_record_size=32;
constexpr uint64_t max_pixels=120000000,max_file=1000000000ULL,max_payload=256000000,max_decoded=256ULL*1024*1024*1024;
constexpr uint32_t max_layers=20000;
void require(bool ok,const char* message){if(!ok)throw std::runtime_error(message);}
uint16_t le16(const uint8_t* p){return uint16_t(p[0])|uint16_t(uint16_t(p[1])<<8);}
uint32_t le32(const uint8_t* p){return uint32_t(p[0])|(uint32_t(p[1])<<8)|(uint32_t(p[2])<<16)|(uint32_t(p[3])<<24);}
float lefloat(const uint8_t* p){const uint32_t bits=le32(p);float f;std::memcpy(&f,&bits,4);return f;}
void read_at(std::ifstream& in,uint64_t offset,uint8_t* data,size_t size,uint64_t limit){
    require(offset<=limit && uint64_t(size)<=limit-offset,"CTB section exceeds file bounds.");
    in.seekg(std::streamoff(offset));require(bool(in),"Cannot seek CTB data.");
    in.read(reinterpret_cast<char*>(data),std::streamsize(size));
    require(in && size_t(in.gcount())==size,"Truncated CTB section.");
}
struct Range {uint64_t a,b;bool layer=false;};
void add_range(std::vector<Range>& ranges,uint64_t offset,uint64_t size,uint64_t file,bool layer=false) {
    require(size && offset<=file && size<=file-offset,"CTB offset or size exceeds file bounds.");
    ranges.push_back({offset,offset+size,layer});
}
void verify_ranges(std::vector<Range>& ranges) {
    std::sort(ranges.begin(),ranges.end(),[](const auto& a,const auto& b){return a.a<b.a || (a.a==b.a && a.b<b.b);});
    for(size_t i=1;i<ranges.size();++i) {
        const auto& a=ranges[i-1];const auto& b=ranges[i];
        if(a.b>b.a)
            require(a.layer && b.layer && a.a==b.a && a.b==b.b,"CTB metadata or layer payload ranges overlap.");
    }
}
void decode_runs(const std::vector<uint8_t>& data,uint64_t expected,CtbLayerInfo& info,std::vector<uint8_t>* pixels){
    info.black=info.gray=info.white=0;
    // Internal change fingerprint only: CTB v2 does not store a layer CRC.
    uint64_t fingerprint=14695981039346656037ULL;
    for(uint8_t b:data){fingerprint^=b;fingerprint*=1099511628211ULL;}
    info.fingerprint=fingerprint;
    if(pixels){pixels->clear();pixels->reserve(size_t(expected));}
    size_t i=0;uint64_t written=0;
    auto byte=[&](){require(i<data.size(),"Truncated CTB RLE run.");return unsigned(data[i++]);};
    while(i<data.size()) {
        const unsigned tag=byte(),gray7=tag&127;
        uint64_t run=1;
        if(tag&128) {
            const unsigned first=byte();
            unsigned extra=0;
            if(!(first&128))run=first;
            else if((first&192)==128){run=first&63;extra=1;}
            else if((first&224)==192){run=first&31;extra=2;}
            else if((first&240)==224){run=first&15;extra=3;}
            else throw std::runtime_error("Invalid CTB run length prefix.");
            while(extra--)run=(run<<8)|byte();
        }
        require(run>0 && written<=expected && run<=expected-written,"CTB run is zero or exceeds image bounds.");
        written+=run;
        // Match the documented 7-bit intensity expansion used by UVtools.
        const uint8_t color=gray7?uint8_t((gray7<<1)|1):0;
        if(!color)info.black+=run;else if(color==255)info.white+=run;else info.gray+=run;
        if(pixels)pixels->insert(pixels->end(),size_t(run),color);
    }
    require(written==expected,"CTB RLE does not fill the complete image.");
}
CtbLayerInfo layer_record(std::ifstream& in,const CtbInspection& result,size_t index) {
    std::array<uint8_t,layer_record_size> d{};
    read_at(in,uint64_t(result.layer_table)+index*d.size(),d.data(),d.size(),result.file_size);
    CtbLayerInfo info;info.z=lefloat(d.data());info.exposure=lefloat(d.data()+4);info.light_off=lefloat(d.data()+8);
    info.offset=le32(d.data()+12);info.size=le32(d.data()+16);
    require(le32(d.data()+20)==0 && (le32(d.data()+24)==0 || le32(d.data()+24)==36),
        "Unsupported CTB v2 paged or extended layer record.");
    require(std::isfinite(info.z) && info.z>=0 && info.z<=result.platform_z+.01f &&
        std::isfinite(info.exposure) && info.exposure>=0 && std::isfinite(info.light_off) && info.light_off>=0,
        "Invalid CTB layer height or timing.");
    require(info.size>0 && info.size<=max_payload && uint64_t(info.size)<=uint64_t(result.width)*result.height*5 &&
        info.offset<=result.file_size && uint64_t(info.size)<=result.file_size-info.offset,"Invalid CTB layer payload range.");
    return info;
}
void verify_preview(std::ifstream& in,uint64_t offset,uint64_t file,std::vector<Range>& ranges){
    if(!offset)return;
    std::array<uint8_t,preview_record_size> header{};
    read_at(in,offset,header.data(),header.size(),file);
    add_range(ranges,offset,header.size(),file);
    const uint64_t pixels=uint64_t(le32(header.data()))*le32(header.data()+4);
    const uint64_t data_offset=le32(header.data()+8),size=le32(header.data()+12);
    require(pixels>0 && pixels<=4000000 && size>0 && size%2==0 && size<=pixels*4,"Invalid CTB thumbnail dimensions or length.");
    add_range(ranges,data_offset,size,file);
    std::vector<uint8_t> data(static_cast<size_t>(size));read_at(in,data_offset,data.data(),data.size(),file);
    uint64_t written=0;
    for(size_t i=0;i<data.size();) {
        const uint16_t tag=le16(data.data()+i);i+=2;
        uint64_t count=1;
        if(tag&32) {
            require(i+2<=data.size(),"Truncated CTB thumbnail run.");
            const uint16_t run=le16(data.data()+i);i+=2;
            require((run&0xf000)==0x3000,"Invalid CTB thumbnail run prefix.");
            count+=run&0xfff;
        }
        require(written<=pixels && count<=pixels-written,"CTB thumbnail pixel overrun.");
        written+=count;
    }
    require(written==pixels,"CTB thumbnail pixel count mismatch.");
}
} // namespace

CtbInspection inspect_ctb_v2(const std::string& filename,const std::function<bool(size_t,size_t)>& progress)
{
    const auto path=std::filesystem::u8path(filename);
    CtbInspection r;r.file_size=std::filesystem::file_size(path);r.modified=std::filesystem::last_write_time(path);
    require(r.file_size>=header_size+layer_record_size+1 && r.file_size<=max_file,"CTB file is too small or exceeds inspection limit.");
    std::ifstream in(path,std::ios::binary);require(bool(in),"Cannot open CTB file.");
    std::array<uint8_t,header_size> h{};read_at(in,0,h.data(),h.size(),r.file_size);
    require(le32(h.data())==ctb_magic && le32(h.data()+4)==2,"Only CTB version 2 is supported. Other CTB/CBDDLP variants are not decoded.");
    require(le32(h.data()+100)==0,"Encrypted CTB files are not supported by this inspector.");
    require(le32(h.data()+92)==1 && le32(h.data()+80)<=1 &&
        le16(h.data()+96)<=255 && le16(h.data()+98)<=255,"Invalid or unsupported CTB v2 image flags.");
    r.platform_x=lefloat(h.data()+8);r.platform_y=lefloat(h.data()+12);r.platform_z=lefloat(h.data()+16);
    r.layer_height=lefloat(h.data()+32);
    for(float x:{r.platform_x,r.platform_y,r.platform_z,r.layer_height})
        require(std::isfinite(x) && x>0.f,"Invalid CTB physical dimensions.");
    for(size_t off:{28u,36u,40u,44u})
        require(std::isfinite(lefloat(h.data()+off)) && lefloat(h.data()+off)>=0.f,"Invalid CTB physical timing or height.");
    r.width=le32(h.data()+52);r.height=le32(h.data()+56);r.layer_table=le32(h.data()+64);r.layer_count=le32(h.data()+68);
    r.mirrored=le32(h.data()+80)!=0;
    const uint64_t pixels=uint64_t(r.width)*r.height;
    require(pixels>0 && pixels<=max_pixels && r.layer_count>0 && r.layer_count<=max_layers &&
        pixels<=max_decoded/r.layer_count,"CTB resolution or layer count exceeds inspection limit.");
    std::vector<Range> ranges;
    ranges.reserve(size_t(r.layer_count)+8);
    add_range(ranges,0,header_size,r.file_size);
    add_range(ranges,r.layer_table,uint64_t(r.layer_count)*layer_record_size,r.file_size);
    auto extension=[&](size_t offset){
        const auto o=le32(h.data()+offset),n=le32(h.data()+offset+4);
        if(o||n){require(o && n && n<=1024*1024,"Invalid CTB extension range.");add_range(ranges,o,n,r.file_size);}
    };
    extension(84);extension(104);
    for(size_t offset:{60u,72u}) {
        const auto preview=le32(h.data()+offset);
        if(preview){verify_preview(in,preview,r.file_size,ranges);++r.previews;}
    }
    uint64_t work=0;
    std::vector<CtbLayerInfo> records;records.reserve(r.layer_count);
    for(size_t i=0;i<r.layer_count;++i) {
        auto layer=layer_record(in,r,i);
        if(!records.empty())require(layer.z+1.e-6f>=records.back().z,"CTB layer Z is not ordered.");
        work+=layer.size;require(work<=max_file,"CTB total encoded inspection work limit exceeded.");
        add_range(ranges,layer.offset,layer.size,r.file_size,true);records.push_back(layer);
    }
    verify_ranges(ranges);
    r.layers.reserve(r.layer_count);
    for(size_t i=0;i<records.size();++i) {
        if(progress && !progress(i,records.size())){r.canceled=true;return r;}
        auto layer=records[i];
        std::vector<uint8_t> bytes(layer.size);read_at(in,layer.offset,bytes.data(),bytes.size(),r.file_size);
        decode_runs(bytes,pixels,layer,nullptr);
        r.black+=layer.black;r.gray+=layer.gray;r.white+=layer.white;r.layers.push_back(layer);
    }
    require(std::filesystem::file_size(path)==r.file_size && std::filesystem::last_write_time(path)==r.modified,
        "CTB file changed during inspection.");
    if(progress && !progress(records.size(),records.size()))r.canceled=true;
    return r;
}
CtbLayerImage read_ctb_v2_layer(const std::string& filename,const CtbInspection& r,size_t index)
{
    const auto path=std::filesystem::u8path(filename);
    require(!r.canceled && r.layers.size()==r.layer_count && index<r.layers.size(),"Incomplete CTB inspection or invalid layer.");
    require(std::filesystem::file_size(path)==r.file_size && std::filesystem::last_write_time(path)==r.modified,"CTB file changed after inspection.");
    std::ifstream in(path,std::ios::binary);require(bool(in),"Cannot open CTB file.");
    auto layer=layer_record(in,r,index);const auto& old=r.layers[index];
    require(layer.offset==old.offset && layer.size==old.size && layer.z==old.z &&
        layer.exposure==old.exposure && layer.light_off==old.light_off,"CTB layer record changed.");
    std::vector<uint8_t> bytes(layer.size);read_at(in,layer.offset,bytes.data(),bytes.size(),r.file_size);
    CtbLayerImage image;image.width=r.width;image.height=r.height;
    decode_runs(bytes,uint64_t(r.width)*r.height,layer,&image.pixels);
    require(layer.fingerprint==old.fingerprint && layer.black==old.black && layer.gray==old.gray && layer.white==old.white,
        "CTB exposure data changed after inspection.");
    return image;
}
} // namespace Slic3r
