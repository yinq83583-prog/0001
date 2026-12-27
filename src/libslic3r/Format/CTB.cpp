#include "CTB.hpp"
#include "GOO.hpp"
#include "PHZ.hpp"
#include <limits>
#include "SL1.hpp"
#include "libslic3r/PNGReadWrite.hpp"
#include "libslic3r/miniz_extension.hpp"
#include <miniz.h>
#include <sstream>
#include <iomanip>
#include <locale>
#include <boost/filesystem.hpp>
#include <cstdio>
#include <cctype>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <fstream>
#include <stdexcept>
namespace Slic3r {
namespace {
constexpr uint32_t ctb_magic=0x12fd0086,cbddlp_magic=0x12fd0019;
constexpr size_t header_size=112,legacy_header_size=108,layer_record_size=36,preview_record_size=32;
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
struct CtbSectionRange {uint64_t a,b;bool layer=false;};
void add_range(std::vector<CtbSectionRange>& ranges,uint64_t offset,uint64_t size,uint64_t file,bool layer=false) {
    require(size && offset<=file && size<=file-offset,"CTB offset or size exceeds file bounds.");
    ranges.push_back({offset,offset+size,layer});
}
void verify_ranges(std::vector<CtbSectionRange>& ranges) {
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
// CBDDLP v2 single bit-plane RLE1, documented in Catibo's public
// cbddlp-ctb specification. Do not interpret AA multi-plane exposure.
void decode_cbddlp_runs(const std::vector<uint8_t>& data,uint64_t expected,CtbLayerInfo& info,std::vector<uint8_t>* pixels)
{
    require(data.size()<=expected,"CBDDLP layer has more runs than pixels.");
    info.black=info.gray=info.white=0;uint64_t fingerprint=14695981039346656037ULL,written=0;
    if(pixels){pixels->clear();pixels->reserve(size_t(expected));}
    for(uint8_t b:data){
        fingerprint^=b;fingerprint*=1099511628211ULL;
        const uint64_t run=b&127u;const uint8_t color=b&128u?255u:0u;
        require(run>0&&written<=expected&&run<=expected-written,"CBDDLP run is zero or exceeds image bounds.");
        written+=run;if(color)info.white+=run;else info.black+=run;
        if(pixels)pixels->insert(pixels->end(),size_t(run),color);
    }
    require(written==expected,"CBDDLP RLE does not fill the complete image.");
    info.fingerprint=fingerprint;
}
CtbLayerInfo layer_record(std::ifstream& in,const CtbInspection& result,size_t index) {
    std::array<uint8_t,layer_record_size> d{};
    read_at(in,uint64_t(result.layer_table)+index*d.size(),d.data(),d.size(),result.file_size);
    CtbLayerInfo info;info.z=lefloat(d.data());info.exposure=lefloat(d.data()+4);info.light_off=lefloat(d.data()+8);
    info.offset=le32(d.data()+12);info.size=le32(d.data()+16);
    if(result.version==1)require(std::all_of(d.begin()+20,d.end(),[](uint8_t x){return x==0;}),"Unsupported nonzero legacy Photon layer padding.");
    else require(le32(d.data()+20)==0 && (le32(d.data()+24)==0 || le32(d.data()+24)==36),
        "Unsupported CTB v2 paged or extended layer record.");
    require(std::isfinite(info.z) && info.z>=0 && info.z<=result.platform_z+.01f &&
        std::isfinite(info.exposure) && info.exposure>=0 && std::isfinite(info.light_off) && info.light_off>=0,
        "Invalid CTB layer height or timing.");
    require(info.size>0 && info.size<=max_payload && uint64_t(info.size)<=uint64_t(result.width)*result.height*5 &&
        info.offset<=result.file_size && uint64_t(info.size)<=result.file_size-info.offset,"Invalid CTB layer payload range.");
    return info;
}
void verify_preview(std::ifstream& in,uint64_t offset,uint64_t file,std::vector<CtbSectionRange>& ranges){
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

static CtbInspection inspect_ctb_family_impl(const std::string& filename,const std::function<bool(size_t,size_t)>& progress,bool allow_cbddlp,bool allow_legacy=false)
{
    const auto path=std::filesystem::u8path(filename);
    CtbInspection r;r.file_size=std::filesystem::file_size(path);r.modified=std::filesystem::last_write_time(path);
    require(r.file_size>=legacy_header_size+layer_record_size+1 && r.file_size<=max_file,"CTB file is too small or exceeds inspection limit.");
    std::ifstream in(path,std::ios::binary);require(bool(in),"Cannot open CTB file.");
    std::array<uint8_t,header_size> h{};read_at(in,0,h.data(),legacy_header_size,r.file_size);
    const uint32_t magic=le32(h.data());r.cbddlp=magic==cbddlp_magic;r.version=le32(h.data()+4);
    const bool legacy=allow_legacy&&allow_cbddlp&&r.cbddlp&&r.version==1;
    require(legacy||((magic==ctb_magic||(allow_cbddlp&&r.cbddlp))&&r.version==2),"Only unencrypted CTB v2 or supported CBDDLP formats are recognized.");
    if(legacy){
        // The genuine legacy layout has one bit-plane and a 108-byte header;
        // its reserved words are not interpreted as v2 motion/encryption fields.
        require(std::all_of(h.begin()+20,h.begin()+32,[](uint8_t b){return b==0;})&&le32(h.data()+76)==0&&
            std::all_of(h.begin()+84,h.begin()+legacy_header_size,[](uint8_t b){return b==0;})&&le32(h.data()+80)<=1,"Unsupported legacy Photon header flags or padding.");r.plane_count=1;
    }else{
        require(r.file_size>=header_size+layer_record_size+1,"Truncated CTB v2 header.");read_at(in,0,h.data(),h.size(),r.file_size);
        require(le32(h.data()+100)==0,"Encrypted CTB files are not supported by this inspector.");r.plane_count=le32(h.data()+92);
        require((r.cbddlp?(r.plane_count>=1&&r.plane_count<=4):r.plane_count==1) && le32(h.data()+80)<=1 &&
            le16(h.data()+96)<=255 && le16(h.data()+98)<=255,"Invalid or unsupported CTB v2 image flags.");
    }
    r.platform_x=lefloat(h.data()+8);r.platform_y=lefloat(h.data()+12);r.platform_z=lefloat(h.data()+16);
    r.layer_height=lefloat(h.data()+32);
    r.common_exposure=lefloat(h.data()+36);r.bottom_exposure=lefloat(h.data()+40);r.bottom_layers=le32(h.data()+48);
    for(float x:{r.platform_x,r.platform_y,r.platform_z,r.layer_height})
        require(std::isfinite(x) && x>0.f,"Invalid CTB physical dimensions.");
    for(size_t off:{28u,36u,40u,44u})
        require(std::isfinite(lefloat(h.data()+off)) && lefloat(h.data()+off)>=0.f,"Invalid CTB physical timing or height.");
    r.width=le32(h.data()+52);r.height=le32(h.data()+56);r.layer_table=le32(h.data()+64);r.layer_count=le32(h.data()+68);
    r.mirrored=le32(h.data()+80)!=0;
    const uint64_t pixels=uint64_t(r.width)*r.height;
    require(pixels>0 && pixels<=max_pixels && r.layer_count>0 && r.layer_count<=max_layers && r.bottom_layers<=r.layer_count &&
        pixels<=max_decoded/(uint64_t(r.layer_count)*r.plane_count),"CTB resolution or layer count exceeds inspection limit.");
    std::vector<CtbSectionRange> ranges;
    const size_t records_count=size_t(r.layer_count)*r.plane_count;
    ranges.reserve(records_count+8);
    add_range(ranges,0,legacy?legacy_header_size:header_size,r.file_size);
    add_range(ranges,r.layer_table,uint64_t(records_count)*layer_record_size,r.file_size);
    auto extension=[&](size_t offset){
        const auto o=le32(h.data()+offset),n=le32(h.data()+offset+4);
        if(o||n){require(o && n && n<=1024*1024,"Invalid CTB extension range.");add_range(ranges,o,n,r.file_size);}
    };
    if(!legacy){extension(84);extension(104);}
    const uint32_t info_offset=legacy?0:le32(h.data()+104),info_size=legacy?0:le32(h.data()+108);
    if(info_size) {
        require(info_size>=36,"CTB slicer information is too short.");
        std::array<uint8_t,36> info{};read_at(in,info_offset,info.data(),info.size(),r.file_size);
        if(r.cbddlp){
            require(info_size>=48,"CBDDLP slicer information is incomplete.");
            std::array<uint8_t,12> flags{};read_at(in,uint64_t(info_offset)+36,flags.data(),flags.size(),r.file_size);
            require(le32(flags.data())==0&&le32(flags.data()+8)==r.plane_count,"CBDDLP encrypted or inconsistent exposure plane settings are unsupported.");
        }
        const uint32_t name_offset=le32(info.data()+28),name_size=le32(info.data()+32);
        if(name_offset||name_size) {
            require(name_offset&&name_size&&name_size<=1024,"Invalid CTB machine name range.");
            add_range(ranges,name_offset,name_size,r.file_size);
            std::vector<uint8_t> name(name_size);read_at(in,name_offset,name.data(),name.size(),r.file_size);
            for(auto ch:name)require(ch>=32 && ch<127,"Unsupported CTB machine name encoding.");
            r.machine.assign(name.begin(),name.end());
        }
    }
    for(size_t offset:{60u,72u}) {
        const auto preview=le32(h.data()+offset);
        if(preview){verify_preview(in,preview,r.file_size,ranges);++r.previews;}
    }
    uint64_t work=0;
    std::vector<CtbLayerInfo> records;records.reserve(records_count);
    for(size_t i=0;i<records_count;++i) {
        auto layer=layer_record(in,r,i);
        const size_t physical=i%r.layer_count;
        if(physical>0){
            if(legacy){if(layer.z+1.e-6f<records.back().z)++r.decreasing_z_records;else if(std::abs(double(layer.z)-records.back().z)<=1.e-6)++r.repeated_z_records;}
            else require(layer.z+1.e-6f>=records.back().z,"CTB/CBDDLP layer Z is not ordered within an exposure plane.");}
        if(i>=r.layer_count)require(std::abs(double(layer.z)-records[physical].z)<=1.e-6,"CBDDLP exposure plane Z does not match the physical layer.");
        work+=layer.size;require(work<=max_file,"CTB total encoded inspection work limit exceeded.");
        add_range(ranges,layer.offset,layer.size,r.file_size,true);records.push_back(layer);
    }
    verify_ranges(ranges);
    r.layers.reserve(records_count);
    for(size_t i=0;i<records.size();++i) {
        if(progress && !progress(i,records.size())){r.canceled=true;return r;}
        auto layer=records[i];
        std::vector<uint8_t> bytes(layer.size);read_at(in,layer.offset,bytes.data(),bytes.size(),r.file_size);
        if(r.cbddlp)decode_cbddlp_runs(bytes,pixels,layer,nullptr);else decode_runs(bytes,pixels,layer,nullptr);
        r.black+=layer.black;r.gray+=layer.gray;r.white+=layer.white;r.layers.push_back(layer);
    }
    require(std::filesystem::file_size(path)==r.file_size && std::filesystem::last_write_time(path)==r.modified,
        "CTB file changed during inspection.");
    if(progress && !progress(records.size(),records.size()))r.canceled=true;
    return r;
}
CtbInspection inspect_ctb_v2(const std::string& filename,const std::function<bool(size_t,size_t)>& progress){return inspect_ctb_family_impl(filename,progress,false);}
CtbInspection inspect_ctb_family_v2(const std::string& filename,const std::function<bool(size_t,size_t)>& progress){return inspect_ctb_family_impl(filename,progress,true);}
CtbInspection inspect_ctb_family(const std::string& filename,const std::function<bool(size_t,size_t)>& progress){return inspect_ctb_family_impl(filename,progress,true,true);}
CtbLayerImage read_ctb_family_layer(const std::string& filename,const CtbInspection& r,size_t index,size_t plane)
{
    const auto path=std::filesystem::u8path(filename);
    require(!r.canceled&&r.plane_count>=1&&r.plane_count<=4&&r.layers.size()==uint64_t(r.layer_count)*r.plane_count&&index<r.layer_count&&plane<r.plane_count,"Incomplete CTB/CBDDLP inspection or invalid exposure layer/plane.");
    const size_t raw_index=index+plane*size_t(r.layer_count);
    require(std::filesystem::file_size(path)==r.file_size && std::filesystem::last_write_time(path)==r.modified,"CTB file changed after inspection.");
    std::ifstream in(path,std::ios::binary);require(bool(in),"Cannot open CTB file.");
    const bool legacy=r.version==1&&r.cbddlp&&r.plane_count==1;require(legacy||r.version==2,"Unsupported inspected CTB family version.");
    std::array<uint8_t,header_size> header{};read_at(in,0,header.data(),legacy?legacy_header_size:header.size(),r.file_size);
    require(le32(header.data())==(r.cbddlp?cbddlp_magic:ctb_magic)&&le32(header.data()+4)==r.version&&
        le32(header.data()+52)==r.width&&le32(header.data()+56)==r.height&&le32(header.data()+64)==r.layer_table&&le32(header.data()+68)==r.layer_count,"CTB/CBDDLP header changed after inspection.");
    if(legacy)require(std::all_of(header.begin()+20,header.begin()+32,[](uint8_t b){return b==0;})&&le32(header.data()+76)==0&&
        std::all_of(header.begin()+84,header.begin()+legacy_header_size,[](uint8_t b){return b==0;})&&le32(header.data()+80)==uint32_t(r.mirrored),"Legacy Photon header changed after inspection.");
    else require(le32(header.data()+100)==0&&le32(header.data()+92)==r.plane_count,"CTB/CBDDLP image flags changed after inspection.");
    auto layer=layer_record(in,r,raw_index);const auto& old=r.layers[raw_index];
    require(layer.offset==old.offset && layer.size==old.size && layer.z==old.z &&
        layer.exposure==old.exposure && layer.light_off==old.light_off,"CTB layer record changed.");
    std::vector<uint8_t> bytes(layer.size);read_at(in,layer.offset,bytes.data(),bytes.size(),r.file_size);
    CtbLayerImage image;image.width=r.width;image.height=r.height;
    if(r.cbddlp)decode_cbddlp_runs(bytes,uint64_t(r.width)*r.height,layer,&image.pixels);else decode_runs(bytes,uint64_t(r.width)*r.height,layer,&image.pixels);
    require(layer.fingerprint==old.fingerprint && layer.black==old.black && layer.gray==old.gray && layer.white==old.white,
        "CTB exposure data changed after inspection.");
    return image;
}

CtbLayerImage read_ctb_family_v2_layer(const std::string& filename,const CtbInspection& r,size_t index,size_t plane){require(r.version==2,"Legacy Photon v1 cannot be used in a v2-only operation.");return read_ctb_family_layer(filename,r,index,plane);}
CtbLayerImage read_ctb_v2_layer(const std::string& filename,const CtbInspection& r,size_t index){require(!r.cbddlp,"CBDDLP cannot be used as a CTB template.");return read_ctb_family_v2_layer(filename,r,index);}
namespace {
// PWS v1 uses a 48-byte directory, named sections and a 32-byte table
// record. The independently documented Photon S sample uses this exact
// layout and one original bilevel plane. No unknown field is interpreted.
bool pws_mark(const uint8_t* bytes,const char* name){
    const size_t len=std::strlen(name);return len<=12&&std::equal(name,name+len,bytes)&&
        std::all_of(bytes+len,bytes+12,[](uint8_t b){return b==0;});
}
uint64_t pws_fingerprint(const uint8_t* bytes,size_t count){
    uint64_t h=14695981039346656037ULL;for(size_t i=0;i<count;++i){h^=bytes[i];h*=1099511628211ULL;}return h;
}
CtbLayerInfo pws_record(std::ifstream& in,const PwsInspection& p,size_t index){
    const auto& r=p.raster;std::array<uint8_t,32> bytes{};
    read_at(in,uint64_t(r.layer_table)+index*bytes.size(),bytes.data(),bytes.size(),r.file_size);
    CtbLayerInfo x;x.offset=le32(bytes.data());x.size=le32(bytes.data()+4);x.exposure=lefloat(bytes.data()+16);
    x.z=std::numeric_limits<float>::quiet_NaN();x.light_off=std::numeric_limits<float>::quiet_NaN();
    for(size_t i:{8u,12u,16u,20u})require(std::isfinite(lefloat(bytes.data()+i))&&lefloat(bytes.data()+i)>=0,"Invalid PWS layer timing or dimensions.");
    require(x.size>0&&x.size<=max_payload&&x.size<=(p.pw0?2*uint64_t(r.width)*r.height+2:uint64_t(r.width)*r.height*r.plane_count)&&x.offset>=p.image_offset&&x.offset<=r.file_size&&x.size<=r.file_size-x.offset,"Invalid PWS layer payload bounds.");
    return x;
}
void decode_pws_single(const std::vector<uint8_t>& data,uint64_t count,CtbLayerInfo& x,std::vector<uint8_t>* pixels){
    // Photon S documented RLE1 has maximum run 125, with MSB the binary pixel.
    require(std::all_of(data.begin(),data.end(),[](uint8_t b){return (b&127u)>=1&&(b&127u)<=125;}),"Invalid PWS binary exposure run.");
    decode_cbddlp_runs(data,count,x,pixels);
}

// PW0 v1 stores a direct 4-bit raster. A manufacturer sample has no
// checksum; public encoders also document a two-byte checksum variant.
// Distinguish by exact raster completion, not by extension or a guessed tail.
uint16_t pw0_checksum(const std::vector<uint8_t>& data,size_t count){
    static const auto table=[](){std::array<uint16_t,256> values{};for(unsigned i=0;i<256;++i){uint16_t v=uint16_t(i);for(int bit=0;bit<8;++bit)v=uint16_t((v>>1)^((v&1)?0xa001u:0u));values[i]=v;}return values;}();
    uint16_t state=0;for(size_t i=0;i<count;++i){const unsigned index=((state>>8)^table[data[i]])&255u;state=uint16_t((unsigned(state)<<8)^table[index]);}
    return uint16_t((unsigned(table[state&255u])<<8)+table[(state>>8)&255u]);
}
bool decode_pw0_direct(const std::vector<uint8_t>& data,uint64_t count,CtbLayerInfo& x,std::vector<uint8_t>* pixels){
    x.black=x.gray=x.white=0;x.fingerprint=pws_fingerprint(data.data(),data.size());
    if(pixels){pixels->clear();pixels->reserve(size_t(count));}
    size_t cursor=0;uint64_t written=0;
    while(written<count){
        require(cursor<data.size(),"Truncated PW0 exposure.");const uint8_t tag=data[cursor++],code=tag>>4;unsigned run=tag&15u;
        if(code==0||code==15){require(cursor<data.size(),"Truncated PW0 extended run.");run=run*256+data[cursor++];}
        require(run>0&&run<=count-written,"PW0 RLE run is zero or exceeds raster bounds.");
        const uint8_t color=uint8_t(code*17u);if(!color)x.black+=run;else if(color==255)x.white+=run;else x.gray+=run;
        if(pixels)pixels->insert(pixels->end(),run,color);written+=run;
    }
    if(cursor==data.size())return false;
    require(data.size()-cursor==2,"Unsupported trailing bytes after PW0 raster.");
    const uint16_t stored=uint16_t((uint16_t(data[cursor])<<8)|data[cursor+1]);
    require(stored==pw0_checksum(data,cursor),"PW0 stored checksum mismatch.");
    return true;
}
}
static PwsInspection inspect_anycubic_v1(const std::string& filename,const std::function<bool(size_t,size_t)>& progress,bool pw0){
    const auto path=std::filesystem::u8path(filename);PwsInspection p;p.pw0=pw0;auto& r=p.raster;r.version=1;r.plane_count=1;
    r.file_size=std::filesystem::file_size(path);r.modified=std::filesystem::last_write_time(path);
    require(r.file_size>=48+96+28+2+20+32+1&&r.file_size<=max_file,"PWS file is truncated or exceeds inspection limit.");
    std::ifstream in(path,std::ios::binary);require(bool(in),"Cannot open PWS file.");
    std::array<uint8_t,144> head{};read_at(in,0,head.data(),head.size(),r.file_size);
    const auto* h=head.data()+48;
    require(pws_mark(head.data(),"ANYCUBIC")&&le32(head.data()+12)==1&&le32(head.data()+16)==4&&
        le32(head.data()+20)==48&&le32(head.data()+24)==0&&le32(head.data()+28)==144&&le32(head.data()+32)==0&&le32(head.data()+40)==0&&
        pws_mark(h,"HEADER")&&le32(h+12)==80,"Unsupported PWS v1 directory or header layout.");
    p.header_fingerprint=pws_fingerprint(head.data(),head.size());p.image_offset=le32(head.data()+44);
    p.pixel_size_um=lefloat(h+16);r.layer_height=lefloat(h+20);r.common_exposure=lefloat(h+24);r.bottom_exposure=lefloat(h+32);
    const float bottom=lefloat(h+36);
    for(size_t i:{16u,20u,24u,28u,32u,36u,40u,44u,48u})require(std::isfinite(lefloat(h+i))&&lefloat(h+i)>=0,"Invalid PWS header settings.");
    p.reported_aa=le32(h+56);r.plane_count=pw0?1:p.reported_aa;
    require(p.pixel_size_um>0&&r.layer_height>0&&bottom<=max_layers&&std::floor(bottom)==bottom&&
        (pw0?(p.reported_aa>=1&&p.reported_aa<=16):(r.plane_count==1||r.plane_count==2||r.plane_count==4||r.plane_count==8)),"Unsupported Anycubic v1 exposure encoding settings.");
    r.bottom_layers=uint32_t(bottom);r.width=le32(h+60);r.height=le32(h+64);
    r.platform_x=float(double(r.width)*p.pixel_size_um/1000.);r.platform_y=float(double(r.height)*p.pixel_size_um/1000.);
    require(std::isfinite(r.platform_x)&&std::isfinite(r.platform_y)&&r.platform_x>0&&r.platform_y>0,"Invalid PWS pixel pitch or dimensions.");
    const uint64_t pix=uint64_t(r.width)*r.height;
    require(pix>0&&pix<=max_pixels,"PWS raster dimensions exceed limits.");
    std::array<uint8_t,28> preview{};read_at(in,144,preview.data(),preview.size(),r.file_size);
    const uint64_t preview_pixels=uint64_t(le32(preview.data()+16))*le32(preview.data()+24),preview_size=le32(preview.data()+12);
    const uint32_t preview_sep=le32(preview.data()+20);
    require(pws_mark(preview.data(),"PREVIEW")&&preview_pixels>0&&preview_pixels<=4000000&&
        (preview_sep==uint32_t('*')||preview_sep==uint32_t('x'))&&(preview_size==12+2*preview_pixels||preview_size==28+2*preview_pixels),"Invalid PWS preview bounds or dimensions.");
    const uint64_t table=le32(head.data()+36);
    require(table==144+28+2*preview_pixels&&table<=r.file_size,"PWS preview and layer table are not contiguous.");
    r.previews=1;
    std::array<uint8_t,20> table_header{};read_at(in,table,table_header.data(),table_header.size(),r.file_size);
    r.layer_count=le32(table_header.data()+16);
    require(pws_mark(table_header.data(),"LAYERDEF")&&r.layer_count>0&&r.layer_count<=max_layers&&
        r.bottom_layers<=r.layer_count&&pix<=max_decoded/(uint64_t(r.layer_count)*r.plane_count)&&le32(table_header.data()+12)==4+32*r.layer_count,"Invalid PWS layer table.");
    r.layer_table=uint32_t(table+20);require(uint64_t(r.layer_table)+uint64_t(r.layer_count)*32==p.image_offset&&p.image_offset<=r.file_size,"Invalid PWS layer data start.");
    uint64_t covered=p.image_offset;r.layers.resize(size_t(r.layer_count)*r.plane_count);p.physical_records.reserve(r.layer_count);
    for(size_t i=0;i<r.layer_count;++i){
        if(progress&&!progress(i,r.layer_count)){r.canceled=true;return p;}
        auto rec=pws_record(in,p,i);require(rec.offset==covered,"PWS layer payload ranges overlap or are not contiguous.");
        std::vector<uint8_t> bytes(rec.size);read_at(in,rec.offset,bytes.data(),bytes.size(),r.file_size);
        size_t cursor=0;
        if(pw0){
            const bool checksum=decode_pw0_direct(bytes,pix,rec,nullptr);if(checksum)++p.checksum_layers;
            require(p.checksum_layers==0||p.checksum_layers==i+1,"Mixed PW0 checksum variants are unsupported.");
            r.black+=rec.black;r.gray+=rec.gray;r.white+=rec.white;r.layers[i]=rec;cursor=bytes.size();
        }else for(size_t plane=0;plane<r.plane_count;++plane){
            const size_t begin=cursor;uint64_t written=0;
            while(written<pix){require(cursor<bytes.size(),"Truncated PWS original exposure plane.");const uint64_t run=bytes[cursor++]&127u;
                require(run>0&&run<=125&&run<=pix-written,"PWS RLE crosses an original exposure plane boundary.");written+=run;}
            CtbLayerInfo one=rec;one.offset+=begin;one.size=uint32_t(cursor-begin);
            const std::vector<uint8_t> encoded(bytes.begin()+begin,bytes.begin()+cursor);decode_pws_single(encoded,pix,one,nullptr);
            r.black+=one.black;r.white+=one.white;r.layers[i+plane*size_t(r.layer_count)]=one;
        }
        require(cursor==bytes.size(),"PWS layer contains trailing or excess exposure-plane data.");
        covered+=rec.size;p.physical_records.push_back(rec);
    }
    require(covered==r.file_size&&std::filesystem::file_size(path)==r.file_size&&std::filesystem::last_write_time(path)==r.modified,"PWS source changed or has unsupported trailing data.");
    if(progress&&!progress(r.layer_count,r.layer_count))r.canceled=true;
    return p;
}
PwsInspection inspect_pws_v1(const std::string& filename,const std::function<bool(size_t,size_t)>& progress){return inspect_anycubic_v1(filename,progress,false);}
PwsInspection inspect_pw0_v1(const std::string& filename,const std::function<bool(size_t,size_t)>& progress){return inspect_anycubic_v1(filename,progress,true);}
static CtbLayerImage read_anycubic_v1_layer(const std::string& filename,const PwsInspection& p,size_t index,size_t plane){
    const auto& r=p.raster;const auto path=std::filesystem::u8path(filename);
    require(!r.canceled&&r.plane_count>=1&&r.plane_count<=8&&r.layers.size()==uint64_t(r.layer_count)*r.plane_count&&p.physical_records.size()==r.layer_count&&index<r.layer_count&&plane<r.plane_count,"Incomplete PWS inspection or invalid layer or plane.");
    require(std::filesystem::file_size(path)==r.file_size&&std::filesystem::last_write_time(path)==r.modified,"PWS file changed after inspection.");
    std::ifstream in(path,std::ios::binary);require(bool(in),"Cannot open PWS file.");
    std::array<uint8_t,144> head{};read_at(in,0,head.data(),head.size(),r.file_size);
    require(pws_fingerprint(head.data(),head.size())==p.header_fingerprint,"PWS header changed after inspection.");
    const auto physical=pws_record(in,p,index);const auto& previous=p.physical_records[index];const auto& old=r.layers[index+plane*size_t(r.layer_count)];
    require(physical.offset==previous.offset&&physical.size==previous.size&&physical.exposure==previous.exposure&&old.offset>=physical.offset&&old.size>0&&old.offset+old.size<=physical.offset+physical.size,"PWS layer record or exposure plane changed after inspection.");
    std::vector<uint8_t> bytes(old.size);read_at(in,old.offset,bytes.data(),bytes.size(),r.file_size);
    auto rec=old;CtbLayerImage image;image.width=r.width;image.height=r.height;
    if(p.pw0)require(decode_pw0_direct(bytes,uint64_t(r.width)*r.height,rec,&image.pixels)==(p.checksum_layers==r.layer_count),"PW0 checksum variant changed.");
    else decode_pws_single(bytes,uint64_t(r.width)*r.height,rec,&image.pixels);
    require(rec.fingerprint==old.fingerprint&&rec.white==old.white&&rec.black==old.black&&rec.gray==old.gray,"Anycubic exposure data changed after inspection.");
    return image;
}
CtbLayerImage read_pws_v1_layer(const std::string& filename,const PwsInspection& p,size_t index,size_t plane){require(!p.pw0,"PW0 is not a PWS binary exposure.");return read_anycubic_v1_layer(filename,p,index,plane);}
CtbLayerImage read_pw0_v1_layer(const std::string& filename,const PwsInspection& p,size_t index){require(p.pw0,"PWS is not a PW0 direct exposure.");return read_anycubic_v1_layer(filename,p,index,0);}

std::vector<uint8_t> encode_ctb_v2_exposure(const std::vector<uint8_t>& pixels) {
    require(!pixels.empty() && pixels.size()<=max_pixels,"CTB exposure pixel count exceeds limits.");
    std::vector<uint8_t> out;
    out.reserve(std::min<size_t>(pixels.size(),1024*1024));
    for(size_t i=0;i<pixels.size();) {
        const uint8_t v=pixels[i];
        require(v==0 || (v>=3 && (v&1)),"The SL1 contains gray values not exactly representable in CTB v2 (7-bit). No lossy conversion was performed.");
        size_t end=i+1;
        while(end<pixels.size() && pixels[end]==v && end-i<0x0fffffff)++end;
        const uint32_t n=uint32_t(end-i);
        const uint8_t code=v>>1;
        if(n==1)out.push_back(code);
        else {
            out.push_back(uint8_t(0x80|code));
            if(n<=0x7f)out.push_back(uint8_t(n));
            else if(n<=0x3fff){out.push_back(uint8_t(0x80|(n>>8)));out.push_back(uint8_t(n));}
            else if(n<=0x1fffff){out.push_back(uint8_t(0xc0|(n>>16)));out.push_back(uint8_t(n>>8));out.push_back(uint8_t(n));}
            else{out.push_back(uint8_t(0xe0|(n>>24)));out.push_back(uint8_t(n>>16));out.push_back(uint8_t(n>>8));out.push_back(uint8_t(n));}
        }
        require(out.size()<=max_payload,"CTB encoded layer exceeds limit.");
        i=end;
    }
    CtbLayerInfo checked;decode_runs(out,pixels.size(),checked,nullptr);
    return out;
}
std::vector<uint8_t> encode_cbddlp_v2_exposure(const std::vector<uint8_t>& pixels)
{
    require(!pixels.empty()&&pixels.size()<=max_pixels,"CBDDLP exposure pixel count exceeds limits.");
    std::vector<uint8_t> out;
    for(size_t i=0;i<pixels.size();){
        const uint8_t value=pixels[i];
        require(value==0||value==255,"The SL1 contains non-binary exposure values. CBDDLP single-level conversion would be lossy.");
        size_t end=i+1;while(end<pixels.size()&&pixels[end]==value&&end-i<125)++end;
        out.push_back(uint8_t((value?128u:0u)|unsigned(end-i)));
        require(out.size()<=max_payload,"CBDDLP encoded layer exceeds limit.");i=end;
    }
    CtbLayerInfo checked;decode_cbddlp_runs(out,pixels.size(),checked,nullptr);return out;
}
namespace {
void put32(uint8_t* p,uint32_t v){for(size_t i=0;i<4;++i)p[i]=uint8_t(v>>(8*i));}
struct CtbTemporary {
    std::filesystem::path path;
    explicit CtbTemporary(const std::filesystem::path& dest):
        path(dest.parent_path()/std::filesystem::u8path(boost::filesystem::unique_path("ctb-export-%%%%-%%%%-%%%%.tmp").string())){
        require(!std::filesystem::exists(path),"Cannot create temporary CTB output.");
    }
    ~CtbTemporary(){std::error_code e;std::filesystem::remove(path,e);}
};
std::string ctb_utf8(const std::filesystem::path& path) {
    const auto u8=path.u8string();return std::string(reinterpret_cast<const char*>(u8.data()),u8.size());
}
void commit_ctb_new_file(const std::filesystem::path& temp,const std::filesystem::path& dest) {
#ifdef _WIN32
    require(::_wrename(temp.c_str(),dest.c_str())==0,"Cannot safely create CTB output. Existing files are not overwritten.");
#else
    std::error_code ec;std::filesystem::create_hard_link(temp,dest,ec);
    require(!ec,"Cannot safely create CTB output. Existing files are not overwritten.");
#endif
}
struct CtbProjection {
    uint32_t width,height,fit_w,fit_h,x0,y0;
    std::vector<uint8_t> values;
    CtbProjection(uint32_t w,uint32_t h,uint32_t sw,uint32_t sh):width(w),height(h),values(size_t(w)*h,0) {
        const double scale=std::min(double(w)/sw,double(h)/sh);
        fit_w=std::max(1u,uint32_t(sw*scale));fit_h=std::max(1u,uint32_t(sh*scale));
        x0=(w-fit_w)/2;y0=(h-fit_h)/2;
    }
    void accumulate(const std::vector<uint8_t>& p,uint32_t sw,uint32_t sh) {
        for(uint32_t y=0;y<fit_h;++y)for(uint32_t x=0;x<fit_w;++x) {
            const auto sx=std::min<size_t>(sw-1,size_t((x+.5)*sw/fit_w));
            const auto sy=std::min<size_t>(sh-1,size_t((y+.5)*sh/fit_h));
            auto& v=values[size_t(y+y0)*width+x+x0];v=std::max(v,p[sy*sw+sx]);
        }
    }
    std::vector<uint8_t> encode()const {
        std::vector<uint8_t> out;
        auto append=[&](uint16_t v){out.push_back(uint8_t(v));out.push_back(uint8_t(v>>8));};
        for(size_t i=0;i<values.size();) {
            const uint8_t v=values[i]>>3;size_t end=i+1;
            while(end<values.size() && (values[end]>>3)==v && end-i<4095)++end;
            const uint16_t color=uint16_t((uint16_t(v)<<11)|(uint16_t(v)<<6)|v);
            if(end-i==1)append(color);
            else{append(uint16_t(color|32));append(uint16_t(0x3000|(end-i-1)));}
            i=end;
        }
        return out;
    }
};
struct CtbPreviewTemplate {
    std::array<uint8_t,preview_record_size> header{};
    uint32_t header_field=0;
    CtbProjection projection;
    CtbPreviewTemplate(std::array<uint8_t,preview_record_size> h,uint32_t field,uint32_t w,uint32_t ht):
        header(h),header_field(field),projection(le32(h.data()),le32(h.data()+4),w,ht){}
};
}
namespace {
// Only already representable direct PW0 levels are written. The original
// template's checksum convention is retained, never inferred from a name.
std::vector<uint8_t> encode_pw0_exact(const std::vector<uint8_t>& pixels,bool checksum){
    require(!pixels.empty()&&pixels.size()<=max_pixels,"PW0 exposure pixel count exceeds limits.");
    std::vector<uint8_t> out;
    for(size_t i=0;i<pixels.size();){
        const uint8_t value=pixels[i];require(value%17==0,"PW0 source contains nonrepresentable 4-bit grayscale values; no rounding was performed.");
        const unsigned code=value/17,limit=(code==0||code==15)?4095u:15u;size_t end=i+1;
        while(end<pixels.size()&&pixels[end]==value&&end-i<limit)++end;
        const unsigned count=unsigned(end-i);
        if(code==0||code==15){out.push_back(uint8_t((code<<4)|(count>>8)));out.push_back(uint8_t(count));}
        else out.push_back(uint8_t((code<<4)|count));
        require(out.size()<=max_payload-2,"PW0 encoded layer exceeds limit.");i=end;
    }
    if(checksum){const uint16_t value=pw0_checksum(out,out.size());out.push_back(uint8_t(value>>8));out.push_back(uint8_t(value));}
    CtbLayerInfo checked;require(decode_pw0_direct(out,pixels.size(),checked,nullptr)==checksum,"PW0 encoded checksum variant mismatch.");
    return out;
}
}
static bool export_anycubic_v1_with_template(const std::string& sl1_source,const std::string& pws_template,const std::string& destination,const std::function<bool(int)>& progress,bool pw0)
{
    // Only the proven legacy one-plane layout. A user must verify the actual
    // target machine and raw raster orientation; v1 does not encode those.
    auto proceed=[&](int n){return !progress||progress(n);};
    const auto dest=std::filesystem::u8path(destination),source_path=std::filesystem::u8path(sl1_source),template_path=std::filesystem::u8path(pws_template);
    auto ext=dest.extension().string();std::transform(ext.begin(),ext.end(),ext.begin(),[](unsigned char c){return char(std::tolower(c));});
    require(ext==(pw0?".pw0":".pws")&&!std::filesystem::exists(dest),"Choose a new matching Anycubic output filename.");
    const auto source_size=std::filesystem::file_size(source_path);const auto source_stamp=std::filesystem::last_write_time(source_path);
    auto source_same=[&]{return std::filesystem::file_size(source_path)==source_size&&std::filesystem::last_write_time(source_path)==source_stamp;};
    const auto source=inspect_sl1_archive(sl1_source,[&](size_t i,size_t n){return proceed(int(15*i/n));});
    if(source.canceled)return false;
    const auto inspected=inspect_anycubic_v1(pws_template,[&](size_t i,size_t n){return proceed(15+int(15*i/n));},pw0);
    const auto& r=inspected.raster;if(r.canceled)return false;
    auto compatible=[](double a,double b){return std::isfinite(a)&&std::isfinite(b)&&std::abs(a-b)<=1.e-4*std::max(1.,std::abs(a));};
    require(r.plane_count==1&&r.bottom_layers>0&&r.common_exposure>0&&r.bottom_exposure>0&&(pw0||source.gray_pixels==0)&&
        !source.portrait&&!source.mirror_x&&!source.mirror_y&&source.width==r.width&&source.height==r.height&&
        compatible(source.display_width_mm,r.platform_x)&&compatible(source.display_height_mm,r.platform_y)&&
        compatible(source.layer_height,r.layer_height)&&compatible(source.initial_layer_height_mm,source.layer_height)&&
        source.expected_layers==r.layer_count&&compatible(source.exposure_seconds,r.common_exposure)&&compatible(source.initial_exposure_seconds,r.bottom_exposure),
        "Anycubic template requires an identical unmirrored landscape raster, dimensions, layer count, thickness and exposure schedule.");
    auto template_same=[&]{return std::filesystem::file_size(template_path)==r.file_size&&std::filesystem::last_write_time(template_path)==r.modified;};
    require(template_same(),"PWS template changed after inspection.");
    std::ifstream in(template_path,std::ios::binary);require(bool(in),"Cannot open PWS template.");
    require(inspected.image_offset<=16*1024*1024,"PWS template metadata exceeds limit.");
    std::vector<uint8_t> metadata(inspected.image_offset);read_at(in,0,metadata.data(),metadata.size(),r.file_size);
    require(pws_fingerprint(metadata.data(),144)==inspected.header_fingerprint,"PWS template header changed after inspection.");
    const auto* header=metadata.data()+48;
    require(le32(header+80)<=1&&le32(header+88)==0&&le32(header+92)==0&&lefloat(header+40)>0&&lefloat(header+44)>0&&lefloat(header+48)>0,
        "PWS template has unsupported transition settings or missing motion fields.");
    for(size_t i=0;i<r.layer_count;++i){
        const auto* d=metadata.data()+r.layer_table+32*i;const auto& previous=inspected.physical_records[i];
        require(le32(d)==previous.offset&&le32(d+4)==previous.size&&lefloat(d+16)==previous.exposure&&
            lefloat(d+8)>0&&lefloat(d+12)>0&&compatible(lefloat(d+16),i<r.bottom_layers?r.bottom_exposure:r.common_exposure)&&
            (lefloat(d+20)==0.f||compatible(lefloat(d+20),r.layer_height))&&le32(d+24)==0&&le32(d+28)==0,
            "PWS template has nonstandard layer exposure, thickness, motion or extra fields.");
    }
    const uint32_t preview_w=le32(metadata.data()+160),preview_h=le32(metadata.data()+168);
    require(uint64_t(preview_w)*preview_h<=100000000ULL/r.layer_count,"PWS preview reconstruction exceeds work limit.");
    CtbProjection projection(preview_w,preview_h,r.width,r.height);
    // Resin volume, weight, price and duration from the template are not
    // estimates of the newly supplied masks. No fictitious estimates.
    for(size_t offset:{52u,68u,72u,84u})put32(metadata.data()+48+offset,0);
    if(!proceed(30))return false;
    CtbTemporary temp(dest);
    std::fstream out(temp.path,std::ios::binary|std::ios::out|std::ios::trunc);require(bool(out),"Cannot open temporary PWS output.");
    auto write=[&](const uint8_t* p,size_t n){out.write(reinterpret_cast<const char*>(p),std::streamsize(n));require(bool(out),"Cannot write PWS output.");};
    write(metadata.data(),metadata.size());size_t visited=0;
    const auto converted=inspect_sl1_archive(sl1_source,[&](size_t i,size_t n){return proceed(30+int(35*i/n));},[&](size_t i,const std::vector<uint8_t>& png_bytes){
        require(i==visited++&&i<r.layer_count,"SL1 layer order changed during PWS conversion.");
        png::ImageGreyscale image{};require(png::decode_png(png::ReadBuf{png_bytes.data(),png_bytes.size()},image)&&image.cols==r.width&&image.rows==r.height,"Cannot decode original SL1 exposure.");
        const auto payload=pw0?encode_pw0_exact(image.buf,inspected.checksum_layers==r.layer_count):encode_cbddlp_v2_exposure(image.buf);projection.accumulate(image.buf,r.width,r.height);
        const auto offset=out.tellp();require(offset>=0&&uint64_t(offset)<=max_file&&payload.size()<=max_file-uint64_t(offset),"PWS output exceeds limit.");
        auto* d=metadata.data()+r.layer_table+i*32;put32(d,uint32_t(offset));put32(d+4,uint32_t(payload.size()));write(payload.data(),payload.size());
    });
    if(converted.canceled)return false;
    require(visited==r.layer_count&&converted.archive_size==source.archive_size&&converted.archive_write_stamp==source.archive_write_stamp&&template_same(),"PWS source or template changed during conversion.");
    // PWS PREVIEW is raw RGB565; no RLE is used in this section. Binary
    // black/white projection represents only the actual supplied layer masks.
    for(size_t i=0;i<projection.values.size();++i){const unsigned v=projection.values[i];const uint16_t color=uint16_t(((v>>3)<<11)|((v>>2)<<5)|(v>>3));metadata[172+i*2]=uint8_t(color);metadata[173+i*2]=uint8_t(color>>8);}
    out.seekp(0);write(metadata.data(),metadata.size());out.close();require(bool(out),"Cannot finish temporary PWS output.");
    if(!proceed(65))return false;
    const auto tmp=ctb_utf8(temp.path);const auto checked=inspect_anycubic_v1(tmp,[&](size_t i,size_t n){return proceed(65+int(15*i/n));},pw0);
    if(checked.raster.canceled)return false;
    require(checked.raster.layer_count==r.layer_count&&checked.raster.plane_count==1&&checked.image_offset==inspected.image_offset&&
        checked.raster.width==r.width&&checked.raster.height==r.height&&(pw0||checked.raster.gray==0)&&checked.pixel_size_um==inspected.pixel_size_um&&checked.reported_aa==inspected.reported_aa&&checked.checksum_layers==inspected.checksum_layers,"PWS output metadata mismatch.");
    std::ifstream staged(temp.path,std::ios::binary);require(bool(staged),"Cannot reopen staged PWS output.");
    std::vector<uint8_t> actual_meta(metadata.size());read_at(staged,0,actual_meta.data(),actual_meta.size(),checked.raster.file_size);require(actual_meta==metadata,"PWS output template, record or preview data changed.");
    const auto verified=inspect_sl1_archive(sl1_source,[&](size_t i,size_t n){return proceed(80+int(19*i/n));},[&](size_t i,const std::vector<uint8_t>& png_bytes){
        png::ImageGreyscale image{};require(png::decode_png(png::ReadBuf{png_bytes.data(),png_bytes.size()},image),"Cannot verify original SL1 exposure.");
        const auto actual=read_anycubic_v1_layer(tmp,checked,i,0);require(actual.pixels==image.buf,"Anycubic output changed original exposure values.");
        std::array<uint8_t,32> original_record{};read_at(in,uint64_t(r.layer_table)+i*32,original_record.data(),original_record.size(),r.file_size);
        require(std::equal(original_record.begin()+8,original_record.end(),actual_meta.begin()+r.layer_table+i*32+8),"PWS output changed template layer settings.");
    });
    if(verified.canceled)return false;
    require(verified.archive_size==source.archive_size&&verified.archive_write_stamp==source.archive_write_stamp&&template_same(),"PWS source or template changed during verification.");
    if(!proceed(100))return false;
    require(source_same()&&template_same()&&std::filesystem::file_size(temp.path)==checked.raster.file_size&&std::filesystem::last_write_time(temp.path)==checked.raster.modified,"PWS source or staged output changed.");
    staged.close();in.close();commit_ctb_new_file(temp.path,dest);return true;
}
bool export_pws_v1_with_template(const std::string& source,const std::string& templ,const std::string& dest,const std::function<bool(int)>& progress){return export_anycubic_v1_with_template(source,templ,dest,progress,false);}
bool export_pw0_v1_with_template(const std::string& source,const std::string& templ,const std::string& dest,const std::function<bool(int)>& progress){return export_anycubic_v1_with_template(source,templ,dest,progress,true);}
static bool export_ctb_family_impl(const std::string& sl1_source,const std::string& ctb_template,
    const std::string& destination,const std::function<bool(int)>& progress,bool cbddlp,bool legacy=false)
{
    auto proceed=[&](int v){return !progress || progress(v);};
    const auto target=std::filesystem::u8path(destination);
    auto ext=target.extension().string();std::transform(ext.begin(),ext.end(),ext.begin(),[](unsigned char x){return char(std::tolower(x));});
    require(ext==(legacy?".photon":cbddlp?".cbddlp":".ctb")&&!std::filesystem::exists(target),"Choose a new output filename with the exact template format extension.");
    const auto source_path=std::filesystem::u8path(sl1_source);
    const auto source_size=std::filesystem::file_size(source_path);const auto source_stamp=std::filesystem::last_write_time(source_path);
    auto source_same=[&]{return std::filesystem::file_size(source_path)==source_size && std::filesystem::last_write_time(source_path)==source_stamp;};
    const auto source=inspect_sl1_archive(sl1_source,[&](size_t i,size_t n){return proceed(int(15*i/n));});
    if(source.canceled)return false;
    const auto profile=inspect_ctb_family_impl(ctb_template,[&](size_t i,size_t n){return proceed(15+int(15*i/n));},cbddlp,legacy);
    if(profile.canceled)return false;
    require(profile.cbddlp==cbddlp&&profile.plane_count==1&&profile.version==(legacy?1u:2u),"Only same-format single-level CTB/CBDDLP templates can be exported; multi-level exposure is inspection-only.");
    auto matches=[](double a,double b){return std::isfinite(a)&&std::isfinite(b)&&std::abs(a-b)<=1.e-4*std::max(1.,std::abs(a));};
    // UVtools' actual CTB ProjectorType is normal or horizontal mirror only.
    require(!source.portrait && !source.mirror_y && source.mirror_x==profile.mirrored &&
        source.width==profile.width && source.height==profile.height &&
        matches(source.display_width_mm,profile.platform_x) && matches(source.display_height_mm,profile.platform_y) &&
        matches(source.layer_height,profile.layer_height) && matches(source.initial_layer_height_mm,source.layer_height) &&
        source.expected_layers==profile.layer_count && (legacy||!profile.machine.empty()) &&
        matches(source.exposure_seconds,profile.common_exposure) && matches(source.initial_exposure_seconds,profile.bottom_exposure),
        "SL1 raster axes, display size, layer count, height, exposure or mirror flags do not match the CTB template.");
    for(size_t i=0;i<profile.layers.size();++i)
        require(profile.layers[i].exposure>0 && std::abs(double(profile.layers[i].z)-double(i+1)*source.layer_height)<=
            .0002+2.e-7*double(i+1)*source.layer_height,"CTB template Z schedule or exposure is incompatible.");
    if(legacy){
        require(!profile.repeated_z_records&&!profile.decreasing_z_records&&profile.bottom_layers>0&&profile.common_exposure>0&&profile.bottom_exposure>0,"Legacy Photon template has an unsupported exposure schedule.");
        for(size_t i=0;i<profile.layers.size();++i)require(matches(profile.layers[i].exposure,i<profile.bottom_layers?profile.bottom_exposure:profile.common_exposure)&&profile.layers[i].z<=profile.platform_z,"Legacy Photon template has nonstandard layer exposure or Z settings.");
    }
    const auto template_path=std::filesystem::u8path(ctb_template);
    auto template_same=[&]{return std::filesystem::file_size(template_path)==profile.file_size &&
        std::filesystem::last_write_time(template_path)==profile.modified;};
    require(template_same(),"CTB template changed after inspection.");
    std::ifstream in(template_path,std::ios::binary);require(bool(in),"Cannot open CTB template.");
    const size_t output_header_size=legacy?legacy_header_size:header_size;
    std::array<uint8_t,header_size> header{};read_at(in,0,header.data(),output_header_size,profile.file_size);
    // Only the published v2 layout: header, 60-byte print parameters,
    // 76-byte slicer info, ASCII machine name, optional preview(s), table/data.
    std::array<uint8_t,60> ext1{};std::array<uint8_t,76> ext2{};
    std::vector<CtbSectionRange> ranges;
    add_range(ranges,0,output_header_size,profile.file_size);
    if(!legacy){
    require(le32(header.data()+88)==60 && le32(header.data()+108)==76 &&
        le32(header.data()+20)==0 && le32(header.data()+24)==0 &&
        le16(header.data()+96)>0 && le16(header.data()+98)>0,
        "The CTB template has unsupported metadata layout or light settings.");
    const uint32_t ext1_offset=le32(header.data()+84),ext2_offset=le32(header.data()+104);
    read_at(in,ext1_offset,ext1.data(),ext1.size(),profile.file_size);
    read_at(in,ext2_offset,ext2.data(),ext2.size(),profile.file_size);
    for(size_t off:{0u,4u,8u,12u,16u,32u,36u})
        require(std::isfinite(lefloat(ext1.data()+off)) && lefloat(ext1.data()+off)>=0.f,"Invalid CTB template motion settings.");
    require(lefloat(ext1.data()+4)>0 && lefloat(ext1.data()+12)>0 && lefloat(ext1.data()+16)>0 &&
        le32(ext1.data()+40)==profile.bottom_layers && le32(ext2.data()+64)==0,
        "Incomplete CTB template motion settings or unsupported extension.");
    const uint32_t machine_offset=le32(ext2.data()+28),machine_size=le32(ext2.data()+32);
    add_range(ranges,ext1_offset,ext1.size(),profile.file_size);
    add_range(ranges,ext2_offset,ext2.size(),profile.file_size);
    add_range(ranges,machine_offset,machine_size,profile.file_size);
    }
    add_range(ranges,profile.layer_table,uint64_t(profile.layer_count)*layer_record_size,profile.file_size);
    for(const auto& l:profile.layers)add_range(ranges,l.offset,l.size,profile.file_size,true);
    std::vector<CtbPreviewTemplate> previews;
    for(uint32_t field:{60u,72u})if(const uint32_t offset=le32(header.data()+field)) {
        verify_preview(in,offset,profile.file_size,ranges);
        std::array<uint8_t,preview_record_size> h{};read_at(in,offset,h.data(),h.size(),profile.file_size);
        previews.emplace_back(h,field,profile.width,profile.height);
    }
    verify_ranges(ranges);
    // Unknown nonzero regions are not silently dropped when relocating
    // known sections. Accept only bounded zero alignment gaps.
    uint64_t covered=0;
    std::array<uint8_t,4096> gap{};
    for(const auto& r:ranges) {
        if(r.a>covered) {
            require(r.a-covered<=gap.size(),"CTB template has an undocumented section.");
            read_at(in,covered,gap.data(),size_t(r.a-covered),profile.file_size);
            require(std::all_of(gap.begin(),gap.begin()+size_t(r.a-covered),[](uint8_t v){return v==0;}),"CTB template has unknown nonzero data.");
        }
        covered=std::max(covered,r.b);
    }
    require(covered==profile.file_size,"CTB template has unsupported trailing data.");
    if(!proceed(30))return false;
    CtbTemporary temp(target);
    std::fstream out(temp.path,std::ios::binary|std::ios::out|std::ios::trunc);
    require(bool(out),"Cannot open temporary CTB file.");
    auto write=[&](const uint8_t* p,size_t n){out.write(reinterpret_cast<const char*>(p),std::streamsize(n));require(bool(out),"Cannot write CTB output.");};
    auto position=[&]{const auto p=out.tellp();require(p>=0 && uint64_t(p)<=max_file,"CTB output exceeds limits.");return uint32_t(p);};
    write(header.data(),output_header_size);
    if(!legacy){
    std::fill(ext1.begin()+20,ext1.begin()+32,0); // old resin estimate is not transferred
    put32(header.data()+84,position());write(ext1.data(),ext1.size());
    const uint32_t new_ext2=position();put32(header.data()+104,new_ext2);
    put32(ext2.data()+28,new_ext2+uint32_t(ext2.size()));write(ext2.data(),ext2.size());
    write(reinterpret_cast<const uint8_t*>(profile.machine.data()),profile.machine.size());
    }
    const uint32_t table=position();put32(header.data()+64,table);
    std::vector<std::array<uint8_t,layer_record_size>> definitions(profile.layer_count);
    std::array<uint8_t,layer_record_size> empty{};
    for(size_t i=0;i<definitions.size();++i){
        read_at(in,uint64_t(profile.layer_table)+i*layer_record_size,definitions[i].data(),layer_record_size,profile.file_size);
        write(empty.data(),empty.size());
    }
    size_t visited=0;
    const auto converted=inspect_sl1_archive(sl1_source,[&](size_t i,size_t n){return proceed(30+int(35*i/n));},
        [&](size_t i,const std::vector<uint8_t>& png_bytes){
            require(i==visited++ && i<definitions.size(),"SL1 layer order changed.");
            png::ImageGreyscale image{};
            require(png::decode_png(png::ReadBuf{png_bytes.data(),png_bytes.size()},image) &&
                image.cols==profile.width && image.rows==profile.height,"Cannot decode original SL1 exposure.");
            auto payload=cbddlp?encode_cbddlp_v2_exposure(image.buf):encode_ctb_v2_exposure(image.buf);
            for(auto& preview:previews)preview.projection.accumulate(image.buf,profile.width,profile.height);
            const uint32_t offset=position();
            require(uint64_t(offset)+payload.size()<=max_file,"CTB output exceeds limit.");
            put32(definitions[i].data()+12,offset);put32(definitions[i].data()+16,uint32_t(payload.size()));
            write(payload.data(),payload.size());
        });
    if(converted.canceled)return false;
    require(visited==profile.layer_count && converted.archive_size==source.archive_size &&
        converted.archive_write_stamp==source.archive_write_stamp && template_same(),"SL1 source or CTB template changed.");
    for(auto& preview:previews) {
        auto data=preview.projection.encode();
        const uint32_t offset=position();put32(header.data()+preview.header_field,offset);
        require(uint64_t(offset)+preview.header.size()+data.size()<=max_file,"CTB thumbnail exceeds output limit.");
        put32(preview.header.data()+8,offset+uint32_t(preview.header.size()));put32(preview.header.data()+12,uint32_t(data.size()));
        write(preview.header.data(),preview.header.size());write(data.data(),data.size());
    }
    out.seekp(table);for(const auto& d:definitions)write(d.data(),d.size());
    out.seekp(0);write(header.data(),output_header_size);out.close();require(bool(out),"Cannot finish temporary CTB output.");
    if(!proceed(65))return false;
    const auto tmp=ctb_utf8(temp.path);
    const auto checked=inspect_ctb_family_impl(tmp,[&](size_t i,size_t n){return proceed(65+int(15*i/n));},cbddlp,legacy);
    if(checked.canceled)return false;
    require(checked.cbddlp==cbddlp&&checked.version==profile.version&&checked.plane_count==1&&checked.width==profile.width && checked.height==profile.height && checked.machine==profile.machine &&
        checked.layers.size()==source.expected_layers && checked.previews==profile.previews,"CTB output metadata mismatch.");
    std::ifstream staged(temp.path,std::ios::binary);require(bool(staged),"Cannot verify CTB output.");
    std::array<uint8_t,header_size> check_header{};read_at(staged,0,check_header.data(),output_header_size,checked.file_size);
    require(check_header==header,"CTB output header changed.");
    if(!legacy){
    std::array<uint8_t,60> check1{};std::array<uint8_t,76> check2{};
    read_at(staged,le32(header.data()+84),check1.data(),check1.size(),checked.file_size);
    read_at(staged,le32(header.data()+104),check2.data(),check2.size(),checked.file_size);
    require(check1==ext1 && check2==ext2,"CTB output template settings changed.");
    }
    const auto verified=inspect_sl1_archive(sl1_source,[&](size_t i,size_t n){return proceed(80+int(19*i/n));},
        [&](size_t i,const std::vector<uint8_t>& png_bytes) {
            png::ImageGreyscale image{};
            require(png::decode_png(png::ReadBuf{png_bytes.data(),png_bytes.size()},image),"Cannot verify original SL1 exposure.");
            const auto actual=read_ctb_family_layer(tmp,checked,i);
            require(actual.pixels==image.buf,"CTB output changed exposure values.");
            std::array<uint8_t,layer_record_size> a{},b{};
            read_at(in,uint64_t(profile.layer_table)+i*layer_record_size,a.data(),a.size(),profile.file_size);
            read_at(staged,uint64_t(checked.layer_table)+i*layer_record_size,b.data(),b.size(),checked.file_size);
            require(std::equal(a.begin(),a.begin()+12,b.begin()) && std::equal(a.begin()+20,a.end(),b.begin()+20),
                "CTB output changed template layer settings.");
        });
    if(verified.canceled)return false;
    require(verified.archive_size==source.archive_size && verified.archive_write_stamp==source.archive_write_stamp && template_same(),
        "SL1 source or CTB template changed during verification.");
    if(!proceed(100))return false;
    require(source_same() && template_same() && std::filesystem::file_size(temp.path)==checked.file_size &&
        std::filesystem::last_write_time(temp.path)==checked.modified,"Source or temporary CTB output changed.");
    staged.close();in.close();commit_ctb_new_file(temp.path,target);
    return true;
}
namespace {
std::string original_plane_name(size_t layer,size_t plane){
    std::ostringstream out;out.imbue(std::locale::classic());
    out<<"layers/"<<std::setw(6)<<std::setfill('0')<<layer+1<<"-plane-"<<std::setw(2)<<plane+1<<".png";
    return out.str();
}
template<class Image>
void verify_original_png(const uint8_t* bytes,size_t size,const Image& image){
    png::ImageGreyscale checked{};
    require(png::decode_png(png::ReadBuf{bytes,size},checked)&&checked.cols==image.width&&checked.rows==image.height&&checked.buf==image.pixels,
        "Original exposure PNG changed pixel values.");
}
template<class ReadLayer>
void save_original_layer_png(const std::string& source,const CtbInspection& inspected,size_t layer,size_t plane,const std::string& destination,ReadLayer read_layer)
{
    const auto dest=std::filesystem::u8path(destination);auto ext=dest.extension().string();
    std::transform(ext.begin(),ext.end(),ext.begin(),[](unsigned char c){return char(std::tolower(c));});
    require(ext==".png"&&!std::filesystem::exists(dest),"Choose a new PNG output filename.");
    const auto image=read_layer(layer,plane);
    const auto encoded=sla::PNGRasterEncoder{}(image.pixels.data(),image.width,image.height,1);
    require(encoded.size()>0&&encoded.size()<=max_payload,"Cannot encode original exposure PNG.");
    verify_original_png(static_cast<const uint8_t*>(encoded.data()),encoded.size(),image);
    CtbTemporary temp(dest);
    std::ofstream out(temp.path,std::ios::binary);require(bool(out),"Cannot open temporary exposure PNG.");
    out.write(reinterpret_cast<const char*>(encoded.data()),std::streamsize(encoded.size()));out.close();require(bool(out),"Cannot save exposure PNG.");
    // Reopen the actual staged file and compare with a fresh, validated source read.
    std::ifstream staged(temp.path,std::ios::binary);require(bool(staged),"Cannot reopen original exposure PNG.");
    std::vector<uint8_t> bytes(encoded.size());
    staged.read(reinterpret_cast<char*>(bytes.data()),std::streamsize(bytes.size()));
    require(bool(staged)&&staged.peek()==std::char_traits<char>::eof(),"Original exposure PNG size mismatch.");
    staged.close();
    verify_original_png(bytes.data(),bytes.size(),read_layer(layer,plane));
    const auto path=std::filesystem::u8path(source);
    require(std::filesystem::file_size(path)==inspected.file_size&&std::filesystem::last_write_time(path)==inspected.modified,
        "Exposure source changed during export.");
    commit_ctb_new_file(temp.path,dest);
}
template<class ReadLayer>
bool export_original_exposure_zip(const std::string& source,const CtbInspection& inspected,const std::string& destination,
    const std::function<bool(int)>& progress,ReadLayer read_layer,const char* format)
{
    const auto dest=std::filesystem::u8path(destination);auto ext=dest.extension().string();
    std::transform(ext.begin(),ext.end(),ext.begin(),[](unsigned char c){return char(std::tolower(c));});
    require(ext==".zip"&&!std::filesystem::exists(dest),"Choose a new exposure ZIP output filename.");
    const size_t records=inspected.layers.size();
    require(!inspected.canceled&&inspected.layer_count&&inspected.plane_count>=1&&inspected.plane_count<=8&&
        records==uint64_t(inspected.layer_count)*inspected.plane_count&&records<=20000&&
        uint64_t(inspected.width)*inspected.height<=16ULL*1024*1024*1024/records,"Original exposure ZIP exceeds its work limit.");
    auto proceed=[&](int n){return !progress||progress(n);};
    if(!proceed(0))return false;
    CtbTemporary temp(dest);uint64_t payload=0;std::string manifest_text;
    {
        Zipper zip(ctb_utf8(temp.path),Zipper::NO_COMPRESSION);
        std::ostringstream manifest;manifest.imbue(std::locale::classic());manifest<<std::setprecision(9);
        manifest<<"physical_layer,original_plane,z_mm,exposure_seconds,light_off_seconds,black,gray,white,image\n";
        for(size_t plane=0;plane<inspected.plane_count;++plane)for(size_t layer=0;layer<inspected.layer_count;++layer){
            const size_t index=layer+plane*size_t(inspected.layer_count);
            if(!proceed(int(49*index/records)))return false;
            const auto image=read_layer(layer,plane);
            const auto encoded=sla::PNGRasterEncoder{}(image.pixels.data(),image.width,image.height,1);
            require(encoded.size()>0&&encoded.size()<=max_payload&&uint64_t(encoded.size())<=max_file-payload,"Original exposure ZIP exceeds output limit.");
            payload+=encoded.size();verify_original_png(static_cast<const uint8_t*>(encoded.data()),encoded.size(),image);
            const auto name=original_plane_name(layer,plane);
            zip.add_entry(name,encoded.data(),encoded.size());
            const auto& rec=inspected.layers[index];
            manifest<<layer+1<<','<<plane+1<<',';if(std::isfinite(rec.z))manifest<<rec.z;manifest<<','<<rec.exposure<<',';
            if(std::isfinite(rec.light_off))manifest<<rec.light_off;
            manifest<<','<<rec.black<<','<<rec.gray<<','<<rec.white<<','<<name<<'\n';
        }
        manifest_text=manifest.str();zip.add_entry("layers.csv");zip<<manifest_text;
        zip.add_entry("README.txt");zip<<std::string("Original decoded ")+format+" pixel values; each original plane is independent. Blank metadata means not reported. Not a printer job. No combined grayscale, motion profile or exposure calibration is inferred.\n";
        zip.finalize();
    }
    if(!proceed(50))return false;
    struct Reader{mz_zip_archive zip{};~Reader(){if(zip.m_pState)close_zip_reader(&zip);}} reader;
    require(open_zip_reader(&reader.zip,ctb_utf8(temp.path)),"Cannot reopen original exposure ZIP.");
    require(mz_zip_reader_get_num_files(&reader.zip)==records+2,"Original exposure ZIP entry count mismatch.");
    size_t manifest_size=0;void* manifest_data=mz_zip_reader_extract_file_to_heap(&reader.zip,"layers.csv",&manifest_size,0);
    require(manifest_data!=nullptr,"Missing original exposure ZIP manifest.");
    const bool manifest_ok=manifest_size==manifest_text.size()&&std::memcmp(manifest_data,manifest_text.data(),manifest_size)==0;mz_free(manifest_data);
    require(manifest_ok&&mz_zip_reader_locate_file(&reader.zip,"README.txt",nullptr,0)>=0,"Original exposure ZIP manifest mismatch.");
    for(size_t plane=0;plane<inspected.plane_count;++plane)for(size_t layer=0;layer<inspected.layer_count;++layer){
        const size_t index=layer+plane*size_t(inspected.layer_count);
        if(!proceed(50+int(49*index/records)))return false;
        const auto image=read_layer(layer,plane);
        const auto name=original_plane_name(layer,plane);
        const int entry=mz_zip_reader_locate_file(&reader.zip,name.c_str(),nullptr,0);
        require(entry>=0,"Missing original exposure ZIP image.");
        mz_zip_archive_file_stat stat{};
        require(mz_zip_reader_file_stat(&reader.zip,mz_uint(entry),&stat)&&stat.m_uncomp_size<=max_payload,"Invalid exposure ZIP image size.");
        std::vector<uint8_t> data(size_t(stat.m_uncomp_size));
        require(mz_zip_reader_extract_to_mem(&reader.zip,mz_uint(entry),data.data(),data.size(),0),"Cannot verify original exposure ZIP image.");
        verify_original_png(data.data(),data.size(),image);
    }
    if(!proceed(100))return false;
    const auto path=std::filesystem::u8path(source);
    require(std::filesystem::file_size(path)==inspected.file_size&&std::filesystem::last_write_time(path)==inspected.modified,"Exposure source changed during ZIP export.");
    close_zip_reader(&reader.zip);commit_ctb_new_file(temp.path,dest);return true;
}
// The metadata adapter is only for an image archive; each format keeps its own
// strict original payload decoder. GOO's light-off field is deliberately left blank.
template<class Inspection>
CtbInspection single_plane_metadata(const Inspection& original){
    CtbInspection result;result.width=original.width;result.height=original.height;
    result.layer_count=uint32_t(original.layers.size());result.canceled=original.canceled;
    result.file_size=original.file_size;result.modified=original.modified;
    result.layers.reserve(original.layers.size());
    for(const auto& layer:original.layers){
        CtbLayerInfo rec;rec.z=layer.z;rec.exposure=layer.exposure;
        rec.black=layer.black;rec.gray=layer.gray;rec.white=layer.white;
        rec.light_off=std::numeric_limits<float>::quiet_NaN();result.layers.push_back(rec);
    }
    return result;
}
} // namespace
void save_ctb_family_layer_png(const std::string& source,const CtbInspection& inspected,size_t layer,size_t plane,const std::string& destination){
    save_original_layer_png(source,inspected,layer,plane,destination,[&](size_t l,size_t p){return read_ctb_family_layer(source,inspected,l,p);});
}
bool export_ctb_family_exposure_zip(const std::string& source,const CtbInspection& inspected,const std::string& destination,const std::function<bool(int)>& progress){
    return export_original_exposure_zip(source,inspected,destination,progress,[&](size_t l,size_t p){return read_ctb_family_layer(source,inspected,l,p);},inspected.version==1?"legacy Photon/CBDDLP v1":"CTB/CBDDLP");
}
void save_pws_v1_layer_png(const std::string& source,const PwsInspection& inspected,size_t layer,const std::string& destination,size_t plane){
    save_original_layer_png(source,inspected.raster,layer,plane,destination,[&](size_t l,size_t p){return read_pws_v1_layer(source,inspected,l,p);});
}
bool export_pws_v1_exposure_zip(const std::string& source,const PwsInspection& inspected,const std::string& destination,const std::function<bool(int)>& progress){
    return export_original_exposure_zip(source,inspected.raster,destination,progress,[&](size_t l,size_t p){return read_pws_v1_layer(source,inspected,l,p);},"Photon Workshop PWS v1");
}
void save_pw0_v1_layer_png(const std::string& source,const PwsInspection& inspected,size_t layer,const std::string& destination){
    require(inspected.pw0,"PWS is not a PW0 direct exposure.");save_original_layer_png(source,inspected.raster,layer,0,destination,[&](size_t l,size_t){return read_pw0_v1_layer(source,inspected,l);});
}
bool export_pw0_v1_exposure_zip(const std::string& source,const PwsInspection& inspected,const std::string& destination,const std::function<bool(int)>& progress){
    require(inspected.pw0,"PWS is not a PW0 direct exposure.");return export_original_exposure_zip(source,inspected.raster,destination,progress,[&](size_t l,size_t){return read_pw0_v1_layer(source,inspected,l);},"Photon Workshop PW0 v1");
}
void save_goo_layer_png(const std::string& source,const GooInspection& inspected,size_t layer,const std::string& destination){
    save_original_layer_png(source,single_plane_metadata(inspected),layer,0,destination,[&](size_t l,size_t){return read_goo_layer(source,inspected,l);});
}
bool export_goo_exposure_zip(const std::string& source,const GooInspection& inspected,const std::string& destination,const std::function<bool(int)>& progress){
    const auto meta=single_plane_metadata(inspected);
    return export_original_exposure_zip(source,meta,destination,progress,[&](size_t l,size_t){return read_goo_layer(source,inspected,l);},"GOO V3.0");
}
void save_phz_v2_layer_png(const std::string& source,const PhzInspection& inspected,size_t layer,const std::string& destination){
    save_original_layer_png(source,single_plane_metadata(inspected),layer,0,destination,[&](size_t l,size_t){return read_phz_v2_layer(source,inspected,l);});
}
bool export_phz_v2_exposure_zip(const std::string& source,const PhzInspection& inspected,const std::string& destination,const std::function<bool(int)>& progress){
    auto meta=single_plane_metadata(inspected);
    for(size_t i=0;i<meta.layers.size();++i)meta.layers[i].light_off=inspected.layers[i].light_off;
    return export_original_exposure_zip(source,meta,destination,progress,[&](size_t l,size_t){return read_phz_v2_layer(source,inspected,l);},"PHZ v2");
}
bool export_ctb_v2_with_template(const std::string& source,const std::string& templ,const std::string& destination,const std::function<bool(int)>& progress){
    return export_ctb_family_impl(source,templ,destination,progress,false);
}
bool export_cbddlp_v2_with_template(const std::string& source,const std::string& templ,const std::string& destination,const std::function<bool(int)>& progress){
    return export_ctb_family_impl(source,templ,destination,progress,true);
}
bool export_photon_v1_with_template(const std::string& source,const std::string& templ,const std::string& destination,const std::function<bool(int)>& progress){
    return export_ctb_family_impl(source,templ,destination,progress,true,true);
}
} // namespace Slic3r
