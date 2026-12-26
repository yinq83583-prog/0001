#include "GOO.hpp"
#include "SL1.hpp"
#include "libslic3r/PNGReadWrite.hpp"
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
    // The manufacturer checksum is weak; use a separate change fingerprint,
    // not a cryptographic authentication or a replacement for that checksum.
    info.fingerprint=14695981039346656037ULL;
    for(uint8_t v:payload){info.fingerprint^=v;info.fingerprint*=1099511628211ULL;}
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
    result.common_exposure=befloat(header.data()+195336);result.bottom_exposure=befloat(header.data()+195369);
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
    require(info.checksum==old.checksum && info.fingerprint==old.fingerprint && info.black==old.black && info.gray==old.gray && info.white==old.white,
        "GOO layer changed after inspection.");
    return image;
}
std::vector<uint8_t> encode_goo_exposure(const std::vector<uint8_t>& pixels)
{
    require(!pixels.empty() && pixels.size()<=max_pixels,"GOO exposure pixel count exceeds limits.");
    std::vector<uint8_t> output;
    output.reserve(std::min<size_t>(pixels.size()+2,1024*1024));
    output.push_back(0x55);
    for(size_t i=0;i<pixels.size();) {
        const uint8_t color=pixels[i];size_t end=i+1;
        while(end<pixels.size() && pixels[end]==color && end-i<0x0fffffff)++end;
        const uint32_t run=uint32_t(end-i);
        const unsigned len=run<=0xf?0:(run<=0xfff?1:(run<=0xfffff?2:3));
        const unsigned type=color==0?0:(color==255?3:1);
        output.push_back(uint8_t((type<<6)|(len<<4)|(run&15)));
        if(type==1)output.push_back(color);
        for(unsigned k=len;k>0;--k)output.push_back(uint8_t(run>>(4+8*(k-1))));
        require(output.size()+1<=max_payload,"GOO encoded layer exceeds size limit.");
        i=end;
    }
    unsigned sum=0;for(size_t i=1;i<output.size();++i)sum=(sum+output[i])&255;
    output.push_back(uint8_t(255-sum));
    GooLayerInfo checked;inspect_rle(output,pixels.size(),checked,nullptr);
    return output;
}

namespace {
struct GooTemporary {
    std::filesystem::path path;
    explicit GooTemporary(const std::filesystem::path& dest):
        path(dest.parent_path()/std::filesystem::u8path(boost::filesystem::unique_path("goo-export-%%%%-%%%%-%%%%.tmp").string())){
        require(!std::filesystem::exists(path),"Cannot create temporary GOO output.");
    }
    ~GooTemporary(){std::error_code ec;std::filesystem::remove(path,ec);}
};
std::string utf8_path(const std::filesystem::path& p){
    const auto u8=p.u8string();return std::string(reinterpret_cast<const char*>(u8.data()),u8.size());
}
void commit_goo_new_file(const std::filesystem::path& temp,const std::filesystem::path& dest){
#ifdef _WIN32
    require(::_wrename(temp.c_str(),dest.c_str())==0,"Cannot safely create GOO output. Existing files are not overwritten.");
#else
    std::error_code ec;std::filesystem::create_hard_link(temp,dest,ec);
    require(!ec,"Cannot safely create GOO output. Existing files are not overwritten.");
#endif
}
void put32(uint8_t* p,uint32_t v){for(size_t i=0;i<4;++i)p[i]=uint8_t(v>>(24-8*i));}
struct Projection {
    uint32_t side,width,height,x0,y0;
    std::vector<uint8_t> pixels;
    Projection(uint32_t s,uint32_t w,uint32_t h):side(s),pixels(size_t(s)*s,0) {
        const double scale=double(s)/std::max(w,h);
        width=std::max(1u,uint32_t(w*scale));height=std::max(1u,uint32_t(h*scale));
        x0=(side-width)/2;y0=(side-height)/2;
    }
    void accumulate(const std::vector<uint8_t>& p,uint32_t w,uint32_t h){
        for(uint32_t y=0;y<height;++y)for(uint32_t x=0;x<width;++x) {
            const auto sx=std::min<size_t>(w-1,size_t((x+.5)*w/width));
            const auto sy=std::min<size_t>(h-1,size_t((y+.5)*h/height));
            auto& v=pixels[size_t(y+y0)*side+x+x0];
            v=std::max(v,p[sy*w+sx]);
        }
    }
    void write565(uint8_t* dst)const{
        for(uint8_t v:pixels) {
            const uint16_t color=uint16_t((uint16_t(v>>3)<<11)|(uint16_t(v>>2)<<5)|(v>>3));
            *dst++=uint8_t(color>>8);*dst++=uint8_t(color);
        }
    }
};
}

bool export_goo_with_template(const std::string& sl1_source,const std::string& goo_template,
    const std::string& destination,const std::function<bool(int)>& progress)
{
    auto proceed=[&](int value){return !progress || progress(value);};
    const auto target=std::filesystem::u8path(destination);
    auto extension=target.extension().string();
    std::transform(extension.begin(),extension.end(),extension.begin(),[](unsigned char c){return char(std::tolower(c));});
    require(extension==".goo" && !std::filesystem::exists(target),"Choose a new GOO output filename.");
    const auto source_path=std::filesystem::u8path(sl1_source);
    const auto source_size=std::filesystem::file_size(source_path);
    const auto source_stamp=std::filesystem::last_write_time(source_path);
    auto same_source=[&]{return std::filesystem::file_size(source_path)==source_size &&
        std::filesystem::last_write_time(source_path)==source_stamp;};
    const auto source=inspect_sl1_archive(sl1_source,[&](size_t i,size_t n){return proceed(int(15*i/n));});
    if(source.canceled)return false;
    const auto profile=inspect_goo_file(goo_template,[&](size_t i,size_t n){return proceed(15+int(15*i/n));});
    if(profile.canceled)return false;
    auto matches=[](double a,double b){return std::isfinite(a)&&std::isfinite(b)&&std::abs(a-b)<=1.e-4*std::max(1.,std::abs(a));};
    // Only verified matching native landscape raster axes; never infer a
    // printer conversion, orientation, mirroring or lift/retract profile.
    require(!source.portrait && source.width==profile.width && source.height==profile.height &&
        source.mirror_x==profile.mirror_x && source.mirror_y==profile.mirror_y &&
        matches(source.display_width_mm,profile.platform_x) && matches(source.display_height_mm,profile.platform_y) &&
        matches(source.layer_height,profile.layer_height) && source.initial_layer_height_mm>0. &&
        matches(source.initial_layer_height_mm,source.layer_height) &&
        source.expected_layers==profile.layers.size() && !profile.machine.empty() &&
        matches(source.exposure_seconds,profile.common_exposure) &&
        matches(source.initial_exposure_seconds,profile.bottom_exposure),
        "SL1 raster axes, display size, layer count, height, exposure or mirror flags do not match the GOO template.");
    for(size_t i=0;i<profile.layers.size();++i)
        require(std::abs(double(profile.layers[i].z)-double(i+1)*source.layer_height)<=
            .0002+2.e-7*double(i+1)*source.layer_height,"GOO template Z schedule does not match the SL1 layers.");
    if(!proceed(30))return false;
    const auto template_path=std::filesystem::u8path(goo_template);
    auto same_template=[&]{
        return std::filesystem::file_size(template_path)==profile.file_size &&
            std::filesystem::last_write_time(template_path)==profile.modified;
    };
    require(same_template(),"GOO template changed after inspection.");
    GooTemporary temp(target);
    std::ifstream in(template_path,std::ios::binary);
    std::fstream out(temp.path,std::ios::binary|std::ios::out|std::ios::trunc);
    require(bool(in) && bool(out),"Cannot open temporary GOO writer.");
    std::vector<uint8_t> header(header_size);read_exact(in,header.data(),header.size());
    // Never carry material-volume, weight or price estimates from an
    // unrelated template. Motion, exposure and remaining metadata stay exact.
    std::fill(header.begin()+195450,header.begin()+195462,0);
    auto write=[&](const uint8_t* p,size_t n){out.write(reinterpret_cast<const char*>(p),std::streamsize(n));require(bool(out),"Cannot write temporary GOO file.");};
    write(header.data(),header.size());
    Projection small(116,profile.width,profile.height),big(290,profile.width,profile.height);
    uint64_t written=header.size();size_t visited=0;
    const auto encoded=inspect_sl1_archive(sl1_source,[&](size_t i,size_t n){return proceed(30+int(35*i/n));},
        [&](size_t i,const std::vector<uint8_t>& png_bytes) {
            require(i==visited++ && i<profile.layers.size(),"SL1 layer order changed during conversion.");
            png::ImageGreyscale image{};
            require(png::decode_png(png::ReadBuf{png_bytes.data(),png_bytes.size()},image) &&
                image.cols==profile.width && image.rows==profile.height,"Cannot decode original SL1 exposure.");
            auto payload=encode_goo_exposure(image.buf);
            small.accumulate(image.buf,profile.width,profile.height);big.accumulate(image.buf,profile.width,profile.height);
            std::array<uint8_t,layer_definition_size> d{};
            in.seekg(std::streamoff(profile.layers[i].offset-layer_definition_size));
            read_exact(in,d.data(),d.size());
            auto actual=parse_definition(d,profile);
            require(actual.z==profile.layers[i].z && actual.exposure==profile.layers[i].exposure,
                "GOO template layer changed during conversion.");
            put32(d.data()+66,uint32_t(payload.size()));
            require(written+d.size()+payload.size()+2+footer_size<=max_work,"GOO output exceeds validated size limit.");
            write(d.data(),d.size());write(payload.data(),payload.size());
            const uint8_t sep[2]={13,10};write(sep,2);
            written+=d.size()+payload.size()+2;
        });
    if(encoded.canceled)return false;
    require(visited==source.expected_layers && encoded.archive_write_stamp==source.archive_write_stamp &&
        encoded.archive_size==source.archive_size && same_template(),"SL1 source or GOO template changed.");
    std::array<uint8_t,footer_size> footer{};
    in.seekg(std::streamoff(profile.file_size-footer_size));read_exact(in,footer.data(),footer.size());
    write(footer.data(),footer.size());
    small.write565(header.data()+194);big.write565(header.data()+27108);
    out.seekp(0);write(header.data(),header.size());out.close();require(bool(out),"Cannot finish temporary GOO output.");
    if(!proceed(65))return false;
    const auto temp_path=utf8_path(temp.path);
    const auto inspected=inspect_goo_file(temp_path,[&](size_t i,size_t n){return proceed(65+int(15*i/n));});
    if(inspected.canceled)return false;
    require(inspected.width==profile.width && inspected.height==profile.height &&
        inspected.layers.size()==source.expected_layers && inspected.machine==profile.machine,
        "GOO verification metadata mismatch.");
    // Verify actual decoded output bytes against the original SL1 grayscale
    // images, and exact template layer definitions except the data length.
    std::ifstream staged(temp.path,std::ios::binary);require(bool(staged),"Cannot verify GOO output.");
    std::vector<uint8_t> checked_header(header_size);read_exact(staged,checked_header.data(),checked_header.size());
    require(checked_header==header,"GOO output header verification failed.");
    const auto verified=inspect_sl1_archive(sl1_source,[&](size_t i,size_t n){return proceed(80+int(19*i/n));},
        [&](size_t i,const std::vector<uint8_t>& png_bytes) {
            png::ImageGreyscale image{};
            require(png::decode_png(png::ReadBuf{png_bytes.data(),png_bytes.size()},image),"Cannot verify original SL1 exposure.");
            const auto pixels=read_goo_layer(temp_path,inspected,i);
            require(pixels.pixels==image.buf,"GOO output changed original exposure pixel values.");
            std::array<uint8_t,layer_definition_size> a{},b{};
            in.seekg(std::streamoff(profile.layers[i].offset-layer_definition_size));
            staged.seekg(std::streamoff(inspected.layers[i].offset-layer_definition_size));
            read_exact(in,a.data(),a.size());read_exact(staged,b.data(),b.size());
            require(std::equal(a.begin(),a.begin()+66,b.begin()),"GOO output changed original template layer settings.");
        });
    if(verified.canceled)return false;
    require(verified.archive_size==source.archive_size && verified.archive_write_stamp==source.archive_write_stamp &&
        same_template(),"Source or GOO template changed during verification.");
    if(!proceed(100))return false;
    require(same_source() && same_template() && std::filesystem::last_write_time(temp.path)==inspected.modified &&
        std::filesystem::file_size(temp.path)==inspected.file_size,"Template or temporary GOO output changed.");
    staged.close();in.close();
    commit_goo_new_file(temp.path,target);
    return true;
}
} // namespace Slic3r
