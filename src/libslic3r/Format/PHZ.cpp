#include "PHZ.hpp"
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
    r.layer_height=lefloat(h.data()+8);r.common_exposure=lefloat(h.data()+12);r.bottom_exposure=lefloat(h.data()+16);r.bottom_layers=le32(h.data()+20);r.platform_x=lefloat(h.data()+76);r.platform_y=lefloat(h.data()+80);r.platform_z=lefloat(h.data()+84);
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

std::vector<uint8_t> encode_phz_v2_exposure(const std::vector<uint8_t>& pixels,uint32_t width,uint32_t height)
{
    require(width&&height&&uint64_t(width)*height==pixels.size()&&pixels.size()<=max_pixels,"PHZ exposure dimensions exceed limits.");
    std::vector<uint8_t> out;
    out.reserve(std::min<size_t>(pixels.size(),1024*1024));
    auto code=[](uint8_t v)->uint8_t{
        if(v==255)return 127;
        const unsigned k=v>>1;
        require(k<126 && (((k<<1)|(k&1))==v),"The SL1 contains gray values not exactly representable in PHZ v2. No lossy conversion was performed.");
        return uint8_t(k);
    };
    // Follow the known PHZ encoder's row/half-row framing and 125-repeat
    // limit. A high-bit color always introduces at least one real pixel.
    for(uint32_t y=0;y<height;++y) {
        for(uint32_t half=0;half<2;++half){
            const uint32_t start=half?width/2:0,end=half?width:width/2;
            for(uint32_t x=start;x<end;){
                const uint8_t v=pixels[size_t(y)*width+x],color=code(v);
                uint32_t stop=x+1;while(stop<end&&pixels[size_t(y)*width+stop]==v)++stop;
                out.push_back(uint8_t(0x80|color));
                uint32_t rest=stop-x-1;
                while(rest){const uint32_t n=std::min(125u,rest);out.push_back(uint8_t(n));rest-=n;}
                require(out.size()<=max_payload,"PHZ exposure payload exceeds limit.");
                x=stop;
            }
        }
    }
    PhzLayerInfo checked;decode_runs(out,pixels.size(),checked,nullptr);
    return out;
}
namespace {
void put32(uint8_t* p,uint32_t v){for(size_t i=0;i<4;++i)p[i]=uint8_t(v>>(8*i));}
struct PhzTemporary {
    std::filesystem::path path;
    explicit PhzTemporary(const std::filesystem::path& dest):
        path(dest.parent_path()/std::filesystem::u8path(boost::filesystem::unique_path("phz-export-%%%%-%%%%-%%%%.tmp").string())){
        require(!std::filesystem::exists(path),"Cannot create temporary PHZ output.");
    }
    ~PhzTemporary(){std::error_code e;std::filesystem::remove(path,e);}
};
std::string phz_utf8(const std::filesystem::path& path) {
    const auto u8=path.u8string();return std::string(reinterpret_cast<const char*>(u8.data()),u8.size());
}
void commit_phz_new_file(const std::filesystem::path& temp,const std::filesystem::path& dest) {
#ifdef _WIN32
    require(::_wrename(temp.c_str(),dest.c_str())==0,"Cannot safely create PHZ output. Existing files are not overwritten.");
#else
    std::error_code ec;std::filesystem::create_hard_link(temp,dest,ec);
    require(!ec,"Cannot safely create PHZ output. Existing files are not overwritten.");
#endif
}
struct PhzProjection {
    uint32_t width,height,fit_w,fit_h,x0,y0;
    std::vector<uint8_t> values;
    PhzProjection(uint32_t w,uint32_t h,uint32_t sw,uint32_t sh):width(w),height(h),values(size_t(w)*h,0) {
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
struct PhzPreviewTemplate {
    std::array<uint8_t,preview_record_size> header{};
    uint32_t header_field=0;
    PhzProjection projection;
    PhzPreviewTemplate(std::array<uint8_t,preview_record_size> h,uint32_t field,uint32_t w,uint32_t ht):
        header(h),header_field(field),projection(le32(h.data()),le32(h.data()+4),w,ht){}
};
}

bool export_phz_v2_with_template(const std::string& sl1_source,const std::string& phz_template,
    const std::string& destination,const std::function<bool(int)>& progress)
{
    auto proceed=[&](int v){return !progress||progress(v);};
    const auto target=std::filesystem::u8path(destination);
    auto ext=target.extension().string();std::transform(ext.begin(),ext.end(),ext.begin(),[](unsigned char x){return char(std::tolower(x));});
    require(ext==".phz"&&!std::filesystem::exists(target),"Choose a new PHZ output filename.");
    const auto source_path=std::filesystem::u8path(sl1_source);
    const auto source_size=std::filesystem::file_size(source_path);const auto source_stamp=std::filesystem::last_write_time(source_path);
    auto source_same=[&]{return std::filesystem::file_size(source_path)==source_size&&std::filesystem::last_write_time(source_path)==source_stamp;};
    const auto source=inspect_sl1_archive(sl1_source,[&](size_t i,size_t n){return proceed(int(15*i/n));});
    if(source.canceled)return false;
    const auto profile=inspect_phz_v2(phz_template,[&](size_t i,size_t n){return proceed(15+int(15*i/n));});
    if(profile.canceled)return false;
    auto matches=[](double a,double b){return std::isfinite(a)&&std::isfinite(b)&&std::abs(a-b)<=1.e-4*std::max(1.,std::abs(a));};
    // The actual PHZ implementation uses normal or horizontal mirror.
    require(!source.portrait&&!source.mirror_y&&source.mirror_x==profile.mirrored&&
        source.width==profile.width&&source.height==profile.height&&
        matches(source.display_width_mm,profile.platform_x)&&matches(source.display_height_mm,profile.platform_y)&&
        matches(source.layer_height,profile.layer_height)&&matches(source.initial_layer_height_mm,source.layer_height)&&
        source.expected_layers==profile.layer_count&&!profile.machine.empty()&&
        matches(source.exposure_seconds,profile.common_exposure)&&matches(source.initial_exposure_seconds,profile.bottom_exposure),
        "SL1 raster axes, display size, layer count, height, exposure or mirror flags do not match the PHZ template.");
    for(size_t i=0;i<profile.layers.size();++i)
        require(profile.layers[i].exposure>0&&std::abs(double(profile.layers[i].z)-double(i+1)*source.layer_height)<=
            .0002+2.e-7*double(i+1)*source.layer_height,"PHZ template Z schedule or exposure is incompatible.");
    const auto template_path=std::filesystem::u8path(phz_template);
    auto template_same=[&]{return std::filesystem::file_size(template_path)==profile.file_size&&
        std::filesystem::last_write_time(template_path)==profile.modified;};
    require(template_same(),"PHZ template changed.");
    std::ifstream in(template_path,std::ios::binary);require(bool(in),"Cannot open PHZ template.");
    std::array<uint8_t,header_size> header{};read_at(in,0,header.data(),header.size(),profile.file_size);
    require(le32(header.data()+100)==profile.bottom_layers&&le16(header.data()+60)>0&&le16(header.data()+62)>0&&
        lefloat(header.data()+112)>0&&lefloat(header.data()+120)>0&&lefloat(header.data()+124)>0&&
        (le32(header.data()+176)==28||le32(header.data()+176)==0),
        "PHZ template has incomplete motion, exposure or unsupported format settings.");
    const uint32_t machine_offset=le32(header.data()+144),machine_size=le32(header.data()+148);
    std::vector<PhzSectionRange> ranges;
    add_range(ranges,0,header.size(),profile.file_size);
    add_range(ranges,machine_offset,machine_size,profile.file_size);
    add_range(ranges,profile.layer_table,uint64_t(profile.layer_count)*layer_record_size,profile.file_size);
    for(const auto& l:profile.layers)add_range(ranges,l.offset,l.size,profile.file_size,true);
    std::vector<PhzPreviewTemplate> previews;
    for(uint32_t field:{32u,44u})if(const uint32_t offset=le32(header.data()+field)) {
        verify_preview(in,offset,profile.file_size,ranges);
        std::array<uint8_t,preview_record_size> h{};read_at(in,offset,h.data(),h.size(),profile.file_size);
        previews.emplace_back(h,field,profile.width,profile.height);
    }
    verify_ranges(ranges);
    uint64_t covered=0;std::array<uint8_t,4096> gap{};
    for(const auto& r:ranges){
        if(r.a>covered){
            require(r.a-covered<=gap.size(),"PHZ template has an undocumented section.");
            read_at(in,covered,gap.data(),size_t(r.a-covered),profile.file_size);
            require(std::all_of(gap.begin(),gap.begin()+size_t(r.a-covered),[](uint8_t v){return v==0;}),"PHZ template has unknown nonzero data.");
        }
        covered=std::max(covered,r.b);
    }
    require(covered==profile.file_size,"PHZ template has unsupported trailing data.");
    if(!proceed(30))return false;
    PhzTemporary temp(target);
    std::fstream out(temp.path,std::ios::binary|std::ios::out|std::ios::trunc);
    require(bool(out),"Cannot open temporary PHZ file.");
    auto write=[&](const uint8_t* p,size_t n){out.write(reinterpret_cast<const char*>(p),std::streamsize(n));require(bool(out),"Cannot write PHZ output.");};
    auto position=[&]{const auto p=out.tellp();require(p>=0&&uint64_t(p)<=max_file,"PHZ output exceeds limits.");return uint32_t(p);};
    // Preserve actual motion/exposure settings, clear old model estimates.
    std::fill(header.begin()+128,header.begin()+140,0);
    write(header.data(),header.size());
    put32(header.data()+144,position());
    write(reinterpret_cast<const uint8_t*>(profile.machine.data()),profile.machine.size());
    const uint32_t table=position();put32(header.data()+36,table);
    std::vector<std::array<uint8_t,layer_record_size>> definitions(profile.layer_count);
    const std::array<uint8_t,layer_record_size> empty{};
    for(size_t i=0;i<definitions.size();++i){
        read_at(in,uint64_t(profile.layer_table)+i*layer_record_size,definitions[i].data(),layer_record_size,profile.file_size);
        write(empty.data(),empty.size());
    }
    size_t visited=0;
    const auto converted=inspect_sl1_archive(sl1_source,[&](size_t i,size_t n){return proceed(30+int(35*i/n));},
        [&](size_t i,const std::vector<uint8_t>& png_bytes){
            require(i==visited++&&i<definitions.size(),"SL1 layer order changed.");
            png::ImageGreyscale image{};
            require(png::decode_png(png::ReadBuf{png_bytes.data(),png_bytes.size()},image)&&
                image.cols==profile.width&&image.rows==profile.height,"Cannot decode original SL1 exposure.");
            auto payload=encode_phz_v2_exposure(image.buf,profile.width,profile.height);
            for(auto& preview:previews)preview.projection.accumulate(image.buf,profile.width,profile.height);
            const uint32_t offset=position();require(uint64_t(offset)+payload.size()<=max_file,"PHZ output exceeds limit.");
            put32(definitions[i].data()+12,offset);put32(definitions[i].data()+16,uint32_t(payload.size()));
            write(payload.data(),payload.size());
        });
    if(converted.canceled)return false;
    require(visited==profile.layer_count&&converted.archive_size==source.archive_size&&
        converted.archive_write_stamp==source.archive_write_stamp&&template_same(),"SL1 source or PHZ template changed.");
    for(auto& preview:previews){
        auto data=preview.projection.encode();
        const uint32_t offset=position();put32(header.data()+preview.header_field,offset);
        require(uint64_t(offset)+preview.header.size()+data.size()<=max_file,"PHZ thumbnail exceeds output limit.");
        put32(preview.header.data()+8,offset+uint32_t(preview.header.size()));put32(preview.header.data()+12,uint32_t(data.size()));
        write(preview.header.data(),preview.header.size());write(data.data(),data.size());
    }
    out.seekp(table);for(const auto& d:definitions)write(d.data(),d.size());
    out.seekp(0);write(header.data(),header.size());out.close();require(bool(out),"Cannot finish temporary PHZ output.");
    if(!proceed(65))return false;
    const auto tmp=phz_utf8(temp.path);
    const auto checked=inspect_phz_v2(tmp,[&](size_t i,size_t n){return proceed(65+int(15*i/n));});
    if(checked.canceled)return false;
    require(checked.width==profile.width&&checked.height==profile.height&&checked.machine==profile.machine&&
        checked.layers.size()==source.expected_layers&&checked.previews==profile.previews,"PHZ output metadata mismatch.");
    std::ifstream staged(temp.path,std::ios::binary);require(bool(staged),"Cannot verify PHZ output.");
    std::array<uint8_t,header_size> check_header{};read_at(staged,0,check_header.data(),check_header.size(),checked.file_size);
    require(check_header==header,"PHZ output header changed.");
    const auto verified=inspect_sl1_archive(sl1_source,[&](size_t i,size_t n){return proceed(80+int(19*i/n));},
        [&](size_t i,const std::vector<uint8_t>& png_bytes){
            png::ImageGreyscale image{};
            require(png::decode_png(png::ReadBuf{png_bytes.data(),png_bytes.size()},image),"Cannot verify original SL1 exposure.");
            const auto actual=read_phz_v2_layer(tmp,checked,i);
            require(actual.pixels==image.buf,"PHZ output changed exposure values.");
            std::array<uint8_t,layer_record_size> a{},b{};
            read_at(in,uint64_t(profile.layer_table)+i*layer_record_size,a.data(),a.size(),profile.file_size);
            read_at(staged,uint64_t(checked.layer_table)+i*layer_record_size,b.data(),b.size(),checked.file_size);
            require(std::equal(a.begin(),a.begin()+12,b.begin())&&std::equal(a.begin()+20,a.end(),b.begin()+20),
                "PHZ output changed original template layer settings.");
        });
    if(verified.canceled)return false;
    require(verified.archive_size==source.archive_size&&verified.archive_write_stamp==source.archive_write_stamp&&template_same(),
        "SL1 source or PHZ template changed during verification.");
    if(!proceed(100))return false;
    require(source_same()&&template_same()&&std::filesystem::file_size(temp.path)==checked.file_size&&
        std::filesystem::last_write_time(temp.path)==checked.modified,"Source or temporary PHZ output changed.");
    staged.close();in.close();commit_phz_new_file(temp.path,target);
    return true;
}
} // namespace Slic3r
