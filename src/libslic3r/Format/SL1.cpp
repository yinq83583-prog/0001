#include "SL1.hpp"
#include "libslic3r/ExPolygon.hpp"
#include "libslic3r/Config.hpp"
#include "libslic3r/libslic3r.h"
#include "libslic3r/Polygon.hpp"
#include "libslic3r/Point.hpp"
#include "libslic3r/Utils.hpp"
#include "libslic3r/Time.hpp"

#include <boost/algorithm/string/case_conv.hpp>
#include <boost/algorithm/string/predicate.hpp>
#include <algorithm>
#include <array>
#include <boost/log/trivial.hpp>
#include <boost/filesystem.hpp>

#include "libslic3r/Zipper.hpp"
#include "libslic3r/SLAPrint.hpp"

#include <cstdint>
#include <cstddef>
#include <miniz.h>
#include <functional>
#include <cctype>
#include <mutex>
#include <cmath>
#include <map>
#include <cassert>
#include <memory>
#include <exception>
#include <sstream>
#include <set>
#include <locale>
#include <iomanip>
#include <charconv>
#include <cstring>
#include <expat.h>
#include <optional>
#include <limits>
#include <iterator>
#include <filesystem>
#include <fstream>
#include <cstdio>

#include "libslic3r/Exception.hpp"
#include "libslic3r/I18N.hpp"
#include "libslic3r/SlicesToTriangleMesh.hpp"
#include "libslic3r/MarchingSquares.hpp"
#include "libslic3r/ClipperUtils.hpp"
#include "libslic3r/PrintConfig.hpp"
#include "libslic3r/SLA/RasterBase.hpp"
#include "libslic3r/SLA/OfficialCycleEstimate.hpp"
#include "libslic3r/miniz_extension.hpp"
#include "libslic3r/PNGReadWrite.hpp"
#include "libslic3r/LocalesUtils.hpp"
#include "libslic3r_version.h"

#include <boost/property_tree/ini_parser.hpp>
#include <boost/filesystem/path.hpp>
#include <boost/algorithm/string.hpp>
#include <vector>
#include <string>
#include <utility>
#include <string_view>
#include "libslic3r/SLA/Pad.hpp"

namespace marchsq {

template<> struct _RasterTraits<Slic3r::png::ImageGreyscale> {
    using Rst = Slic3r::png::ImageGreyscale;

    // The type of pixel cell in the raster
    using ValueType = uint8_t;

    // Value at a given position
    static uint8_t get(const Rst &rst, size_t row, size_t col)
    {
        return rst.get(row, col);
    }

    // Number of rows and cols of the raster
    static size_t rows(const Rst &rst) { return rst.rows; }
    static size_t cols(const Rst &rst) { return rst.cols; }
};

} // namespace marchsq

namespace Slic3r {

namespace {

struct PNGBuffer { std::vector<uint8_t> buf; std::string fname; };
struct ArchiveData {
    boost::property_tree::ptree profile, config;
    std::vector<PNGBuffer> images;
};

static const constexpr char *CONFIG_FNAME  = "config.ini";
static const constexpr char *PROFILE_FNAME = "prusaslicer.ini";

boost::property_tree::ptree read_ini(const mz_zip_archive_file_stat &entry,
                                     MZ_Archive &                    zip)
{
    std::string buf(size_t(entry.m_uncomp_size), '\0');

    if (!mz_zip_reader_extract_file_to_mem(&zip.arch, entry.m_filename,
                                           buf.data(), buf.size(), 0))
        throw Slic3r::FileIOError(zip.get_errorstr());

    boost::property_tree::ptree tree;
    std::stringstream ss(buf);
    boost::property_tree::read_ini(ss, tree);
    return tree;
}

PNGBuffer read_png(const mz_zip_archive_file_stat &entry,
                   MZ_Archive &                    zip,
                   const std::string &             name)
{
    std::vector<uint8_t> buf(entry.m_uncomp_size);

    if (!mz_zip_reader_extract_file_to_mem(&zip.arch, entry.m_filename,
                                           buf.data(), buf.size(), 0))
        throw Slic3r::FileIOError(zip.get_errorstr());

    return {std::move(buf), (name.empty() ? entry.m_filename : name)};
}

ArchiveData extract_sla_archive(const std::string &zipfname,
                                const std::string &exclude)
{
    ArchiveData arch;

    // Little RAII
    struct Arch: public MZ_Archive {
        Arch(const std::string &fname) {
            if (!open_zip_reader(&arch, fname))
                throw Slic3r::FileIOError(get_errorstr());
        }

        ~Arch() { close_zip_reader(&arch); }
    } zip (zipfname);

    mz_uint num_entries = mz_zip_reader_get_num_files(&zip.arch);

    for (mz_uint i = 0; i < num_entries; ++i)
    {
        mz_zip_archive_file_stat entry;

        if (mz_zip_reader_file_stat(&zip.arch, i, &entry))
        {
            std::string name = entry.m_filename;
            boost::algorithm::to_lower(name);

            if (boost::algorithm::contains(name, exclude)) continue;

            if (name == CONFIG_FNAME) arch.config = read_ini(entry, zip);
            if (name == PROFILE_FNAME) arch.profile = read_ini(entry, zip);

            if (boost::filesystem::path(name).extension().string() == ".png") {
                auto it = std::lower_bound(
                    arch.images.begin(), arch.images.end(), PNGBuffer{{}, name},
                    [](const PNGBuffer &r1, const PNGBuffer &r2) {
                        return std::less<std::string>()(r1.fname, r2.fname);
                    });

                arch.images.insert(it, read_png(entry, zip, name));
            }
        }
    }

    return arch;
}

ExPolygons rings_to_expolygons(const std::vector<marchsq::Ring> &rings,
                               double px_w, double px_h)
{
    auto polys = reserve_vector<ExPolygon>(rings.size());

    for (const marchsq::Ring &ring : rings) {
        Polygon poly; Points &pts = poly.points;
        pts.reserve(ring.size());

        for (const marchsq::Coord &crd : ring)
            pts.emplace_back(scaled(crd.c * px_w), scaled(crd.r * px_h));

        polys.emplace_back(poly);
    }

    // TODO: Is a union necessary?
    return union_ex(polys);
}

template<class Fn> void foreach_vertex(ExPolygon &poly, Fn &&fn)
{
    for (auto &p : poly.contour.points) fn(p);
    for (auto &h : poly.holes)
        for (auto &p : h.points) fn(p);
}

void invert_raster_trafo(ExPolygons &                  expolys,
                         const sla::RasterBase::Trafo &trafo,
                         coord_t                       width,
                         coord_t                       height)
{
    if (trafo.flipXY) std::swap(height, width);

    for (auto &expoly : expolys) {
        if (trafo.mirror_y)
            foreach_vertex(expoly, [height](Point &p) {p.y() = height - p.y(); });

        if (trafo.mirror_x)
            foreach_vertex(expoly, [width](Point &p) {p.x() = width - p.x(); });

        expoly.translate(-trafo.center_x, -trafo.center_y);

        if (trafo.flipXY)
            foreach_vertex(expoly, [](Point &p) { std::swap(p.x(), p.y()); });

        if ((trafo.mirror_x + trafo.mirror_y + trafo.flipXY) % 2) {
            expoly.contour.reverse();
            for (auto &h : expoly.holes) h.reverse();
        }
    }
}

struct RasterParams {
    sla::RasterBase::Trafo trafo; // Raster transformations
    coord_t        width, height; // scaled raster dimensions (not resolution)
    double         px_h, px_w;    // pixel dimesions
    marchsq::Coord win;           // marching squares window size
};

RasterParams get_raster_params(const DynamicPrintConfig &cfg)
{
    auto *opt_disp_cols = cfg.option<ConfigOptionInt>("display_pixels_x");
    auto *opt_disp_rows = cfg.option<ConfigOptionInt>("display_pixels_y");
    auto *opt_disp_w    = cfg.option<ConfigOptionFloat>("display_width");
    auto *opt_disp_h    = cfg.option<ConfigOptionFloat>("display_height");
    auto *opt_mirror_x  = cfg.option<ConfigOptionBool>("display_mirror_x");
    auto *opt_mirror_y  = cfg.option<ConfigOptionBool>("display_mirror_y");
    auto *opt_orient    = cfg.option<ConfigOptionEnum<SLADisplayOrientation>>("display_orientation");

    if (!opt_disp_cols || !opt_disp_rows || !opt_disp_w || !opt_disp_h ||
        !opt_mirror_x || !opt_mirror_y || !opt_orient)
        throw MissingProfileError("Invalid SL1 / SL1S file");

    RasterParams rstp;

    rstp.px_w = opt_disp_w->value / (opt_disp_cols->value - 1);
    rstp.px_h = opt_disp_h->value / (opt_disp_rows->value - 1);

    rstp.trafo = sla::RasterBase::Trafo{opt_orient->value == sladoLandscape ?
                                     sla::RasterBase::roLandscape :
                                     sla::RasterBase::roPortrait,
                                 {opt_mirror_x->value, opt_mirror_y->value}};

    rstp.height = scaled(opt_disp_h->value);
    rstp.width  = scaled(opt_disp_w->value);

    return rstp;
}

struct SliceParams { double layerh = 0., initial_layerh = 0.; };

SliceParams get_slice_params(const DynamicPrintConfig &cfg)
{
    auto *opt_layerh = cfg.option<ConfigOptionFloat>("layer_height");
    auto *opt_init_layerh = cfg.option<ConfigOptionFloat>("initial_layer_height");

    if (!opt_layerh || !opt_init_layerh)
        throw MissingProfileError("Invalid SL1 / SL1S file");

    return SliceParams{opt_layerh->getFloat(), opt_init_layerh->getFloat()};
}

std::vector<ExPolygons> extract_slices_from_sla_archive(
    ArchiveData &            arch,
    const RasterParams &     rstp,
    std::function<bool(int)> progr)
{
    auto jobdir = arch.config.get<std::string>("jobDir");
    for (auto &c : jobdir) c = std::tolower(c);

    if(arch.images.empty())throw FileIOError(I18N::translate("SL1 archive has missing exposure layers."));
    std::vector<ExPolygons> slices(arch.images.size());

    struct Status
    {
        double          incr, val, prev;
        bool            stop = false;
        tbb::spin_mutex mutex = {};
    } st {100. / slices.size(), 0., 0.};

    tbb::parallel_for(size_t(0), arch.images.size(),
                     [&arch, &slices, &st, &rstp, progr](size_t i) {
        // Status indication guarded with the spinlock
        {
            std::lock_guard<tbb::spin_mutex> lck(st.mutex);
            if (st.stop) return;

            st.val += st.incr;
            double curr = std::round(st.val);
            if (curr > st.prev) {
                st.prev = curr;
                st.stop = !progr(int(curr));
            }
        }

        png::ImageGreyscale img;
        png::ReadBuf rb{arch.images[i].buf.data(), arch.images[i].buf.size()};
        if (!png::decode_png(rb, img))
            throw FileIOError(I18N::translate("Cannot decode SLA exposure layer: ")+arch.images[i].fname);

        uint8_t isoval = 128;
        auto rings = marchsq::execute(img, isoval, rstp.win);
        ExPolygons expolys = rings_to_expolygons(rings, rstp.px_w, rstp.px_h);

        // Invert the raster transformations indicated in the profile metadata
        invert_raster_trafo(expolys, rstp.trafo, rstp.width, rstp.height);

        slices[i] = std::move(expolys);
    });

    if (st.stop) slices = {};

    return slices;
}

} // namespace


namespace {

std::pair<uint64_t,int64_t> sl1_file_stamp(const std::string& filename)
{
    std::error_code ec;
    const auto path=std::filesystem::u8path(filename);
    const auto size=std::filesystem::file_size(path,ec);
    if(ec)throw FileIOError(I18N::translate("Cannot read SL1 archive file information."));
    const auto time=std::filesystem::last_write_time(path,ec);
    if(ec)throw FileIOError(I18N::translate("Cannot read SL1 archive file information."));
    return {uint64_t(size),int64_t(time.time_since_epoch().count())};
}

bool same_sl1_stamp(const std::string& file,const SL1Inspection& inspection)
{
    return sl1_file_stamp(file)==std::make_pair(inspection.archive_size,inspection.archive_write_stamp);
}

// Read by numeric ZIP index, never by a potentially ambiguous file name.
std::vector<uint8_t> read_sl1_entry(mz_zip_archive& zip,mz_uint index,uint64_t limit)
{
    mz_zip_archive_file_stat info{};
    if(!mz_zip_reader_file_stat(&zip,index,&info) || !info.m_uncomp_size || info.m_uncomp_size>limit)
        throw FileIOError(I18N::translate("SL1 entry size is invalid or exceeds the inspection limit."));
    std::vector<uint8_t> bytes(size_t(info.m_uncomp_size));
    if(!mz_zip_reader_extract_to_mem(&zip,index,bytes.data(),bytes.size(),0))
        throw FileIOError(I18N::translate("SL1 ZIP entry is corrupt or cannot be read."));
    return bytes;
}

boost::property_tree::ptree read_sl1_metadata(mz_zip_archive& zip,mz_uint index)
{
    const auto bytes=read_sl1_entry(zip,index,4ull*1024*1024);
    std::istringstream stream(std::string(bytes.begin(),bytes.end()));
    boost::property_tree::ptree result;
    try {boost::property_tree::read_ini(stream,result);}
    catch(const std::exception&) {
        throw FileIOError(I18N::translate("SL1 INI metadata is invalid."));
    }
    return result;
}

template<class T> T strict_sl1_value(const boost::property_tree::ptree& metadata,const char* key)
{
    const auto raw=metadata.get_optional<std::string>(key);
    T value{};std::string extra;
    if(raw) {
        std::istringstream in(*raw);in.imbue(std::locale::classic());
        if(in>>value && !(in>>extra))return value;
    }
    throw FileIOError(I18N::translate("SL1 metadata is missing or invalid: ")+std::string(key));
}

uint32_t sl1_be32(const uint8_t* p)
{
    return (uint32_t(p[0])<<24)|(uint32_t(p[1])<<16)|(uint32_t(p[2])<<8)|uint32_t(p[3]);
}

bool complete_sl1_grayscale_png(const std::vector<uint8_t>& bytes,size_t width,size_t height)
{
    constexpr uint8_t sig[]={137,80,78,71,13,10,26,10};
    if(bytes.size()<45 || !std::equal(std::begin(sig),std::end(sig),bytes.begin()))return false;
    size_t off=8;bool header=false,data=false;
    while(off<=bytes.size() && bytes.size()-off>=12) {
        const size_t length=sl1_be32(bytes.data()+off);
        if(length>bytes.size()-off-12)return false;
        const auto* type=bytes.data()+off+4;
        const std::string_view kind(reinterpret_cast<const char*>(type),4);
        const auto* body=type+4;
        // Check every chunk CRC, including IEND. The ordinary grayscale
        // decoder intentionally does not consume read_end.
        if(uint32_t(mz_crc32(0,type,length+4))!=sl1_be32(body+length))return false;
        if(!header) {
            if(kind!="IHDR" || length!=13 || sl1_be32(body)!=width ||
                sl1_be32(body+4)!=height || body[8]!=8 || body[9]!=0 ||
                body[10]!=0 || body[11]!=0 || body[12]!=0)return false;
            header=true;
        } else if(kind=="IHDR")return false;
        else if(kind=="IDAT")data=true;
        else if(kind=="IEND")return length==0 && data && off+12==bytes.size();
        off+=length+12;
    }
    return false;
}

} // namespace

SL1Inspection inspect_sl1_archive(const std::string& filename,
    std::function<bool(size_t,size_t)> progress,
    std::function<void(size_t,const std::vector<uint8_t>&)> layer_visitor)
{
    SL1Inspection result;
    const auto stamp=sl1_file_stamp(filename);
    result.archive_size=stamp.first;result.archive_write_stamp=stamp.second;
    struct Reader {
        mz_zip_archive zip{};
        ~Reader(){if(zip.m_pState)close_zip_reader(&zip);}
    } reader;
    if(!open_zip_reader(&reader.zip,filename))
        throw FileIOError(I18N::translate("Cannot open SL1 ZIP archive."));
    const auto count=mz_zip_reader_get_num_files(&reader.zip);
    if(count<3 || count>100100)
        throw FileIOError(I18N::translate("SL1 archive entry count is invalid or exceeds the inspection limit."));
    std::set<std::string> unique_names;
    std::optional<mz_uint> config_index,profile_index;
    std::vector<std::pair<std::string,mz_uint>> names;
    names.reserve(count);
    for(mz_uint i=0;i<count;++i) {
        mz_zip_archive_file_stat info{};
        if(!mz_zip_reader_file_stat(&reader.zip,i,&info))
            throw FileIOError(I18N::translate("SL1 ZIP entry is corrupt or cannot be read."));
        std::string name(info.m_filename),folded=name;
        boost::algorithm::to_lower(folded);
        if(!unique_names.insert(folded).second)
            throw FileIOError(I18N::translate("SL1 archive contains duplicate entry names."));
        if(name==CONFIG_FNAME)config_index=i;
        else if(name==PROFILE_FNAME)profile_index=i;
        else if(boost::algorithm::ends_with(folded,".png") &&
            !boost::algorithm::starts_with(folded,"thumbnail/"))names.emplace_back(name,i);
    }
    if(!config_index || !profile_index)
        throw FileIOError(I18N::translate("SL1 strict inspection requires config.ini and prusaslicer.ini."));
    const auto config=read_sl1_metadata(reader.zip,*config_index);
    const auto profile=read_sl1_metadata(reader.zip,*profile_index);
    result.job_name=config.get<std::string>("jobDir","");
    if(result.job_name.empty() || result.job_name.size()>512 ||
        result.job_name.find_first_of("/\\")!=std::string::npos ||
        std::any_of(result.job_name.begin(),result.job_name.end(),[](unsigned char c){return c<32;}))
        throw FileIOError(I18N::translate("SL1 metadata has an invalid job name."));
    const auto fast=strict_sl1_value<int>(config,"numFast"),slow=strict_sl1_value<int>(config,"numSlow");
    if(fast<0 || slow<0 || uint64_t(fast)+uint64_t(slow)>100000 || fast+slow==0)
        throw FileIOError(I18N::translate("SL1 metadata layer count is invalid."));
    result.expected_layers=size_t(fast)+size_t(slow);
    result.layer_height=strict_sl1_value<double>(config,"layerHeight");
    result.exposure_seconds=strict_sl1_value<double>(config,"expTime");
    result.initial_exposure_seconds=strict_sl1_value<double>(config,"expTimeFirst");
    const auto positive=[](double v,double limit){return std::isfinite(v) && v>0. && v<=limit;};
    const auto agrees=[](double a,double b){return std::isfinite(a) && std::isfinite(b) && std::abs(a-b)<=1.e-6*std::max(1.,std::abs(a));};
    if(!positive(result.layer_height,10.) || !positive(result.exposure_seconds,1.e6) ||
        !positive(result.initial_exposure_seconds,1.e6) ||
        !agrees(result.layer_height,strict_sl1_value<double>(profile,"layer_height")) ||
        !agrees(result.exposure_seconds,strict_sl1_value<double>(profile,"exposure_time")) ||
        !agrees(result.initial_exposure_seconds,strict_sl1_value<double>(profile,"initial_exposure_time")))
        throw FileIOError(I18N::translate("SL1 exposure metadata is invalid or inconsistent."));
    const int x=strict_sl1_value<int>(profile,"display_pixels_x"),y=strict_sl1_value<int>(profile,"display_pixels_y");
    const int mirror_x=strict_sl1_value<int>(profile,"display_mirror_x"),mirror_y=strict_sl1_value<int>(profile,"display_mirror_y");
    const std::string orientation=profile.get<std::string>("display_orientation","");
    if(x<2 || y<2 || x>32768 || y>32768 || uint64_t(x)*uint64_t(y)>128ull*1024*1024 ||
        !positive(strict_sl1_value<double>(profile,"display_width"),1.e5) ||
        !positive(strict_sl1_value<double>(profile,"display_height"),1.e5) ||
        (mirror_x!=0 && mirror_x!=1) || (mirror_y!=0 && mirror_y!=1) ||
        (orientation!="portrait" && orientation!="landscape"))
        throw FileIOError(I18N::translate("SL1 display metadata is invalid or exceeds the inspection limit."));
    result.display_width_mm=strict_sl1_value<double>(profile,"display_width");
    result.display_height_mm=strict_sl1_value<double>(profile,"display_height");
    // This optional value is required by the template-based GOO writer, not
    // by the existing read-only SL1 inspector. Old archives remain readable.
    try { result.initial_layer_height_mm=profile.get<double>("initial_layer_height",0.); }
    catch (...) {result.initial_layer_height_mm=0.;}
    if(!std::isfinite(result.initial_layer_height_mm) || result.initial_layer_height_mm<=0.)result.initial_layer_height_mm=0.;
    result.portrait=orientation=="portrait";result.mirror_x=mirror_x!=0;result.mirror_y=mirror_y!=0;
    result.width=size_t(result.portrait?y:x);result.height=size_t(result.portrait?x:y);
    // A limit on total decoded work and a per-layer allocation limit. The
    // inspector never holds the entire raster stack in memory.
    if(uint64_t(result.width)*result.height*result.expected_layers>256ull*1024*1024*1024)
        throw FileIOError(I18N::translate("SL1 decoded pixel count exceeds the inspection limit."));
    std::map<size_t,mz_uint> layers;
    for(const auto& row:names) {
        const auto& name=row.first;
        const size_t prefix=result.job_name.size();
        if(name.size()!=prefix+9 || name.compare(0,prefix,result.job_name)!=0 ||
            name.compare(prefix+5,4,".png")!=0)
            throw FileIOError(I18N::translate("SL1 layer filename does not match the numbered job sequence."));
        size_t layer=0;
        for(size_t i=prefix;i<prefix+5;++i) {
            if(name[i]<'0' || name[i]>'9')
                throw FileIOError(I18N::translate("SL1 layer filename does not match the numbered job sequence."));
            layer=10*layer+size_t(name[i]-'0');
        }
        if(layer>=result.expected_layers || !layers.emplace(layer,row.second).second)
            throw FileIOError(I18N::translate("SL1 layer index is duplicate or outside the declared count."));
    }
    if(layers.size()!=result.expected_layers)
        throw FileIOError(I18N::translate("SL1 archive has missing exposure layers."));
    result.layers.reserve(result.expected_layers);
    for(size_t i=0;i<result.expected_layers;++i) {
        if(progress && !progress(i,result.expected_layers)){result.canceled=true;return result;}
        const auto it=layers.find(i);
        if(it==layers.end())throw FileIOError(I18N::translate("SL1 archive has missing exposure layers."));
        auto bytes=read_sl1_entry(reader.zip,it->second,128ull*1024*1024);
        if(result.encoded_bytes+bytes.size()>32ull*1024*1024*1024)
            throw FileIOError(I18N::translate("SL1 encoded size exceeds the inspection limit."));
        png::ImageGreyscale image{};
        // Header/CRC checks precede the decoder's allocation.
        if(!complete_sl1_grayscale_png(bytes,result.width,result.height) ||
            !png::decode_png(png::ReadBuf{bytes.data(),bytes.size()},image) ||
            image.cols!=result.width || image.rows!=result.height ||
            image.buf.size()!=result.width*result.height)
            throw FileIOError(I18N::translate("SL1 exposure PNG is corrupt, not 8-bit grayscale, or has incorrect dimensions. Layer: ")+std::to_string(i+1));
        SL1LayerInspection layer;
        layer.encoded_bytes=bytes.size();layer.crc=uint32_t(mz_crc32(0,bytes.data(),bytes.size()));
        for(const auto pixel:image.buf) {
            if(pixel==0)++layer.black_pixels;
            else if(pixel==255)++layer.white_pixels;
            else ++layer.gray_pixels;
        }
        result.black_pixels+=layer.black_pixels;result.gray_pixels+=layer.gray_pixels;result.white_pixels+=layer.white_pixels;
        if(layer_visitor)layer_visitor(i,bytes);
        result.layers.push_back(layer);
        result.encoded_bytes+=bytes.size();++result.checked_layers;
    }
    if(!same_sl1_stamp(filename,result))throw FileIOError(I18N::translate("SL1 archive changed after inspection. Check it again."));
    if(progress && !progress(result.expected_layers,result.expected_layers))result.canceled=true;
    return result;
}


SL1OriginalLayer read_sl1_original_layer(const std::string& filename,const SL1Inspection& inspection,size_t layer)
{
    if(inspection.canceled || !inspection.expected_layers || inspection.checked_layers!=inspection.expected_layers ||
        inspection.layers.size()!=inspection.expected_layers || layer>=inspection.layers.size() ||
        !inspection.width || !inspection.height || inspection.width>32768 || inspection.height>32768 ||
        uint64_t(inspection.width)*inspection.height>128ull*1024*1024 || !same_sl1_stamp(filename,inspection))
        throw FileIOError(I18N::translate("SL1 archive changed after inspection. Check it again."));
    struct Reader {
        mz_zip_archive zip{};
        ~Reader(){if(zip.m_pState)close_zip_reader(&zip);}
    } reader;
    if(!open_zip_reader(&reader.zip,filename))
        throw FileIOError(I18N::translate("Cannot open SL1 ZIP archive."));
    const auto name=inspection.job_name+string_printf("%.5d",int(layer))+".png";
    const int index=mz_zip_reader_locate_file(&reader.zip,name.c_str(),nullptr,0);
    mz_zip_archive_file_stat info{};
    if(index<0 || !mz_zip_reader_file_stat(&reader.zip,mz_uint(index),&info) ||
        name!=info.m_filename || info.m_uncomp_size!=inspection.layers[layer].encoded_bytes)
        throw FileIOError(I18N::translate("SL1 archive changed after inspection. Check it again."));
    auto bytes=read_sl1_entry(reader.zip,mz_uint(index),128ull*1024*1024);
    png::ImageGreyscale image{};
    if(uint32_t(mz_crc32(0,bytes.data(),bytes.size()))!=inspection.layers[layer].crc ||
        !complete_sl1_grayscale_png(bytes,inspection.width,inspection.height) ||
        !png::decode_png(png::ReadBuf{bytes.data(),bytes.size()},image) ||
        image.cols!=inspection.width || image.rows!=inspection.height ||
        image.buf.size()!=inspection.width*inspection.height || !same_sl1_stamp(filename,inspection))
        throw FileIOError(I18N::translate("SL1 archive changed after inspection. Check it again."));
    return {image.cols,image.rows,std::move(bytes),std::move(image.buf)};
}

namespace {

struct SL1TemporaryOutput {
    std::filesystem::path path;
    explicit SL1TemporaryOutput(const std::filesystem::path& destination)
        : path(destination.parent_path()/std::filesystem::u8path(boost::filesystem::unique_path("sl1-copy-%%%%-%%%%-%%%%.tmp").string()))
    {
        std::error_code ec;
        if(std::filesystem::exists(path,ec) || ec)
            throw FileIOError(I18N::translate("Cannot create temporary original SL1 output."));
    }
    ~SL1TemporaryOutput(){std::error_code ec;std::filesystem::remove(path,ec);}
};

std::string sl1_utf8_path(const std::filesystem::path& path)
{
    const auto text=path.u8string();
    return std::string(reinterpret_cast<const char*>(text.data()),text.size());
}

void commit_sl1_new_file(const std::filesystem::path& temp,const std::filesystem::path& destination)
{
    // Windows CRT _wrename is a same-directory rename that fails when
    // the target already exists; unlike filesystem::rename it does not
    // replace an existing destination. This also works on FAT/exFAT.
#ifdef _WIN32
    if(::_wrename(temp.c_str(),destination.c_str())!=0)
        throw FileIOError(I18N::translate("Cannot safely create the original SL1 output. Existing files are not overwritten."));
#else
    // POSIX rename can replace a destination. Link atomically instead
    // and let the temporary-file guard unlink our staging name.
    std::error_code ec;
    std::filesystem::create_hard_link(temp,destination,ec);
    if(ec)
        throw FileIOError(I18N::translate("Cannot safely create the original SL1 output. Existing files are not overwritten."));
#endif
}

bool equal_sl1_inspection(const SL1Inspection& a,const SL1Inspection& b)
{
    if(a.canceled || b.canceled || a.expected_layers!=b.expected_layers || a.checked_layers!=b.checked_layers ||
        a.width!=b.width || a.height!=b.height || a.job_name!=b.job_name ||
        a.portrait!=b.portrait || a.mirror_x!=b.mirror_x || a.mirror_y!=b.mirror_y ||
        a.layer_height!=b.layer_height || a.exposure_seconds!=b.exposure_seconds ||
        a.initial_exposure_seconds!=b.initial_exposure_seconds ||
        a.display_width_mm!=b.display_width_mm || a.display_height_mm!=b.display_height_mm ||
        a.initial_layer_height_mm!=b.initial_layer_height_mm || a.archive_size!=b.archive_size ||
        a.encoded_bytes!=b.encoded_bytes || a.black_pixels!=b.black_pixels ||
        a.gray_pixels!=b.gray_pixels || a.white_pixels!=b.white_pixels || a.layers.size()!=b.layers.size())return false;
    return std::equal(a.layers.begin(),a.layers.end(),b.layers.begin(),[](const auto& x,const auto& y) {
        return x.encoded_bytes==y.encoded_bytes && x.crc==y.crc &&
            x.black_pixels==y.black_pixels && x.gray_pixels==y.gray_pixels && x.white_pixels==y.white_pixels;
    });
}

} // namespace

void save_sl1_original_layer(const std::string& filename,const SL1Inspection& inspection,size_t layer,
    const std::string& destination)
{
    const auto image=read_sl1_original_layer(filename,inspection,layer);
    const auto path=std::filesystem::u8path(destination);
    std::error_code ec;
    if(path.extension()!=".png" || std::filesystem::exists(path,ec) || ec)
        throw FileIOError(I18N::translate("Choose a new PNG filename. Existing files are not overwritten."));
    SL1TemporaryOutput temp(path);
    {
        std::ofstream out(temp.path,std::ios::binary|std::ios::trunc);
        if(!out)throw FileIOError(I18N::translate("Cannot write original SL1 exposure PNG."));
        out.write(reinterpret_cast<const char*>(image.encoded.data()),std::streamsize(image.encoded.size()));
        out.close();
        if(!out)throw FileIOError(I18N::translate("Cannot write original SL1 exposure PNG."));
    }
    if(!same_sl1_stamp(filename,inspection))
        throw FileIOError(I18N::translate("SL1 archive changed after inspection. Check it again."));
    commit_sl1_new_file(temp.path,path);
}

bool copy_original_sl1_archive(const std::string& filename,const SL1Inspection& inspection,
    const std::string& destination,std::function<bool(int)> progress)
{
    if(inspection.canceled || !inspection.expected_layers ||
        inspection.checked_layers!=inspection.expected_layers ||
        inspection.layers.size()!=inspection.expected_layers ||
        !same_sl1_stamp(filename,inspection))
        throw FileIOError(I18N::translate("SL1 archive changed after inspection. Check it again."));
    if(!inspection.archive_size || inspection.archive_size>64ull*1024*1024*1024)
        throw FileIOError(I18N::translate("Original SL1 archive exceeds the copy size limit."));
    const auto source=std::filesystem::u8path(filename),target=std::filesystem::u8path(destination);
    std::error_code ec;
    std::string extension=sl1_utf8_path(target.extension());boost::algorithm::to_lower(extension);
    if(extension!=".sl1" || std::filesystem::exists(target,ec) || ec)
        throw FileIOError(I18N::translate("Choose a new SL1 filename. Existing files are not overwritten."));
    if(progress && !progress(0))return false;
    SL1TemporaryOutput temp(target);
    constexpr size_t block=1024*1024;
    std::vector<char> chunk(block),comparison(block);
    {
        std::ifstream in(source,std::ios::binary);
        std::ofstream out(temp.path,std::ios::binary|std::ios::trunc);
        if(!in || !out)throw FileIOError(I18N::translate("Cannot copy original SL1 archive."));
        uint64_t done=0;
        while(done<inspection.archive_size) {
            const size_t amount=size_t(std::min<uint64_t>(block,inspection.archive_size-done));
            in.read(chunk.data(),std::streamsize(amount));
            if(in.gcount()!=std::streamsize(amount) || !in)
                throw FileIOError(I18N::translate("SL1 archive changed after inspection. Check it again."));
            out.write(chunk.data(),std::streamsize(amount));
            if(!out)throw FileIOError(I18N::translate("Cannot copy original SL1 archive."));
            done+=amount;
            if(progress && !progress(int(45*done/inspection.archive_size)))return false;
        }
        if(in.peek()!=std::char_traits<char>::eof() || in.bad())
            throw FileIOError(I18N::translate("SL1 archive changed after inspection. Check it again."));
        out.close();if(!out)throw FileIOError(I18N::translate("Cannot copy original SL1 archive."));
    }
    if(!same_sl1_stamp(filename,inspection))
        throw FileIOError(I18N::translate("SL1 archive changed after inspection. Check it again."));
    // Validate the actual temporary archive, not just the source. All
    // declared images, CRCs, metadata and pixel statistics must still match.
    const auto copied=inspect_sl1_archive(sl1_utf8_path(temp.path),[&](size_t i,size_t count) {
        return !progress || progress(45+int(45*i/count));
    });
    if(copied.canceled)return false;
    if(!equal_sl1_inspection(inspection,copied))
        throw FileIOError(I18N::translate("Copied SL1 archive no longer matches the inspected original."));
    // A structural check alone would ignore ZIP compression, thumbnails,
    // metadata formatting and unknown entries. Compare the entire raw files
    // in bounded blocks to prove byte-for-byte preservation.
    {
        std::ifstream in(source,std::ios::binary),out(temp.path,std::ios::binary);
        if(!in || !out)throw FileIOError(I18N::translate("Cannot verify original SL1 archive copy."));
        uint64_t done=0;
        while(done<inspection.archive_size) {
            const size_t amount=size_t(std::min<uint64_t>(block,inspection.archive_size-done));
            in.read(chunk.data(),std::streamsize(amount));out.read(comparison.data(),std::streamsize(amount));
            if(in.gcount()!=std::streamsize(amount) || out.gcount()!=std::streamsize(amount) ||
                !in || !out || !std::equal(chunk.begin(),chunk.begin()+amount,comparison.begin()))
                throw FileIOError(I18N::translate("Copied SL1 archive no longer matches the inspected original."));
            done+=amount;
            if(progress && !progress(90+int(9*done/inspection.archive_size)))return false;
        }
        if(in.peek()!=std::char_traits<char>::eof() || out.peek()!=std::char_traits<char>::eof() || in.bad() || out.bad())
            throw FileIOError(I18N::translate("Copied SL1 archive no longer matches the inspected original."));
    }
    if(progress && !progress(100))return false;
    // The progress dialog pumps UI events. Check source and staging stamps
    // again after the final callback before committing the new filename.
    if(!same_sl1_stamp(filename,inspection) || !same_sl1_stamp(sl1_utf8_path(temp.path),copied))
        throw FileIOError(I18N::translate("SL1 archive changed after inspection. Check it again."));
    commit_sl1_new_file(temp.path,target);
    return true;
}

namespace {

struct RestrictedSvgXML {
    XML_Parser parser=nullptr;
    bool bad=false,root=false,closed=false;
    size_t depth=0,bytes=0;
    double width=0.,height=0.;
    int64_t grid_x=0,grid_y=0;
    std::vector<std::string> paths;
    static bool decimal_mm(const std::string& text,double& out){
        if(text.size()<3||text.substr(text.size()-2)!="mm")return false;
        std::istringstream in(text.substr(0,text.size()-2));in.imbue(std::locale::classic());
        std::string extra;return bool(in>>out)&&!(in>>extra)&&std::isfinite(out)&&out>0.&&out<=1.e5;
    }
    static void XMLCALL start(void* raw,const XML_Char* name,const XML_Char** attributes) noexcept {
        auto& x=*static_cast<RestrictedSvgXML*>(raw);
        try{
            if(x.bad){return;}
            if(x.depth==0){
                if(x.root||strcmp(name,"svg")!=0){x.bad=true;return;}
                x.root=true;bool view=false,w=false,h=false,style=false,white=false,nostroke=false,nonzero=false;
                for(size_t i=0;attributes[i];i+=2){
                    const std::string key=attributes[i],value=attributes[i+1];
                    if(key=="width")w=decimal_mm(value,x.width);
                    else if(key=="height")h=decimal_mm(value,x.height);
                    else if(key=="viewBox"){
                        std::istringstream in(value);in.imbue(std::locale::classic());int64_t zx=0,zy=0;std::string extra;
                        view=bool(in>>zx>>zy>>x.grid_x>>x.grid_y)&&!(in>>extra)&&zx==0&&zy==0&&x.grid_x>0&&x.grid_y>0&&x.grid_x<=1000000000&&x.grid_y<=1000000000;
                    }else if(key=="xmlns"){if(value!="http://www.w3.org/2000/svg")x.bad=true;}
                    else if(key=="xmlns:svg"){if(value!="http://www.w3.org/2000/svg")x.bad=true;}
                    else if(key=="xmlns:xlink"){if(value!="http://www.w3.org/1999/xlink")x.bad=true;}
                    else if(key=="style"){style=value=="fill: white; stroke: none; fill-rule: nonzero"||value=="fill: white; stroke: none; fill-rule: nonzero;";if(!style)x.bad=true;}
                    else if(key=="fill"){white=value=="white";if(!white)x.bad=true;}
                    else if(key=="stroke"){nostroke=value=="none";if(!nostroke)x.bad=true;}
                    else if(key=="fill-rule"){nonzero=value=="nonzero";if(!nonzero)x.bad=true;}
                    else if(key=="version"){if(value!="1.0"&&value!="1.1")x.bad=true;}
                    else x.bad=true;
                }
                if(!view||!w||!h||!(style||(white&&nostroke&&nonzero)))x.bad=true;
            }else if(x.depth==1){
                if(strcmp(name,"path")!=0){x.bad=true;return;}
                std::string path;bool seen=false;
                for(size_t i=0;attributes[i];i+=2){
                    const std::string key=attributes[i],value=attributes[i+1];
                    if(key=="d"&&!seen){path=value;seen=true;}
                    else if(key=="fill-rule"&&value=="nonzero"){}
                    else if(key=="fill"&&value=="white"){}
                    else if(key=="stroke"&&value=="none"){}
                    else x.bad=true;
                }
                if(!seen||path.empty()||x.paths.size()>=1500000||path.size()>50000000-x.bytes)x.bad=true;
                if(!x.bad){x.bytes+=path.size();x.paths.emplace_back(std::move(path));}
            }else x.bad=true;
            ++x.depth;
        }catch(...){x.bad=true;}
    }
    static void XMLCALL end(void* raw,const XML_Char*) noexcept{
        auto& x=*static_cast<RestrictedSvgXML*>(raw);
        if(x.depth==0)x.bad=true;else if(--x.depth==0)x.closed=true;
    }
    static void XMLCALL text(void* raw,const XML_Char* data,int size) noexcept{
        auto& x=*static_cast<RestrictedSvgXML*>(raw);
        for(int i=0;i<size;++i)if(!std::isspace(static_cast<unsigned char>(data[i]))){x.bad=true;break;}
    }
    static void XMLCALL doctype(void* raw,const XML_Char* name,const XML_Char* sysid,const XML_Char* pubid,int internal) noexcept{
        auto& x=*static_cast<RestrictedSvgXML*>(raw);
        // The known Prusa writer uses a harmless external SVG DTD declaration.
        // Accept that declaration as text only; never load it. Reject any
        // internal subset or other external entity.
        if(internal||!name||strcmp(name,"svg")!=0||!sysid||
           strcmp(sysid,"http://www.w3.org/TR/2001/REC-SVG-20010904/DTD/svg10.dtd")!=0||
           !pubid||strcmp(pubid,"-//W3C//DTD SVG 1.0//EN")!=0)x.bad=true;
    }
    static int XMLCALL external(XML_Parser,const XML_Char*,const XML_Char*,const XML_Char*,const XML_Char*) noexcept{return XML_STATUS_ERROR;}
    static void XMLCALL processing(void* raw,const XML_Char*,const XML_Char*) noexcept{static_cast<RestrictedSvgXML*>(raw)->bad=true;}
    explicit RestrictedSvgXML(const std::vector<uint8_t>& data){
        parser=XML_ParserCreate(nullptr);
        if(!parser)throw FileIOError("Unable to initialize SVG parser.");
        XML_SetUserData(parser,this);
        XML_SetElementHandler(parser,start,end);XML_SetCharacterDataHandler(parser,text);
        XML_SetStartDoctypeDeclHandler(parser,doctype);XML_SetExternalEntityRefHandler(parser,external);
        XML_SetProcessingInstructionHandler(parser,processing);
        XML_SetParamEntityParsing(parser,XML_PARAM_ENTITY_PARSING_NEVER);
        const bool valid=XML_Parse(parser,reinterpret_cast<const char*>(data.data()),int(data.size()),XML_TRUE)==XML_STATUS_OK;
        XML_ParserFree(parser);parser=nullptr;
        if(!valid||bad||!root||!closed||depth!=0)
            throw FileIOError(I18N::translate("Unsupported or invalid SVG exposure markup."));
    }
    ~RestrictedSvgXML(){if(parser)XML_ParserFree(parser);}
};

ExPolygons read_svg_grid_geometry(const RestrictedSvgXML& xml)
{
    constexpr size_t vertex_limit=1500000;
    size_t vertices=0;
    Polygons rings;
    for(const auto& data:xml.paths){
        size_t pos=0;
        char command=0;
        int64_t x=0,y=0,first_x=0,first_y=0;
        Polygon ring;
        bool open=false;
        auto skip=[&](){while(pos<data.size()&&(std::isspace(static_cast<unsigned char>(data[pos]))||data[pos]==','))++pos;};
        auto fail=[](){throw FileIOError(I18N::translate("Unsupported or invalid SVG exposure path."));};
        auto number=[&](){
            skip();int64_t n=0;const char* b=data.data()+pos;const char* end=data.data()+data.size();
            const auto result=std::from_chars(b,end,n);
            if(result.ec!=std::errc{}||result.ptr==b||n< -2000000000LL||n>2000000000LL)fail();
            pos=size_t(result.ptr-data.data());return n;
        };
        auto append=[&](){
            if(x<0||y<0||x>xml.grid_x||y>xml.grid_y||vertices>=vertex_limit)fail();
            Point q{coord_t(x),coord_t(y)};++vertices;
            if(ring.points.empty()||ring.points.back()!=q)ring.points.push_back(q);
        };
        for(;;){
            skip();if(pos==data.size())break;
            const char c=data[pos];
            if(std::isalpha(static_cast<unsigned char>(c))){
                command=data[pos++];
                if(command=='z'||command=='Z'){
                    if(!open)fail();
                    if(ring.points.size()>1&&ring.points.front()==ring.points.back())ring.points.pop_back();
                    if(ring.points.size()<3||std::abs(ring.area())<.5)fail();
                    rings.emplace_back(std::move(ring));ring=Polygon{};open=false;command=0;x=first_x;y=first_y;continue;
                }
                if(command!='M'&&command!='L'&&command!='l')fail();
            }
            if(command=='M'){
                if(open)fail();x=number();y=number();first_x=x;first_y=y;open=true;append();command='L';
            }else if(command=='L'||command=='l'){
                if(!open)fail();const int64_t a=number(),b=number();
                if(command=='L'){x=a;y=b;}else{x+=a;y+=b;}
                append();
            }else fail();
        }
        if(open)fail();
    }
    auto result=union_ex(rings,pftNonZero);
    if(!rings.empty()&&result.empty())throw FileIOError(I18N::translate("Invalid empty SVG exposure geometry."));
    return result;
}

ExPolygons decode_svg_sections(const std::vector<uint8_t>& data,const DynamicPrintConfig& profile)
{
    RestrictedSvgXML xml(data);
    const auto rp=get_raster_params(profile);
    const auto* oprec=profile.option<ConfigOptionFloat>("sla_output_precision");
    if(!oprec||!std::isfinite(oprec->value)||oprec->value<.000001||oprec->value>1.)
        throw FileIOError(I18N::translate("Invalid SVG exposure coordinate precision."));
    const double width=unscaled<double>(rp.trafo.flipXY?rp.height:rp.width),
                 height=unscaled<double>(rp.trafo.flipXY?rp.width:rp.height);
    if(!std::isfinite(width)||!std::isfinite(height)||width<=0.||height<=0.||width>1.e5||height>1.e5||
       std::abs(xml.width-width)>1.e-6||std::abs(xml.height-height)>1.e-6||
       std::abs(double(xml.grid_x)-std::round(width/oprec->value))>1.||
       std::abs(double(xml.grid_y)-std::round(height/oprec->value))>1.)
        throw FileIOError(I18N::translate("SVG exposure grid does not match the physical profile."));
    auto sections=read_svg_grid_geometry(xml);
    for(auto& region:sections){
        foreach_vertex(region,[&](Point& p){
            p.x()=scaled<coord_t>(double(p.x())*width/double(xml.grid_x));
            p.y()=scaled<coord_t>(double(p.y())*height/double(xml.grid_y));
        });
    }
    const auto normalized=union_ex(sections);
    size_t before=0,after=0;for(const auto& r:sections)before+=r.holes.size();for(const auto& r:normalized)after+=r.holes.size();
    if(normalized.size()!=sections.size()||before!=after)
        throw FileIOError(I18N::translate("SVG exposure precision changes contour topology."));
    sections=normalized;
    invert_raster_trafo(sections,rp.trafo,rp.width,rp.height);
    return sections;
}

bool is_svg_sl1_path(const std::string& path)
{
    const auto ext=boost::algorithm::to_lower_copy(boost::filesystem::path(path).extension().string());
    if(ext==".sl1_svg")return true;
    if(ext!=".zip")return false;
    // Official registry also accepts a .zip alias. Detect by exact typed
    // metadata rather than trying an SVG renderer on arbitrary ZIP entries.
    struct Reader{mz_zip_archive zip{};~Reader(){if(zip.m_pState)close_zip_reader(&zip);}} reader;
    if(!open_zip_reader(&reader.zip,path))return false;
    const int index=mz_zip_reader_locate_file(&reader.zip,PROFILE_FNAME,nullptr,0);
    if(index<0)return false;
    try{
        const auto profile=read_sl1_metadata(reader.zip,mz_uint(index));
        return profile.get<std::string>("sla_archive_format","")=="SL1SVG";
    }catch(const std::exception&){return false;}
}

} // anonymous namespace

SL1SVGStack read_sl1_svg_archive(const std::string& filename,std::function<bool(int)> progress,bool profile_only)
{
    SL1SVGStack stack;
    const auto stamp=sl1_file_stamp(filename);
    struct Reader {mz_zip_archive zip{};~Reader(){if(zip.m_pState)close_zip_reader(&zip);}} reader;
    if(!open_zip_reader(&reader.zip,filename))throw FileIOError(I18N::translate("Cannot open SL1 SVG archive."));
    const auto count=mz_zip_reader_get_num_files(&reader.zip);
    if(count<3||count>12100)throw FileIOError(I18N::translate("SVG exposure archive exceeds output budget."));
    std::set<std::string> unique;
    std::optional<mz_uint> metadata,profile;
    std::map<std::string,mz_uint> layers;
    for(mz_uint i=0;i<count;++i){
        mz_zip_archive_file_stat info{};
        if(!mz_zip_reader_file_stat(&reader.zip,i,&info))throw FileIOError(I18N::translate("SL1 ZIP entry is corrupt or cannot be read."));
        std::string name(info.m_filename),folded=boost::algorithm::to_lower_copy(name);
        if(!unique.insert(folded).second)throw FileIOError(I18N::translate("SL1 archive contains duplicate entry names."));
        if(name==CONFIG_FNAME)metadata=i;
        else if(name==PROFILE_FNAME)profile=i;
        else if(boost::algorithm::iends_with(name,".svg")){
            if(name.find_first_of("/\\")!=std::string::npos)throw FileIOError(I18N::translate("Unsupported or invalid SVG exposure markup."));
            layers.emplace(name,i);
        }else if(boost::algorithm::iends_with(name,".png")&&name.find_first_of("/\\")==std::string::npos)
            throw FileIOError(I18N::translate("SL1 SVG archive mixes raster and vector exposure layers."));
    }
    if(!metadata||!profile||layers.empty()||layers.size()>12000)throw FileIOError(I18N::translate("SL1 archive has missing exposure layers."));
    const auto meta=read_sl1_metadata(reader.zip,*metadata),cfg=read_sl1_metadata(reader.zip,*profile);
    stack.substitutions=stack.profile.load(cfg,ForwardCompatibilitySubstitutionRule::Enable);
    const auto* fmt=stack.profile.option<ConfigOptionString>("sla_archive_format");
    if(!fmt||fmt->value!="SL1SVG")throw MissingProfileError(I18N::translate("SL1 SVG profile is missing or invalid."));
    const auto job=meta.get_optional<std::string>("jobDir");
    if(!job||job->empty()||job->size()>200||job->find_first_of("/\\")!=std::string::npos)
        throw FileIOError(I18N::translate("SL1 SVG profile is missing or invalid."));
    stack.job_name=*job;
    stack.expected_layers=layers.size();
    const auto slow=strict_sl1_value<size_t>(meta,"numSlow"),fast=strict_sl1_value<size_t>(meta,"numFast");
    if(slow>12000||fast>12000||slow+fast!=stack.expected_layers)
        throw FileIOError(I18N::translate("SL1 SVG layer count is inconsistent."));
    const auto params=get_slice_params(stack.profile);
    stack.layer_height=params.layerh;stack.initial_layer_height=params.initial_layerh;
    if(!std::isfinite(stack.layer_height)||!std::isfinite(stack.initial_layer_height)||stack.layer_height<=0.||stack.initial_layer_height<=0.)
        throw MissingProfileError(I18N::translate("SL1 SVG profile is missing or invalid."));
    // Exact physical profile and format are required, never inferred from pixel defaults.
    const auto* w=stack.profile.option<ConfigOptionFloat>("display_width");
    const auto* h=stack.profile.option<ConfigOptionFloat>("display_height");
    const auto* nx=stack.profile.option<ConfigOptionInt>("display_pixels_x");
    const auto* ny=stack.profile.option<ConfigOptionInt>("display_pixels_y");
    const auto* prec=stack.profile.option<ConfigOptionFloat>("sla_output_precision");
    if(!w||!h||!nx||!ny||!prec||!std::isfinite(w->value)||!std::isfinite(h->value)||
       w->value<=0.||h->value<=0.||w->value>1.e5||h->value>1.e5||nx->value<2||ny->value<2||
       !std::isfinite(prec->value)||prec->value<.000001||prec->value>1.)
        throw MissingProfileError(I18N::translate("SL1 SVG profile is missing or invalid."));
    get_raster_params(stack.profile);
    size_t total=0;constexpr size_t max_total=500000000;
    bool material=false;
    if(!profile_only)stack.layers.reserve(stack.expected_layers);
    for(size_t i=0;i<stack.expected_layers;++i){
        if(progress&&!progress(int(100*i/stack.expected_layers))){stack.canceled=true;stack.layers.clear();return stack;}
        const auto name=stack.job_name+string_printf("%.5d",int(i))+".svg";
        const auto found=layers.find(name);
        if(found==layers.end())throw FileIOError(I18N::translate("SL1 SVG layer count is inconsistent."));
        mz_zip_archive_file_stat info{};
        if(!mz_zip_reader_file_stat(&reader.zip,found->second,&info)||!info.m_uncomp_size||
           info.m_uncomp_size>50000000||info.m_uncomp_size>max_total-total)
            throw FileIOError(I18N::translate("SVG exposure archive exceeds output budget."));
        total+=size_t(info.m_uncomp_size);
        if(profile_only)continue;
        const auto data=read_sl1_entry(reader.zip,found->second,50000000);
        auto section=decode_svg_sections(data,stack.profile);material|=!section.empty();stack.layers.emplace_back(std::move(section));
    }
    if(!profile_only&&!material)throw FileIOError(I18N::translate("Invalid empty SVG exposure geometry."));
    if(sl1_file_stamp(filename)!=stamp)throw FileIOError(I18N::translate("SL1 SVG archive changed during reading."));
    if(progress&&!progress(100)){stack.canceled=true;stack.layers.clear();}
    return stack;
}

ConfigSubstitutions import_sla_archive(const std::string &zipfname, DynamicPrintConfig &out)
{
    if(is_svg_sl1_path(zipfname)){
        auto svg=read_sl1_svg_archive(zipfname,{},true);
        out=std::move(svg.profile);return std::move(svg.substitutions);
    }
    ArchiveData arch = extract_sla_archive(zipfname, "png");
    return out.load(arch.profile, ForwardCompatibilitySubstitutionRule::Enable);
}

// If the profile is missing from the archive (older PS versions did not have
// it), profile_out's initial value will be used as fallback. profile_out will be empty on
// function return if the archive did not contain any profile.
ConfigSubstitutions import_sla_archive(
    const std::string &      zipfname,
    Vec2i32                    windowsize,
    indexed_triangle_set &           out,
    DynamicPrintConfig &     profile_out,
    std::function<bool(int)> progr)
{
    if(is_svg_sl1_path(zipfname)){
        auto svg=read_sl1_svg_archive(zipfname,progr);
        if(svg.canceled)return {};
        auto reconstructed=slices_to_mesh(svg.layers,0,svg.layer_height,svg.initial_layer_height);
        if(reconstructed.indices.empty())throw FileIOError(I18N::translate("Invalid empty SVG exposure geometry."));
        out=std::move(reconstructed);
        profile_out=std::move(svg.profile);
        return std::move(svg.substitutions);
    }
    // Ensure minimum window size for marching squares
    windowsize.x() = std::max(1, windowsize.x());
    windowsize.y() = std::max(1, windowsize.y());

    std::string exclude_entries{"thumbnail"};
    ArchiveData arch = extract_sla_archive(zipfname, exclude_entries);
    DynamicPrintConfig profile_in, profile_use;
    ConfigSubstitutions config_substitutions =
        profile_in.load(arch.profile,
                        ForwardCompatibilitySubstitutionRule::Enable);

    if (profile_in.empty()) { // missing profile... do guess work
        // try to recover the layer height from the config.ini which was
        // present in all versions of sl1 files.
        if (auto lh_opt = arch.config.find("layerHeight");
            lh_opt != arch.config.not_found())
        {
            auto lh_str = lh_opt->second.data();

            size_t pos;
            double lh = string_to_double_decimal_point(lh_str, &pos);
            if (pos) { // TODO: verify that pos is 0 when parsing fails
                profile_out.set("layer_height", lh);
                profile_out.set("initial_layer_height", lh);
            }
        }
    }

    // If the archive contains an empty profile, use the one that was passed as output argument
    // then replace it with the readed profile to report that it was empty.
    profile_use = profile_in.empty() ? profile_out : profile_in;
    profile_out = profile_in;

    RasterParams rstp = get_raster_params(profile_use);
    rstp.win          = {windowsize.y(), windowsize.x()};

    SliceParams slicp = get_slice_params(profile_use);

    std::vector<ExPolygons> slices =
        extract_slices_from_sla_archive(arch, rstp, progr);

    if (!slices.empty())
        out = slices_to_mesh(slices, 0, slicp.layerh, slicp.initial_layerh);

    return config_substitutions;
}

using ConfMap = std::map<std::string, std::string>;

namespace {

std::string to_ini(const ConfMap &m)
{
    std::string ret;
    for (auto &param : m) ret += param.first + " = " + param.second + "\n";
    
    return ret;
}

std::string get_cfg_value(const DynamicPrintConfig &cfg, const std::string &key)
{
    std::string ret;
    
    if (cfg.has(key)) {
        auto opt = cfg.option(key);
        if (opt) ret = opt->serialize();
    }
    
    return ret;    
}

void fill_iniconf(ConfMap &m, const SLAPrint &print)
{
    CNumericLocalesSetter locales_setter; // for to_string
    auto &cfg = print.full_print_config();
    m["layerHeight"]    = get_cfg_value(cfg, "layer_height");
    m["expTime"]        = get_cfg_value(cfg, "exposure_time");
    m["expTimeFirst"]   = get_cfg_value(cfg, "initial_exposure_time");
    // The existing SL1 profile metadata must not silently turn a selected
    // high-viscosity material back into fast mode. Match the documented
    // PrusaSlicer 2.9.7 SL1.cpp profile encoding (AGPL-3.0-or-later).
    const std::string material_speed = get_cfg_value(cfg, "material_print_speed");
    if(material_speed=="slow")m["expUserProfile"]="1";
    else if(material_speed=="high_viscosity")m["expUserProfile"]="2";
    else if(material_speed.empty()||material_speed=="fast")m["expUserProfile"]="0";
    else throw SlicingError("Unsupported SLA resin profile metadata.");
    m["materialName"]   = get_cfg_value(cfg, "sla_material_settings_id");
    m["printerModel"]   = get_cfg_value(cfg, "printer_model");
    m["printerVariant"] = get_cfg_value(cfg, "printer_variant");
    m["printerProfile"] = get_cfg_value(cfg, "printer_settings_id");
    m["printProfile"]   = get_cfg_value(cfg, "sla_print_settings_id");
    m["fileCreationTimestamp"] = Utils::utc_timestamp();
    m["prusaSlicerVersion"]    = SLIC3R_BUILD_ID;
    
    SLAPrintStatistics stats = print.print_statistics();
    // Set statistics values to the printer
    
    double used_material = (stats.objects_used_material +
                            stats.support_used_material) / 1000;
    
    int num_fade = print.default_object_config().faded_layers.getInt();
    num_fade = num_fade >= 0 ? num_fade : 0;
    
    m["usedMaterial"] = std::to_string(used_material);
    m["numFade"]      = std::to_string(num_fade);
    m["numSlow"]      = std::to_string(stats.slow_layers_count);
    m["numFast"]      = std::to_string(stats.fast_layers_count);
    m["printTime"]    = std::to_string(stats.estimated_print_time);

    bool hollow_en = false;
    auto it = print.objects().begin();
    while (!hollow_en && it != print.objects().end())
        hollow_en = (*it++)->config().hollowing_enable;

    m["hollow"] = hollow_en ? "1" : "0";
    
    m["action"] = "print";
}

void fill_slicerconf(ConfMap &m, const SLAPrint &print)
{
    using namespace std::literals::string_view_literals;
    
    // Sorted list of config keys, which shall not be stored into the ini.
    static constexpr auto banned_keys = { 
		"compatible_printers"sv,
        "compatible_prints"sv
    };
    
    assert(std::is_sorted(banned_keys.begin(), banned_keys.end()));
    auto is_banned = [](const std::string &key) {
        return std::binary_search(banned_keys.begin(), banned_keys.end(), key);
    };
    
    auto &cfg = print.full_print_config();
    const bool official_profile=!sla::official_timing_model(cfg).empty();
    for (const std::string &key : cfg.keys())
        if (!is_banned(key) && !cfg.option(key)->is_nil() &&
            (official_profile||key=="printer_model"||!sla::is_official_timing_key(key)))
            m[key] = cfg.opt_serialize(key);
    
}

} // namespace

std::string sla_svg_exposure_layer(const ExPolygons& sections,const Point& plate_origin,const SLAPrinterConfig& cfg)
{
    // The physical grid and orientation follow the published PrusaSlicer
    // 2.9.7 SL1_SVG.cpp (AGPL-3.0-or-later). Compose real holes into one
    // nonzero-winding path per region and reject collapsed contours.
    double width=cfg.display_width.value,height=cfg.display_height.value;
    const double precision=cfg.sla_output_precision.value;
    if(!std::isfinite(width)||!std::isfinite(height)||width<=0.||height<=0.||width>1.e5||height>1.e5||
       !std::isfinite(precision)||precision<0.000001||precision>1.)
        throw SlicingError(I18N::translate("Invalid SVG exposure coordinate precision."));
    const bool portrait=cfg.display_orientation.value==sladoPortrait;
    const sla::RasterBase::Trafo tr(portrait?sla::RasterBase::roPortrait:sla::RasterBase::roLandscape,
        {cfg.display_mirror_x.value,cfg.display_mirror_y.value});
    if(portrait)std::swap(width,height);
    const double columns=std::round(width/precision),rows=std::round(height/precision);
    if(columns<1.||rows<1.||columns>1.e9||rows>1.e9)
        throw SlicingError(I18N::translate("SVG exposure grid exceeds supported dimensions."));
    const coord_t gx=coord_t(columns),gy=coord_t(rows);
    constexpr size_t max_vertices=1500000,max_bytes=50000000;
    size_t budget=0;
    auto convert=[&](const Polygon& source,bool hole){
        Polygon result;
        if(source.points.size()>max_vertices-budget)
            throw SlicingError(I18N::translate("SVG exposure layer exceeds geometry budget."));
        budget+=source.points.size();
        result.points.reserve(source.points.size());
        for(const auto& pt:source.points){
            double x=unscaled<double>(pt.x())-unscaled<double>(plate_origin.x()),
                   y=unscaled<double>(pt.y())-unscaled<double>(plate_origin.y());
            if(tr.flipXY)std::swap(x,y);
            if(tr.mirror_x)x=width-x;
            if(tr.mirror_y)y=height-y;
            constexpr double epsilon=1.e-6;
            if(!std::isfinite(x)||!std::isfinite(y)||x< -epsilon||y< -epsilon||x>width+epsilon||y>height+epsilon)
                throw SlicingError(I18N::translate("SVG exposure geometry extends outside the physical display."));
            const Point q(coord_t(std::llround(std::clamp(x,0.,width)*columns/width)),
                          coord_t(std::llround(std::clamp(y,0.,height)*rows/height)));
            if(result.points.empty()||result.points.back()!=q)result.points.push_back(q);
        }
        if(result.points.size()>1&&result.points.front()==result.points.back())result.points.pop_back();
        if(result.points.size()<3||std::abs(result.area())<.5)
            throw SlicingError(I18N::translate("SVG exposure precision collapses a contour."));
        if(hole)result.make_clockwise();else result.make_counter_clockwise();
        return result;
    };
    ExPolygons grid;
    grid.reserve(sections.size());
    size_t holes=0;double expected_area=0.;
    for(const auto& region:sections){
        if(region.contour.points.empty())continue;
        ExPolygon q;
        q.contour=convert(region.contour,false);
        for(const auto& hole:region.holes){q.holes.emplace_back(convert(hole,true));++holes;}
        if(q.area()<=0.)
            throw SlicingError(I18N::translate("SVG exposure precision collapses a contour."));
        expected_area+=q.area();
        grid.emplace_back(std::move(q));
    }
    const auto merged=union_ex(grid);
    size_t merged_holes=0;double merged_area=0.;
    for(const auto& region:merged){merged_holes+=region.holes.size();merged_area+=region.area();}
    if(merged.size()!=grid.size()||merged_holes!=holes||std::abs(expected_area-merged_area)>.5)
        throw SlicingError(I18N::translate("SVG exposure precision changes contour topology."));
    std::ostringstream out;out.imbue(std::locale::classic());out<<std::setprecision(12);
    out<<"<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n"
       <<"<svg xmlns=\"http://www.w3.org/2000/svg\" width=\""<<width<<"mm\" height=\""<<height
       <<"mm\" viewBox=\"0 0 "<<gx<<' '<<gy<<"\" style=\"fill: white; stroke: none; fill-rule: nonzero\">\n";
    auto ring=[&](const Polygon& poly){
        const auto& pts=poly.points;
        out<<"M "<<pts.front().x()<<' '<<pts.front().y();
        for(size_t i=1;i<pts.size();++i)out<<" L "<<pts[i].x()<<' '<<pts[i].y();
        out<<" Z ";
    };
    for(const auto& region:grid){
        out<<"<path d=\"";ring(region.contour);for(const auto& hole:region.holes)ring(hole);
        out<<"\"/>\n";
        if(out.tellp()>std::streamoff(max_bytes))
            throw SlicingError(I18N::translate("SVG exposure layer exceeds output budget."));
    }
    out<<"</svg>\n";return out.str();
}

std::unique_ptr<sla::RasterBase> SL1Archive::create_raster() const
{
    sla::Resolution res;
    sla::PixelDim   pxdim;
    std::array<bool, 2>         mirror;

    double w  = m_cfg.display_width.getFloat();
    double h  = m_cfg.display_height.getFloat();
    auto   pw = size_t(m_cfg.display_pixels_x.getInt());
    auto   ph = size_t(m_cfg.display_pixels_y.getInt());

    mirror[X] = m_cfg.display_mirror_x.getBool();
    mirror[Y] = m_cfg.display_mirror_y.getBool();
    
    auto ro = m_cfg.display_orientation.getInt();
    sla::RasterBase::Orientation orientation =
        ro == sla::RasterBase::roPortrait ? sla::RasterBase::roPortrait :
                                            sla::RasterBase::roLandscape;
    
    if (orientation == sla::RasterBase::roPortrait) {
        std::swap(w, h);
        std::swap(pw, ph);
    }

    res   = sla::Resolution{pw, ph};
    pxdim = sla::PixelDim{w / pw, h / ph};
    sla::RasterBase::Trafo tr{orientation, mirror};

    double gamma = m_cfg.gamma_correction.getFloat();

    return sla::create_raster_grayscale_aa(res, pxdim, gamma, tr);
}

sla::RasterEncoder SL1Archive::get_encoder() const
{
    return sla::PNGRasterEncoder{};
}

void SL1Archive::validate_export(const SLAPrint &print) const
{
    if (!print.finished() || !has_complete_layers(print.print_layers().size()))
        throw Slic3r::SlicingError(Slic3r::I18N::translate(
            "SLA layer images are incomplete. Slice the entire plate before exporting."));
}

void SL1Archive::export_print(Zipper& zipper,
                              const SLAPrint &print,
                              const std::string &prjname)
{
    validate_export(print);
    std::string project =
        prjname.empty() ?
            boost::filesystem::path(zipper.get_filename()).stem().string() :
            prjname;
    
    ConfMap iniconf, slicerconf;
    fill_iniconf(iniconf, print);
    
    iniconf["jobDir"] = project;

    fill_slicerconf(slicerconf, print);
    slicerconf["sla_archive_format"]="SL1"; // This explicit writer always writes PNG exposure layers.

    try {
        zipper.add_entry("config.ini");
        zipper << to_ini(iniconf);
        zipper.add_entry("prusaslicer.ini");
        zipper << to_ini(slicerconf);
        
        size_t i = 0;
        for (const sla::EncodedRaster &rst : m_layers) {

            std::string imgname = project + string_printf("%.5d", i++) + "." +
                                  rst.extension();
            
            zipper.add_entry(imgname.c_str(), rst.data(), rst.size());
        }
    } catch(std::exception& e) {
        BOOST_LOG_TRIVIAL(error) << e.what();
        // Rethrow the exception
        throw;
    }
}

void SL1Archive::export_svg_print(Zipper& zipper,const SLAPrint& print,const std::string& prjname)
{
    validate_export(print);
    const auto& cfg=print.printer_config();
    if(cfg.sla_archive_format.value!="SL1SVG"||boost::filesystem::path(zipper.get_filename()).extension()!=".sl1_svg")
        throw SlicingError(I18N::translate("SL1 SVG exposure archive must use the .sl1_svg extension."));
    const auto& layers=print.print_layers();
    if(layers.empty()||layers.size()>12000)
        throw SlicingError(I18N::translate("SVG exposure archive exceeds output budget."));
    // Render the entire validated stack before adding any archive entries.
    // Bounded staging makes topology/precision failures explicit, rather than
    // exporting a truncated or partially guessed archive.
    size_t total=0;constexpr size_t max_total=500000000;
    std::vector<std::string> rendered;rendered.reserve(layers.size());
    for(const auto& layer:layers){
        if(print.canceled())throw SlicingError(I18N::translate("SLA export canceled."));
        auto svg=sla_svg_exposure_layer(layer.transformed_slices(),print.plate_origin(),cfg);
        if(svg.size()>max_total-total)throw SlicingError(I18N::translate("SVG exposure archive exceeds output budget."));
        total+=svg.size();rendered.emplace_back(std::move(svg));
    }
    const std::string project=prjname.empty()?boost::filesystem::path(zipper.get_filename()).stem().string():prjname;
    ConfMap iniconf,slicerconf;fill_iniconf(iniconf,print);iniconf["jobDir"]=project;
    fill_slicerconf(slicerconf,print);slicerconf["sla_archive_format"]="SL1SVG";
    zipper.add_entry("config.ini");zipper<<to_ini(iniconf);
    zipper.add_entry("prusaslicer.ini");zipper<<to_ini(slicerconf);
    for(size_t i=0;i<rendered.size();++i){
        const std::string name=project+string_printf("%.5d",int(i))+".svg";
        const auto& svg=rendered[i];
        zipper.add_entry(name.c_str(),reinterpret_cast<const uint8_t*>(svg.data()),svg.size());
    }
}

} // namespace Slic3r
