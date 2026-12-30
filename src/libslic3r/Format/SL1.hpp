#ifndef ARCHIVETRAITS_HPP
#define ARCHIVETRAITS_HPP

#include <algorithm>
#include <memory>
#include <functional>
#include <stdexcept>
#include <string>
#include <utility>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "libslic3r/PrintConfig.hpp"
#include "libslic3r/SLA/RasterBase.hpp"
#include "libslic3r/Config.hpp"
#include "libslic3r/Point.hpp"
#include "libslic3r/Exception.hpp"
#include "libslic3r/Zipper.hpp"
#include "libslic3r/SLAPrint.hpp"

namespace Slic3r {

// Render actual model/support/pad sections into the documented SL1SVG
// physical grid. Pure offline geometry: no device or motion commands.
std::string sla_svg_exposure_layer(const ExPolygons& sections, const Point& plate_origin,
                                   const SLAPrinterConfig& cfg);

class SL1Archive: public SLAArchive {
    SLAPrinterConfig m_cfg;
    
protected:
    std::unique_ptr<sla::RasterBase> create_raster() const override;
    sla::RasterEncoder get_encoder() const override;

public:
    
    SL1Archive() = default;
    explicit SL1Archive(const SLAPrinterConfig &cfg): m_cfg(cfg) {}
    explicit SL1Archive(SLAPrinterConfig &&cfg): m_cfg(std::move(cfg)) {}
    
    // Reject partial, stale or failed raster jobs before opening the destination file.
    void validate_export(const SLAPrint &print) const;

    void export_print(Zipper &zipper, const SLAPrint &print, const std::string &projectname = "");
    void export_svg_print(Zipper &zipper, const SLAPrint &print, const std::string &projectname = "");
    void export_print(const std::string &fname, const SLAPrint &print, const std::string &projectname = "")
    {
        validate_export(print);
        Zipper zipper(fname);
        export_print(zipper, print, projectname);
        zipper.finalize();
    }
    
    void apply(const SLAPrinterConfig &cfg) override
    {
        auto diff = m_cfg.diff(cfg);
        if (!diff.empty()) {
            // Metadata-only printer settings (such as printable height) do not
            // invalidate rasterization in SLAPrint. Keep those encoded layers.
            const bool raster_changed = std::any_of(diff.begin(), diff.end(), [](const auto &key) {
                return key == "display_width" || key == "display_height" ||
                       key == "display_pixels_x" || key == "display_pixels_y" ||
                       key == "display_mirror_x" || key == "display_mirror_y" ||
                       key == "display_orientation" || key == "gamma_correction";
            });
            m_cfg.apply_only(cfg, diff);
            if (raster_changed) m_layers.clear();
        }
    }
};
    
struct SL1LayerInspection {
    uint64_t encoded_bytes=0,black_pixels=0,gray_pixels=0,white_pixels=0;
    uint32_t crc=0;
};

// Strict, read-only inspection of the numbered native SL1 raster archive.
struct SL1Inspection {
    size_t expected_layers=0,checked_layers=0,width=0,height=0;
    uint64_t encoded_bytes=0,black_pixels=0,gray_pixels=0,white_pixels=0;
    double layer_height=0.,exposure_seconds=0.,initial_exposure_seconds=0.;
    double display_width_mm=0.,display_height_mm=0.,initial_layer_height_mm=0.;
    bool portrait=false,mirror_x=false,mirror_y=false,canceled=false;
    std::string job_name;
    uint64_t archive_size=0;
    int64_t archive_write_stamp=0;
    std::vector<SL1LayerInspection> layers;
};

// The callback sees the original encoded layer bytes in physical layer order.
// They are not retained by the inspector. Cancellation never reports success.
SL1Inspection inspect_sl1_archive(const std::string& filename,
    std::function<bool(size_t,size_t)> progress={},
    std::function<void(size_t,const std::vector<uint8_t>&)> layer_visitor={});

// An inspected layer is read from the archive on demand. Original encoded
// bytes are retained separately from the decoded physical grayscale pixels.
struct SL1OriginalLayer {
    size_t width=0,height=0;
    std::vector<uint8_t> encoded,pixels;
};

SL1OriginalLayer read_sl1_original_layer(const std::string& filename,const SL1Inspection& inspection,size_t layer);
// Save the exact encoded image without re-encoding or replacing an existing file.
void save_sl1_original_layer(const std::string& filename,const SL1Inspection& inspection,size_t layer,
    const std::string& destination);

// Save a verified original SL1 archive byte-for-byte, including metadata,
// thumbnails and all exposures. False means cancellation; no destination is
// created in that case. Never overwrites an existing file.
bool copy_original_sl1_archive(const std::string& filename,const SL1Inspection& inspection,
    const std::string& destination,std::function<bool(int)> progress={});

// Strict reader for the known official SL1SVG M/L/l/Z exposure path subset,
// not a general SVG document renderer. Coordinates are restored to the
// physical print bed, excluding machine calibration/operation.
struct SL1SVGStack {
    DynamicPrintConfig profile;
    ConfigSubstitutions substitutions;
    std::vector<ExPolygons> layers;
    std::string job_name;
    size_t expected_layers=0;
    double layer_height=0.,initial_layer_height=0.;
    bool canceled=false;
};
SL1SVGStack read_sl1_svg_archive(const std::string& filename,
    std::function<bool(int)> progress={},bool profile_only=false);

ConfigSubstitutions import_sla_archive(const std::string &zipfname, DynamicPrintConfig &out);

ConfigSubstitutions import_sla_archive(
    const std::string &      zipfname,
    Vec2i32                    windowsize,
    indexed_triangle_set &   out,
    DynamicPrintConfig &     profile,
    std::function<bool(int)> progr = [](int) { return true; });

inline ConfigSubstitutions import_sla_archive(
    const std::string &      zipfname,
    Vec2i32                    windowsize,
    indexed_triangle_set &   out,
    std::function<bool(int)> progr = [](int) { return true; })
{
    DynamicPrintConfig profile;
    return import_sla_archive(zipfname, windowsize, out, profile, progr);
}

class MissingProfileError : public RuntimeError { using RuntimeError::RuntimeError; };

} // namespace Slic3r::sla

#endif // ARCHIVETRAITS_HPP
