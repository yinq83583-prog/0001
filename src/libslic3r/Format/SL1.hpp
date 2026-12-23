#ifndef ARCHIVETRAITS_HPP
#define ARCHIVETRAITS_HPP

#include <algorithm>
#include <memory>
#include <functional>
#include <stdexcept>
#include <string>
#include <utility>

#include "libslic3r/PrintConfig.hpp"
#include "libslic3r/SLA/RasterBase.hpp"
#include "libslic3r/Config.hpp"
#include "libslic3r/Point.hpp"
#include "libslic3r/Exception.hpp"
#include "libslic3r/Zipper.hpp"
#include "libslic3r/SLAPrint.hpp"

namespace Slic3r {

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
