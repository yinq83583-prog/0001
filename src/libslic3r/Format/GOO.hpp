#pragma once
#include <cstdint>
#include <filesystem>
#include <functional>
#include <string>
#include <vector>

namespace Slic3r {
struct GooLayerInfo {
    uint64_t offset=0,black=0,gray=0,white=0,fingerprint=0;
    uint32_t encoded_size=0;
    float z=0.f,exposure=0.f;
    uint8_t checksum=0;
};
struct GooInspection {
    std::string version,machine;
    uint32_t width=0,height=0,declared_layers=0;
    float platform_x=0.f,platform_y=0.f,platform_z=0.f,layer_height=0.f;
    float common_exposure=0.f,bottom_exposure=0.f;
    bool mirror_x=false,mirror_y=false,canceled=false;
    uint64_t file_size=0,black=0,gray=0,white=0;
    std::filesystem::file_time_type modified;
    std::vector<GooLayerInfo> layers;
};
struct GooLayerImage {
    uint32_t width=0,height=0;
    std::vector<uint8_t> pixels;
};
// Strict read-only subset of Elegoo GOO V3.0, 8-bit grayscale.
// Header/layout: Elegoo Goo Format Spec V1.2 (elegooofficial/GOO).
// Byte order, checksum complement and footer corroborated by UVtools GooFile.
GooInspection inspect_goo_file(const std::string& path,
    const std::function<bool(size_t,size_t)>& progress={});
GooLayerImage read_goo_layer(const std::string& path,const GooInspection& inspected,size_t layer);
// Encode actual 8-bit grayscale pixels using the canonical GOO run scheme.
std::vector<uint8_t> encode_goo_exposure(const std::vector<uint8_t>& pixels);
// Create a new GOO from verified SL1 masks and the user's compatible GOO
// template. Keep exact machine, motion, pause and per-layer exposure settings;
// exposure projection previews are rebuilt and stale resin estimates cleared.
// Strictly matched physical raster axes, Z schedule, resolution and layer
// count. Never overwrites; cancellation leaves no destination.
bool export_goo_with_template(const std::string& sl1_source,const std::string& goo_template,
    const std::string& destination,const std::function<bool(int)>& progress={});
// Original source image export only; not a printer job.
void save_goo_layer_png(const std::string& source,const GooInspection& inspected,size_t layer,const std::string& destination);
bool export_goo_exposure_zip(const std::string& source,const GooInspection& inspected,const std::string& destination,
    const std::function<bool(int)>& progress={});
} // namespace Slic3r
