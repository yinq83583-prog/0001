#pragma once
#include <cstdint>
#include <filesystem>
#include <functional>
#include <string>
#include <vector>
namespace Slic3r {
struct CtbLayerInfo {
    uint64_t offset=0,black=0,gray=0,white=0,fingerprint=0;
    uint32_t size=0;
    float z=0.f,exposure=0.f,light_off=0.f;
};
struct CtbInspection {
    uint32_t width=0,height=0,layer_count=0,layer_table=0,previews=0;
    float platform_x=0.f,platform_y=0.f,platform_z=0.f,layer_height=0.f;
    bool mirrored=false,canceled=false;
    uint64_t file_size=0,black=0,gray=0,white=0;
    std::filesystem::file_time_type modified;
    std::vector<CtbLayerInfo> layers;
};
struct CtbLayerImage {
    uint32_t width=0,height=0;
    std::vector<uint8_t> pixels;
};
// Strict unencrypted CTB v2 subset. Format facts from Catibo's public
// cbddlp-ctb description and UVtools ChituboxFile/CtbRleCodec.
// No attempt to decrypt other variants, nor to write printer jobs.
CtbInspection inspect_ctb_v2(const std::string& filename,const std::function<bool(size_t,size_t)>& progress={});
CtbLayerImage read_ctb_v2_layer(const std::string& filename,const CtbInspection& result,size_t layer);
} // namespace Slic3r
