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
    uint32_t width=0,height=0,layer_count=0,layer_table=0,previews=0,plane_count=1,version=2;
    size_t decreasing_z_records=0,repeated_z_records=0;
    float platform_x=0.f,platform_y=0.f,platform_z=0.f,layer_height=0.f;
    float common_exposure=0.f,bottom_exposure=0.f;
    uint32_t bottom_layers=0;
    std::string machine;
    bool mirrored=false,canceled=false,cbddlp=false;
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
// Also recognizes documented unencrypted CBDDLP v2 original bilevel
// planes (1–4) by its own magic. No guessed gray/exposure composition.
CtbInspection inspect_ctb_family_v2(const std::string& filename,const std::function<bool(size_t,size_t)>& progress={});
CtbLayerImage read_ctb_family_v2_layer(const std::string& filename,const CtbInspection& result,size_t layer,size_t plane=0);
// Adds legacy unencrypted .photon/CBDDLP v1 read-only inspection, preserving original record order.
CtbInspection inspect_ctb_family(const std::string& filename,const std::function<bool(size_t,size_t)>& progress={});
CtbLayerImage read_ctb_family_layer(const std::string& filename,const CtbInspection& result,size_t layer,size_t plane=0);
// Encodes exact representable expanded 7-bit intensities (0 or odd >=3).
// Rejects quantization rather than silently changing original exposure.
// Original exposure images only, not a printer job. Each plane remains separate.
void save_ctb_family_layer_png(const std::string& source,const CtbInspection& inspected,size_t layer,size_t plane,const std::string& destination);
bool export_ctb_family_exposure_zip(const std::string& source,const CtbInspection& inspected,const std::string& destination,
    const std::function<bool(int)>& progress={});
std::vector<uint8_t> encode_ctb_v2_exposure(const std::vector<uint8_t>& pixels);
std::vector<uint8_t> encode_cbddlp_v2_exposure(const std::vector<uint8_t>& pixels);
bool export_cbddlp_v2_with_template(const std::string& sl1_source,const std::string& cbddlp_template,
    const std::string& destination,const std::function<bool(int)>& progress={});
bool export_ctb_v2_with_template(const std::string& sl1_source,const std::string& ctb_template,
    const std::string& destination,const std::function<bool(int)>& progress={});
// Strict binary legacy export with a matching, user-provided target machine template. No machine identity or motion fields exist in v1.
bool export_photon_v1_with_template(const std::string& sl1_source,const std::string& photon_template,
    const std::string& destination,const std::function<bool(int)>& progress={});
// Read-only Photon Workshop PWS v1, documented legacy layout, 1/2/4/8 original binary planes. No combined gray inferred.
// Absolute physical Z is not encoded by the older per-layer table.
struct PwsInspection {
    CtbInspection raster;
    uint32_t image_offset=0,reported_aa=0,checksum_layers=0;
    bool pw0=false;
    float pixel_size_um=0.f;
    uint64_t header_fingerprint=0;
    std::vector<CtbLayerInfo> physical_records;
};
PwsInspection inspect_pws_v1(const std::string& filename,const std::function<bool(size_t,size_t)>& progress={});
CtbLayerImage read_pws_v1_layer(const std::string& filename,const PwsInspection& inspected,size_t layer,size_t plane=0);
void save_pws_v1_layer_png(const std::string& source,const PwsInspection& inspected,size_t layer,const std::string& destination,size_t plane=0);
bool export_pws_v1_exposure_zip(const std::string& source,const PwsInspection& inspected,const std::string& destination,const std::function<bool(int)>& progress={});
// Matching-target template only; exact single-plane binary masks, no raster transform or synthesized motion settings.
bool export_pws_v1_with_template(const std::string& sl1_source,const std::string& pws_template,const std::string& destination,const std::function<bool(int)>& progress={});
// Legacy PW0 v1 direct 4-bit raster (expanded nibble values exactly).
// Raw manufacturer form without checksum and a documented checked variant.
PwsInspection inspect_pw0_v1(const std::string& filename,const std::function<bool(size_t,size_t)>& progress={});
CtbLayerImage read_pw0_v1_layer(const std::string& filename,const PwsInspection& inspected,size_t layer);
void save_pw0_v1_layer_png(const std::string& source,const PwsInspection& inspected,size_t layer,const std::string& destination);
bool export_pw0_v1_exposure_zip(const std::string& source,const PwsInspection& inspected,const std::string& destination,const std::function<bool(int)>& progress={});
// Exact 4-bit direct exposure, matching verified target template and original CRC convention.
bool export_pw0_v1_with_template(const std::string& source,const std::string& templ,const std::string& dest,const std::function<bool(int)>& progress={});
} // namespace Slic3r
