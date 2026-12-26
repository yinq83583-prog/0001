#pragma once
#include <cstdint>
#include <string>
#include <vector>

namespace Slic3r {
// Separate read-only source records. Values remain text, including unknown
// numeric enum values. No parser supplies hardware defaults or executes tags.
struct ArcCfgSetting {std::string section,key,value;size_t line=0;};
struct ArcFactoryCfgInspection {
    uint64_t file_size=0;
    size_t lines=0,duplicate_keys=0;
    std::vector<ArcCfgSetting> settings;
};
struct ArcControllerField {char key=0;std::string value;};
struct ArcControllerRecord {std::string tag;size_t line=0;std::vector<ArcControllerField> fields;};
struct ArcControllerInspection {
    uint64_t file_size=0;
    size_t lines=0,duplicate_tags=0,duplicate_fields=0;
    bool terminal_marker=false,non_ascii_comments=false;
    std::vector<ArcControllerRecord> records;
};
enum class ArcSourceMatch { MissingOrAmbiguous, NonNumeric, NumericallyEqual, NumericallyDifferent };
struct ArcSourceComparison {
    std::string cfg_key,controller_tag,cfg_value,controller_value;
    char field=0;
    ArcSourceMatch match=ArcSourceMatch::MissingOrAmbiguous;
};
ArcFactoryCfgInspection inspect_arc_factory_cfg(const std::string& filename);
ArcControllerInspection inspect_arc_controller_config(const std::string& filename);
// Only compares three explicit numerical slicer build-area fields against
// the corresponding recorded controller travel fields. The two sources
// remain distinct; equal values do not certify geometry or calibration.
std::vector<ArcSourceComparison> compare_arc_build_area(const ArcFactoryCfgInspection& factory,
    const ArcControllerInspection& controller);
} // namespace Slic3r
