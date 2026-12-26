#pragma once
#include <cstdint>
#include <functional>
#include <map>
#include <string>
#include <vector>

namespace Slic3r {
// Read-only structural inspection of the observed legacy ARC-style ASCII
// job framing. G/M command execution and physical machine semantics are
// intentionally not inferred. Coordinate records are only offline evidence.
struct ArcSlaLayerInfo {
    uint32_t layer=0;
    uint64_t xy_records=0,partial_xy_records=0,type_groups=0;
};
struct ArcSlaFirstGroup {
    std::string type;
    uint64_t xy_records=0;
    size_t previous_group=0; // previous group of same type, one based; zero if none
    bool same_ordered_xy=false;
};
struct ArcSlaJobInspection {
    uint32_t declared_layers=0;
    uint64_t file_size=0,lines=0,commands=0,layer_xy_records=0,partial_xy_records=0,unlayered_xy_records=0;
    bool canceled=false,has_xy=false;
    double min_x=0.,min_y=0.,max_x=0.,max_y=0.;
    std::vector<ArcSlaLayerInfo> layers;
    std::vector<ArcSlaFirstGroup> first_groups;
    std::map<std::string,uint64_t> command_counts,type_counts;
};
ArcSlaJobInspection inspect_arc_sla_job(const std::string& filename,
    const std::function<bool(uint64_t,uint64_t)>& progress={});
} // namespace Slic3r
