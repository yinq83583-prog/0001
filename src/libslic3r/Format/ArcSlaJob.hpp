#pragma once
#include <cstdint>
#include <functional>
#include <filesystem>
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
    uint64_t start_offset=0,end_offset=0,fingerprint=14695981039346656037ULL;
    uint64_t g0_records=0,g1_records=0,connected_segments=0,trace_runs=0;
    bool has_xy=false;
    double min_x=0.,min_y=0.,max_x=0.,max_y=0.,raw_trace_length=0.,max_raw_step=0.;
};
struct ArcSlaFirstGroup {
    std::string type;
    uint64_t xy_records=0;
    size_t previous_group=0; // previous group of same type, one based; zero if none
    bool same_ordered_xy=false;
};
// Aggregated only within the observed group occurrence, never bridges labels.
struct ArcSlaLabelTrace {
    ArcSlaLayerInfo trace;
    uint64_t groups=0,layers_with_xy=0,incoming_boundary_segments=0;
    uint32_t last_layer=0;
};
struct ArcSlaJobInspection {
    uint32_t declared_layers=0;
    uint64_t file_size=0,lines=0,commands=0,layer_xy_records=0,partial_xy_records=0,unlayered_xy_records=0;
    bool canceled=false,has_xy=false;
    // Observed ending pattern from the authentic legacy reference, not a device protocol guarantee.
    uint64_t observed_terminal_tags=0,observed_terminal_line=0;
    bool observed_terminal_at_end=false,observed_terminal_line_terminated=false;
    std::filesystem::file_time_type modified;
    double min_x=0.,min_y=0.,max_x=0.,max_y=0.;
    uint64_t file_fingerprint=14695981039346656037ULL,total_connected_segments=0;
    double total_raw_trace_length=0.;
    size_t longest_trace_layer=0; // one-based; zero if no connected trace
    std::vector<ArcSlaLayerInfo> layers;
    std::vector<ArcSlaFirstGroup> first_groups;
    std::map<std::string,uint64_t> command_counts,type_counts;
    // Explicit raw tokens only; no units, modal inheritance or meaning inferred.
    std::map<std::string,std::map<std::string,uint64_t>> raw_reference_counts;
    bool raw_reference_counts_limited=false;
    std::map<std::string,ArcSlaLabelTrace> label_traces;
    ArcSlaLabelTrace unlabeled_trace;
};
ArcSlaJobInspection inspect_arc_sla_job(const std::string& filename,
    const std::function<bool(uint64_t,uint64_t)>& progress={});
// Original bounded layer window, with raw explicit XY records only.
// A segment is connected only across adjacent complete XY records with no
// intervening non-XY command. Record colors are not laser-state semantics.
struct ArcSlaXYRecord {
    double x=0.,y=0.;
    size_t group=0;
    bool g1=false,connected_to_previous=false;
};
struct ArcSlaLayerPath {
    uint32_t layer=0;
    std::vector<std::string> groups;
    std::vector<ArcSlaXYRecord> records;
    uint64_t partial_xy_records=0;
};
ArcSlaLayerPath read_arc_sla_layer(const std::string& filename,const ArcSlaJobInspection& inspected,size_t layer);
// Selected group numbers are one-based, 0 means all original records.
// Group filtering must not draw an incoming trace from a hidden group.
struct ArcSlaGroupTraceSummary {
    ArcSlaLayerInfo visible;
    uint64_t excluded_incoming_segments=0;
};
ArcSlaGroupTraceSummary summarize_arc_sla_layer_group(const ArcSlaLayerPath& path,size_t selected_group);
// Offline original record statistics only; coordinates have raw source units.
std::string arc_sla_layer_statistics_csv(const ArcSlaJobInspection& inspected);
bool save_arc_sla_layer_statistics_csv(const std::string& source,const ArcSlaJobInspection& inspected,const std::string& destination,
    const std::function<bool(uint64_t,uint64_t)>& progress={});
// Same-index ordered comparison is allowed only for equal declared layer counts.
// Comparison is raw source evidence, not proof of physical alignment or printer compatibility.
struct ArcSlaJobComparison {
    bool canceled=false, comparable_layers=false;
    size_t equal_xy_layers=0, different_xy_layers=0, incomplete_xy_layers=0, first_different_layer=0;
    ArcSlaJobInspection reference, variant;
};
ArcSlaJobComparison compare_arc_sla_jobs(const std::string& reference,const std::string& variant,
    const std::function<bool(uint64_t,uint64_t)>& progress={});
} // namespace Slic3r
