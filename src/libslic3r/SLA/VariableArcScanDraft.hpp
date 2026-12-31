#pragma once
#include "libslic3r/Format/ArcSlaDraft.hpp"
#include "libslic3r/Format/ArcSlaJob.hpp"
#include "libslic3r/SLA/VariableOfflinePlan.hpp"
#include <boost/filesystem.hpp>
#include <boost/nowide/fstream.hpp>
namespace Slic3r::sla {
struct VariableArcDraftSummary {size_t layers=0,visits=0,xy_records=0,bytes=0,collapsed_visits=0;};
inline VariableArcDraftSummary export_variable_arc_scan_draft(Zipper& zip,const VariableSLAStack& stack,
    const VariableLaserOptions& vectors,const ArcDraftConfig& config,const std::function<bool(size_t,size_t)>& progress={})
{
    const size_t count=stack.sections.size();
    if(!count||count!=stack.schedule.layers.size()||count>12000)throw SlicingError("Incomplete actual geometry for ARC scan draft.");
    const size_t total=3*count+1;
    auto tick=[&](size_t n){if(progress&&!progress(n,total))throw SlicingError("ARC scan draft canceled.");};
    tick(0);ArcScanDraftWriter writer(count,config);
    for(size_t i=0;i<count;++i){
        tick(i);const auto plan=variable_laser_layer(stack,i,vectors);const auto& slab=stack.schedule.layers[i];
        writer.begin_layer(slab.top_mm,slab.height_mm);
        for(size_t pass=0;pass<plan.geometry_passes;++pass){
            writer.begin_pass();
            auto emit=[&](const auto& s,ArcDraftRole role){
                writer.add(s.start.x(),s.start.y(),s.end.x(),s.end.y(),role);
            };
            for(const auto& s:plan.contours)emit(s,ArcDraftRole::Contour);
            for(const auto& s:plan.hatches)emit(s,plan.is_short_fill(s)?ArcDraftRole::ShortFill:ArcDraftRole::Fill);
        }
    }
    auto draft=writer.finish();
    // Verify the actual serialized bytes using the independent legacy parser.
    // This verifies raw coordinate/record integrity only, not machine semantics.
    const auto directory=boost::filesystem::path(zip.get_filename()).parent_path();
    const auto temp=directory/boost::filesystem::unique_path("arc-scan-draft-%%%%-%%%%-%%%%.txt");
    try{
        {boost::nowide::ofstream f(temp.string(),std::ios::binary);f.write(draft.data(),std::streamsize(draft.size()));if(!f)throw SlicingError("Cannot write ARC verification draft.");}
        const auto inspected=inspect_arc_sla_job(temp.string(),[&](uint64_t n,uint64_t d){
            return !progress||progress(count+size_t(d?std::min(n,d)*count/d:0),total);
        });
        if(inspected.canceled||inspected.declared_layers!=count||inspected.file_size!=draft.size()||
           inspected.partial_xy_records||inspected.unlayered_xy_records||inspected.observed_terminal_tags||
           inspected.layer_xy_records!=2*writer.visits())throw SlicingError("ARC offline draft structural verification failed.");
        nlohmann::json layers=nlohmann::json::array();size_t collapsed=0;
        for(size_t i=0;i<count;++i){
            tick(2*count+i);const auto actual=read_arc_sla_layer(temp.string(),inspected,i);const auto& expected=writer.layers()[i];
            uint64_t digest=14695981039346656037ULL;
            for(const auto& p:actual.records)arc_draft_hash_record(digest,std::llround(p.x*1000.),std::llround(p.y*1000.),p.g1,p.group);
            if(actual.records.size()!=expected.xy_records||actual.groups.size()!=expected.groups||digest!=expected.digest)
                throw SlicingError("ARC draft re-read coordinates differ from emitted native geometry.");
            collapsed+=expected.collapsed_visits;
            layers.push_back({{"layer",i+1},{"physical_top_mm",expected.top_mm},{"physical_thickness_mm",expected.height_mm},
                {"scan_visits",expected.visits},{"explicit_xy_records",expected.xy_records},{"groups",expected.groups},{"collapsed_at_raw_precision",expected.collapsed_visits}});
        }
        boost::filesystem::remove(temp);
        const auto pair=[](const ArcDraftRawPair& p){return nlohmann::json{{"E",p.e},{"F",p.f}};};
        const nlohmann::json manifest={{"schema","entropy.arc.scan_draft.v1"},{"notPrinterJob",true},{"device_protocol_verified",false},
            {"coordinate_calibration_verified",false},{"raw_reference_values_only",true},{"roundtrip_legacy_parser_verified",true},
            {"scope","Observed lexical G0/G1 XY forms only; independent start/end per native segment. Contours use WALL-OUTER reference label, hatches use FILL; not vendor wall decomposition."},
            {"omitted","All device initialization, Z motion, laser switching, auxiliary mechanisms and terminal sequence; no printer commands for hardware operation."},
            {"precision_warning","Collapsed-at-precision records are retained and counted, not approved for machine execution."},
            {"raw_coordinate_assumption",{{"raw_per_mm",config.scale},{"offset_x",config.offset_x},{"offset_y",config.offset_y},{"max_x",config.width},{"max_y",config.height}}},
            {"raw_reference_pairs",{{"first",pair(config.first)},{"contour",pair(config.contour)},{"fill",pair(config.fill)},
                {"short_fill",config.short_fill?pair(*config.short_fill):nlohmann::json(nullptr)}}},
            {"layers",layers},{"collapsed_at_raw_precision",collapsed},{"scan_visits",writer.visits()},{"explicit_xy_records",inspected.layer_xy_records},{"draft_bytes",draft.size()}};
        const std::string m=manifest.dump(2);
        const std::string readme="ARC offline scan draft / ARC 离线扫描草案\nNOT A PRINTER JOB. DO NOT SEND TO A PRINTER.\n"
            "This is a lexical geometry draft for offline comparison, using actual native layer scan segments, not a manufacturer validated G-code job. "
            "The original syntax reference uses raw E/F tokens, not verified physical units. This draft intentionally omits all machine setup, Z, laser switching, auxiliary and terminal records.\n"
            "仅用于离线格式对照及解析验证，不得直接上机。坐标比例、偏移和 E/F 原始参考值均未经过目标固件及设备标定。\n";
        zip.add_entry("scan-draft.gcode.txt",draft.data(),draft.size());zip.add_entry("arc-draft-manifest.json",m.data(),m.size());
        zip.add_entry("README.txt",readme.data(),readme.size());tick(total);
        return {count,writer.visits(),size_t(inspected.layer_xy_records),draft.size(),collapsed};
    }catch(...){boost::system::error_code ec;boost::filesystem::remove(temp,ec);throw;}
}
}
