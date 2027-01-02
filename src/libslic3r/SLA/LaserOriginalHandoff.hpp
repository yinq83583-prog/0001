#pragma once
// Original-slicer handoff, not machine job or proprietary G-code. Export only
// actual already-generated aligned native geometry and explicit offline data.
#include "libslic3r/SLA/VariableWorkStatistics.hpp"
#include "libslic3r/SLA/LaserMachineProfile.hpp"
#include "libslic3r/Format/ArcSlaJob.hpp"
#include <boost/filesystem.hpp>
#include <boost/nowide/fstream.hpp>
namespace Slic3r::sla {
struct LaserHandoffSummary {size_t files=0,layers=0,geometry_facets=0;uint64_t payload_bytes=0;bool machine_reference_included=false,source_evidence_included=false;};
inline nlohmann::json laser_handoff_source_evidence(const ArcSlaJobInspection& sample)
{
    if(sample.canceled)throw SlicingError("Canceled original source is not suitable for reference evidence.");
    return {{"readOnly",true},{"file_bytes",sample.file_size},{"original_lines",sample.lines},{"command_records",sample.commands},
        {"declared_layers",sample.declared_layers},{"observed_layers",sample.layers.size()},{"explicit_xy_records",sample.layer_xy_records},
        {"partial_xy_records",sample.partial_xy_records},{"observed_reference_ending",sample.observed_terminal_at_end},
        {"raw_xy_extent",sample.has_xy?nlohmann::json::array({sample.min_x,sample.min_y,sample.max_x,sample.max_y}):nlohmann::json(nullptr)},
        {"coordinate_unit_verified",false},{"device_semantics_verified",false}};
}
inline LaserHandoffSummary export_laser_original_handoff(Zipper& zip,const SLAGeometryComponents& components,
    const VariableSLAStack& stack,const VariableLaserOptions& vectors,const std::vector<VariableProcessProfile>& profiles,
    const std::vector<VariableAuxiliaryProfile>& auxiliary,const std::vector<VariableMechanismRule>& mechanisms,
    const std::optional<LaserMachineProfile>& machine={},const std::optional<ArcSlaJobInspection>& source={},
    const std::function<bool(size_t,size_t)>& progress={})
{
    if(components.model.empty()||stack.sections.empty()||stack.sections.size()!=stack.schedule.layers.size())
        throw SlicingError("Incomplete actual geometry for original-slicer handoff.");
    const size_t count=stack.sections.size();const size_t max_faces=2000000;
    size_t facets=0;
    for(const auto* mesh:{&components.model,&components.supports,&components.pad}){
        if(mesh->facets_count()>max_faces-facets)throw SlicingError("Original-slicer handoff geometry exceeds triangle budget.");
        facets+=mesh->facets_count();
    }
    const size_t total=4*count+4;
    auto tick=[&](size_t n){if(progress&&!progress(n,total))throw SlicingError("Original-slicer handoff canceled.");};
    tick(0);
    const auto plan=export_variable_offline_json(stack,vectors,profiles,auxiliary,[&](size_t i,size_t){return !progress||progress(i,total);},mechanisms);
    const auto stats=inspect_variable_work_statistics(stack,vectors,profiles,auxiliary,mechanisms,[&](size_t i,size_t){return !progress||progress(2*count+i,total);});
    const auto statistics=stats.csv();
    LaserHandoffSummary summary;summary.layers=count;summary.geometry_facets=facets;
    constexpr uint64_t max_bytes=400ULL*1024*1024;
    auto entry=[&](const char* name,const char* data,size_t size){
        if(size>max_bytes-summary.payload_bytes)throw SlicingError("Original-slicer handoff exceeds payload budget.");
        zip.add_entry(name,data,size);summary.payload_bytes+=size;++summary.files;
    };
    auto add_text=[&](const char* name,const std::string& bytes){entry(name,bytes.data(),bytes.size());};
    nlohmann::json geometry=nlohmann::json::array();
    const auto directory=boost::filesystem::path(zip.get_filename()).parent_path();
    auto pack=[&](const char* name,const TriangleMesh& mesh){
        if(mesh.empty())return;
        const auto box=mesh.bounding_box();
        if(!box.min.allFinite()||!box.max.allFinite())throw SlicingError("Invalid handoff geometry bounds.");
        const auto temp=directory/boost::filesystem::unique_path("sla-handoff-%%%%-%%%%-%%%%.stl");
        try{
            if(!mesh.write_binary(temp.string().c_str()))throw SlicingError("Cannot write aligned handoff STL.");
            const auto size=boost::filesystem::file_size(temp);
            if(size!=84+50ULL*mesh.facets_count()||size>max_bytes-summary.payload_bytes)
                throw SlicingError("Invalid or excessive handoff STL payload.");
            std::vector<char> bytes(static_cast<size_t>(size));
            {boost::nowide::ifstream in(temp.string(),std::ios::binary);if(!in||!in.read(bytes.data(),static_cast<std::streamsize>(bytes.size())))throw SlicingError("Cannot read aligned handoff STL.");}
            entry(name,bytes.data(),bytes.size());boost::filesystem::remove(temp);
            geometry.push_back({{"file",name},{"facets",mesh.facets_count()},{"bytes",size},
                {"min_mm",{box.min.x(),box.min.y(),box.min.z()}},{"max_mm",{box.max.x(),box.max.y(),box.max.z()}}});
        }catch(...){boost::system::error_code ec;boost::filesystem::remove(temp,ec);throw;}
    };
    tick(4*count);pack("model.stl",components.model);tick(4*count+1);pack("supports.stl",components.supports);tick(4*count+2);pack("pad.stl",components.pad);
    tick(4*count+3);const auto combined=components.combined(true,true,true);pack("aligned-combined.stl",combined);
    add_text("offline-plan.json",plan);add_text("work-statistics.csv",statistics);
    if(machine){
        auto active=*machine;
        // Local original model path is not needed by the handoff recipient.
        const auto it=active.fields.find({"default","dir"});if(it!=active.fields.end())it->second={};
        const auto bank=encode_laser_machine_bank(LaserMachineBank{{active},0});
        add_text("laser-reference.json",bank);summary.machine_reference_included=true;
    }
    if(source){add_text("original-source-evidence.json",laser_handoff_source_evidence(*source).dump());summary.source_evidence_included=true;}
    const nlohmann::json manifest={
        {"schema","entropy.laser.original_slicer_handoff.v1"},{"planningOnly",true},{"notPrinterJob",true},
        {"manufacturer_gcode_generated",false},{"device_protocol_verified",false},
        {"geometry",geometry},{"geometry_frame","native plate-local millimeters; components share placement; not Boolean welded"},
        {"variable_physical_layers",count},{"variable_total_height_mm",stack.schedule.total_height_mm},
        {"plan_json_bytes",plan.size()},{"statistics_csv_bytes",statistics.size()},
        {"machine_reference_included",summary.machine_reference_included},{"original_source_evidence_included",summary.source_evidence_included},
        {"missing_compatibility_evidence",nlohmann::json::array({"manufacturer job-format specification and exact firmware/model identity","verified raw XY coordinate unit and origin plus optical calibration","verified process parameter semantics and stage sequence","target-machine validation by qualified operator"})}
    };
    add_text("handoff-manifest.json",manifest.dump(2));
    add_text("README.txt",R"TXT(GnomeSlic original-slicer handoff / 原厂切片软件交接包
THIS IS NOT A PRINTER JOB. No proprietary G-code has been generated.
本包仅提供实际原生几何与离线参考，不是打印机作业。

Extract the archive. Open aligned-combined.stl OR the appropriate model/components in your authorized original STL-capable slicer; do not import both combined and separate components together. Confirm orientation, platform, supports, cavities and overlap in the original slicer before using its own device-specific export. The component meshes share native plate-local millimeters. The combined STL is aligned concatenated components, not Boolean welded; intentional support joints may intersect. The original slicer may center or reslice differently. The variable layer plan is offline geometry evidence, not a guarantee that the original slicer's layer schedule matches.

解压后可在获授权的原版切片软件打开 aligned-combined.stl 或选择单独组件，勿同时导入合并文件与相同的分件。请在原版核对摆放、支撑、孔腔及重叠，再使用其原厂作业导出。合并 STL 为同坐标下的组件汇总，未做布尔焊接。原版可能重新居中或切片。
offline-plan.json and work-statistics.csv are neutral offline data. laser-reference.json if present contains only the selected local reference profile (original model path omitted), not firmware configuration; do not apply automatically.
original-source-evidence.json if present contains read-only format evidence, not verified coordinate units or device semantics. No original G-code is copied or modified.
缺少厂商作业协议、坐标单位及原点、参数语义与目标设备验收时，不能断言专有作业兼容。
)TXT");
    tick(total);return summary;
}
}
