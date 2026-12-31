#pragma once
#include "libslic3r/Format/ArcSlaRecipe.hpp"
#include "libslic3r/SLA/VariableArcFrameDraft.hpp"
#include "libslic3r/SLA/VariableSLAGeometrySnapshot.hpp"
#include <atomic>
#include <iterator>
namespace Slic3r::sla {
struct ArcRecipeExportSummary {size_t source_layers=0,target_layers=0,visits=0,groups=0,bytes=0;double actual_height_mm=0.,nominal_height_mm=0.,step_mm=0.;};
inline std::vector<ArcFrameDraftGroup> arc_recipe_order_groups(std::vector<ArcFrameDraftGroup> input)
{
    std::vector<ArcFrameDraftGroup> full,tail;
    for(size_t j=0;j<input.size();){
        if(j+2<input.size()&&input[j].label=="WALL-INNER"&&input[j+1].label=="WALL-OUTER"&&input[j+2].label=="FILL"){
            for(size_t k=0;k<3;++k)full.push_back(std::move(input[j+k]));j+=3;
        }else if(input[j].label=="WALL-OUTER"){
            if(!tail.empty())throw SlicingError("Several incomplete native island groups exceed observed ARC reference recipe.");
            tail.push_back(std::move(input[j++]));
            if(j<input.size()&&input[j].label=="FILL")tail.push_back(std::move(input[j++]));
        }else throw SlicingError("Native island has an unsupported ARC reference recipe group layout.");
    }
    full.insert(full.end(),std::make_move_iterator(tail.begin()),std::make_move_iterator(tail.end()));return full;
}
inline ArcRecipeExportSummary export_arc_reference_recipe_candidate(Zipper& zip,const VariableSLAGeometrySnapshot& snapshot,
    VariableLaserOptions vectors,const ArcDraftConfig& mapping,const std::string& source_path,
    const std::function<bool(size_t,size_t)>& progress={})
{
    std::atomic<bool> canceled{false};auto tick=[&](size_t p){if(progress&&!progress(p,1000)){canceled=true;throw SlicingError("ARC reference candidate canceled.");}};
    tick(0);validate_arc_draft_config(mapping);
    // Known literal source recipe selected by the user. No unknown hardware
    // profile inference or modification of the supplied original file.
    const auto recipe=extract_arc_reference_recipe(source_path,[&](uint64_t d,uint64_t t){tick(t?size_t(d*200/t):0);return true;});
    ArcRecipeExportSummary summary;summary.source_layers=recipe.verified_source_layers;summary.step_mm=recipe.step_mm;
    // This is a separate fixed nominal grid and 2 geometric contours; do not
    // silently apply current variable-layer overrides to original raw fields.
    vectors.contour_passes=2;vectors.concentric=false;vectors.grid=false;vectors.first_layer_passes=1;vectors.overrides.clear();vectors.segment_profiles.clear();
    const auto stack=arc_reference_sections_from_snapshot(snapshot,recipe.step_mm,summary.actual_height_mm,{
        [&]{if(canceled.load())throw SlicingError("ARC reference candidate canceled.");},
        [&](VariableSLAProgressPhase phase,size_t done,size_t total){
            size_t p=200;switch(phase){
                case VariableSLAProgressPhase::Planning:p=200;break;
                case VariableSLAProgressPhase::Objects:p=270;break;
                case VariableSLAProgressPhase::CrossSupports:p=470;break;
                case VariableSLAProgressPhase::Merge:p=500;break;
                case VariableSLAProgressPhase::Finished:p=650;break;
            }
            const size_t span=phase==VariableSLAProgressPhase::Planning?70:phase==VariableSLAProgressPhase::Objects?200:phase==VariableSLAProgressPhase::CrossSupports?30:phase==VariableSLAProgressPhase::Merge?150:0;
            tick(p+(total?span*std::min(done,total)/total:0));
        }});
    const size_t n=stack.sections.size();summary.target_layers=n;summary.nominal_height_mm=stack.schedule.total_height_mm;
    std::string generated=recipe.header(n);const std::string expected_header=generated;
    nlohmann::json layers=nlohmann::json::array();std::vector<size_t> records;records.reserve(n);
    constexpr size_t max_visits=1000000,max_payload=150ULL*1024*1024;
    for(size_t i=0;i<n;++i){
        tick(650+i*150/n);
        const auto native=arc_recipe_order_groups(variable_arc_frame_native_groups(stack,i,vectors));const auto& slab=stack.schedule.layers[i];
        std::string bytes;ArcFrameLayer original_frame;
        try{original_frame=recipe.frame(i+1,n,native);bytes=recompose_arc_frame_layer(original_frame,native,mapping,slab.top_mm,0.);}
        catch(const std::exception& e){throw SlicingError("ARC reference candidate layer "+std::to_string(i+1)+": "+e.what());}
        const auto parsed=parse_arc_frame_layer(bytes,uint32_t(i+1));size_t visits=0;for(const auto& g:native)visits+=g.segments.size();
        if(!arc_frame_controls_equal(original_frame,parsed)||!arc_frame_geometry_equal(parsed,native,mapping)||parsed.xy_records!=2*visits)
            throw SlicingError("ARC reference recipe lexical geometry verification failed.");
        if(visits>max_visits-summary.visits||bytes.size()>max_payload-generated.size())throw SlicingError("ARC reference candidate exceeds payload budget.");
        generated+=bytes;summary.visits+=visits;summary.groups+=native.size();records.push_back(2*visits);
        layers.push_back({{"layer",i+1},{"nominal_top_mm",slab.top_mm},{"actual_sample_mm",slab.sample_mm},{"scan_visits",visits},{"groups",native.size()}});
    }
    const auto temp=boost::filesystem::path(zip.get_filename()).parent_path()/boost::filesystem::unique_path("arc-reference-candidate-%%%%-%%%%.txt");
    try{
        {boost::nowide::ofstream out(temp.string(),std::ios::binary);out.write(generated.data(),std::streamsize(generated.size()));if(!out)throw SlicingError("ARC reference verification write failed.");}
        const auto parsed=inspect_arc_sla_job(temp.string(),[&](uint64_t d,uint64_t t){tick(800+(t?size_t(d*100/t):0));return true;});
        if(!parsed.observed_terminal_at_end||parsed.partial_xy_records||parsed.declared_layers!=n||parsed.layer_xy_records!=2*summary.visits||
           parsed.file_size!=generated.size()||parsed.file_fingerprint!=arc_frame_hash(14695981039346656037ULL,generated)||
           read_arc_frame_window(temp.string(),parsed,0,parsed.layers.front().start_offset)!=expected_header)
            throw SlicingError("ARC reference candidate did not pass complete lexical readback.");
        for(size_t i=0;i<n;++i){
            tick(900+i*100/n);const auto f=inspect_arc_frame_layer(temp.string(),parsed,i);std::vector<ArcFrameDraftGroup> labels;
            for(const auto& g:f.groups)labels.push_back({g.label,{}});
            const auto expected=recipe.frame(i+1,n,labels);
            if(!arc_frame_controls_equal(f,expected)||records[i]!=f.xy_records)throw SlicingError("ARC reference candidate control cycle readback failed.");
        }
        boost::filesystem::remove(temp);summary.bytes=generated.size();
        const nlohmann::json meta={{"schema","entropy.arc.reference_recipe_candidate.v1"},{"notPrinterJob",true},{"device_protocol_verified",false},
            {"coordinate_calibration_verified",false},{"literal_recipe_source_verified",true},{"complete_lexical_readback_verified",true},
            {"source_layers",summary.source_layers},{"source_groups",recipe.verified_source_groups},{"source_exceptional_tails",recipe.exceptional_source_layers},
            {"target_layers",n},{"actual_geometry_height_mm",summary.actual_height_mm},{"nominal_grid_height_mm",summary.nominal_height_mm},
            {"first_nominal_mm",recipe.first_mm},{"regular_nominal_mm",recipe.step_mm},{"scan_visits",summary.visits},{"groups",summary.groups},{"bytes",summary.bytes},
            {"raw_mapping",{{"raw_per_mm",mapping.scale},{"offset_x",mapping.offset_x},{"offset_y",mapping.offset_y},{"max_x",mapping.width},{"max_y",mapping.height}}},
            {"geometric_options",{{"contour_passes",2},{"hatch_spacing_mm",vectors.spacing_mm},{"contour_gap_mm",vectors.contour_gap_mm},{"density_percent",vectors.density_percent}}},
            {"layers",layers}};
        const auto m=meta.dump(2);const std::string readme="ARC observed-reference recipe / ARC 原厂参考周期离线候选\nNOT APPROVED FOR MACHINE USE. DO NOT SEND TO A PRINTER.\n"
            "The selected original complete job was verified over every source layer against the observed literal cycle, raw Z and group recipe. "
            "New geometry is sliced on a separate nominal 0.10 first / 0.03 or 0.05 regular grid. A terminal sample within actual geometry is used if nominal height rounds up. "
            "The original literal reference frames and raw E/F assignments are reused in the observed recipe. This is not a manufacturer protocol guarantee or physical calibration.\n"
            "现有原厂文件全部层的字面周期、原始坐标层序与路径组参考已核对，新模型采用独立固定参考层序及真实原生截面。仅用于离线兼容性核对，未验证固件和设备标定，禁止直接上机。\n";
        zip.add_entry("arc-reference-recipe.gcode.txt",generated.data(),generated.size());zip.add_entry("arc-reference-recipe-manifest.json",m.data(),m.size());zip.add_entry("README.txt",readme.data(),readme.size());tick(1000);return summary;
    }catch(...){boost::system::error_code ec;boost::filesystem::remove(temp,ec);throw;}
}
}
