#pragma once
#include "libslic3r/Format/ArcSlaFrame.hpp"
#include "libslic3r/SLA/VariableOfflinePlan.hpp"
#include <boost/filesystem.hpp>
#include <boost/nowide/fstream.hpp>
namespace Slic3r::sla {
// Independent native island contour geometry: outside pass and subsequent
// inward offsets are separate groups. Original labels are a lexical mapping,
// not a claim of identical vendor wall segmentation.
inline std::vector<ArcFrameDraftGroup> variable_arc_frame_native_groups(const VariableSLAStack& stack,size_t i,const VariableLaserOptions& vectors)
{
    if(i>=stack.sections.size())throw SlicingError("Invalid ARC template native layer.");
    const auto all=variable_laser_layer(stack,i,vectors);
    std::vector<ArcFrameDraftGroup> single;size_t visits=0;
    auto group=[&](const char* label,auto begin,auto end){
        if(begin==end)return;
        ArcFrameDraftGroup g;g.label=label;
        for(auto it=begin;it!=end;++it){
            if(++visits>100000)throw SlicingError("ARC template native group budget exceeded.");
            g.segments.push_back({it->start.x(),it->start.y(),it->end.x(),it->end.y()});
        }
        if(single.size()>=4096)throw SlicingError("ARC template native group count exceeded.");
        single.push_back(std::move(g));
    };
    for(const auto& polygon:stack.sections[i].merged){
        const ExPolygons island{polygon};
        const auto plan=plan_sla_laser_section(island,vectors.spacing_mm,all.angle_degrees,vectors.concentric,
            vectors.contour_passes,vectors.contour_gap_mm,vectors.grid,vectors.density_percent,vectors.short_threshold_mm);
        size_t outer=0;
        if(vectors.contour_passes){
            const auto edge=plan_sla_laser_section(island,vectors.spacing_mm,all.angle_degrees,vectors.concentric,
                1,vectors.contour_gap_mm,vectors.grid,vectors.density_percent,vectors.short_threshold_mm);
            outer=edge.contours.size();
            if(outer>plan.contours.size()||!std::equal(edge.contours.begin(),edge.contours.end(),plan.contours.begin(),
                [](const auto& a,const auto& b){return (a.start-b.start).squaredNorm()==0.&&(a.end-b.end).squaredNorm()==0.;}))
                throw SlicingError("Native ARC original and inset contour decomposition differs.");
        }
        group("WALL-INNER",plan.contours.begin()+outer,plan.contours.end());
        group("WALL-OUTER",plan.contours.begin(),plan.contours.begin()+outer);
        group("FILL",plan.hatches.begin(),plan.hatches.end());
    }
    if(!all.geometry_passes||all.geometry_passes>100||visits>100000/all.geometry_passes||single.size()>4096/all.geometry_passes)
        throw SlicingError("ARC template repeated work exceeds budget.");
    std::vector<ArcFrameDraftGroup> result;
    for(size_t pass=0;pass<all.geometry_passes;++pass)result.insert(result.end(),single.begin(),single.end());
    return result;
}
struct VariableArcFrameSummary {size_t layers=0,visits=0,groups=0,bytes=0;};
inline VariableArcFrameSummary export_variable_arc_frame_candidate(Zipper& zip,const VariableSLAStack& stack,
    const VariableLaserOptions& vectors,const ArcDraftConfig& mapping,double z_offset,const std::string& original,
    const std::function<bool(size_t,size_t)>& progress={})
{
    const size_t n=stack.sections.size();if(!n||n>12000||stack.schedule.layers.size()!=n)throw SlicingError("Incomplete native ARC template geometry.");
    const size_t total=4*n+1;auto tick=[&](size_t k){if(progress&&!progress(k,total))throw SlicingError("ARC template candidate canceled.");};
    tick(0);validate_arc_draft_config(mapping);
    const auto source=inspect_arc_sla_job(original,[&](uint64_t d,uint64_t t){return !progress||progress(t?size_t(std::min(d,t)*n/t):0,total);});
    if(source.canceled)throw SlicingError("ARC template candidate canceled.");
    if(!source.observed_terminal_at_end||source.partial_xy_records||source.unlayered_xy_records||source.declared_layers!=n)
        throw SlicingError("ARC template must be a complete original job with the same actual physical layer count.");
    const auto header=read_arc_frame_window(original,source,0,source.layers.front().start_offset);
    std::string candidate=header;uint64_t original_hash=arc_frame_hash(14695981039346656037ULL,header);
    constexpr size_t max_payload=150ULL*1024*1024,max_visits=1000000;
    VariableArcFrameSummary summary;summary.layers=n;nlohmann::json layers=nlohmann::json::array();
    std::vector<size_t> expected_records;expected_records.reserve(n);
    for(size_t i=0;i<n;++i){
        tick(n+i);const auto frame=inspect_arc_frame_layer(original,source,i);
        original_hash=arc_frame_hash(original_hash,frame.reconstruct_original());
        const auto groups=variable_arc_frame_native_groups(stack,i,vectors);
        const auto& layer=stack.schedule.layers[i];
        size_t visits=0;for(const auto& group:groups)visits+=group.segments.size();
        if(visits>max_visits-summary.visits)throw SlicingError("ARC template candidate exceeds scan budget.");
        std::string generated;
        try{generated=recompose_arc_frame_layer(frame,groups,mapping,layer.top_mm,z_offset);}
        catch(const std::exception& e){throw SlicingError("ARC template layer "+std::to_string(i+1)+": "+e.what());}
        const auto rebuilt=parse_arc_frame_layer(generated,uint32_t(i+1));
        if(!arc_frame_controls_equal(frame,rebuilt)||!arc_frame_geometry_equal(rebuilt,groups,mapping)||rebuilt.xy_records!=2*visits)
            throw SlicingError("ARC template frame or geometry count changed during lexical recomposition.");
        if(generated.size()>max_payload-candidate.size())throw SlicingError("ARC template candidate exceeds byte budget.");
        candidate+=generated;summary.visits+=visits;summary.groups+=groups.size();expected_records.push_back(2*visits);
        layers.push_back({{"layer",i+1},{"top_mm",layer.top_mm},{"source_raw_z",*frame.raw_z},{"groups",groups.size()},{"scan_visits",visits}});
    }
    if(original_hash!=source.file_fingerprint)throw SlicingError("Original ARC source changed during frame reading.");
    const auto temp=boost::filesystem::path(zip.get_filename()).parent_path()/boost::filesystem::unique_path("arc-template-candidate-%%%%-%%%%.txt");
    try{
        {boost::nowide::ofstream f(temp.string(),std::ios::binary);f.write(candidate.data(),std::streamsize(candidate.size()));if(!f)throw SlicingError("Cannot write ARC candidate verification source.");}
        const auto parsed=inspect_arc_sla_job(temp.string(),[&](uint64_t d,uint64_t t){return !progress||progress(2*n+(t?size_t(std::min(d,t)*n/t):0),total);});
        if(parsed.canceled||!parsed.observed_terminal_at_end||parsed.partial_xy_records||parsed.declared_layers!=n||parsed.layer_xy_records!=2*summary.visits||parsed.file_size!=candidate.size()||parsed.file_fingerprint!=arc_frame_hash(14695981039346656037ULL,candidate)||
           read_arc_frame_window(temp.string(),parsed,0,parsed.layers.front().start_offset)!=header)
            throw SlicingError("ARC template candidate failed complete lexical readback.");
        for(size_t i=0;i<n;++i){
            tick(3*n+i);const auto a=inspect_arc_frame_layer(original,source,i);const auto b=inspect_arc_frame_layer(temp.string(),parsed,i);
            if(!arc_frame_controls_equal(a,b)||b.xy_records!=expected_records[i])throw SlicingError("ARC template candidate discarded an original literal control record.");
        }
        boost::filesystem::remove(temp);
        summary.bytes=candidate.size();
        const nlohmann::json manifest={{"schema","entropy.arc.original_frame_candidate.v1"},{"notPrinterJob",true},{"device_protocol_verified",false},
            {"coordinate_calibration_verified",false},{"source_literal_frame_preserved",true},{"lexical_readback_verified",true},
            {"source_file_bytes",source.file_size},{"candidate_bytes",candidate.size()},{"groups",summary.groups},{"scan_visits",summary.visits},
            {"raw_mapping",{{"raw_per_mm",mapping.scale},{"offset_x",mapping.offset_x},{"offset_y",mapping.offset_y},{"max_x",mapping.width},{"max_y",mapping.height},{"explicit_z_offset",z_offset}}},
            {"source_raw_ef_preserved",true},{"new_geometry","Native island contours, inset contours and fill; group count and label order must match original."},{"layers",layers}};
        const auto m=manifest.dump(2);
        const std::string readme="ARC template-framed offline candidate / ARC 原厂框架离线候选\nNOT APPROVED FOR MACHINE USE. DO NOT SEND TO A PRINTER.\n"
            "Original literal prelude, layer control frames, group separators, raw E/F reference assignments and ending were preserved from the selected original job. "
            "Only matched native raw XY geometry records were re-encoded. Source layer count, explicit nominal raw Z alignment and label order must match. "
            "No firmware protocol, optical calibration, resin or actual machine safety guarantee.\n"
            "本包含完整格式的离线候选文本，仅用于原厂软件或合格人员离线核验，不是已验收的打印文件。原厂控制框架及参考字段原样保留，仅在严格匹配的情况下替换二维几何。\n";
        zip.add_entry("arc-template-candidate.gcode.txt",candidate.data(),candidate.size());zip.add_entry("arc-template-manifest.json",m.data(),m.size());zip.add_entry("README.txt",readme.data(),readme.size());
        tick(total);return summary;
    }catch(...){boost::system::error_code ec;boost::filesystem::remove(temp,ec);throw;}
}
}
