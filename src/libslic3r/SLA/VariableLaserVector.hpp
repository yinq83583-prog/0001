#pragma once
// Neutral full-stack variable-Z vector geometry. Neither a calibrated
// exposure profile nor a device command stream.
#include "libslic3r/SLA/VariableLayerPlan.hpp"
#include "libslic3r/SLA/VariableLayerOverrides.hpp"
#include "libslic3r/SLA/VariableSegmentProfile.hpp"
#include "libslic3r/SLA/VariableNeutralTravel.hpp"
#include "libslic3r/SLAPrint.hpp"
#include "libslic3r/Zipper.hpp"
#include <functional>

namespace Slic3r::sla {
struct VariableLaserOptions {
    double spacing_mm=.5,angle_degrees=0.,contour_gap_mm=.4,density_percent=100.,short_threshold_mm=0.;
    size_t contour_passes=1,first_layer_passes=1;
    bool alternate=false,concentric=false,grid=false;
    std::vector<VariableLayerOverride> overrides;
    std::vector<VariableSegmentProfile> segment_profiles;
    std::optional<VariableTravelReference> travel_reference;
};
inline SLALaserVectorPlan variable_laser_layer(const VariableSLAStack& stack,size_t i,const VariableLaserOptions& o)
{
    if(stack.sections.size()!=stack.schedule.layers.size()||i>=stack.sections.size())
        throw SlicingError("Invalid variable SLA vector layer.");
    if((o.concentric&&(o.grid||o.alternate))||(o.grid&&o.alternate)||o.first_layer_passes<1||o.first_layer_passes>10)
        throw SlicingError("Invalid variable SLA geometric mode or first-layer repetition.");
    validate_variable_overrides(o.overrides,stack.sections.size());
    validate_variable_segment_profiles(o.segment_profiles);
    if(o.travel_reference)validate_variable_travel_reference(*o.travel_reference);
    const double angle=o.concentric?0.:sla_laser_vector_angle(o.angle_degrees,o.alternate,i);
    auto plan=plan_sla_laser_section(stack.sections[i].merged,o.spacing_mm,angle,o.concentric,o.contour_passes,
                                     o.contour_gap_mm,o.grid,o.density_percent,o.short_threshold_mm);
    plan.layer_index=i;plan.z_mm=stack.schedule.layers[i].sample_mm;
    plan.first_layer_passes_requested=o.first_layer_passes;
    plan.geometry_passes=i==0?o.first_layer_passes:1;
    if(const auto* r=variable_override_at(o.overrides,i);r&&r->passes)plan.geometry_passes=*r->passes;
    return plan;
}
inline SLALaserVectorStackSummary export_variable_laser_stack(const VariableSLAStack& stack,Zipper& zip,
    const VariableLaserOptions& o,const std::function<bool(size_t,size_t)>& progress={})
{
    if(stack.sections.empty()||stack.sections.size()!=stack.schedule.layers.size()||stack.sections.size()>12000)
        throw SlicingError("Incomplete or oversized variable SLA geometry.");
    const size_t count=stack.sections.size();SLALaserVectorStackSummary summary;
    std::ostringstream manifest;manifest.imbue(std::locale::classic());manifest<<std::fixed<<std::setprecision(6)
        <<"layer,bottom_mm,top_mm,sample_mm,height_mm,merged_area_mm2,spacing_mm,angle_degrees,"
          "contour_segments,fill_segments,contour_length_mm,fill_length_mm,requested_contour_passes,applied_contour_passes,"
          "contour_gap_mm,grid_primary_segments,grid_cross_segments,base_spacing_mm,density_percent,short_threshold_mm,"
          "short_segments,short_length_mm,geometry_passes,weighted_contour_length_mm,weighted_fill_length_mm,planning_only,file\n";
    constexpr size_t segment_limit=2000000;
    uint64_t output_bytes=0;
    for(size_t i=0;i<count;++i) {
        if(progress&&!progress(i,count))return summary;
        const auto plan=variable_laser_layer(stack,i,o);
        if(plan.contours.size()+plan.hatches.size()>segment_limit-summary.contour_segments-summary.hatch_segments)
            throw SlicingError("Variable SLA vector ZIP exceeds total segment budget.");
        const auto name=sla_laser_vector_entry_name(i),data=plan.csv();
        output_bytes+=data.size();if(output_bytes>500ULL*1024*1024)throw SlicingError("Variable SLA vector ZIP exceeds output budget.");
        zip.add_entry(name,data.data(),data.size());
        const auto& layer=stack.schedule.layers[i];
        manifest<<i+1<<','<<layer.bottom_mm<<','<<layer.top_mm<<','<<layer.sample_mm<<','<<layer.height_mm<<','<<plan.area_mm2<<','
            <<plan.spacing_mm<<','<<plan.angle_degrees<<','<<plan.contours.size()<<','<<plan.hatches.size()<<','
            <<plan.contour_length_mm<<','<<plan.hatch_length_mm<<','<<plan.requested_contour_passes<<','<<plan.applied_contour_passes<<','
            <<plan.contour_gap_mm<<','<<plan.grid_primary_segments<<','<<(plan.grid?plan.hatches.size()-plan.grid_primary_segments:0)<<','
            <<plan.base_spacing_mm<<','<<plan.density_percent<<','<<plan.short_fill_threshold_mm<<','<<plan.short_fill_segments<<','
            <<plan.short_fill_length_mm<<','<<plan.geometry_passes<<','<<plan.weighted_contour_length_mm()<<','<<plan.weighted_fill_length_mm()<<",1,"<<name<<'\n';
        ++summary.layers;summary.contour_segments+=plan.contours.size();summary.hatch_segments+=plan.hatches.size();
        summary.contour_length_mm+=plan.contour_length_mm;summary.hatch_length_mm+=plan.hatch_length_mm;
        summary.short_fill_segments+=plan.short_fill_segments;summary.short_fill_length_mm+=plan.short_fill_length_mm;
        summary.weighted_contour_length_mm+=plan.weighted_contour_length_mm();summary.weighted_fill_length_mm+=plan.weighted_fill_length_mm();
        summary.weighted_short_fill_length_mm+=plan.weighted_short_fill_length_mm();summary.peak_area_mm2=std::max(summary.peak_area_mm2,plan.area_mm2);
    }
    if(progress&&!progress(count,count))return summary;
    const auto table=manifest.str(),layers=stack.csv();
    zip.add_entry("manifest.csv",table.data(),table.size());zip.add_entry("layers.csv",layers.data(),layers.size());
    std::ostringstream readme;readme.imbue(std::locale::classic());
    readme<<"VARIABLE LAYER LASER SLA GEOMETRY ANALYSIS ONLY - NOT A PRINTER JOB\n"
          <<"Native physical variable-Z merged sections; XY scene millimeters, no machine coordinate transform.\n"
          <<"Mode: "<<(o.concentric?"concentric":o.grid?"cross-grid":"clipped hatch")<<"\n"
          <<"First-layer repetition weights geometric length only. No duplicate device moves, laser power, calibrated timing or commands.\n"
          <<"Layers: "<<summary.layers<<"\n";
    const auto note=readme.str();zip.add_entry("README.txt",note.data(),note.size());summary.complete=true;return summary;
}
}
