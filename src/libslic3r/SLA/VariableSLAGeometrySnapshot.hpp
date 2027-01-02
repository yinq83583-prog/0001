#pragma once
// Immutable copied native geometry for the variable SLA analysis worker.
// No GUI, model-object or live SLAPrint pointers cross the worker boundary.
#include "libslic3r/SLA/VariableLayerPlan.hpp"
#include "libslic3r/TriangleMeshSlicer.hpp"
#include <functional>

namespace Slic3r::sla {
struct VariableSLAInstanceSnapshot { Point shift; double rotation=0.; };
struct VariableSLAObjectSnapshot {
    TriangleMesh shell,support,pad;
    indexed_triangle_set interior;
    std::vector<TriangleMesh> holes;
    std::vector<VariableSLAInstanceSnapshot> instances;
    double bed=0.;
    bool left_handed=false;
    MeshSlicingParamsEx model_params;
};
struct VariableSLAGeometrySnapshot {
    std::vector<VariableSLAObjectSnapshot> objects;
    std::vector<TriangleMesh> cross_supports;
};
enum class VariableSLAProgressPhase { Planning, Objects, CrossSupports, Merge, Finished };
struct VariableSLAAnalysisControl {
    // cancel() may be invoked by multiple slicing worker threads; caller
    // must provide a thread-safe callback which throws to cancel.
    std::function<void()> cancel;
    // progress() is called by the owning analysis thread, not parallel slicers.
    std::function<void(VariableSLAProgressPhase,size_t,size_t)> progress;
};
VariableSLAPlan variable_sla_plan_from_snapshot(const VariableSLAGeometrySnapshot&,const VariableSLAOptions&,
    const VariableSLAAnalysisControl& control={});
VariableSLAStack variable_sla_sections_from_snapshot(const VariableSLAGeometrySnapshot&,const VariableSLAOptions&,
    const VariableSLAAnalysisControl& control={});
VariableSLAStack arc_reference_sections_from_snapshot(const VariableSLAGeometrySnapshot&,double regular_mm,
    double& actual_height_mm,const VariableSLAAnalysisControl& control={});
}
