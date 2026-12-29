#pragma once
#include "libslic3r/ExPolygon.hpp"
#include <cstddef>
namespace Slic3r { namespace sla {
class SupportTreeBuilder;
class IndexedMesh;
struct SupportTreeConfig;

// This first native adapter is intentionally ground-only. No tree mutation
// occurs unless every existing valid contact head has a checked route to a
// pedestal wholly inside the provided physical bed polygon.
struct GroundBranchingResult {
    bool complete=false;
    size_t heads=0,branches=0,junctions=0,pillars=0,detours=0,anchors=0;
};
GroundBranchingResult build_ground_branching_supports(
    SupportTreeBuilder& builder,const IndexedMesh& model,
    const SupportTreeConfig& cfg,const ExPolygons& bed);
// Internal model-anchoring stage. The limit is the original geometric
// branch-weight metric, not a material or load rating.
GroundBranchingResult build_branching_supports(SupportTreeBuilder& builder,
    const IndexedMesh& model,const SupportTreeConfig& cfg,const ExPolygons& bed,
    double max_weight_on_model,bool sample_model_surface=true);
}}
