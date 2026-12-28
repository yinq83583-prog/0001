#ifndef slic3r_SLA_MeshRepair_hpp_
#define slic3r_SLA_MeshRepair_hpp_
#include "libslic3r/TriangleMesh.hpp"
#include <string>
#include <vector>

namespace Slic3r::sla {
struct MeshInspection {
    bool evaluated=false,limited=false;
    size_t faces=0,vertices=0,boundary=0,nonmanifold=0,winding=0,degenerate=0,duplicate=0;
};
struct MeshRepairResult {
    bool evaluated=false,changed=false,limited=false,fill_blocked=false;
    size_t removed_degenerate=0,removed_duplicate=0,filled_loops=0,skipped_loops=0;
    MeshInspection before,after;
    indexed_triangle_set mesh;
};
// Exact coordinate welding for topology only; no near-vertex snapping.
MeshInspection inspect_native_mesh(const indexed_triangle_set& mesh);
// Clean duplicates/zero-area triangles. Optionally add only isolated,
// simple planar opening caps, using real physical mm coordinates and
// retaining every original nondegenerate facet. Bounded, non-destructive.
MeshRepairResult repair_native_mesh(const indexed_triangle_set& mesh,const Transform3d& physical,bool fill_planar);
struct PlatePreflightSource {
    size_t object_id=0,instance_id=0;
    std::string name;
    const indexed_triangle_set* mesh=nullptr;
    Transform3d world=Transform3d::Identity();
    bool plate_contains=false;
};
struct PlatePreflightEntry {
    size_t object_id=0,instance_id=0;
    std::string name;
    bool checked=false,outside=false,lifted=false,plate_contains=false;
    Vec3d lo=Vec3d::Zero(),hi=Vec3d::Zero();
    MeshInspection topology;
};
struct PlatePreflightPair {size_t first=0,second=0;Vec3d positive_overlap=Vec3d::Zero();};
struct PlatePreflightReport {
    bool evaluated=false,limited=false;
    size_t checked=0,unknown=0,outside=0,lifted=0,topology_risks=0;
    std::vector<PlatePreflightEntry> entries;
    std::vector<PlatePreflightPair> possible_overlaps;
};
// Source-only pre-slice risk screen for caller's real current-plate
// membership. Positive box overlap is explicitly not solid collision.
PlatePreflightReport analyze_native_plate_preflight(const std::vector<PlatePreflightSource>& sources,const Vec3d& plate_lo,const Vec3d& plate_hi);
}
#endif
