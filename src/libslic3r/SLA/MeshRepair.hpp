#ifndef slic3r_SLA_MeshRepair_hpp_
#define slic3r_SLA_MeshRepair_hpp_
#include "libslic3r/TriangleMesh.hpp"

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
}
#endif
