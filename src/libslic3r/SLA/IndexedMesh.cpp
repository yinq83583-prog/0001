#include "IndexedMesh.hpp"
#include "libslic3r/BoundingBox.hpp"
#include "libslic3r/ClipperUtils.hpp"
#include "libslic3r/Polygon.hpp"
#include "Concurrency.hpp"
#include "libslic3r/Point.hpp"
#include "libslic3r/libslic3r.h"

#include <igl/Hit.h>
#include <Eigen/Core>
#include <cstddef>
#include <cassert>
#include <cmath>
#include <algorithm>
#include <Eigen/Geometry>
#include <cstdlib>
#include <functional>
#include <libslic3r/AABBTreeIndirect.hpp>
#include <libslic3r/TriangleMesh.hpp>

#include <limits>
#include <numeric>
#include <array>
#include <map>
#include <set>
#include <cstdint>
#include <vector>
#include <sstream>
#include <locale>

#ifdef SLIC3R_HOLE_RAYCASTER
#include <libslic3r/SLA/Hollowing.hpp>
#endif

namespace Slic3r {

namespace sla {

class IndexedMesh::AABBImpl {
private:
    AABBTreeIndirect::Tree3f m_tree;
    double                   m_triangle_ray_epsilon;

public:
    void init(const indexed_triangle_set &its, bool calculate_epsilon)
    {
        m_triangle_ray_epsilon = 0.000001;
        if (calculate_epsilon) {
            // Calculate epsilon from average triangle edge length.
            double l = its_average_edge_length(its);
            if (l > 0)
                m_triangle_ray_epsilon = 0.000001 * l * l;
        }
        m_tree = AABBTreeIndirect::build_aabb_tree_over_indexed_triangle_set(
            its.vertices, its.indices);
    }

    void visit_intersecting_faces(const Vec3f& lo, const Vec3f& hi,
                                  const std::function<bool(size_t)>& visitor) const
    {
        const Eigen::AlignedBox<float,3> box(lo, hi);
        AABBTreeIndirect::traverse(m_tree, AABBTreeIndirect::intersecting(box),
            [&](const auto& node) { return visitor(node.idx); });
    }

    void intersect_ray(const indexed_triangle_set &its,
                       const Vec3d &               s,
                       const Vec3d &               dir,
                       igl::Hit<float> &                  hit)
    {
        AABBTreeIndirect::intersect_ray_first_hit(its.vertices, its.indices,
                                                  m_tree, s, dir, hit, m_triangle_ray_epsilon);
    }

    void intersect_ray(const indexed_triangle_set &its,
                       const Vec3d &               s,
                       const Vec3d &               dir,
                       std::vector<igl::Hit<float>> &     hits)
    {
        AABBTreeIndirect::intersect_ray_all_hits(its.vertices, its.indices,
                                                 m_tree, s, dir, hits, m_triangle_ray_epsilon);
    }

    double squared_distance(const indexed_triangle_set & its,
                            const Vec3d &                point,
                            int &                        i,
                            Eigen::Matrix<double, 1, 3> &closest)
    {
        size_t idx_unsigned { 0 };
        Vec3d  closest_vec3d { Vec3d::Zero() };
        const double dist {
            AABBTreeIndirect::squared_distance_to_indexed_triangle_set(
                its.vertices, its.indices, m_tree, point, idx_unsigned,
                closest_vec3d) };
        i       = int(idx_unsigned);
        closest = closest_vec3d;
        return dist;
    }
};

template<class M> void IndexedMesh::init(const M &mesh, bool calculate_epsilon)
{
    BoundingBoxf3 bb = bounding_box(mesh);
    m_ground_level += bb.min(Z);

    // Build the AABB accelaration tree
    m_aabb->init(*m_tm, calculate_epsilon);
}

IndexedMesh::IndexedMesh(const indexed_triangle_set& tmesh, bool calculate_epsilon)
    : m_aabb(new AABBImpl()), m_tm(&tmesh)
{
    init(tmesh, calculate_epsilon);
}

IndexedMesh::IndexedMesh(const TriangleMesh &mesh, bool calculate_epsilon)
    : m_aabb(new AABBImpl()), m_tm(&mesh.its)
{
    init(mesh, calculate_epsilon);
}

IndexedMesh::~IndexedMesh() {}

IndexedMesh::IndexedMesh(const IndexedMesh &other):
    m_tm(other.m_tm), m_ground_level(other.m_ground_level),
    m_aabb( new AABBImpl(*other.m_aabb) ) {}


IndexedMesh &IndexedMesh::operator=(const IndexedMesh &other)
{
    m_tm = other.m_tm;
    m_ground_level = other.m_ground_level;
    m_aabb.reset(new AABBImpl(*other.m_aabb)); return *this;
}

IndexedMesh &IndexedMesh::operator=(IndexedMesh &&other) = default;

IndexedMesh::IndexedMesh(IndexedMesh &&other) = default;



const std::vector<Vec3f>& IndexedMesh::vertices() const
{
    return m_tm->vertices;
}



const std::vector<Vec3i32>& IndexedMesh::indices()  const
{
    return m_tm->indices;
}



const Vec3f& IndexedMesh::vertices(size_t idx) const
{
    return m_tm->vertices[idx];
}



const Vec3i32& IndexedMesh::indices(size_t idx) const
{
    return m_tm->indices[idx];
}


Vec3d IndexedMesh::normal_by_face_id(int face_id) const {

    return its_unnormalized_normal(*m_tm, face_id).cast<double>().normalized();
}


IndexedMesh::hit_result
IndexedMesh::query_ray_hit(const Vec3d &s, const Vec3d &dir) const
{
    assert(is_approx(dir.norm(), 1.));
    igl::Hit<float> hit{-1, -1, 0.f, 0.f, 0.f};
    hit.t = std::numeric_limits<float>::infinity();

#ifdef SLIC3R_HOLE_RAYCASTER
    if (! m_holes.empty()) {

        // If there are holes, the hit_results will be made by
        // query_ray_hits (object) and filter_hits (holes):
        return filter_hits(query_ray_hits(s, dir));
    }
#endif

    m_aabb->intersect_ray(*m_tm, s, dir, hit);
    hit_result ret(*this);
    ret.m_t = double(hit.t);
    ret.m_dir = dir;
    ret.m_source = s;
    if(!std::isinf(hit.t) && !std::isnan(hit.t)) {
        ret.m_normal = this->normal_by_face_id(hit.id);
        ret.m_face_id = hit.id;
    }

    return ret;
}

std::vector<IndexedMesh::hit_result>
IndexedMesh::query_ray_hits(const Vec3d &s, const Vec3d &dir) const
{
    std::vector<IndexedMesh::hit_result> outs;
    std::vector<igl::Hit<float>> hits;
    m_aabb->intersect_ray(*m_tm, s, dir, hits);

    // The sort is necessary, the hits are not always sorted.
    std::sort(hits.begin(), hits.end(),
              [](const igl::Hit<float>& a, const igl::Hit<float>& b) { return a.t < b.t; });

    // Remove duplicates. They sometimes appear, for example when the ray is cast
    // along an axis of a cube due to floating-point approximations in igl (?)
    // BBS: STUDIO-2591 A mesh with overlapping faces cannot be painted
    //hits.erase(std::unique(hits.begin(), hits.end(),
    //                       [](const igl::Hit<float>& a, const igl::Hit<float>& b)
    //                       { return a.t == b.t; }),
    //           hits.end());

    //  Convert the igl::Hit<float> into hit_result
    outs.reserve(hits.size());
    for (const igl::Hit<float>& hit : hits) {
        outs.emplace_back(IndexedMesh::hit_result(*this));
        outs.back().m_t = double(hit.t);
        outs.back().m_dir = dir;
        outs.back().m_source = s;
        if(!std::isinf(hit.t) && !std::isnan(hit.t)) {
            outs.back().m_normal = this->normal_by_face_id(hit.id);
            outs.back().m_face_id = hit.id;
        }
    }

    return outs;
}


#ifdef SLIC3R_HOLE_RAYCASTER
IndexedMesh::hit_result IndexedMesh::filter_hits(
    const std::vector<IndexedMesh::hit_result>& object_hits) const
{
    assert(! m_holes.empty());
    hit_result out(*this);

    if (object_hits.empty())
        return out;

    const Vec3d& s = object_hits.front().source();
    const Vec3d& dir = object_hits.front().direction();

    // A helper struct to save an intersetion with a hole
    struct HoleHit {
        HoleHit(float t_p, const Vec3d& normal_p, bool entry_p) :
            t(t_p), normal(normal_p), entry(entry_p) {}
        float t;
        Vec3d normal;
        bool entry;
    };
    std::vector<HoleHit> hole_isects;
    hole_isects.reserve(m_holes.size());

    auto sf = s.cast<float>();
    auto dirf = dir.cast<float>();

    // Collect hits on all holes, preserve information about entry/exit
    for (const sla::DrainHole& hole : m_holes) {
        std::array<std::pair<float, Vec3d>, 2> isects;
        if (hole.get_intersections(sf, dirf, isects)) {
            // Ignore hole hits behind the source
            if (isects[0].first > 0.f) hole_isects.emplace_back(isects[0].first, isects[0].second, true);
            if (isects[1].first > 0.f) hole_isects.emplace_back(isects[1].first, isects[1].second, false);
        }
    }

    // Holes can intersect each other, sort the hits by t
    std::sort(hole_isects.begin(), hole_isects.end(),
              [](const HoleHit& a, const HoleHit& b) { return a.t < b.t; });

    // Now inspect the intersections with object and holes, in the order of
    // increasing distance. Keep track how deep are we nested in mesh/holes and
    // pick the correct intersection.
    // This needs to be done twice - first to find out how deep in the structure
    // the source is, then to pick the correct intersection.
    int hole_nested = 0;
    int object_nested = 0;
    for (int dry_run=1; dry_run>=0; --dry_run) {
        hole_nested = -hole_nested;
        object_nested = -object_nested;

        bool is_hole = false;
        bool is_entry = false;
        const HoleHit* next_hole_hit = hole_isects.empty() ? nullptr : &hole_isects.front();
        const hit_result* next_mesh_hit = &object_hits.front();

        while (next_hole_hit || next_mesh_hit) {
            if (next_hole_hit && next_mesh_hit) // still have hole and obj hits
                is_hole = (next_hole_hit->t < next_mesh_hit->m_t);
            else
                is_hole = next_hole_hit; // one or the other ran out

            // Is this entry or exit hit?
            is_entry = is_hole ? next_hole_hit->entry : ! next_mesh_hit->is_inside();

            if (! dry_run) {
                if (! is_hole && hole_nested == 0) {
                    // This is a valid object hit
                    return *next_mesh_hit;
                }
                if (is_hole && ! is_entry && object_nested != 0) {
                    // This holehit is the one we seek
                    out.m_t = next_hole_hit->t;
                    out.m_normal = next_hole_hit->normal;
                    out.m_source = s;
                    out.m_dir = dir;
                    return out;
                }
            }

            // Increase/decrease the counter
            (is_hole ? hole_nested : object_nested) += (is_entry ? 1 : -1);

            // Advance the respective pointer
            if (is_hole && next_hole_hit++ == &hole_isects.back())
                next_hole_hit = nullptr;
            if (! is_hole && next_mesh_hit++ == &object_hits.back())
                next_mesh_hit = nullptr;
        }
    }

    // if we got here, the ray ended up in infinity
    return out;
}
#endif


double IndexedMesh::squared_distance(const Vec3d &p, int& i, Vec3d& c) const {
    double sqdst = 0;
    Eigen::Matrix<double, 1, 3> pp = p;
    Eigen::Matrix<double, 1, 3> cc;
    sqdst = m_aabb->squared_distance(*m_tm, pp, i, cc);
    c = cc;
    return sqdst;
}



void IndexedMesh::visit_intersecting_faces(const Vec3f& lo, const Vec3f& hi,
    const std::function<bool(size_t)>& visitor) const
{
    if (m_aabb && lo.allFinite() && hi.allFinite() && (lo.array() <= hi.array()).all())
        m_aabb->visit_intersecting_faces(lo, hi, visitor);
}

namespace {
using CollisionTriangle = std::array<Vec3d,3>;

bool collision_triangle(const std::vector<Vec3f>& vertices, const Vec3i32& face, CollisionTriangle& t)
{
    for (int i=0; i<3; ++i) {
        if (face[i] < 0 || size_t(face[i]) >= vertices.size()) return false;
        t[i] = vertices[size_t(face[i])].cast<double>();
        if (!t[i].allFinite()) return false;
    }
    return (t[1]-t[0]).cross(t[2]-t[0]).squaredNorm() > 1e-24;
}

// Separating-axis test of two closed triangles. Their face normals and all
// edge cross-products suffice in noncoplanar cases; in-plane edge normals
// also cover coplanar disjoint triangles whose AABBs overlap.
bool collision_triangles_intersect(const CollisionTriangle& a, const CollisionTriangle& b)
{
    constexpr double eps = 1e-6;
    const std::array<Vec3d,3> ea{a[1]-a[0], a[2]-a[1], a[0]-a[2]};
    const std::array<Vec3d,3> eb{b[1]-b[0], b[2]-b[1], b[0]-b[2]};
    const Vec3d na = ea[0].cross(ea[1]), nb = eb[0].cross(eb[1]);
    auto separated = [&](const Vec3d& axis) {
        const double length = axis.norm();
        if (!(length > 1e-12) || !std::isfinite(length)) return false;
        const Vec3d n = axis / length;
        // Relative origin limits precision loss at large world coordinates.
        double amin = 0., amax = 0.;
        double bmin = (b[0]-a[0]).dot(n), bmax = bmin;
        for (int k=1; k<3; ++k) {
            const double p = (a[k]-a[0]).dot(n), q = (b[k]-a[0]).dot(n);
            amin = std::min(amin,p); amax = std::max(amax,p);
            bmin = std::min(bmin,q); bmax = std::max(bmax,q);
        }
        return amax < bmin - eps || bmax < amin - eps;
    };
    if (separated(na) || separated(nb)) return false;
    for (const Vec3d& e : ea) {
        if (separated(e.cross(na))) return false;
        for (const Vec3d& f : eb)
            if (separated(e.cross(f))) return false;
    }
    for (const Vec3d& f : eb)
        if (separated(f.cross(nb))) return false;
    return true;
}
} // namespace

SupportMeshIntersectionReport assess_support_mesh_intersections(
    const IndexedMesh& model, const SupportPoints& contacts,
    const indexed_triangle_set& support, double allowed_penetration_mm, size_t pair_limit)
{
    SupportMeshIntersectionReport r;
    r.support_faces = support.indices.size();
    if (model.indices().empty() || model.vertices().empty() || support.indices.empty()) return r;
    r.evaluated = true;
    if (!std::isfinite(allowed_penetration_mm) || allowed_penetration_mm < 0.)
        allowed_penetration_mm = 0.;
    // Local intended-contact neighborhoods. A convex spherical envelope
    // can contain an entire support triangle iff it contains every vertex.
    struct Tip { Vec3d pos; double radius; };
    std::vector<Tip> tips;
    double cell_size = 0.1;
    for (const auto& p : contacts) {
        if (!p.pos.allFinite() || p.pos.cwiseAbs().maxCoeff() > 1e7f ||
            !std::isfinite(p.head_front_radius) || p.head_front_radius <= 0.f ||
            p.head_front_radius > 100.f) continue;
        const double envelope = allowed_penetration_mm + 2.*double(p.head_front_radius) + 0.2;
        if (!std::isfinite(envelope) || envelope > 1e6) continue;
        tips.push_back({p.pos.cast<double>(), envelope});
        cell_size = std::max(cell_size,envelope);
    }
    using Cell = std::array<int64_t,3>;
    auto cell_of = [&](const Vec3d& pos) {
        Cell c{};
        for (int d=0; d<3; ++d) c[d] = int64_t(std::floor(pos[d]/cell_size));
        return c;
    };
    std::map<Cell,std::vector<size_t>> grid;
    for (size_t i=0; i<tips.size(); ++i) grid[cell_of(tips[i].pos)].push_back(i);
    auto near_tip = [&](const CollisionTriangle& t) {
        // If all vertices fit the same envelope, its center must be in a
        // neighboring cell of the first vertex. Do not suppress merely
        // because one tip vertex, or a broad-phase box, is near a contact.
        const Cell c = cell_of(t[0]);
        for (int dx=-1; dx<=1; ++dx) for (int dy=-1; dy<=1; ++dy) for (int dz=-1; dz<=1; ++dz) {
            const auto it = grid.find({c[0]+dx,c[1]+dy,c[2]+dz});
            if (it == grid.end()) continue;
            for (size_t i : it->second) {
                const auto& tip = tips[i];
                const double rr = tip.radius*tip.radius;
                if (std::all_of(t.begin(),t.end(),[&](const Vec3d& p){ return (p-tip.pos).squaredNorm() <= rr; }))
                    return true;
            }
        }
        return false;
    };
    // Every valid support triangle is queried against the existing model
    // BVH. The budget limits actual candidate work, not vertex subsampling.
    for (const auto& face : support.indices) {
        CollisionTriangle t;
        if (!collision_triangle(support.vertices,face,t) ||
            t[0].cwiseAbs().maxCoeff() > 1e7 || t[1].cwiseAbs().maxCoeff() > 1e7 ||
            t[2].cwiseAbs().maxCoeff() > 1e7) { ++r.invalid_faces; continue; }
        Vec3f lo = t[0].cast<float>(), hi = lo;
        for (int k=1; k<3; ++k) {
            const Vec3f p = t[k].cast<float>();
            lo = lo.cwiseMin(p); hi = hi.cwiseMax(p);
        }
        lo.array() -= 1e-6f; hi.array() += 1e-6f;
        bool classified = false, inside_tip = false, outside_tip_face = false;
        model.visit_intersecting_faces(lo,hi,[&](size_t i) {
            if (r.candidate_pairs >= pair_limit) { r.limited = true; return false; }
            ++r.candidate_pairs;
            if (i >= model.indices().size()) { ++r.invalid_faces; return true; }
            CollisionTriangle m;
            if (!collision_triangle(model.vertices(),model.indices(i),m)) {
                ++r.invalid_faces; return true;
            }
            if (!collision_triangles_intersect(t,m)) return true;
            ++r.intersection_pairs;
            if (!classified) { inside_tip = near_tip(t); classified = true; }
            if (inside_tip) ++r.near_tip_pairs;
            else { ++r.outside_tip_pairs; outside_tip_face=true; }
            return true;
        });
        if(outside_tip_face) {
            ++r.outside_tip_faces;
            if(r.outside_tip_face_markers.size()<1000)
                r.outside_tip_face_markers.push_back((t[0]+t[1]+t[2])/3.);
        }
        if (r.limited) break;
        ++r.reviewed_faces;
    }
    return r;
}


SupportContainmentReport assess_support_containment(const IndexedMesh& model,
    const SupportPoints& contacts, const indexed_triangle_set& support,
    double allowed_penetration_mm, size_t query_limit)
{
    SupportContainmentReport result;
    result.support_in_model.vertices = support.vertices.size();
    result.model_in_support.vertices = model.vertices().size();
    if (model.indices().empty() || model.vertices().empty() ||
        support.indices.empty() || support.vertices.empty()) return result;
    if (!std::isfinite(allowed_penetration_mm) || allowed_penetration_mm < 0.)
        allowed_penetration_mm = 0.;

    // A point has an intended-contact envelope only when it is locally
    // near a valid tip and no deeper than its configured penetration plus
    // tip radius. A large tip somewhere else cannot hide a collision here.
    struct Tip { Vec3d pos; double radius, depth; };
    using Cell = std::array<int64_t,3>;
    std::vector<Tip> tips;
    double pitch = 0.1;
    for (const auto& p : contacts) {
        if (!p.pos.allFinite() || p.pos.cwiseAbs().maxCoeff() > 1e7f ||
            !std::isfinite(p.head_front_radius) || p.head_front_radius <= 0.f ||
            p.head_front_radius > 100.f) continue;
        const double r = allowed_penetration_mm + 2.*double(p.head_front_radius) + .2;
        if (!std::isfinite(r) || r > 1e6) continue;
        tips.push_back({p.pos.cast<double>(),r,allowed_penetration_mm+double(p.head_front_radius)+.2});
        pitch = std::max(pitch,r);
    }
    auto cell_of = [&](const Vec3d& p) {
        Cell c{};
        for (int d=0; d<3; ++d) c[d] = int64_t(std::floor(p[d]/pitch));
        return c;
    };
    std::map<Cell,std::vector<size_t>> grid;
    for (size_t i=0; i<tips.size(); ++i) grid[cell_of(tips[i].pos)].push_back(i);
    auto near_tip = [&](const Vec3d& p,double depth) {
        const Cell c = cell_of(p);
        for (int dx=-1; dx<=1; ++dx) for (int dy=-1; dy<=1; ++dy) for (int dz=-1; dz<=1; ++dz) {
            const auto it = grid.find({c[0]+dx,c[1]+dy,c[2]+dz});
            if (it == grid.end()) continue;
            for (size_t i : it->second) {
                const auto& tip = tips[i];
                if (depth <= tip.depth && (p-tip.pos).squaredNorm() <= tip.radius*tip.radius)
                    return true;
            }
        }
        return false;
    };

    const Vec3d a = Vec3d(1.,0.371,0.593).normalized();
    const Vec3d b = Vec3d(-0.283,1.,0.419).normalized();
    constexpr double surface_epsilon_mm = 1e-4;
    auto scan = [&](const std::vector<Vec3f>& source, const IndexedMesh& target,
                    SupportContainmentDirection& out) {
        Eigen::AlignedBox<double,3> bounds;
        bounds.setEmpty();
        for (const auto& v : target.vertices())
            if (v.allFinite()) bounds.extend(v.cast<double>());
        if (bounds.isEmpty()) return;
        out.evaluated = true;
        // Exhaustively walk the vertex list. A bounding-box rejection is
        // exact for containment, and avoids expensive queries outside it.
        // Only actual KD/BVH/geometric queries consume the budget.
        for (const auto& v : source) {
            const Vec3d p = v.cast<double>();
            if (!p.allFinite() || p.cwiseAbs().maxCoeff() > 1e7) {
                ++out.invalid; ++out.reviewed; continue;
            }
            if (!bounds.contains(p)) { ++out.reviewed; continue; }
            if (out.geometric_queries >= query_limit) { out.limited = true; break; }
            ++out.geometric_queries; ++out.reviewed;
            const double sq = target.squared_distance(p);
            if (!std::isfinite(sq) || sq < 0.) { ++out.invalid; continue; }
            if (sq <= surface_epsilon_mm*surface_epsilon_mm) continue;
            const auto ha = target.query_ray_hit(p,a), hb = target.query_ray_hit(p,b);
            const bool ia = ha.is_inside(), ib = hb.is_inside();
            if (ia != ib) { ++out.ambiguous; continue; }
            if (!(ia && ib)) continue;
            const double depth = std::sqrt(sq);
            if (near_tip(p,depth)) ++out.near_tip;
            else {
                ++out.outside_tip;
                out.max_suspect_depth_mm = std::max(out.max_suspect_depth_mm,depth);
                if(out.outside_tip_vertex_markers.size()<1000)
                    out.outside_tip_vertex_markers.push_back(p);
            }
        }
    };

    scan(support.vertices, model, result.support_in_model);
    // Build the reverse index only for a finite, valid support mesh. Retain
    // a bounded allocation limit and explicitly mark unavailable, never
    // presenting an omitted reverse check as a completed clean result.
    constexpr size_t reverse_face_limit = 1000000;
    if (support.indices.size() > reverse_face_limit || support.vertices.size() > reverse_face_limit ||
        std::any_of(support.vertices.begin(),support.vertices.end(),
            [](const Vec3f& v){ return !v.allFinite() || v.cwiseAbs().maxCoeff() > 1e7f; }) ||
        std::any_of(support.indices.begin(),support.indices.end(),[&](const Vec3i32& f){
            return (f.array() < 0).any() || size_t(f.maxCoeff()) >= support.vertices.size();
        })) {
        result.reverse_unavailable = true;
        result.model_in_support.limited = true;
        return result;
    }
    const IndexedMesh support_index(support);
    scan(model.vertices(),support_index,result.model_in_support);
    return result;
}

namespace {

// Squared distance between two finite segments. Endpoint projections cover
// parallel, collinear and endpoint cases; the interior stationary point
// covers nonparallel crossings. Degenerate segments are handled as points.
double member_segment_distance_sq(const Vec3d& a, const Vec3d& b,
    const Vec3d& c, const Vec3d& d)
{
    auto point_segment = [](const Vec3d& p, const Vec3d& x, const Vec3d& y) {
        const Vec3d v = y-x;
        const double vv = v.squaredNorm();
        const double t = vv > 0. ? std::clamp((p-x).dot(v)/vv,0.,1.) : 0.;
        return (p-x-t*v).squaredNorm();
    };
    double best = std::min({point_segment(a,c,d),point_segment(b,c,d),
                            point_segment(c,a,b),point_segment(d,a,b)});
    const Vec3d u=b-a, v=d-c, w=a-c;
    const double uu=u.squaredNorm(), vv=v.squaredNorm(), uv=u.dot(v);
    const double uw=u.dot(w), vw=v.dot(w);
    const double det=u.cross(v).squaredNorm();
    if (det > 1e-14*uu*vv && uu > 0. && vv > 0.) {
        const double s=(uv*vw-vv*uw)/det, t=(uu*vw-uv*uw)/det;
        if (s >= 0. && s <= 1. && t >= 0. && t <= 1.)
            best=std::min(best,(w+s*u-t*v).squaredNorm());
    }
    return best;
}

} // namespace

std::optional<CrossbraceAxisKey> crossbrace_axis_key(const Vec3d& a,const Vec3d& b)
{
    if(!a.allFinite() || !b.allFinite() || a.cwiseAbs().maxCoeff()>1.e6 || b.cwiseAbs().maxCoeff()>1.e6)return {};
    std::array<int,3> x{},y{};
    for(int k=0;k<3;++k) {x[k]=int(std::llround(a[k]*1000.));y[k]=int(std::llround(b[k]*1000.));}
    if(x==y)return {};
    if(y<x)std::swap(x,y);
    return CrossbraceAxisKey{x[0],x[1],x[2],y[0],y[1],y[2]};
}

static bool valid_width_axis(const CrossbraceAxisKey& key)
{
    const std::array<int,3> a{key[0],key[1],key[2]},b{key[3],key[4],key[5]};
    return a<b&&std::none_of(key.begin(),key.end(),[](int v){return v < -1000000000 || v > 1000000000;});
}
static bool valid_base_size(const CrossbraceAxisKey& key,int diameter,int height)
{
    return valid_width_axis(key)&&key[0]==key[3]&&key[1]==key[4]&&key[2]<key[5]&&
        diameter>=50&&diameter<=150&&height>=50&&height<=150;
}

static bool valid_head_width_request(const HeadWidthRequest& r)
{
    auto diameter_valid=[](double d){return std::isfinite(d)&&(d==0.||(d>=.1&&d<=10.));};
    return r.contact.allFinite()&&r.contact.cwiseAbs().maxCoeff()<=100000.&&std::isfinite(r.width)&&r.tip_shape>=0&&r.tip_shape<=4&&
        diameter_valid(r.connector_lower)&&diameter_valid(r.connector_upper)&&
        ((r.width>=0.&&r.width<=5.)||(r.width==-1.&&(r.tip_shape>0||r.connector_lower>0.||r.connector_upper>0.)));
}

bool parse_head_width_requests(const std::string& data,std::vector<HeadWidthRequest>& out)
{
    if(data.empty()){out.clear();return true;}if(data.size()>8192)return false;
    std::istringstream input(data);input.imbue(std::locale::classic());std::string version;size_t count=0;
    if(!(input>>version>>count)||(version!="v1"&&version!="v2"&&version!="v3"&&version!="v4")||count>32)return false;
    std::vector<HeadWidthRequest> parsed;parsed.reserve(count);
    for(size_t i=0;i<count;++i){
        HeadWidthRequest r;if(!(input>>r.contact.x()>>r.contact.y()>>r.contact.z()>>r.width)||(version!="v1"&&!(input>>r.tip_shape))||(version=="v2"&&r.tip_shape>1)||(version=="v4"&&!(input>>r.connector_lower>>r.connector_upper))||!valid_head_width_request(r)||
            std::any_of(parsed.begin(),parsed.end(),[&](const auto& p){return (p.contact-r.contact).norm()<.005;}))return false;
        parsed.push_back(r);
    }
    std::string extra;if(input>>extra)return false;out=std::move(parsed);return true;
}
std::string serialize_head_width_requests(const std::vector<HeadWidthRequest>& requests)
{
    if(requests.empty()||requests.size()>32)return {};
    std::ostringstream out;out.imbue(std::locale::classic());out.precision(std::numeric_limits<double>::max_digits10);
    const bool v2=std::any_of(requests.begin(),requests.end(),[](const auto& r){return r.tip_shape!=0;});
    const bool v3=std::any_of(requests.begin(),requests.end(),[](const auto& r){return r.tip_shape>1;});
    const bool v4=std::any_of(requests.begin(),requests.end(),[](const auto& r){return r.connector_lower>0.||r.connector_upper>0.;});
    out<<(v4?"v4 ":v3?"v3 ":v2?"v2 ":"v1 ")<<requests.size();
    for(const auto& r:requests){if(!valid_head_width_request(r))return {};out<<" "<<r.contact.x()<<" "<<r.contact.y()<<" "<<r.contact.z()<<" "<<r.width;if(v2||v4)out<<" "<<r.tip_shape;if(v4)out<<" "<<r.connector_lower<<" "<<r.connector_upper;}
    std::vector<HeadWidthRequest> verified;return parse_head_width_requests(out.str(),verified)?out.str():std::string{};
}

bool edit_head_shape_request(std::vector<HeadWidthRequest>& requests,const Vec3d& contact,int shape)
{
    if(!contact.allFinite()||contact.cwiseAbs().maxCoeff()>100000.||shape<0||shape>4)return false;
    auto found=requests.end();size_t count=0;
    for(auto i=requests.begin();i!=requests.end();++i)if((i->contact-contact).norm()<.005){found=i;++count;}
    if(count>1)return false;
    if(found==requests.end()){
        if(!shape)return true;
        if(requests.size()>=32)return false;requests.push_back({contact,-1.,shape});
    }else{
        found->contact=contact;found->tip_shape=shape;
        if(!shape&&found->width<0.&&!found->connector_lower&&!found->connector_upper)requests.erase(found);
    }
    return true;
}

bool edit_head_connector_request(std::vector<HeadWidthRequest>& requests,const Vec3d& contact,double lower,double upper)
{
    auto valid=[](double d){return std::isfinite(d)&&(d==0.||(d>=.1&&d<=10.));};
    if(!contact.allFinite()||contact.cwiseAbs().maxCoeff()>100000.||!valid(lower)||!valid(upper))return false;
    auto found=requests.end();size_t count=0;
    for(auto i=requests.begin();i!=requests.end();++i)if((i->contact-contact).norm()<.005){found=i;++count;}
    if(count>1)return false;
    if(found==requests.end()){
        if(!lower&&!upper)return true;
        if(requests.size()>=32)return false;
        HeadWidthRequest value;value.contact=contact;value.width=-1.;value.connector_lower=lower;value.connector_upper=upper;requests.push_back(value);
    }else{
        found->contact=contact;found->connector_lower=lower;found->connector_upper=upper;
        if(!lower&&!upper&&!found->tip_shape&&found->width<0.)requests.erase(found);
    }
    return true;
}

bool edit_head_width_request(std::vector<HeadWidthRequest>& requests,const Vec3d& contact,std::optional<double> width)
{
    if(!contact.allFinite()||contact.cwiseAbs().maxCoeff()>100000.||(width&&(!std::isfinite(*width)||*width<0.||*width>5.)))return false;
    auto found=requests.end();size_t count=0;
    for(auto i=requests.begin();i!=requests.end();++i)if((i->contact-contact).norm()<.005){found=i;++count;}
    if(count>1)return false;
    if(!width){if(found!=requests.end()){if(found->tip_shape||found->connector_lower||found->connector_upper)found->width=-1.;else requests.erase(found);}return true;}
    if(found!=requests.end()){found->contact=contact;found->width=*width;return true;}
    if(requests.size()>=32)return false;requests.push_back({contact,*width});return true;
}

bool parse_crossbrace_width_overrides(const std::string& value,std::vector<CrossbraceWidthOverride>& out)
{
    if(value.empty()) {out.clear();return true;}
    if(value.size()>8192)return false;
    std::istringstream in(value);in.imbue(std::locale::classic());
    std::string version;int count=0;
    if(!(in>>version>>count) || (version!="v1"&&version!="v2"&&version!="v3"&&version!="v4"&&version!="v5"&&version!="v6"&&version!="v7") || count<0 || count>64)return false;
    std::vector<CrossbraceWidthOverride> parsed;
    parsed.reserve(size_t(count));
    for(int i=0;i<count;++i) {
        CrossbraceWidthOverride row;
        for(int& v:row.axis)if(!(in>>v) || v < -1000000000 || v > 1000000000)return false;
        if(!(in>>row.percent))return false;
        if(version!="v1"&&!(in>>row.base_diameter_percent>>row.base_height_percent))return false;
        if((version=="v3"||version=="v4"||version=="v5"||version=="v6"||version=="v7")&&!(in>>row.base_shape))return false;
        if((version=="v4"||version=="v5"||version=="v6"||version=="v7")&&!(in>>row.pillar_shape))return false;
        if((version=="v5"||version=="v6"||version=="v7")&&!(in>>row.pillar_bottom_percent))return false;
        if((version=="v6"||version=="v7")&&!(in>>row.boss_height_cmm>>row.boss_diameter_cmm))return false;
        if(version=="v7"&&!(in>>row.pillar_style))return false;
        if(row.pillar_style<0||row.pillar_style>3||(row.pillar_style&&(row.percent||row.pillar_bottom_percent||
            row.axis[0]!=row.axis[3]||row.axis[1]!=row.axis[4]||row.axis[2]>=row.axis[5])))return false;
        if(row.boss_height_cmm<0||row.boss_height_cmm>1000||row.boss_diameter_cmm<0||row.boss_diameter_cmm>3000||(!row.boss_height_cmm&&row.boss_diameter_cmm)||
            (row.boss_height_cmm&&(row.boss_height_cmm<10||(row.boss_diameter_cmm&&row.boss_diameter_cmm<10)||row.axis[0]!=row.axis[3]||row.axis[1]!=row.axis[4]||row.axis[2]>=row.axis[5])))return false;
        const bool has_base=row.base_diameter_percent!=0||row.base_height_percent!=0;
        if((row.pillar_bottom_percent!=0&&(row.pillar_bottom_percent<50||row.pillar_bottom_percent>150||row.axis[0]!=row.axis[3]||row.axis[1]!=row.axis[4]||row.axis[2]>=row.axis[5]))||row.pillar_shape<0||row.pillar_shape>1||(row.pillar_shape&&(row.axis[0]!=row.axis[3]||row.axis[1]!=row.axis[4]||row.axis[2]>=row.axis[5]))||row.base_shape<0||row.base_shape>1||(row.base_shape&&!has_base)||!valid_width_axis(row.axis)|| (has_base&&!valid_base_size(row.axis,row.base_diameter_percent,row.base_height_percent)) ||
           (row.percent==0?!has_base&&!row.pillar_shape&&!row.pillar_bottom_percent&&!row.boss_height_cmm&&!row.pillar_style:(row.percent<50||row.percent>150||
               (row.percent<100&&(version=="v1"||row.axis[0]!=row.axis[3]||row.axis[1]!=row.axis[4]||row.axis[2]>=row.axis[5]))))||
           std::any_of(parsed.begin(),parsed.end(),[&](const auto& item){return item.axis==row.axis;}))return false;
        parsed.push_back(row);
    }
    std::string extra;
    if(in>>extra)return false;
    out=std::move(parsed);
    return true;
}

std::string serialize_crossbrace_width_overrides(const std::vector<CrossbraceWidthOverride>& entries)
{
    if(entries.empty()||entries.size()>64)return {};
    const bool v7=std::any_of(entries.begin(),entries.end(),[](const auto& row){return row.pillar_style!=0;});
    const bool v6=std::any_of(entries.begin(),entries.end(),[](const auto& row){return row.boss_height_cmm!=0||row.boss_diameter_cmm!=0;});
    const bool v5=std::any_of(entries.begin(),entries.end(),[](const auto& row){return row.pillar_bottom_percent!=0;});
    const bool v4=std::any_of(entries.begin(),entries.end(),[](const auto& row){return row.pillar_shape!=0;});
    const bool v3=std::any_of(entries.begin(),entries.end(),[](const auto& row){return row.base_shape!=0;});
    const bool v2=std::any_of(entries.begin(),entries.end(),[](const auto& row){return row.base_diameter_percent||row.base_height_percent||(row.percent>0&&row.percent<100);});
    std::ostringstream out;out.imbue(std::locale::classic());
    out<<(v7?"v7 ":v6?"v6 ":v5?"v5 ":v4?"v4 ":v3?"v3 ":v2?"v2 ":"v1 ")<<entries.size();
    for(const auto& row:entries) {
        for(int v:row.axis)out<<' '<<v;
        out<<' '<<row.percent;
        if(v2||v3||v4||v5||v6||v7)out<<' '<<row.base_diameter_percent<<' '<<row.base_height_percent;
        if(v3||v4||v5||v6||v7)out<<' '<<row.base_shape;
        if(v4||v5||v6||v7)out<<' '<<row.pillar_shape;
        if(v5||v6||v7)out<<' '<<row.pillar_bottom_percent;
        if(v6||v7)out<<' '<<row.boss_height_cmm<<' '<<row.boss_diameter_cmm;
        if(v7)out<<' '<<row.pillar_style;
    }
    std::vector<CrossbraceWidthOverride> verified;
    return parse_crossbrace_width_overrides(out.str(),verified)?out.str():std::string{};
}

bool edit_crossbrace_width_override(std::vector<CrossbraceWidthOverride>& entries,const CrossbraceAxisKey& key,int percent)
{
    if(percent!=0 && (percent<50 || percent>150))return false;
    if(!valid_width_axis(key)||(percent>0&&percent<100&&(key[0]!=key[3]||key[1]!=key[4]||key[2]>=key[5])))return false;
    auto row=std::find_if(entries.begin(),entries.end(),[&](const auto& item){return item.axis==key;});
    if(percent==0) {
        if(row!=entries.end()){
            if((row->base_diameter_percent&&row->base_height_percent)||row->pillar_shape||row->pillar_bottom_percent||row->boss_height_cmm||row->pillar_style)row->percent=0;
            else entries.erase(row);
        }
    } else if(row!=entries.end()){row->percent=percent;row->pillar_style=0;}
    else {
        if(entries.size()>=64)return false;
        entries.push_back({key,percent});
    }
    return true;
}

bool edit_pillar_bottom_override(std::vector<CrossbraceWidthOverride>& entries,const CrossbraceAxisKey& axis,int percent)
{
    if((percent!=0&&(percent<50||percent>150))||!valid_width_axis(axis)||axis[0]!=axis[3]||axis[1]!=axis[4]||axis[2]>=axis[5])return false;
    auto row=std::find_if(entries.begin(),entries.end(),[&](const auto& item){return item.axis==axis;});
    if(row==entries.end()){
        if(!percent)return true;
        if(entries.size()>=64)return false;
        CrossbraceWidthOverride value;value.axis=axis;value.percent=0;value.pillar_bottom_percent=percent;entries.push_back(value);
    }else{
        row->pillar_bottom_percent=percent;if(percent)row->pillar_style=0;
        if(!percent&&!row->percent&&!row->base_diameter_percent&&!row->base_height_percent&&!row->pillar_shape&&!row->boss_height_cmm&&!row->pillar_style)entries.erase(row);
    }
    return true;
}

bool edit_pillar_shape_override(std::vector<CrossbraceWidthOverride>& entries,const CrossbraceAxisKey& axis,int shape)
{
    if(shape<0||shape>1||!valid_width_axis(axis)||axis[0]!=axis[3]||axis[1]!=axis[4]||axis[2]>=axis[5])return false;
    auto row=std::find_if(entries.begin(),entries.end(),[&](const auto& item){return item.axis==axis;});
    if(row==entries.end()){
        if(!shape)return true;
        if(entries.size()>=64)return false;
        CrossbraceWidthOverride value;value.axis=axis;value.percent=0;value.pillar_shape=shape;entries.push_back(value);
    }else{
        row->pillar_shape=shape;
        if(!shape&&!row->percent&&!row->base_diameter_percent&&!row->base_height_percent&&!row->pillar_bottom_percent&&!row->boss_height_cmm&&!row->pillar_style)entries.erase(row);
    }
    return true;
}

bool edit_pedestal_size_override(std::vector<CrossbraceWidthOverride>& entries,const CrossbraceAxisKey& axis,int diameter,int height,int shape)
{
    if(!valid_width_axis(axis)||axis[0]!=axis[3]||axis[1]!=axis[4]||axis[2]>=axis[5])return false;
    const bool reset=diameter==0&&height==0&&shape==0;
    if(shape<0||shape>1||(!reset&&!valid_base_size(axis,diameter,height)))return false;
    auto row=std::find_if(entries.begin(),entries.end(),[&](const auto& item){return item.axis==axis;});
    if(reset){
        if(row!=entries.end()){
            if(row->percent||row->pillar_shape||row->pillar_bottom_percent||row->boss_height_cmm||row->pillar_style){row->base_diameter_percent=0;row->base_height_percent=0;row->base_shape=0;}
            else entries.erase(row);
        }
    }else if(row!=entries.end()){row->base_diameter_percent=diameter;row->base_height_percent=height;row->base_shape=shape;}
    else{
        if(entries.size()>=64)return false;
        entries.push_back({axis,0,diameter,height,shape});
    }
    return true;
}

bool edit_pedestal_boss_override(std::vector<CrossbraceWidthOverride>& entries,const CrossbraceAxisKey& axis,int height,int diameter)
{
    if(!valid_width_axis(axis)||axis[0]!=axis[3]||axis[1]!=axis[4]||axis[2]>=axis[5]||
        height<0||height>1000||diameter<0||diameter>3000||(!height&&diameter)||(height&&(height<10||(diameter&&diameter<10))))return false;
    auto row=std::find_if(entries.begin(),entries.end(),[&](const auto& item){return item.axis==axis;});
    if(row==entries.end()){
        if(!height)return true;
        if(entries.size()>=64)return false;
        CrossbraceWidthOverride value;value.axis=axis;value.percent=0;value.boss_height_cmm=height;value.boss_diameter_cmm=diameter;entries.push_back(value);
    }else{
        row->boss_height_cmm=height;row->boss_diameter_cmm=diameter;
        if(!height&&!row->percent&&!row->base_diameter_percent&&!row->base_height_percent&&!row->pillar_shape&&!row->pillar_bottom_percent&&!row->pillar_style)entries.erase(row);
    }
    return true;
}

bool edit_pillar_style_override(std::vector<CrossbraceWidthOverride>& entries,const CrossbraceAxisKey& axis,int style)
{
    if(style<0||style>3||!valid_width_axis(axis)||axis[0]!=axis[3]||axis[1]!=axis[4]||axis[2]>=axis[5])return false;
    auto row=std::find_if(entries.begin(),entries.end(),[&](const auto& item){return item.axis==axis;});
    if(row==entries.end()){
        if(!style)return true;
        if(entries.size()>=64)return false;
        CrossbraceWidthOverride value;value.axis=axis;value.percent=0;value.pillar_style=style;entries.push_back(value);
    }else{
        row->pillar_style=style;
        if(style){row->percent=0;row->pillar_bottom_percent=0;}
        else if(!row->percent&&!row->base_diameter_percent&&!row->base_height_percent&&!row->pillar_shape&&!row->pillar_bottom_percent&&!row->boss_height_cmm)entries.erase(row);
    }
    return true;
}

PillarStyleBatchPlan plan_pillar_style_batch(const std::vector<SupportMember>& members,const std::vector<CrossbraceWidthOverride>& existing,int style)
{
    PillarStyleBatchPlan out;out.requests=existing;
    if(style<0||style>3||members.size()>50000||existing.size()>64)return out;
    if(!existing.empty()&&serialize_crossbrace_width_overrides(existing).empty())return out;
    std::map<CrossbraceAxisKey,std::vector<const SupportMember*>> grouped;
    for(const auto& m:members)if(m.kind==SupportMemberKind::Pillar){
        const auto key=crossbrace_axis_key(m.start,m.end);
        if(!key||(*key)[0]!=(*key)[3]||(*key)[1]!=(*key)[4]||(*key)[2]>=(*key)[5]){++out.ambiguous;continue;}
        grouped[*key].push_back(&m);
    }
    std::vector<CrossbraceAxisKey> changes;
    for(const auto& group:grouped){
        if(group.second.size()!=1){out.ambiguous+=group.second.size();continue;}
        const auto& m=*group.second.front();
        if(!std::isfinite(m.direct_tip_radius)||m.direct_tip_radius<=0.){++out.indirect;continue;}
        const auto e=std::find_if(existing.begin(),existing.end(),[&](const auto& r){return r.axis==group.first;});
        if(e!=existing.end()&&(e->percent||e->pillar_bottom_percent)){++out.preserved_custom;continue;}
        ++out.eligible;
        if((e==existing.end()?0:e->pillar_style)==style)continue;
        changes.push_back(group.first);
    }
    for(const auto& axis:changes)if(!edit_pillar_style_override(out.requests,axis,style)){
        out.requests=existing;out.changed=0;out.limited=true;return out;
    }
    out.changed=changes.size();out.valid=true;return out;
}

bool add_crossbrace_suppression(std::vector<CrossbraceAxisKey>& entries,const CrossbraceAxisKey& key)
{
    const std::array<int,3> a{key[0],key[1],key[2]}, b{key[3],key[4],key[5]};
    if (!(a<b) || entries.size()>=64 ||
        std::any_of(key.begin(),key.end(),[](int v){return v < -1000000000 || v > 1000000000;}) ||
        std::find(entries.begin(),entries.end(),key)!=entries.end()) return false;
    entries.push_back(key); return true;
}

bool parse_crossbrace_suppressions(const std::string& value,std::vector<CrossbraceAxisKey>& out)
{
    if (value.empty()) {out.clear();return true;}
    if (value.size()>8192) return false;
    std::istringstream in(value);in.imbue(std::locale::classic());
    std::string version;int count=0;
    if (!(in>>version>>count) || version!="v1" || count<0 || count>64) return false;
    std::vector<CrossbraceAxisKey> parsed;
    for (int i=0;i<count;++i) {
        CrossbraceAxisKey key{};
        for (int& v:key) if (!(in>>v)) return false;
        if (!add_crossbrace_suppression(parsed,key)) return false;
    }
    std::string extra;
    if (in>>extra) return false;
    out=std::move(parsed); return true;
}

std::string serialize_crossbrace_suppressions(const std::vector<CrossbraceAxisKey>& entries)
{
    if (entries.empty()) return {};
    std::ostringstream out;out.imbue(std::locale::classic());
    out<<"v1 "<<entries.size();
    for (const auto& key:entries) for (int v:key) out<<' '<<v;
    return out.str();
}

std::vector<size_t> plan_crossbrace_suppressions(const std::vector<SupportMember>& members,
    const std::vector<CrossbraceAxisKey>& requests)
{
    std::vector<size_t> removed;
    if (requests.empty() || requests.size()>64 || members.size()>300000) return removed;
    using XY=std::array<int,2>;
    using Pair=std::array<size_t,2>;
    struct PillarAxis { size_t id=0; int lower=0,upper=0; bool unique=true; };
    std::map<XY,PillarAxis> pillars;
    std::map<CrossbraceAxisKey,std::vector<size_t>> axes;
    for(size_t i=0;i<members.size();++i) {
        const auto& m=members[i];
        if (m.kind!=SupportMemberKind::Pillar && m.kind!=SupportMemberKind::Crossbridge) continue;
        if (!std::isfinite(m.start_radius) || !std::isfinite(m.end_radius) ||
            m.start_radius<=0. || m.end_radius<=0.) continue;
        const auto key=crossbrace_axis_key(m.start,m.end);
        if (!key) continue;
        if (m.kind==SupportMemberKind::Pillar) {
            if ((*key)[0]!=(*key)[3] || (*key)[1]!=(*key)[4] || (*key)[2]==(*key)[5]) continue;
            auto found=pillars.emplace(XY{(*key)[0],(*key)[1]},PillarAxis{i,(*key)[2],(*key)[5],true});
            // Ambiguous stacked or duplicate pillar axes are not editable.
            if (!found.second) found.first->second.unique=false;
        } else axes[*key].push_back(i);
    }
    auto match=[&](const CrossbraceAxisKey& key)->std::optional<Pair> {
        const auto a=pillars.find(XY{key[0],key[1]}),b=pillars.find(XY{key[3],key[4]});
        if (a==pillars.end() || b==pillars.end() || a==b || !a->second.unique || !b->second.unique ||
            key[2]<a->second.lower || key[2]>a->second.upper ||
            key[5]<b->second.lower || key[5]>b->second.upper) return {};
        return Pair{std::min(a->second.id,b->second.id),std::max(a->second.id,b->second.id)};
    };
    std::map<Pair,size_t> remaining;
    for(const auto& entry:axes) if (entry.second.size()==1) {
        if (const auto pair=match(entry.first)) ++remaining[*pair];
    }
    // Keep at least one proven automatic crossbrace between the same
    // two pillars. Manual braces and ordinary support bridges cannot
    // establish redundancy; duplicate axes cannot act as a fallback.
    for (const auto& key:requests) {
        const auto found=axes.find(key);
        if (found==axes.end() || found->second.size()!=1) continue;
        const size_t id=found->second.front();
        if (std::find(removed.begin(),removed.end(),id)!=removed.end()) continue;
        const auto pair=match(key);
        if (!pair) continue;
        auto count=remaining.find(*pair);
        if (count==remaining.end() || count->second<=1) continue;
        --count->second; removed.push_back(id);
    }
    std::sort(removed.begin(),removed.end());
    return removed;
}

// Conservatively extend only a nominal crossbrace that already passed the
// ordinary routing test. Treat additional model-envelope uncertainty as blocked.
bool crossbrace_envelope_clear(const IndexedMesh& model,const Vec3d& start,const Vec3d& end,
    double radius,double safety_mm)
{
    if(!std::isfinite(radius) ||
        radius<=0. || !std::isfinite(safety_mm) || safety_mm<0. ||
        !start.allFinite() || !end.allFinite() || (end-start).norm()<=1.e-9)return false;
    const auto* mesh=model.get_triangle_mesh();
    if(!mesh || mesh->indices.empty() || mesh->vertices.empty())return false;
    const double envelope=radius+safety_mm;
    if(!std::isfinite(envelope) || envelope>1.e4 || start.cwiseAbs().maxCoeff()>1.e6 ||
        end.cwiseAbs().maxCoeff()>1.e6)return false;
    // Subdivide the diagonal into bounded boxes to avoid rejecting empty
    // regions far from the axis. These boxes cover the entire expanded
    // segment capsule, including both end caps. Reject any BVH overlap;
    // no sparse ray acceptance can override a possible surface contact.
    const double length=(end-start).norm();
    const size_t n=size_t(std::ceil(length/std::max(envelope,0.25)));
    if(!n || n>256)return false;
    const Vec3d axis=end-start;
    for(size_t i=0;i<n;++i) {
        const Vec3d a=start+(double(i)/n)*axis,b=start+(double(i+1)/n)*axis;
        const double fuzz=1.e-5+4.*std::numeric_limits<float>::epsilon()*
            std::max({1.,a.cwiseAbs().maxCoeff(),b.cwiseAbs().maxCoeff(),envelope});
        const Vec3f lo=(a.cwiseMin(b).array()-envelope-fuzz).matrix().cast<float>();
        const Vec3f hi=(a.cwiseMax(b).array()+envelope+fuzz).matrix().cast<float>();
        bool possible=false;
        model.visit_intersecting_faces(lo,hi,[&](size_t){possible=true;return false;});
        if(possible)return false;
    }
    // A closed body could wholly contain an envelope without intersecting
    // its surface. Check two independent ray signs at its actual center.
    // This still assumes consistent mesh orientation, not a strength proof.
    const Vec3d center=(start+end)*.5;
    const Vec3d dirs[]={Vec3d(1.,.173,.291).normalized(),Vec3d(-.211,1.,.419).normalized()};
    for(const auto& dir:dirs) {
        const auto hit=model.query_ray_hit(center,dir);
        if(hit.is_hit() && (hit.is_inside() || !std::isfinite(hit.distance()) ||
            !hit.normal().allFinite() || std::abs(hit.normal().dot(dir))<1.e-5))return false;
    }
    return true;
}

double clear_crossbrace_radius(const IndexedMesh& model,const Vec3d& start,const Vec3d& end,
    double nominal_radius,int diameter_percent,double safety_mm)
{
    if(diameter_percent<=100 || diameter_percent>150)return nominal_radius;
    const double requested=nominal_radius*double(diameter_percent)*.01;
    return crossbrace_envelope_clear(model,start,end,requested,safety_mm)?requested:nominal_radius;
}

double clear_pillar_override_radius(const IndexedMesh& model,const std::vector<SupportMember>& members,
    size_t index,int percent,double safety_mm)
{
    if(index>=members.size())return 0.;
    const auto& pillar=members[index];
    const double nominal=pillar.start_radius;
    if(members.size()>50000 || pillar.kind!=SupportMemberKind::Pillar ||
        !pillar.start.allFinite() || !pillar.end.allFinite() ||
        (pillar.end-pillar.start).head<2>().norm()>1.e-5 ||
        !std::isfinite(nominal) || nominal<=0. || !std::isfinite(pillar.end_radius) ||
        std::abs(pillar.end_radius-nominal)>1.e-6 || percent<=100 || percent>150 ||
        !std::isfinite(safety_mm) || safety_mm<0.)return nominal;
    const double proposed=clear_crossbrace_radius(model,pillar.start,pillar.end,nominal,percent,safety_mm);
    if(proposed<=nominal)return nominal;
    for(size_t i=0;i<members.size();++i) {
        if(i==index)continue;
        const auto& other=members[i];
        const double r=std::max(other.start_radius,other.end_radius);
        if(!other.start.allFinite() || !other.end.allFinite() || !std::isfinite(r) || r<=0. ||
           !std::isfinite(other.start_radius)||!std::isfinite(other.end_radius))return nominal;
        const double bound=proposed+r+safety_mm;
        // Cheap conservative AABB rejection before exact finite axis distance.
        const Vec3d lo=(pillar.start.cwiseMin(pillar.end).array()-bound).matrix();
        const Vec3d hi=(pillar.start.cwiseMax(pillar.end).array()+bound).matrix();
        if((other.start.cwiseMax(other.end).array()<lo.array()).any() ||
           (other.start.cwiseMin(other.end).array()>hi.array()).any())continue;
        const double distance=std::sqrt(member_segment_distance_sq(pillar.start,pillar.end,other.start,other.end));
        if(!std::isfinite(distance))return nominal;
        // Independent neighboring pillars must remain separated. Existing
        // bridge joints are retained; don't create a new proximity pair.
        if(other.kind==SupportMemberKind::Pillar) {
            if(distance<=bound)return nominal;
        }else if(distance>nominal+r+1.e-5 && distance<=bound)return nominal;
    }
    return proposed;
}

bool valid_mini_support_request(const MiniSupportRequest& r)
{
    return r.upper.allFinite()&&r.upper.cwiseAbs().maxCoeff()<=100000.&&
        std::isfinite(r.max_gap)&&r.max_gap>=.2&&r.max_gap<=20.&&
        std::isfinite(r.shaft_diameter)&&r.shaft_diameter>=.1&&r.shaft_diameter<=3.&&
        std::isfinite(r.tip_diameter)&&r.tip_diameter>=.05&&r.tip_diameter<=r.shaft_diameter&&
        std::isfinite(r.upper_penetration)&&r.upper_penetration>=.02&&r.upper_penetration<=.4&&
        std::isfinite(r.lower_penetration)&&r.lower_penetration>=.02&&r.lower_penetration<=.4&&
        std::isfinite(r.lower_tip_diameter)&&(r.lower_tip_diameter==0.||(r.lower_tip_diameter>=.05&&r.lower_tip_diameter<=r.shaft_diameter))&&
        std::isfinite(r.upper_head_length)&&(r.upper_head_length==0.||(r.upper_head_length>=.05&&r.upper_head_length<=5.))&&
        std::isfinite(r.lower_head_length)&&(r.lower_head_length==0.||(r.lower_head_length>=.05&&r.lower_head_length<=5.));
}

bool parse_mini_support_requests(const std::string& value,std::vector<MiniSupportRequest>& out)
{
    out.clear();if(value.empty())return true;
    std::istringstream stream(value);stream.imbue(std::locale::classic());
    std::string version;size_t count=0;if(!(stream>>version>>count)||(version!="v1"&&version!="v2")||count>64)return false;
    std::vector<MiniSupportRequest> parsed;parsed.reserve(count);
    for(size_t i=0;i<count;++i){
        MiniSupportRequest r;if(!(stream>>r.upper.x()>>r.upper.y()>>r.upper.z()>>r.max_gap>>r.shaft_diameter>>r.tip_diameter>>r.upper_penetration>>r.lower_penetration))return false;
        if(version=="v2"&&!(stream>>r.lower_tip_diameter>>r.upper_head_length>>r.lower_head_length))return false;
        if(!valid_mini_support_request(r))return false;
        if(std::any_of(parsed.begin(),parsed.end(),[&](const auto& p){return (p.upper-r.upper).norm()<.02;}))return false;
        parsed.push_back(r);
    }
    std::string tail;if(stream>>tail)return false;out=std::move(parsed);return true;
}

std::string serialize_mini_support_requests(const std::vector<MiniSupportRequest>& requests)
{
    if(requests.empty())return {};
    if(requests.size()>64)return {};
    std::ostringstream stream;stream.imbue(std::locale::classic());stream.precision(std::numeric_limits<double>::max_digits10);
    const bool asymmetric=std::any_of(requests.begin(),requests.end(),[](const auto& r){
        return r.lower_tip_diameter!=0.||r.upper_head_length!=0.||r.lower_head_length!=0.;
    });
    stream<<(asymmetric?"v2 ":"v1 ")<<requests.size();
    for(const auto& r:requests){
        if(!valid_mini_support_request(r))return {};
        stream<<" "<<r.upper.x()<<" "<<r.upper.y()<<" "<<r.upper.z()<<" "<<r.max_gap<<" "<<r.shaft_diameter<<" "<<r.tip_diameter<<" "<<r.upper_penetration<<" "<<r.lower_penetration;
        if(asymmetric)stream<<" "<<r.lower_tip_diameter<<" "<<r.upper_head_length<<" "<<r.lower_head_length;
    }
    std::vector<MiniSupportRequest> verified;
    return parse_mini_support_requests(stream.str(),verified)?stream.str():std::string{};
}

// Reject any actual triangle's BVH box meeting the open shaft or interior
// penetration slab. This is intentionally conservative (not a sparse ray
// approximation accepting unknown geometry).
static bool mini_open_box_clear(const IndexedMesh& model,const Vec3d& center,double radius,double lo_z,double hi_z)
{
    if(hi_z<=lo_z)return false;
    const Vec3f lo(float(center.x()-radius),float(center.y()-radius),float(lo_z));
    const Vec3f hi(float(center.x()+radius),float(center.y()+radius),float(hi_z));
    bool clear=true;model.visit_intersecting_faces(lo,hi,[&](size_t){clear=false;return false;});return clear;
}

static bool mini_contact_footprint(const IndexedMesh& model,const Vec3d& center,double radius,bool upper)
{
    const auto* mesh=model.get_triangle_mesh();if(!mesh||mesh->indices.empty())return false;
    constexpr double plane_tol=.002;
    const Vec3f lo(float(center.x()-radius-.001),float(center.y()-radius-.001),float(center.z()-plane_tol));
    const Vec3f hi(float(center.x()+radius+.001),float(center.y()+radius+.001),float(center.z()+plane_tol));
    Polygons faces;size_t visited=0;bool limited=false;
    model.visit_intersecting_faces(lo,hi,[&](size_t fi){
        if(++visited>8192||fi>=mesh->indices.size()){limited=true;return false;}
        const auto& face=mesh->indices[fi];Polygon polygon;
        for(int k=0;k<3;++k){
            if(face[k]<0||size_t(face[k])>=mesh->vertices.size()){limited=true;return false;}
            const auto& v=mesh->vertices[size_t(face[k])];
            if(!v.allFinite()){limited=true;return false;}
            if(std::abs(double(v.z())-center.z())>plane_tol)return true;
            polygon.points.emplace_back(scaled(double(v.x())),scaled(double(v.y())));
        }
        const Vec3d normal=model.normal_by_face_id(int(fi));
        if(!normal.allFinite()||(upper?normal.z()>-.99:normal.z()<.99))return true;
        if(std::abs(polygon.area())<1.)return true;
        polygon.make_counter_clockwise();faces.push_back(std::move(polygon));return true;
    });
    if(limited||faces.empty())return false;
    // Require an entire square enclosing the intended circular tip, so an
    // uncovered slit between sampled points cannot be accepted.
    Polygon square;
    for(const auto& p:std::array<Vec2d,4>{Vec2d(center.x()-radius,center.y()-radius),
        Vec2d(center.x()+radius,center.y()-radius),Vec2d(center.x()+radius,center.y()+radius),Vec2d(center.x()-radius,center.y()+radius)})
        square.points.emplace_back(scaled(p.x()),scaled(p.y()));
    square.make_counter_clockwise();
    return diff_ex(Polygons{square},union_ex(faces)).empty();
}

// A tilted plane's maximum vertical excursion over the enclosing XY square.
// Using the square (not just a few radial rays) bounds the whole tip/core.
static double mini_plane_deviation(const Vec3d& normal,double radius)
{
    return radius*(std::abs(normal.x())+std::abs(normal.y()))/std::abs(normal.z());
}

static bool mini_plane_face(const IndexedMesh& model,const indexed_triangle_set& mesh,size_t fi,const Vec3d& center,const Vec3d& normal)
{
    if(fi>=mesh.indices.size())return false;
    const auto& face=mesh.indices[fi];
    for(int k=0;k<3;++k){
        if(face[k]<0||size_t(face[k])>=mesh.vertices.size())return false;
        const Vec3d v=mesh.vertices[size_t(face[k])].cast<double>();
        if(!v.allFinite()||std::abs(normal.dot(v-center))>.002)return false;
    }
    const Vec3d n=model.normal_by_face_id(int(fi));
    return n.allFinite()&&n.norm()>1.e-9&&n.normalized().dot(normal)>.999;
}

static bool mini_tilted_footprint(const IndexedMesh& model,const Vec3d& center,const Vec3d& normal,double radius)
{
    const auto* mesh=model.get_triangle_mesh();if(!mesh||mesh->indices.empty())return false;
    const double dz=mini_plane_deviation(normal,radius+.002)+.004;
    const Vec3f lo(float(center.x()-radius-.002),float(center.y()-radius-.002),float(center.z()-dz));
    const Vec3f hi(float(center.x()+radius+.002),float(center.y()+radius+.002),float(center.z()+dz));
    Polygons faces;size_t visited=0;bool limited=false;
    model.visit_intersecting_faces(lo,hi,[&](size_t fi){
        if(++visited>8192){limited=true;return false;}
        if(!mini_plane_face(model,*mesh,fi,center,normal))return true;
        Polygon polygon;
        for(int k=0;k<3;++k){
            const auto& v=mesh->vertices[size_t(mesh->indices[fi][k])];
            polygon.points.emplace_back(scaled(double(v.x())),scaled(double(v.y())));
        }
        if(std::abs(polygon.area())>=1.){polygon.make_counter_clockwise();faces.push_back(std::move(polygon));}
        return true;
    });
    if(limited||faces.empty())return false;
    Polygon square;
    for(const auto& p:std::array<Vec2d,4>{Vec2d(center.x()-radius,center.y()-radius),Vec2d(center.x()+radius,center.y()-radius),
        Vec2d(center.x()+radius,center.y()+radius),Vec2d(center.x()-radius,center.y()+radius)})
        square.points.emplace_back(scaled(p.x()),scaled(p.y()));
    square.make_counter_clockwise();
    return diff_ex(Polygons{square},union_ex(faces)).empty();
}

// Exact convex clipping after the BVH broad phase: the bounding box of a
// tilted plate triangle can span the entire gap even when the triangle itself
// is far outside the local column. Keep uncertain/invalid faces conservative.
static bool mini_triangle_hits_box(const indexed_triangle_set& mesh,size_t fi,const Vec3d& lo,const Vec3d& hi)
{
    if(fi>=mesh.indices.size())return true;
    std::vector<Vec3d> polygon;polygon.reserve(10);
    for(int k=0;k<3;++k){
        const auto id=mesh.indices[fi][k];if(id<0||size_t(id)>=mesh.vertices.size())return true;
        const Vec3d p=mesh.vertices[size_t(id)].cast<double>();if(!p.allFinite())return true;
        polygon.push_back(p);
    }
    constexpr double fuzz=1.e-7;
    for(int axis=0;axis<3;++axis)for(int side=0;side<2;++side){
        if(polygon.empty())return false;
        const double plane=side?hi[axis]+fuzz:lo[axis]-fuzz;
        auto dist=[&](const Vec3d& p){return side?plane-p[axis]:p[axis]-plane;};
        std::vector<Vec3d> clipped;clipped.reserve(12);
        for(size_t i=0;i<polygon.size();++i){
            const auto& a=polygon[i];const auto& b=polygon[(i+1)%polygon.size()];
            const double da=dist(a),db=dist(b);const bool ina=da>=0.,inb=db>=0.;
            if(ina)clipped.push_back(a);
            if(ina!=inb){
                const double denominator=da-db;
                if(!std::isfinite(denominator)||std::abs(denominator)<1.e-15)return true;
                const Vec3d q=a+std::clamp(da/denominator,0.,1.)*(b-a);
                if(!q.allFinite())return true;clipped.push_back(q);
            }
        }
        polygon=std::move(clipped);
    }
    return !polygon.empty();
}

bool pedestal_envelope_clear(const IndexedMesh& model,const Vec3d& base,double radius,double height,double safety)
{
    const auto* mesh=model.get_triangle_mesh();
    if(!mesh||mesh->indices.empty()||mesh->vertices.empty()||!base.allFinite()||base.cwiseAbs().maxCoeff()>1.e6||
        !std::isfinite(radius)||radius<=0.||radius>100.||!std::isfinite(height)||height<=0.||height>100.||
        !std::isfinite(safety)||safety<0.||safety>100.)return false;
    const double fuzz=1.e-5+4.*std::numeric_limits<float>::epsilon()*std::max({1.,base.cwiseAbs().maxCoeff(),radius,height,safety});
    const double xy=radius+safety+fuzz,z=safety+fuzz;
    const Vec3d lo=base-Vec3d(xy,xy,z),hi=base+Vec3d(xy,xy,height+z);
    size_t visited=0;bool clear=true;
    model.visit_intersecting_faces(lo.cast<float>(),hi.cast<float>(),[&](size_t fi){
        if(++visited>8192||mini_triangle_hits_box(*mesh,fi,lo,hi)){clear=false;return false;}
        return true;
    });
    if(!clear)return false;
    // Fully containing closed bodies can have no triangle inside the box.
    const Vec3d center=base+Vec3d(0,0,height*.5);
    const Vec3d dirs[]={Vec3d(1.,.173,.291).normalized(),Vec3d(-.211,1.,.419).normalized()};
    for(const auto& dir:dirs){
        const auto hit=model.query_ray_hit(center,dir);
        if(hit.is_hit()&&(hit.is_inside()||!hit.is_valid()||!std::isfinite(hit.distance())||
            !hit.normal().allFinite()||std::abs(hit.normal().dot(dir))<1.e-5))return false;
    }
    return true;
}

// The entire prospective vertical column prism may meet only its two
// verified planar contact patches. Any third possible intersecting face or
// opposing/noncoplanar face is rejected conservatively using native BVH.
static bool mini_tilted_prism_clear(const IndexedMesh& model,const Vec3d& upper,const Vec3d& un,
    const Vec3d& lower,const Vec3d& ln,double radius,double lower_depth,double upper_depth)
{
    const auto* mesh=model.get_triangle_mesh();if(!mesh)return false;
    double z0=lower.z()-std::max(lower_depth,mini_plane_deviation(ln,radius))-.004;
    double z1=upper.z()+std::max(upper_depth,mini_plane_deviation(un,radius))+.004;
    const Vec3d lo(upper.x()-radius-.0002,upper.y()-radius-.0002,z0-.0002);
    const Vec3d hi(upper.x()+radius+.0002,upper.y()+radius+.0002,z1+.0002);
    size_t visits=0;bool clear=true;
    model.visit_intersecting_faces(lo.cast<float>(),hi.cast<float>(),[&](size_t fi){
        if(++visits>8192||(!mini_plane_face(model,*mesh,fi,upper,un)&&!mini_plane_face(model,*mesh,fi,lower,ln)&&mini_triangle_hits_box(*mesh,fi,lo,hi))){
            clear=false;return false;
        }
        return true;
    });
    return clear;
}

std::optional<MiniSupportPlan> plan_mini_support(const IndexedMesh& model,const MiniSupportRequest& r,double ground_z)
{
    if(!valid_mini_support_request(r)||!std::isfinite(ground_z))return {};
    const auto* mesh=model.get_triangle_mesh();if(!mesh||mesh->indices.empty()||mesh->indices.size()>1000000)return {};
    int face=-1;Vec3d upper;const double error=model.squared_distance(r.upper,face,upper);
    if(face<0||!std::isfinite(error)||error>.0001||!upper.allFinite())return {};
    Vec3d top_normal=model.normal_by_face_id(face);
    if(!top_normal.allFinite()||top_normal.norm()<1.e-9)return {};
    top_normal.normalize();if(top_normal.z()>-.5)return {};
    const Vec3d down=-Vec3d::UnitZ(),up=Vec3d::UnitZ();
    constexpr double epsilon=.004;
    const auto lower_hit=model.query_ray_hit(upper+epsilon*down,down);
    if(!lower_hit.is_hit()||!lower_hit.is_valid()||lower_hit.is_inside()||!lower_hit.normal().allFinite()||lower_hit.normal().norm()<1.e-9)return {};
    const Vec3d lower_normal=lower_hit.normal().normalized();if(lower_normal.z()<.5)return {};
    const Vec3d lower=lower_hit.position();
    const double gap=upper.z()-lower.z();
    if(!lower.allFinite()||lower.z()<ground_z+.05||gap<.15||gap>r.max_gap+1e-5)return {};
    const double upper_tip=r.tip_diameter*.5,lower_tip=(r.lower_tip_diameter>0.?r.lower_tip_diameter:r.tip_diameter)*.5;
    const double shaft=r.shaft_diameter*.5,upper_tip_box=upper_tip+.006,lower_tip_box=lower_tip+.006,shaft_box=std::max({upper_tip,lower_tip,shaft})+.015;
    const double auto_head=std::min({.7,r.shaft_diameter,gap*.35});
    const double upper_head=r.upper_head_length>0.?r.upper_head_length:auto_head;
    const double lower_head=r.lower_head_length>0.?r.lower_head_length:auto_head;
    // Both requested axial lengths must leave a genuine positive shaft;
    // never silently shorten either specified head to fit the gap.
    if(gap-upper_head-lower_head<.02)return {};
    auto material_exit_ok=[&](const Vec3d& p,const Vec3d& dir,double penetration){
        const auto hit=model.query_ray_hit(p+epsilon*dir,dir);
        return hit.is_hit()&&hit.is_valid()&&hit.is_inside()&&std::isfinite(hit.distance())&&hit.distance()+epsilon>penetration+.003;
    };
    if(!material_exit_ok(upper,up,r.upper_penetration)||!material_exit_ok(lower,down,r.lower_penetration))return {};
    const bool horizontal=top_normal.head<2>().norm()<1.e-5&&lower_normal.head<2>().norm()<1.e-5;
    if(horizontal){
        // Preserve the previously verified horizontal-contact path exactly.
        if(!mini_contact_footprint(model,upper,upper_tip_box,true)||!mini_contact_footprint(model,lower,lower_tip_box,false)||
            !mini_open_box_clear(model,upper,shaft_box,lower.z()+epsilon,upper.z()-epsilon)||
            !mini_open_box_clear(model,upper,upper_tip_box,upper.z()+epsilon,upper.z()+r.upper_penetration+.003)||
            !mini_open_box_clear(model,lower,lower_tip_box,lower.z()-r.lower_penetration-.003,lower.z()-epsilon))return {};
    } else {
        // No inferred contact. Require complete coplanar coverage of a
        // square enclosing the entire shaft, enough requested center
        // penetration to cover the whole tip on its slope, and clearance
        // of the shaft across the two opposed planes including seam overlap.
        const double top_dev=mini_plane_deviation(top_normal,shaft_box);
        const double bottom_dev=mini_plane_deviation(lower_normal,shaft_box);
        if(r.upper_penetration<=mini_plane_deviation(top_normal,upper_tip_box)+.006||
           r.lower_penetration<=mini_plane_deviation(lower_normal,lower_tip_box)+.006||
           upper_head<=top_dev+epsilon+.005||lower_head<=bottom_dev+epsilon+.005||
           lower.z()+bottom_dev+epsilon>=upper.z()-top_dev-epsilon)return {};
        if(!mini_tilted_footprint(model,upper,top_normal,shaft_box)||
           !mini_tilted_footprint(model,lower,lower_normal,shaft_box)||
           !mini_tilted_prism_clear(model,upper,top_normal,lower,lower_normal,shaft_box,r.lower_penetration,r.upper_penetration))return {};
    }
    MiniSupportPlan plan;plan.upper=upper;plan.lower=lower;plan.gap=gap;
    plan.upper_face=size_t(face);plan.lower_face=size_t(lower_hit.face());
    const Vec3d a=lower-r.lower_penetration*up,b=lower+lower_head*up,c=upper-upper_head*up,d=upper+r.upper_penetration*up;
    plan.segments={SupportMember{a,b,lower_tip,shaft,SupportMemberKind::TaperedBridge},
                   SupportMember{b-.005*up,c+.005*up,shaft,shaft,SupportMemberKind::Bridge},
                   SupportMember{c,d,shaft,upper_tip,SupportMemberKind::TaperedBridge}};
    return plan;
}

bool mini_support_clear_of_support_mesh(const MiniSupportPlan& plan,const IndexedMesh& supports,double safety)
{
    const auto* mesh=supports.get_triangle_mesh();if(!mesh||mesh->indices.empty())return true;
    const auto& a=plan.segments.front();const auto& b=plan.segments.back();
    return crossbrace_envelope_clear(supports,a.start,b.end,std::max(a.end_radius,b.start_radius),safety);
}

bool mini_support_pair_clear(const MiniSupportPlan& a,const MiniSupportPlan& b,double safety)
{
    if(!std::isfinite(safety)||safety<0.)return false;
    const auto& aa=a.segments.front();const auto& ab=a.segments.back();const auto& ba=b.segments.front();const auto& bb=b.segments.back();
    if(ab.end.z()+safety<ba.start.z()||bb.end.z()+safety<aa.start.z())return true;
    return (a.upper-b.upper).head<2>().norm()>aa.end_radius+ba.end_radius+safety;
}

MiniSupportCandidates find_mini_support_candidates(const IndexedMesh& model,const MiniSupportRequest& dimensions,double ground_z,
    const IndexedMesh* supports,double spacing,size_t limit,size_t first_face,size_t last_face,
    const std::function<bool(const MiniSupportPlan&)>& accept)
{
    MiniSupportCandidates out;
    const auto* mesh=model.get_triangle_mesh();
    if(!mesh||!valid_mini_support_request(dimensions)||!std::isfinite(spacing)||spacing<.5||spacing>20.||!limit||limit>64)return out;
    if(mesh->indices.size()>250000){out.limited=true;return out;}
    last_face=std::min(last_face,mesh->indices.size());
    if(first_face>=last_face)return out;
    size_t attempts=0,grid_work=0;std::set<std::array<long long,3>> visited;
    auto consider=[&](const Vec3d& p){
        if(out.plans.size()>=limit||attempts>=1500){out.limited=true;return;}
        if(!p.allFinite()||p.cwiseAbs().maxCoeff()>100000.)return;
        const std::array<long long,3> key={std::llround(p.x()/spacing),std::llround(p.y()/spacing),std::llround(p.z()/.01)};
        if(!visited.insert(key).second)return;
        ++attempts;auto r=dimensions;r.upper=p;const auto plan=plan_mini_support(model,r,ground_z);
        if(!plan)return;
        if(supports&&!mini_support_clear_of_support_mesh(*plan,*supports,.03))return;
        if(accept&&!accept(*plan))return;
        for(const auto& prior:out.plans)
            if(!mini_support_pair_clear(prior,*plan,.03)||
                ((prior.upper-plan->upper).head<2>().norm()<spacing&&std::abs(prior.upper.z()-plan->upper.z())<.01))return;
        out.plans.push_back(*plan);
    };
    for(size_t i=first_face;i<last_face&&!out.limited;++i){
        const auto& f=mesh->indices[i];std::array<Vec3d,3> p;
        bool valid=true;for(int k=0;k<3;++k){
            if(f[k]<0||size_t(f[k])>=mesh->vertices.size()){valid=false;break;}
            p[k]=mesh->vertices[size_t(f[k])].cast<double>();if(!p[k].allFinite()||p[k].cwiseAbs().maxCoeff()>100000.){valid=false;break;}
        }
        if(!valid)continue;
        Vec3d normal=model.normal_by_face_id(int(i));
        if(!normal.allFinite()||normal.norm()<1.e-9)continue;
        normal.normalize();if(normal.z()>-.5)continue;
        consider((p[0]+p[1]+p[2])/3.);
        const Vec3d lo=p[0].cwiseMin(p[1]).cwiseMin(p[2]),hi=p[0].cwiseMax(p[1]).cwiseMax(p[2]);
        const auto cross=[](const Vec2d& a,const Vec2d& b){return a.x()*b.y()-a.y()*b.x();};
        const Vec2d a=p[0].head<2>(),b=p[1].head<2>(),c=p[2].head<2>();
        const double orient=cross(b-a,c-a);if(std::abs(orient)<1e-9)continue;
        for(double x=std::ceil(lo.x()/spacing)*spacing;x<=hi.x()+1e-8&&!out.limited;x+=spacing)
            for(double y=std::ceil(lo.y()/spacing)*spacing;y<=hi.y()+1e-8&&!out.limited;y+=spacing){
                if(++grid_work>100000){out.limited=true;break;}
                const Vec2d q(x,y);
                if(cross(b-a,q-a)*orient>=-1e-8&&cross(c-b,q-b)*orient>=-1e-8&&cross(a-c,q-c)*orient>=-1e-8)
                    consider(Vec3d(x,y,p[0].z()-(normal.x()*(x-p[0].x())+normal.y()*(y-p[0].y()))/normal.z()));
            }
    }
    return out;
}

bool valid_cross_mini_identity(const std::string& identity)
{
    return identity.size()==32&&std::any_of(identity.begin(),identity.end(),[](char ch){return ch!='0';})&&
        std::all_of(identity.begin(),identity.end(),[](char ch){return (ch>='0'&&ch<='9')||(ch>='a'&&ch<='f');});
}

bool parse_cross_mini_links(const std::string& value,std::vector<CrossMiniSavedLink>& out)
{
    out.clear();if(value.empty())return true;
    if(value.size()>16384)return false;
    std::istringstream stream(value);stream.imbue(std::locale::classic());
    std::string version;size_t count=0;if(!(stream>>version>>count)||version!="v1"||!count||count>64)return false;
    std::vector<CrossMiniSavedLink> parsed;parsed.reserve(count);
    for(size_t i=0;i<count;++i){
        CrossMiniSavedLink link;auto& r=link.request;
        if(!(stream>>link.lower_identity>>r.upper.x()>>r.upper.y()>>r.upper.z()>>
            link.lower_local.x()>>link.lower_local.y()>>link.lower_local.z()>>r.max_gap>>r.shaft_diameter>>r.tip_diameter>>
            r.upper_penetration>>r.lower_penetration>>r.lower_tip_diameter>>r.upper_head_length>>r.lower_head_length)||
            !valid_cross_mini_identity(link.lower_identity)||!valid_mini_support_request(r)||!link.lower_local.allFinite()||
            link.lower_local.cwiseAbs().maxCoeff()>100000.)return false;
        if(std::any_of(parsed.begin(),parsed.end(),[&](const auto& prior){return (prior.request.upper-r.upper).norm()<.02;}))return false;
        parsed.push_back(std::move(link));
    }
    std::string tail;if(stream>>tail)return false;out=std::move(parsed);return true;
}

std::string serialize_cross_mini_links(const std::vector<CrossMiniSavedLink>& links)
{
    if(links.empty())return {};
    if(links.size()>64)return {};
    std::ostringstream stream;stream.imbue(std::locale::classic());stream.precision(17);
    stream<<"v1 "<<links.size();
    for(const auto& l:links){const auto& r=l.request;
        stream<<' '<<l.lower_identity<<' '<<r.upper.x()<<' '<<r.upper.y()<<' '<<r.upper.z()<<' '<<l.lower_local.x()<<' '<<l.lower_local.y()<<' '<<l.lower_local.z()<<' '<<r.max_gap<<' '<<r.shaft_diameter<<' '<<r.tip_diameter<<' '<<r.upper_penetration<<' '<<r.lower_penetration<<' '<<r.lower_tip_diameter<<' '<<r.upper_head_length<<' '<<r.lower_head_length;
    }
    std::vector<CrossMiniSavedLink> validated;const auto value=stream.str();
    return parse_cross_mini_links(value,validated)?value:std::string{};
}

CrossMiniReport find_cross_instance_mini_candidates(const std::vector<CrossMiniInstanceView>& instances,size_t upper_index,
    const MiniSupportRequest& dimensions,double spacing,size_t limit,const CrossMiniExactRequest* exact)
{
    CrossMiniReport out;out.instances=instances.size();
    if(instances.size()<2||upper_index>=instances.size()||!valid_mini_support_request(dimensions)||
        !std::isfinite(spacing)||spacing<.5||spacing>20.||!limit||limit>64)return out;
    if(exact&&(!exact->lower_instance||!exact->expected_lower.allFinite()||exact->expected_lower.cwiseAbs().maxCoeff()>100000.||
       exact->lower_instance==instances[upper_index].id))return out;
    if(instances.size()>64){out.limited=true;return out;}
    indexed_triangle_set combined,obstacles;
    std::vector<std::pair<size_t,size_t>> ranges;
    std::vector<std::unique_ptr<IndexedMesh>> owners;owners.reserve(instances.size());ranges.reserve(instances.size());
    std::set<size_t> ids;
    auto valid=[](const indexed_triangle_set* mesh,bool empty_allowed){
        if(!mesh)return false;
        if(mesh->indices.empty())return empty_allowed&&mesh->vertices.empty();
        if(mesh->vertices.empty())return false;
        return std::all_of(mesh->vertices.begin(),mesh->vertices.end(),[](const Vec3f& p){return p.allFinite()&&p.cwiseAbs().maxCoeff()<=100000.f;})&&
            std::all_of(mesh->indices.begin(),mesh->indices.end(),[&](const Vec3i32& f){return f.minCoeff()>=0&&size_t(f.maxCoeff())<mesh->vertices.size();});
    };
    for(const auto& instance:instances){
        if(!instance.id||!ids.insert(instance.id).second||!valid(instance.model,false)||!valid(instance.supports,true)||!valid(instance.pad,true)){
            ++out.unavailable;return out;
        }
        if(instance.model->indices.size()>250000-combined.indices.size()||instance.model->vertices.size()>500000-combined.vertices.size()){
            out.limited=true;return out;
        }
        const size_t begin=combined.indices.size();its_merge(combined,*instance.model);
        if(combined.indices.size()!=begin+instance.model->indices.size()){++out.unavailable;return out;}
        ranges.push_back({begin,combined.indices.size()});owners.push_back(std::make_unique<IndexedMesh>(*instance.model));
        for(const auto* mesh:{instance.supports,instance.pad}){
            if(mesh->indices.size()>1000000-obstacles.indices.size()||mesh->vertices.size()>1000000-obstacles.vertices.size()){
                out.limited=true;return out;
            }
            if(!mesh->indices.empty())its_merge(obstacles,*mesh);
        }
    }
    const IndexedMesh model(combined);
    std::unique_ptr<IndexedMesh> support;if(!obstacles.indices.empty())support=std::make_unique<IndexedMesh>(obstacles);
    auto face_owner=[&](size_t face)->std::optional<size_t>{
        for(size_t i=0;i<ranges.size();++i)if(face>=ranges[i].first&&face<ranges[i].second)return i;
        return {};
    };
    auto unique_owner=[&](const Vec3d& p,size_t expected){
        size_t matches=0,owner=0;
        for(size_t i=0;i<owners.size();++i){
            const double distance=owners[i]->squared_distance(p);
            if(!std::isfinite(distance))return false;
            if(distance<=.0001){++matches;owner=i;}
        }
        return matches==1&&owner==expected;
    };
    auto isolated_contacts=[&](const MiniSupportPlan& plan){
        const auto upper=face_owner(plan.upper_face),lower=face_owner(plan.lower_face);
        if(!upper||!lower||*upper!=upper_index||*upper==*lower||!unique_owner(plan.upper,*upper)||!unique_owner(plan.lower,*lower))return false;
        const Vec3d un=model.normal_by_face_id(int(plan.upper_face)).normalized(),ln=model.normal_by_face_id(int(plan.lower_face)).normalized();
        if(!un.allFinite()||!ln.allFinite()||un.z()>-.5||ln.z()<.5)return false;
        const double top_tip=dimensions.tip_diameter*.5+.006,bottom_tip=(dimensions.lower_tip_diameter>0.?dimensions.lower_tip_diameter:dimensions.tip_diameter)*.5+.006;
        const double shaft_box=dimensions.shaft_diameter*.5+.015;
        const bool horizontal=un.head<2>().norm()<1.e-5&&ln.head<2>().norm()<1.e-5;
        // A merged plate patch is not sufficient. Each actual opposing
        // contact must be wholly covered by the unique individual owner.
        if(horizontal){
            if(!mini_contact_footprint(*owners[*upper],plan.upper,top_tip,true)||!mini_contact_footprint(*owners[*lower],plan.lower,bottom_tip,false))return false;
        }else if(!mini_tilted_footprint(*owners[*upper],plan.upper,un,shaft_box)||
                 !mini_tilted_footprint(*owners[*lower],plan.lower,ln,shaft_box))return false;
        // The combined solver already checked the two true contacts and
        // the gap. Independently exclude even coplanar third-model faces
        // from the entire expanded prism, plus any possible containment.
        const double z0=plan.lower.z()-std::max(dimensions.lower_penetration,mini_plane_deviation(ln,shaft_box))-.004;
        const double z1=plan.upper.z()+std::max(dimensions.upper_penetration,mini_plane_deviation(un,shaft_box))+.004;
        if(!std::isfinite(z0)||!std::isfinite(z1)||z1<=z0)return false;
        const Vec3d base(plan.lower.x(),plan.lower.y(),z0);
        for(size_t i=0;i<owners.size();++i)if(i!=*upper&&i!=*lower&&!pedestal_envelope_clear(*owners[i],base,shaft_box,z1-z0,.003))return false;
        return true;
    };
    if(exact){
        out.evaluated=true;
        const auto plan=plan_mini_support(model,dimensions,0.);
        if(!plan||!isolated_contacts(*plan)||(support&&!mini_support_clear_of_support_mesh(*plan,*support,.03)))return out;
        const auto lower=face_owner(plan->lower_face);
        if(!lower||instances[*lower].id!=exact->lower_instance||
           (plan->upper-dimensions.upper).norm()>.01||(plan->lower-exact->expected_lower).norm()>.01)return out;
        out.candidates.push_back({instances[upper_index].id,instances[*lower].id,*plan});
        return out;
    }
    auto candidates=find_mini_support_candidates(model,dimensions,0.,support.get(),spacing,limit,
        ranges[upper_index].first,ranges[upper_index].second,isolated_contacts);
    out.limited=candidates.limited;out.evaluated=true;
    for(const auto& plan:candidates.plans){
        const auto lower=face_owner(plan.lower_face);
        if(lower&&*lower!=upper_index)out.candidates.push_back({instances[upper_index].id,instances[*lower].id,plan});
    }
    return out;
}

TriangleMesh make_cross_mini_solid(const MiniSupportPlan& plan)
{
    const auto& a=plan.segments[0];const auto& b=plan.segments[1];const auto& c=plan.segments[2];
    const auto eps=1.e-6;
    // Require the exact vertical, aligned three-member arrangement produced
    // by plan_mini_support, including its deliberate 0.005 mm shaft overlap.
    if(!plan.upper.allFinite()||!plan.lower.allFinite()||
       !std::isfinite(plan.gap)||plan.gap<.15||std::abs(plan.gap-(plan.upper.z()-plan.lower.z()))>eps||
       a.kind!=SupportMemberKind::TaperedBridge||b.kind!=SupportMemberKind::Bridge||c.kind!=SupportMemberKind::TaperedBridge)return {};
    for(const auto* m:{&a,&b,&c}){
        if(!m->start.allFinite()||!m->end.allFinite()||m->start.cwiseAbs().maxCoeff()>100000.||
           m->end.cwiseAbs().maxCoeff()>100000.||m->end.z()<=m->start.z()||
           !std::isfinite(m->start_radius)||!std::isfinite(m->end_radius)||
           m->start_radius<.025||m->end_radius<.025||m->start_radius>1.5||m->end_radius>1.5||
           (m->start.head<2>()-plan.upper.head<2>()).norm()>eps||
           (m->end.head<2>()-plan.upper.head<2>()).norm()>eps)return {};
    }
    if((plan.lower.head<2>()-plan.upper.head<2>()).norm()>eps||
       a.start.z()>=plan.lower.z()||a.end.z()<=plan.lower.z()||
       c.start.z()>=plan.upper.z()||c.end.z()<=plan.upper.z()||
       a.end.z()+.02>c.start.z()+eps||
       std::abs(b.start.z()-(a.end.z()-.005))>eps||std::abs(b.end.z()-(c.start.z()+.005))>eps||
       std::abs(a.end_radius-b.start_radius)>eps||std::abs(b.start_radius-b.end_radius)>eps||
       std::abs(b.end_radius-c.start_radius)>eps||a.start_radius>a.end_radius+eps||c.end_radius>c.start_radius+eps)return {};
    constexpr int n=45;
    const std::array<Vec3d,4> centers={a.start,a.end,c.start,c.end};
    const std::array<double,4> radii={a.start_radius,a.end_radius,c.start_radius,c.end_radius};
    indexed_triangle_set mesh;mesh.vertices.reserve(4*n+2);mesh.indices.reserve(8*n);
    for(int ring=0;ring<4;++ring)for(int i=0;i<n;++i){
        const double angle=2.*PI*double(i)/n;
        const Vec3d v=centers[ring]+Vec3d(radii[ring]*std::cos(angle),radii[ring]*std::sin(angle),0.);
        mesh.vertices.emplace_back(v.cast<float>());
    }
    mesh.vertices.emplace_back(centers.front().cast<float>());mesh.vertices.emplace_back(centers.back().cast<float>());
    for(int ring=0;ring<3;++ring)for(int i=0;i<n;++i){
        const int j=(i+1)%n,lo=ring*n,hi=(ring+1)*n;
        mesh.indices.emplace_back(lo+i,lo+j,hi+j);mesh.indices.emplace_back(lo+i,hi+j,hi+i);
    }
    for(int i=0;i<n;++i){
        const int j=(i+1)%n;mesh.indices.emplace_back(4*n,j,i);mesh.indices.emplace_back(4*n+1,3*n+i,3*n+j);
    }
    TriangleMesh result(std::move(mesh));
    if(result.empty()||!std::isfinite(result.volume())||result.volume()<=0.)return {};
    return result;
}

static bool valid_manual_axis_key(const CrossbraceAxisKey& key)
{
    const std::array<int,3> first{key[0],key[1],key[2]},second{key[3],key[4],key[5]};
    return first<second&&std::none_of(key.begin(),key.end(),[](int v){return v < -1000000000 || v > 1000000000;});
}
static bool valid_manual_pillar_key(const CrossbraceAxisKey& key)
{
    return key[0]==key[3] && key[1]==key[4] && key[2]<key[5] &&
        std::none_of(key.begin(),key.end(),[](int v){return v < -1000000000 || v > 1000000000;});
}

bool add_manual_crossbrace_link(std::vector<ManualCrossbraceLink>& entries,ManualCrossbraceLink spec)
{
    if(entries.size()>=32 || !valid_manual_axis_key(spec.first) || !valid_manual_axis_key(spec.second) ||
        spec.first==spec.second ||
        spec.first_height<10 || spec.first_height>90 || spec.second_height<10 ||
        spec.second_height>90 || spec.diameter_percent<50 || spec.diameter_percent>100)return false;
    if(spec.chain_anchor&&spec.first_manual==spec.second_manual)return false;
    if((spec.first_manual&&spec.second_manual)||(spec.first_manual&&valid_manual_pillar_key(spec.first))||
       (spec.second_manual&&valid_manual_pillar_key(spec.second))||((spec.first_manual||spec.second_manual)&&spec.joint_percent!=0))return false;
    if(spec.joint_percent==0){
        if(spec.joint_offset_um!=std::array<int,3>{0,0,0})return false;
    }else if(spec.joint_percent<20||spec.joint_percent>80||!valid_manual_pillar_key(spec.first)||!valid_manual_pillar_key(spec.second)||
        std::any_of(spec.joint_offset_um.begin(),spec.joint_offset_um.end(),[](int v){return v < -3000 || v > 3000;}))return false;
    if(spec.second<spec.first) {std::swap(spec.first,spec.second);std::swap(spec.first_height,spec.second_height);std::swap(spec.first_manual,spec.second_manual);}
    if(std::any_of(entries.begin(),entries.end(),[&](const auto& row){
        return row.first==spec.first && row.second==spec.second && row.first_height==spec.first_height && row.second_height==spec.second_height;
    }))return false;
    entries.push_back(spec);
    return true;
}

bool replace_manual_crossbrace_link(std::vector<ManualCrossbraceLink>& entries,size_t index,ManualCrossbraceLink spec)
{
    if(index>=entries.size() || entries.size()>32)return false;
    auto next=entries;
    next.erase(next.begin()+index);
    if(!add_manual_crossbrace_link(next,spec))return false;
    const auto replacement=next.back();next.pop_back();
    next.insert(next.begin()+index,replacement);
    entries.swap(next);return true;
}

bool remove_manual_root_with_dependents(std::vector<ManualCrossbraceLink>& entries,size_t root_index,
    const std::vector<CrossbraceAxisKey>& actual_axes,size_t& removed)
{
    removed=0;
    // A v6 tree must remove leaves first until chain-aware cascade validation is available.
    if(std::any_of(entries.begin(),entries.end(),[](const auto& link){return link.chain_anchor;}))return false;
    if(entries.size()>32||root_index>=entries.size()||entries[root_index].first_manual||entries[root_index].second_manual||
       actual_axes.size()!=(entries[root_index].joint_percent?2u:1u))return false;
    auto axes=actual_axes;
    std::sort(axes.begin(),axes.end());
    if(std::adjacent_find(axes.begin(),axes.end())!=axes.end()||
       std::any_of(axes.begin(),axes.end(),[](const auto& key){return !valid_manual_axis_key(key)||valid_manual_pillar_key(key);}))return false;
    std::vector<ManualCrossbraceLink> next;next.reserve(entries.size());
    size_t children=0;
    for(size_t i=0;i<entries.size();++i){
        if(i==root_index)continue;
        const auto& link=entries[i];
        if((link.first_manual&&std::binary_search(axes.begin(),axes.end(),link.first))||
           (link.second_manual&&std::binary_search(axes.begin(),axes.end(),link.second))){
            ++children;continue;
        }
        next.push_back(link);
    }
    if(!children)return false;
    entries.swap(next);removed=children+1;return true;
}

bool parse_manual_crossbrace_links(const std::string& value,std::vector<ManualCrossbraceLink>& out)
{
    if(value.empty()){out.clear();return true;}
    if(value.size()>8192)return false;
    std::istringstream in(value);in.imbue(std::locale::classic());
    std::string version;int count=0;
    if(!(in>>version>>count) || (version!="v1"&&version!="v2"&&version!="v3"&&version!="v4"&&version!="v5"&&version!="v6") || count<0 || count>32)return false;
    std::vector<ManualCrossbraceLink> parsed;
    for(int i=0;i<count;++i) {
        ManualCrossbraceLink spec;
        for(int& v:spec.first)if(!(in>>v))return false;
        for(int& v:spec.second)if(!(in>>v))return false;
        if(!(in>>spec.first_height>>spec.second_height>>spec.diameter_percent))return false;
        if(version=="v4"||version=="v5"||version=="v6"){
            if(!(in>>spec.joint_percent))return false;
            for(int& v:spec.joint_offset_um)if(!(in>>v))return false;
        }
        if(version=="v5"||version=="v6"){
            int first=0,second=0;if(!(in>>first>>second)||(first!=0&&first!=1)||(second!=0&&second!=1))return false;
            spec.first_manual=first!=0;spec.second_manual=second!=0;
        }
        if(version=="v6"){
            int chain=0;if(!(in>>chain)||(chain!=0&&chain!=1))return false;
            spec.chain_anchor=chain!=0;
        }
        if(!(spec.first<spec.second) || (version=="v1"&&(!valid_manual_pillar_key(spec.first)||!valid_manual_pillar_key(spec.second))) ||
            (version=="v2"&&!valid_manual_pillar_key(spec.first)&&!valid_manual_pillar_key(spec.second)) || !add_manual_crossbrace_link(parsed,spec))return false;
    }
    std::string extra;if(in>>extra)return false;
    out=std::move(parsed);return true;
}

std::string serialize_manual_crossbrace_links(const std::vector<ManualCrossbraceLink>& entries)
{
    if(entries.empty())return {};
    std::ostringstream out;out.imbue(std::locale::classic());
    const bool branch=std::any_of(entries.begin(),entries.end(),[](const auto& row){return !valid_manual_pillar_key(row.first)||!valid_manual_pillar_key(row.second);});
    const bool dual=std::any_of(entries.begin(),entries.end(),[](const auto& row){return !valid_manual_pillar_key(row.first)&&!valid_manual_pillar_key(row.second);});
    const bool split=std::any_of(entries.begin(),entries.end(),[](const auto& row){return row.joint_percent!=0;});
    const bool dependent=std::any_of(entries.begin(),entries.end(),[](const auto& row){return row.first_manual||row.second_manual;});
    const bool chained=std::any_of(entries.begin(),entries.end(),[](const auto& row){return row.chain_anchor;});
    out<<(chained?"v6 ":dependent?"v5 ":split?"v4 ":dual?"v3 ":branch?"v2 ":"v1 ")<<entries.size();
    for(const auto& row:entries) {
        for(int v:row.first)out<<' '<<v;
        for(int v:row.second)out<<' '<<v;
        out<<' '<<row.first_height<<' '<<row.second_height<<' '<<row.diameter_percent;
        if(split||dependent){out<<' '<<row.joint_percent;for(int v:row.joint_offset_um)out<<' '<<v;}
        if(dependent)out<<' '<<int(row.first_manual)<<' '<<int(row.second_manual);
        if(chained)out<<' '<<int(row.chain_anchor);
    }
    return out.str();
}

std::optional<SupportMember> make_manual_crossbrace(const ManualCrossbraceLink& spec,
    const SupportMember& first,const SupportMember& second,double slope_rad,double max_length,double minimum_z)
{
    std::vector<ManualCrossbraceLink> once;
    const bool branch=first.kind!=SupportMemberKind::Pillar||second.kind!=SupportMemberKind::Pillar;
    auto eligible=[](const SupportMember& m,bool manual){return manual?m.kind==SupportMemberKind::ManualCrossbridge:
        m.kind==SupportMemberKind::Pillar||m.kind==SupportMemberKind::Crossbridge;};
    if(spec.joint_percent!=0||!add_manual_crossbrace_link(once,spec) || !eligible(first,spec.first_manual)||!eligible(second,spec.second_manual)||
        crossbrace_axis_key(first.start,first.end)!=std::optional<CrossbraceAxisKey>{spec.first} ||
        crossbrace_axis_key(second.start,second.end)!=std::optional<CrossbraceAxisKey>{spec.second} ||
        !std::isfinite(slope_rad) || slope_rad<0. || slope_rad>=PI*.5 || !std::isfinite(max_length) ||
        max_length<=0. || !std::isfinite(minimum_z))return {};
    for(double r:{first.start_radius,first.end_radius,second.start_radius,second.end_radius})
        if(!std::isfinite(r) || r<=0.)return {};
    const double first_radius=std::min(first.start_radius,first.end_radius);
    const double second_radius=std::min(second.start_radius,second.end_radius);
    if(!std::isfinite(first_radius) || !std::isfinite(second_radius) || first_radius<=0. || second_radius<=0.)return {};
    const double radius=std::min(first_radius,second_radius)*double(spec.diameter_percent)*.01;
    auto anchor=[&](const SupportMember& member,int height)->std::optional<Vec3d> {
        Vec3d low=member.start,high=member.end;
        if(member.kind==SupportMemberKind::Pillar){
            if(low.z()>high.z())low.swap(high);
            if((high-low).head<2>().norm()>1.e-5)return {};
        }else{
            // Exactly the same canonical physical endpoint order as the stored
            // quantized axis key. 0% is endpoint A, 100% is endpoint B.
            const auto key=crossbrace_axis_key(low,high);if(!key||valid_manual_pillar_key(*key))return {};
            const std::array<int,3> start_key{int(std::llround(low.x()*1000.)),int(std::llround(low.y()*1000.)),int(std::llround(low.z()*1000.))};
            if(start_key!=std::array<int,3>{(*key)[0],(*key)[1],(*key)[2]})low.swap(high);
        }
        const Vec3d point=low+(double(height)/100.)*(high-low);
        if((point-low).norm()<2.*radius||(high-point).norm()<2.*radius||point.z()-radius<minimum_z)return {};
        return point;
    };
    const auto pa=anchor(first,spec.first_height),pb=anchor(second,spec.second_height);
    if(!pa || !pb)return {};
    // Return the actual downward connection for the native route query.
    Vec3d a=*pa,b=*pb;if(a.z()<b.z())a.swap(b);
    const Vec3d delta=a-b;
    const double length=delta.norm(),horizontal=delta.head<2>().norm();
    if(!std::isfinite(length) || length>max_length || horizontal<=first_radius+second_radius ||
        delta.z()<=0. || delta.z()+1.e-8<horizontal*std::tan(slope_rad))return {};
    if(branch){
        const Vec3d axis=delta/length;
        for(const auto* member:{&first,&second}){
            const Vec3d target=member->end-member->start;
            if(target.norm()<1.e-8||std::abs(axis.dot(target.normalized()))>.985)return {};
        }
    }
    return SupportMember{a,b,radius,radius,SupportMemberKind::ManualCrossbridge};
}

std::optional<std::array<SupportMember,2>> make_split_manual_crossbrace(const ManualCrossbraceLink& spec,
    const SupportMember& first,const SupportMember& second,double slope_rad,double max_length,double minimum_z)
{
    std::vector<ManualCrossbraceLink> validated;
    if(!spec.joint_percent||!add_manual_crossbrace_link(validated,spec)||
       first.kind!=SupportMemberKind::Pillar||second.kind!=SupportMemberKind::Pillar)return {};
    auto straight_spec=spec;straight_spec.joint_percent=0;straight_spec.joint_offset_um={0,0,0};
    const auto direct=make_manual_crossbrace(straight_spec,first,second,slope_rad,max_length,minimum_z);
    if(!direct)return {};
    const Vec3d offset=Vec3d(double(spec.joint_offset_um[0]),double(spec.joint_offset_um[1]),double(spec.joint_offset_um[2]))*.001;
    const Vec3d joint=direct->start+(double(spec.joint_percent)*.01)*(direct->end-direct->start)+offset;
    const double radius=direct->start_radius;
    if(!joint.allFinite()||joint.z()-radius<minimum_z)return {};
    const Vec3d upper=direct->start-joint,lower=joint-direct->end;
    const double l1=upper.norm(),l2=lower.norm();
    if(!std::isfinite(l1)||!std::isfinite(l2)||l1+l2>max_length||l1<4.*radius||l2<4.*radius||
       upper.z()<=0.||lower.z()<=0.||upper.head<2>().norm()<=radius||lower.head<2>().norm()<=radius||
       upper.z()+1.e-8<upper.head<2>().norm()*std::tan(slope_rad)||lower.z()+1.e-8<lower.head<2>().norm()*std::tan(slope_rad))return {};
    // An excessively folded or nearly vertical connection could create a
    // new long overlapping joint, instead of two useful distinct branches.
    if(upper.normalized().dot(lower.normalized())<.5||
       std::abs(upper.normalized().z())>.985||std::abs(lower.normalized().z())>.985)return {};
    const bool start_on_first=(direct->start-first.start).head<2>().norm()<1.e-5;
    const auto& top=start_on_first?first:second;const auto& bottom=start_on_first?second:first;
    auto clear_other=[&](const Vec3d& a,const Vec3d& b,const SupportMember& target){
        const double bound=radius+std::max(target.start_radius,target.end_radius)+.05;
        const double d2=member_segment_distance_sq(a,b,target.start,target.end);
        return std::isfinite(d2)&&d2>bound*bound;
    };
    if(!clear_other(direct->start,joint,bottom)||!clear_other(joint,direct->end,top))return {};
    return std::array<SupportMember,2>{SupportMember{direct->start,joint,radius,radius,SupportMemberKind::ManualCrossbridge},
        SupportMember{joint,direct->end,radius,radius,SupportMemberKind::ManualCrossbridge}};
}

ManualCrossbracePreview preview_manual_crossbrace(const ManualCrossbraceLink& spec,const SupportMember& first,
    const SupportMember& second,const IndexedMesh& model,double slope_rad,double max_length,double minimum_z,double safety_mm)
{
    ManualCrossbracePreview report;
    if(!std::isfinite(safety_mm)||safety_mm<0.)return report;
    if(spec.joint_percent){
        const auto route=make_split_manual_crossbrace(spec,first,second,slope_rad,max_length,minimum_z);
        if(!route)return report;
        report.sections.assign(route->begin(),route->end());
    }else{
        const auto route=make_manual_crossbrace(spec,first,second,slope_rad,max_length,minimum_z);
        if(!route)return report;
        report.sections.push_back(*route);
    }
    report.geometry_valid=true;report.model_clear=true;
    for(const auto& leg:report.sections){
        report.total_length_mm+=(leg.end-leg.start).norm();
        const bool clear=crossbrace_envelope_clear(model,leg.start,leg.end,leg.start_radius,safety_mm);
        report.model_clear_by_section.push_back(clear);
        report.model_clear=report.model_clear&&clear;
    }
    return report;
}

std::optional<std::vector<CrossbraceAxisKey>> actual_manual_connection_axes(const ManualCrossbraceLink& spec,
    const std::vector<SupportMember>& members,double slope_rad,double max_length,double minimum_z)
{
    if(members.size()>50000)return {};
    auto unique=[&](const CrossbraceAxisKey& key,bool manual)->const SupportMember*{
        const SupportMember* found=nullptr;
        for(const auto& member:members)if(crossbrace_axis_key(member.start,member.end)==std::optional<CrossbraceAxisKey>{key}){
            if(found)return nullptr;
            found=&member;
        }
        if(!found)return nullptr;
        const bool eligible=manual?found->kind==SupportMemberKind::ManualCrossbridge:
            found->kind==SupportMemberKind::Pillar||found->kind==SupportMemberKind::Crossbridge;
        return eligible?found:nullptr;
    };
    const auto* first=unique(spec.first,spec.first_manual);const auto* second=unique(spec.second,spec.second_manual);
    if(!first||!second)return {};
    std::vector<SupportMember> path;
    if(spec.joint_percent){
        const auto split=make_split_manual_crossbrace(spec,*first,*second,slope_rad,max_length,minimum_z);
        if(!split)return {};
        path.assign(split->begin(),split->end());
    }else{
        const auto link=make_manual_crossbrace(spec,*first,*second,slope_rad,max_length,minimum_z);
        if(!link)return {};
        path.push_back(*link);
    }
    std::vector<CrossbraceAxisKey> result;
    for(const auto& leg:path){
        const auto key=crossbrace_axis_key(leg.start,leg.end);
        if(!key||!unique(*key,true))return {};
        result.push_back(*key);
    }
    return result;
}

std::optional<std::vector<CrossbraceAxisKey>> actual_manual_root_axes(const ManualCrossbraceLink& spec,
    const std::vector<SupportMember>& members,double slope_rad,double max_length,double minimum_z)
{
    if(spec.first_manual||spec.second_manual)return {};
    return actual_manual_connection_axes(spec,members,slope_rad,max_length,minimum_z);
}

ManualSupportDependencyGraph analyze_manual_support_dependencies(const std::vector<ManualCrossbraceLink>& entries,
    const std::vector<SupportMember>& members,double slope_rad,double max_length,double minimum_z)
{
    ManualSupportDependencyGraph graph;
    if(entries.size()>32||members.size()>50000)return graph;
    graph.source_metadata=serialize_manual_crossbrace_links(entries);
    graph.parent.resize(entries.size());
    graph.output_axes.resize(entries.size());
    auto& outputs=graph.output_axes;
    bool good=true;
    for(size_t i=0;i<entries.size();++i){
        outputs[i]=actual_manual_connection_axes(entries[i],members,slope_rad,max_length,minimum_z);
        if(outputs[i])++graph.verified_outputs;else good=false;
    }
    // Every physical generated axis belongs to one and only one stored
    // request. Sharing the same predicted output is not resolved ownership.
    for(size_t i=0;i<outputs.size();++i)if(outputs[i])
        for(const auto& key:*outputs[i]){
            size_t count=0;
            for(const auto& axes:outputs)if(axes)count+=size_t(std::count(axes->begin(),axes->end(),key));
            if(count!=1)good=false;
        }
    for(size_t i=0;i<entries.size();++i){
        const auto& link=entries[i];
        if(!link.first_manual&&!link.second_manual)continue;
        if(link.first_manual==link.second_manual){good=false;continue;}
        const auto& key=link.first_manual?link.first:link.second;
        size_t count=0,owner=0;
        for(size_t j=0;j<outputs.size();++j)if(outputs[j]&&std::find(outputs[j]->begin(),outputs[j]->end(),key)!=outputs[j]->end()){
            ++count;owner=j;
        }
        if(count!=1||owner==i){good=false;continue;}
        const auto& parent=entries[owner];
        if(link.chain_anchor!=(parent.first_manual||parent.second_manual)){good=false;continue;}
        graph.parent[i]=owner;++graph.verified_edges;
    }
    for(size_t i=0;i<graph.parent.size();++i){
        size_t at=i;
        for(size_t depth=0;graph.parent[at];++depth){
            if(depth>=entries.size()){good=false;break;}
            at=*graph.parent[at];
            if(at==i){good=false;break;}
        }
    }
    graph.complete=good;return graph;
}

bool remove_manual_subtree(std::vector<ManualCrossbraceLink>& entries,size_t source_index,
    const ManualSupportDependencyGraph& graph,size_t& removed)
{
    removed=0;
    if(!graph.complete||entries.size()>32||source_index>=entries.size()||graph.parent.size()!=entries.size()||
       graph.verified_outputs!=entries.size()||graph.source_metadata!=serialize_manual_crossbrace_links(entries))return false;
    std::vector<bool> erase(entries.size(),false);erase[source_index]=true;
    for(size_t pass=0;pass<entries.size();++pass){
        bool changed=false;
        for(size_t i=0;i<entries.size();++i)if(graph.parent[i]){
            const size_t parent=*graph.parent[i];if(parent>=entries.size()||parent==i)return false;
            if(!erase[i]&&erase[parent]){erase[i]=true;changed=true;}
        }
        if(!changed)break;
    }
    const size_t count=size_t(std::count(erase.begin(),erase.end(),true));
    if(count<2)return false;
    std::vector<ManualCrossbraceLink> next;next.reserve(entries.size()-count);
    for(size_t i=0;i<entries.size();++i)if(!erase[i])next.push_back(entries[i]);
    entries.swap(next);removed=count;return true;
}

ManualSubtreeRelocationPlan plan_manual_subtree_relocation(const std::vector<ManualCrossbraceLink>& entries,size_t source_index,
    const ManualCrossbraceLink& root_proposal,const ManualSupportDependencyGraph& graph,const std::vector<SupportMember>& members,
    const IndexedMesh& model,double slope_rad,double max_length,double minimum_z,double safety_mm,bool scale_descendant_diameters,bool reanchor_external,bool reanchor_parent)
{
    ManualSubtreeRelocationPlan report;
    auto reject=[&](const char* why,size_t index){report.failure_reason=why;report.blocked_request=index+1;return report;};
    if(!graph.complete||graph.source_metadata!=serialize_manual_crossbrace_links(entries)||entries.size()>32||
       source_index>=entries.size()||members.size()>50000||graph.parent.size()!=entries.size()||
       graph.output_axes.size()!=entries.size()||graph.verified_outputs!=entries.size()||
       !std::isfinite(safety_mm)||safety_mm<0.)return reject("source graph",source_index);
    const auto& old_root=entries[source_index];
    if(scale_descendant_diameters&&(old_root.diameter_percent<50||old_root.diameter_percent>100||
       root_proposal.diameter_percent<50||root_proposal.diameter_percent>100))return reject("diameter scale range",source_index);
    const double diameter_scale=scale_descendant_diameters?double(root_proposal.diameter_percent)/old_root.diameter_percent:1.;
    std::optional<size_t> new_parent_request;
    if(reanchor_external||reanchor_parent){
        if(old_root.first_manual==old_root.second_manual||root_proposal.first_manual==root_proposal.second_manual||
           old_root.joint_percent||root_proposal.joint_percent)
            return reject("reanchor requires a single dependent rod",source_index);
        const auto& old_parent=old_root.first_manual?old_root.first:old_root.second;
        const auto& new_parent=root_proposal.first_manual?root_proposal.first:root_proposal.second;
        const auto& old_external=old_root.first_manual?old_root.second:old_root.first;
        const auto& new_external=root_proposal.first_manual?root_proposal.second:root_proposal.first;
        if((old_parent!=new_parent)!=reanchor_parent||(old_external!=new_external)!=reanchor_external||!graph.parent[source_index])
            return reject("requested reanchor identity mismatch",source_index);
        if(reanchor_parent){
            for(size_t i=0;i<entries.size();++i)if(graph.output_axes[i]&&
                 std::find(graph.output_axes[i]->begin(),graph.output_axes[i]->end(),new_parent)!=graph.output_axes[i]->end()){
                if(new_parent_request)return reject("ambiguous parent anchor",source_index);
                new_parent_request=i;
            }
            if(!new_parent_request||root_proposal.chain_anchor!=graph.parent[*new_parent_request].has_value())
                return reject("new parent provenance mismatch",source_index);
        }else if(old_root.chain_anchor!=root_proposal.chain_anchor)return reject("external reanchor changed parent provenance",source_index);
    }else if(root_proposal.first!=old_root.first||root_proposal.second!=old_root.second||
       root_proposal.first_manual!=old_root.first_manual||root_proposal.second_manual!=old_root.second_manual||
       root_proposal.chain_anchor!=old_root.chain_anchor||(root_proposal.joint_percent!=0)!=(old_root.joint_percent!=0))return reject("root identity",source_index);
    std::vector<bool> affected(entries.size(),false);affected[source_index]=true;
    for(size_t pass=0;pass<entries.size();++pass){
        bool changed=false;
        for(size_t i=0;i<entries.size();++i)if(graph.parent[i]){
            const auto p=*graph.parent[i];if(p>=entries.size()||p==i)return reject("invalid parent",i);
            if(affected[p]&&!affected[i]){affected[i]=true;changed=true;}
        }
        if(!changed)break;
    }
    if(new_parent_request&&affected[*new_parent_request])return reject("new parent is in affected subtree",source_index);
    const size_t count=size_t(std::count(affected.begin(),affected.end(),true));
    if(count<2)return reject("no descendants",source_index);
    std::vector<CrossbraceAxisKey> old_axes;
    for(size_t i=0;i<entries.size();++i)if(affected[i]){
        if(!graph.output_axes[i]||graph.output_axes[i]->empty())return reject("missing old outputs",i);
        old_axes.insert(old_axes.end(),graph.output_axes[i]->begin(),graph.output_axes[i]->end());
    }
    std::sort(old_axes.begin(),old_axes.end());
    if(std::adjacent_find(old_axes.begin(),old_axes.end())!=old_axes.end())return reject("duplicate old outputs",source_index);
    auto unique=[&](const std::vector<SupportMember>& source,const CrossbraceAxisKey& key,bool manual)->const SupportMember*{
        const SupportMember* found=nullptr;
        for(const auto& m:source)if(crossbrace_axis_key(m.start,m.end)==std::optional<CrossbraceAxisKey>{key}){
            if(found)return nullptr;
            found=&m;
        }
        if(!found)return nullptr;
        return (manual?found->kind==SupportMemberKind::ManualCrossbridge:
            found->kind==SupportMemberKind::Pillar||found->kind==SupportMemberKind::Crossbridge)?found:nullptr;
    };
    for(const auto& key:old_axes)if(!unique(members,key,true))return reject("missing actual old rod",source_index);
    std::vector<SupportMember> working;working.reserve(members.size()+64);
    for(const auto& m:members){
        const auto key=crossbrace_axis_key(m.start,m.end);
        if(!key)return reject("invalid actual axis",source_index);
        if(!std::binary_search(old_axes.begin(),old_axes.end(),*key))working.push_back(m);
    }
    struct Remap { CrossbraceAxisKey old_axis,new_axis;bool reverse=false; };
    std::vector<Remap> remaps;
    std::vector<ManualSubtreeRodPreview> preview_rods;
    auto plans=entries;std::vector<bool> done(entries.size(),false);
    size_t moved=0,rods=0,adjusted=0,scaled=0;int max_adjustment=0;
    auto is_start=[&](const SupportMember& member,const CrossbraceAxisKey& key){
        return std::array<int,3>{int(std::llround(member.start.x()*1000.)),int(std::llround(member.start.y()*1000.)),
            int(std::llround(member.start.z()*1000.))}==std::array<int,3>{key[0],key[1],key[2]};
    };
    for(size_t pass=0;pass<entries.size();++pass){
        const size_t before=moved;
        for(size_t i=0;i<entries.size();++i){
            if(!affected[i]||done[i]||(i!=source_index&&(!graph.parent[i]||!done[*graph.parent[i]])))continue;
            auto spec=i==source_index?root_proposal:entries[i];
            if(i!=source_index){
                auto& key=spec.first_manual?spec.first:spec.second;
                auto& height=spec.first_manual?spec.first_height:spec.second_height;
                auto mapped=std::find_if(remaps.begin(),remaps.end(),[&](const Remap& row){return row.old_axis==key;});
                if(mapped==remaps.end())return reject("unmapped parent",i);
                key=mapped->new_axis;if(mapped->reverse)height=100-height;
                if(scale_descendant_diameters){
                    const int new_diameter=int(std::lround(double(spec.diameter_percent)*diameter_scale));
                    if(new_diameter<50||new_diameter>100)return reject("descendant diameter exceeds range",i);
                    if(new_diameter!=spec.diameter_percent){++scaled;spec.diameter_percent=new_diameter;}
                }
            }
            // Preserve the original mapped percentage first. If the parent's
            // new geometry makes that attachment physically impossible,
            // search bounded nearby positions on the same two real anchors.
            // The selected request itself is never automatically adjusted.
            std::vector<std::pair<int,int>> shifts{{0,0}};
            if(i!=source_index){
                for(int n=1;n<=15;++n){shifts.emplace_back(n,0);shifts.emplace_back(-n,0);}
                for(int n=1;n<=8;++n){shifts.emplace_back(0,n);shifts.emplace_back(0,-n);}
                for(int a:{-8,-6,-4,-2,2,4,6,8})for(int b:{-4,-2,2,4})shifts.emplace_back(a,b);
                if(reanchor_external||reanchor_parent){
                    // Replacing an anchor can move the actual support
                    // axis much farther than the small relocation adjustment.
                    // Keep descendant anchor identities fixed, but search a
                    // bounded 5-point grid across the legal physical percentages.
                    const int on_parent=spec.first_manual?spec.first_height:spec.second_height;
                    const int on_external=spec.first_manual?spec.second_height:spec.first_height;
                    for(int pa=10;pa<=90;pa+=5)for(int ex=10;ex<=90;ex+=5){
                        const std::pair<int,int> shift{pa-on_parent,ex-on_external};
                        if(std::find(shifts.begin(),shifts.end(),shift)==shifts.end())shifts.push_back(shift);
                    }
                }
                std::stable_sort(shifts.begin()+1,shifts.end(),[](const auto& a,const auto& b){
                    // Prefer movement along the moving manual parent to
                    // changes of the stable external attachment.
                    return std::abs(a.first)+2*std::abs(a.second)<std::abs(b.first)+2*std::abs(b.second);
                });
            }
            ManualCrossbracePreview chosen;std::vector<Remap> chosen_remaps;bool accepted=false;
            const char* why="invalid candidate metadata";int chosen_adjustment=0;
            for(const auto& [parent_shift,external_shift]:shifts){
                auto candidate=spec;
                if(i!=source_index){
                    auto& on_parent=candidate.first_manual?candidate.first_height:candidate.second_height;
                    auto& on_external=candidate.first_manual?candidate.second_height:candidate.first_height;
                    on_parent+=parent_shift;on_external+=external_shift;
                }
                std::vector<ManualCrossbraceLink> normalized;
                if(!add_manual_crossbrace_link(normalized,candidate)){why="invalid candidate metadata";continue;}
                candidate=normalized.front();
                const auto* first=unique(working,candidate.first,candidate.first_manual);const auto* second=unique(working,candidate.second,candidate.second_manual);
                if(!first||!second){why="missing candidate anchor";continue;}
                auto preview=preview_manual_crossbrace(candidate,*first,*second,model,slope_rad,max_length,minimum_z,safety_mm);
                if(!preview.geometry_valid){why="native geometry limits";continue;}
                if(!preview.model_clear){why="model envelope";continue;}
                if(preview.sections.size()!=graph.output_axes[i]->size()){why="different segment count";continue;}
                std::vector<Remap> next;bool clear=true;
                for(size_t k=0;k<preview.sections.size();++k){
                    const auto& leg=preview.sections[k];
                    const auto new_axis=crossbrace_axis_key(leg.start,leg.end);
                    if(!new_axis){why="invalid candidate axis";clear=false;break;}
                    if(!manual_branch_clear(leg,working,candidate.first,candidate.second)){why="other support clearance";clear=false;break;}
                    if(std::any_of(working.begin(),working.end(),[&](const auto& m){return crossbrace_axis_key(m.start,m.end)==new_axis;})){
                        why="duplicate candidate axis";clear=false;break;}
                    const auto& old_axis=(*graph.output_axes[i])[k];const auto* old=unique(members,old_axis,true);
                    if(!old){why="old axis missing";clear=false;break;}
                    next.push_back({old_axis,*new_axis,is_start(*old,old_axis)!=is_start(leg,*new_axis)});
                }
                if(!clear)continue;
                spec=candidate;chosen=std::move(preview);chosen_remaps=std::move(next);
                chosen_adjustment=std::max(std::abs(parent_shift),std::abs(external_shift));accepted=true;break;
            }
            if(!accepted)return reject(why,i);
            if(chosen_adjustment){++adjusted;max_adjustment=std::max(max_adjustment,chosen_adjustment);}
            for(size_t k=0;k<chosen.sections.size();++k){
                const auto* previous=unique(members,(*graph.output_axes[i])[k],true);
                if(!previous)return reject("old preview axis missing",i);
                preview_rods.push_back({i,*previous,chosen.sections[k]});
            }
            remaps.insert(remaps.end(),chosen_remaps.begin(),chosen_remaps.end());
            working.insert(working.end(),chosen.sections.begin(),chosen.sections.end());
            plans[i]=spec;done[i]=true;++moved;rods+=chosen.sections.size();
        }
        if(moved==count||moved==before)break;
    }
    if(moved!=count)return reject("unresolved descendants",source_index);
    std::vector<ManualCrossbraceLink> verified;verified.reserve(plans.size());
    for(const auto& spec:plans)if(!add_manual_crossbrace_link(verified,spec))return reject("duplicate candidate request",source_index);
    if(serialize_manual_crossbrace_links(verified)==graph.source_metadata)return reject("unchanged",source_index);
    if(preview_rods.size()!=rods)return reject("incomplete preview rods",source_index);
    report.links=std::move(verified);report.moved_requests=moved;report.proposed_rods=rods;report.adjusted_descendants=adjusted;
    report.preview_rods=std::move(preview_rods);
    report.max_anchor_adjustment_percent=max_adjustment;report.scaled_descendants=scaled;report.diameter_scale=diameter_scale;report.valid=true;return report;
}

bool manual_branch_clear(const SupportMember& link,const std::vector<SupportMember>& original,
    const CrossbraceAxisKey& first,const CrossbraceAxisKey& second)
{
    if(original.size()>50000||!link.start.allFinite()||!link.end.allFinite()||!std::isfinite(link.start_radius)||link.start_radius<=0.)return false;
    size_t matched_first=0,matched_second=0;
    for(const auto& other:original){
        const auto key=crossbrace_axis_key(other.start,other.end);
        if(!key||!std::isfinite(other.start_radius)||!std::isfinite(other.end_radius)||other.start_radius<=0.||other.end_radius<=0.)return false;
        if(*key==first){++matched_first;continue;}if(*key==second){++matched_second;continue;}
        const double bound=link.start_radius+std::max(other.start_radius,other.end_radius)+.05;
        const Vec3d lo=(link.start.cwiseMin(link.end).array()-bound).matrix(),hi=(link.start.cwiseMax(link.end).array()+bound).matrix();
        if((other.start.cwiseMax(other.end).array()<lo.array()).any()||(other.start.cwiseMin(other.end).array()>hi.array()).any())continue;
        const double d2=member_segment_distance_sq(link.start,link.end,other.start,other.end);
        if(!std::isfinite(d2)||d2<=bound*bound)return false;
    }
    return matched_first==1&&matched_second==1;
}

ManualDependentRelocationPreview preview_manual_dependent_relocation(const ManualCrossbraceLink& current,
    const ManualCrossbraceLink& proposed,const std::vector<SupportMember>& members,const IndexedMesh& model,
    double slope_rad,double max_length,double minimum_z,double safety_mm)
{
    ManualDependentRelocationPreview result;
    if(members.size()>50000||current.first_manual==current.second_manual||proposed.first_manual==proposed.second_manual||
       current.joint_percent||proposed.joint_percent)return result;
    auto resolve=[&](const CrossbraceAxisKey& key,bool manual)->const SupportMember*{
        const SupportMember* found=nullptr;
        for(const auto& m:members)if(crossbrace_axis_key(m.start,m.end)==std::optional<CrossbraceAxisKey>{key}){
            if(found)return nullptr;found=&m;
        }
        if(!found)return nullptr;
        return (manual?found->kind==SupportMemberKind::ManualCrossbridge:
            found->kind==SupportMemberKind::Pillar||found->kind==SupportMemberKind::Crossbridge)?found:nullptr;
    };
    const auto* first=resolve(current.first,current.first_manual);
    const auto* second=resolve(current.second,current.second_manual);
    if(!first||!second)return result;
    const auto old=make_manual_crossbrace(current,*first,*second,slope_rad,max_length,minimum_z);
    if(!old)return result;
    result.old_axis=crossbrace_axis_key(old->start,old->end);
    if(!result.old_axis)return result;
    const auto* old_actual=resolve(*result.old_axis,true);
    if(!old_actual)return result;
    if((old_actual->start-old->start).norm()>1.e-6||(old_actual->end-old->end).norm()>1.e-6||
       std::abs(old_actual->start_radius-old->start_radius)>1.e-6||std::abs(old_actual->end_radius-old->end_radius)>1.e-6)return result;
    result.source_verified=true;
    if(proposed.first==*result.old_axis||proposed.second==*result.old_axis)return result;
    first=resolve(proposed.first,proposed.first_manual);second=resolve(proposed.second,proposed.second_manual);
    if(!first||!second)return result;
    result.proposed=preview_manual_crossbrace(proposed,*first,*second,model,slope_rad,max_length,minimum_z,safety_mm);
    if(!result.proposed.geometry_valid||result.proposed.sections.size()!=1)return result;
    const auto& leg=result.proposed.sections.front();
    result.new_axis=crossbrace_axis_key(leg.start,leg.end);
    if(!result.new_axis)return result;
    std::vector<SupportMember> others;others.reserve(members.size()-1);
    for(const auto& m:members)if(&m!=old_actual)others.push_back(m);
    result.other_members_clear=manual_branch_clear(leg,others,proposed.first,proposed.second);
    return result;
}

bool add_manual_crossbrace_series(std::vector<ManualCrossbraceLink>& entries,ManualCrossbraceLink base,
    const SupportMember& first,const SupportMember& second,const IndexedMesh& model,
    int count,int step,double slope_rad,double max_length,double minimum_z,double safety_mm)
{
    if(base.joint_percent!=0||first.kind!=SupportMemberKind::Pillar||second.kind!=SupportMemberKind::Pillar||count<2 || count>5 || step < -40 || step > 40 || std::abs(step)<2 ||
       base.first_height<10 || base.first_height>90 || base.second_height<10 || base.second_height>90 ||
       entries.size()>32 || entries.size()+size_t(count)>32 || !std::isfinite(safety_mm) || safety_mm<0.)return false;
    auto next=entries;
    std::vector<SupportMember> actual;
    actual.reserve(size_t(count)+entries.size());
    // Existing manual connections on this same pillar pair must not be
    // duplicated or overlapped by a new series.
    for(const auto& existing:entries) {
        if(existing.joint_percent!=0&&((existing.first==base.first&&existing.second==base.second)||(existing.first==base.second&&existing.second==base.first)))return false;
        std::optional<SupportMember> link;
        if(existing.first==base.first && existing.second==base.second)
            link=make_manual_crossbrace(existing,first,second,slope_rad,max_length,minimum_z);
        else if(existing.first==base.second && existing.second==base.first)
            link=make_manual_crossbrace(existing,second,first,slope_rad,max_length,minimum_z);
        if(link)actual.push_back(*link);
    }
    for(int n=0;n<count;++n) {
        auto spec=base;
        spec.first_height+=n*step;spec.second_height+=n*step;
        if(!add_manual_crossbrace_link(next,spec))return false;
        auto link=make_manual_crossbrace(spec,first,second,slope_rad,max_length,minimum_z);
        if(!link || !crossbrace_envelope_clear(model,link->start,link->end,link->start_radius,safety_mm))return false;
        for(const auto& other:actual) {
            const double distance=std::sqrt(member_segment_distance_sq(link->start,link->end,other.start,other.end));
            if(!std::isfinite(distance) || distance<=link->start_radius+other.start_radius+.05)return false;
        }
        actual.push_back(*link);
    }
    entries.swap(next);return true;
}

// Two physical endpoint rings, four generators and the actual axis.
// Wire geometry is an inspection aid, not a substitute for the merged mesh.
std::vector<Vec3d> support_member_outline(const SupportMember& member)
{
    const Vec3d delta=member.end-member.start;
    const double length=delta.norm();
    if(!member.start.allFinite() || !member.end.allFinite() || !std::isfinite(length) || length<=1e-9 ||
        member.start.cwiseAbs().maxCoeff()>1.e7 || member.end.cwiseAbs().maxCoeff()>1.e7 ||
        !std::isfinite(member.start_radius) || !std::isfinite(member.end_radius) ||
        member.start_radius<=0. || member.end_radius<=0. ||
        member.start_radius>1.e7 || member.end_radius>1.e7)return {};
    const Vec3d axis=delta/length,u=axis.unitOrthogonal(),v=axis.cross(u);
    std::vector<Vec3d> lines;
    lines.reserve(74);
    auto line=[&](const Vec3d& a,const Vec3d& b){lines.push_back(a);lines.push_back(b);};
    auto direction=[&](int i)->Vec3d {
        const double a=2.*PI*double(i)/16.;
        if(member.square&&member.kind==SupportMemberKind::Pillar){
            const double x=std::cos(a),y=std::sin(a),den=std::max(std::abs(x),std::abs(y));
            return Vec3d(x/den,y/den,0.);
        }
        return std::cos(a)*u+std::sin(a)*v;
    };
    for(int i=0;i<16;++i) {
        const Vec3d a=direction(i),b=direction(i+1);
        line(member.start+member.start_radius*a,member.start+member.start_radius*b);
        line(member.end+member.end_radius*a,member.end+member.end_radius*b);
        if(i%4==0)line(member.start+member.start_radius*a,member.end+member.end_radius*a);
    }
    line(member.start,member.end);
    return lines;
}

SupportMemberClearanceReport assess_support_member_clearance(
    const std::vector<SupportMember>& members, size_t pair_limit)
{
    SupportMemberClearanceReport out;
    out.evaluated = true;
    out.members = members.size();
    if (members.size() > 250000) { out.limited=true; return out; }
    struct Bounds { size_t index; Vec3d lo, hi; double length, max_r, min_r; };
    std::vector<Bounds> bounds;
    bounds.reserve(members.size());
    std::vector<int> rows(members.size(),-1);
    for (size_t i=0; i<members.size(); ++i) {
        const auto& m=members[i];
        switch(m.kind) {
            case SupportMemberKind::Pillar: ++out.pillars; break;
            case SupportMemberKind::Bridge: ++out.bridges; break;
            case SupportMemberKind::Crossbridge: ++out.crossbridges; break;
            case SupportMemberKind::TaperedBridge: ++out.tapered_bridges; break;
            case SupportMemberKind::ManualCrossbridge: ++out.manual_crossbridges; break;
        }
        const double len=(m.end-m.start).norm();
        if (!m.start.allFinite() || !m.end.allFinite() || !std::isfinite(len) || len<=1e-9 ||
            !std::isfinite(m.start_radius) || !std::isfinite(m.end_radius) ||
            m.start_radius<=0. || m.end_radius<=0.) { ++out.invalid_members; continue; }
        const double r=std::max(m.start_radius,m.end_radius)*(m.square?std::sqrt(2.):1.);
        const Vec3d lo=(m.start.cwiseMin(m.end).array()-r).matrix();
        const Vec3d hi=(m.start.cwiseMax(m.end).array()+r).matrix();
        if (!lo.allFinite() || !hi.allFinite()) { ++out.invalid_members; continue; }
        bounds.push_back({i,lo,hi,len,r,std::min(m.start_radius,m.end_radius)});
        if(out.inspections.size()<500 && m.start.cwiseAbs().maxCoeff()<=1.e7 &&
            m.end.cwiseAbs().maxCoeff()<=1.e7 && r<=1.e7) {
            rows[i]=int(out.inspections.size());
            out.inspections.push_back({i,m,0,0});
        }
    }
    out.valid_members=bounds.size();
    std::sort(bounds.begin(),bounds.end(),[](const Bounds& a,const Bounds& b){
        return a.lo.x() < b.lo.x() || (a.lo.x()==b.lo.x() && a.index<b.index);
    });
    for (size_t i=0;i<bounds.size();++i) {
        const auto& a=bounds[i];
        const auto& ma=members[a.index];
        for (size_t j=i+1;j<bounds.size() && bounds[j].lo.x()<=a.hi.x();++j) {
            if (out.candidate_pairs>=pair_limit) { out.limited=true; return out; }
            ++out.candidate_pairs; // includes rejected yz spans: cap real sweep work
            const auto& b=bounds[j];
            if (a.hi.y()<b.lo.y() || b.hi.y()<a.lo.y() ||
                a.hi.z()<b.lo.z() || b.hi.z()<a.lo.z()) continue;
            const auto& mb=members[b.index];
            const double envelope=a.max_r+b.max_r;
            if (member_segment_distance_sq(ma.start,ma.end,mb.start,mb.end) >= envelope*envelope)
                continue;
            // Only classify a potential body overlap when the clearance
            // remains low after trimming BOTH members by a full joint
            // envelope. Short or taper-only pairs remain end/envelope
            // candidates, not asserted collisions.
            const double radius=a.min_r+b.min_r;
            if (a.length>2*envelope && b.length>2*envelope) {
                const Vec3d da=(ma.end-ma.start)*(envelope/a.length);
                const Vec3d db=(mb.end-mb.start)*(envelope/b.length);
                if (member_segment_distance_sq(ma.start+da,ma.end-da,
                    mb.start+db,mb.end-db)<radius*radius) {
                    ++out.body_proximity_pairs;
                    if(rows[a.index]>=0)++out.inspections[size_t(rows[a.index])].body_pairs;
                    if(rows[b.index]>=0)++out.inspections[size_t(rows[b.index])].body_pairs;
                    continue;
                }
            }
            ++out.end_region_pairs;
            if(rows[a.index]>=0)++out.inspections[size_t(rows[a.index])].end_pairs;
            if(rows[b.index]>=0)++out.inspections[size_t(rows[b.index])].end_pairs;
        }
    }
    return out;
}

WallThicknessReport assess_wall_thickness(const indexed_triangle_set& mesh,
    double threshold_mm, size_t sample_limit)
{
    WallThicknessReport out;
    out.threshold_mm=threshold_mm;
    out.faces=mesh.indices.size();
    if (!std::isfinite(threshold_mm) || threshold_mm<=0. || mesh.indices.empty() || mesh.vertices.empty()) {
        out.geometry_unavailable=true;
        return out;
    }
    // An invalid index/non-finite coordinate must not enter the BVH.
    // Large meshes are explicitly unavailable rather than silently simplified.
    if (mesh.indices.size()>1000000 || mesh.vertices.size()>1000000) {
        out.geometry_unavailable=true; out.limited=true; return out;
    }
    for (const auto& v : mesh.vertices)
        if (!v.allFinite()) ++out.invalid_vertices;
    for (const auto& f : mesh.indices)
        for (int k=0;k<3;++k)
            if (f[k]<0 || size_t(f[k])>=mesh.vertices.size()) ++out.invalid_indices;
    if (out.invalid_indices || out.invalid_vertices) {
        out.geometry_unavailable=true;
        return out;
    }

    out.evaluated=true;
    const size_t possible=mesh.indices.size()*4;
    const size_t n=std::min({possible,sample_limit,size_t(40000)});
    out.limited=n<possible;
    if (!n) return out;
    const IndexedMesh index(mesh);
    const std::array<Vec3d,4> weights{Vec3d(1./3.,1./3.,1./3.),Vec3d(.6,.2,.2),
        Vec3d(.2,.6,.2),Vec3d(.2,.2,.6)};
    // Four interior barycentric positions per face, deterministically
    // stratified across the full face index range when limited.
    struct Measurement { size_t face; Vec3d p; double thickness; bool valid; };
    std::vector<Measurement> results(n);
    ccr::for_each(size_t(0),n,[&](size_t i) {
        const size_t sample=size_t((uint64_t(i)*uint64_t(possible))/uint64_t(n));
        const size_t face=sample/4;
        auto& result=results[i];
        result.face=face;
        result.valid=false;
        const auto& f=mesh.indices[face];
        const Vec3d a=mesh.vertices[f[0]].cast<double>(), b=mesh.vertices[f[1]].cast<double>(),
                    c=mesh.vertices[f[2]].cast<double>();
        Vec3d normal=(b-a).cross(c-a);
        const double norm=normal.norm();
        if (!std::isfinite(norm) || norm<=1e-12) return;
        const Vec3d dir=-normal/norm;
        const Vec3d& w=weights[sample%4];
        const Vec3d p=w.x()*a+w.y()*b+w.z()*c;
        const double eps=std::max(1e-6,4.*std::numeric_limits<float>::epsilon()*
            std::max(1.,p.cwiseAbs().maxCoeff()));
        // Distances below numerical resolution remain unknown, never safe.
        if (eps>threshold_mm*0.01) return;
        const auto forward=index.query_ray_hit(p+eps*dir,dir);
        if (!forward.is_hit() || forward.face()==int(face) || !std::isfinite(forward.distance()) ||
            forward.distance()<=eps || !forward.normal().allFinite() || forward.normal().dot(dir)<=0.1) return;
        const Vec3d q=forward.position();
        const auto reverse=index.query_ray_hit(q-eps*dir,-dir);
        if (!reverse.is_hit() || reverse.face()==forward.face() || !std::isfinite(reverse.distance()) ||
            reverse.distance()<=eps || !reverse.normal().allFinite() || reverse.normal().dot(-dir)<=0.1 ||
            (reverse.position()-p).norm()>std::max(1e-4,eps*8.)) return;
        result.p=p;
        result.thickness=forward.distance()+eps;
        result.valid=std::isfinite(result.thickness);
    });
    size_t last_face=mesh.indices.size();
    out.samples=n;
    for (const auto& r:results) {
        if (r.face!=last_face) { ++out.sampled_faces; last_face=r.face; }
        if (!r.valid) { ++out.uncertain; continue; }
        if (!out.measured || r.thickness<out.min_measured_mm) out.min_measured_mm=r.thickness;
        ++out.measured;
        if (r.thickness>=threshold_mm) continue;
        ++out.thin;
        // Keep at most 100 smallest risk samples for inspection.
        WallThicknessFinding finding{r.face,r.p,r.thickness};
        if (out.findings.size()<100) out.findings.push_back(finding);
        else {
            auto worst=std::max_element(out.findings.begin(),out.findings.end(),
                [](const auto& x,const auto& y){ return x.thickness_mm<y.thickness_mm; });
            if (finding.thickness_mm<worst->thickness_mm) *worst=finding;
        }
    }
    std::stable_sort(out.findings.begin(),out.findings.end(),
        [](const auto& a,const auto& b){ return a.thickness_mm<b.thickness_mm; });
    // For visualization, distribute the available marker budget over the
    // full ordered thin-sample sequence rather than showing only the
    // first (or the thinnest 100) closely clustered samples. Unknown and
    // above-threshold regions are never marked as safe.
    const size_t marker_count=std::min(out.thin,size_t(2000));
    out.risk_markers.reserve(marker_count);
    size_t rank=0,next=0;
    for (const auto& r:results) {
        if (!r.valid || r.thickness>=threshold_mm) continue;
        if (next<marker_count && rank==size_t(uint64_t(next)*uint64_t(out.thin)/uint64_t(marker_count))) {
            out.risk_markers.push_back({r.face,r.p,r.thickness});
            ++next;
        }
        ++rank;
    }
    return out;
}

SupportQualityReport assess_support_quality(const IndexedMesh &mesh, const SupportPoints &points,
    const std::vector<Vec3f> &support_vertices, double allowed_penetration_mm)
{
    SupportQualityReport result;
    result.contacts = points.size();
    if (mesh.indices().empty() || mesh.vertices().empty()) {
        result.invalid_contacts = points.size();
        return result;
    }
    if (!std::isfinite(allowed_penetration_mm) || allowed_penetration_mm < 0.)
        allowed_penetration_mm = 0.;
    constexpr double contact_tolerance = 0.15;
    std::vector<bool> valid(points.size(), false), flagged(points.size(), false);
    double max_radius = 0.;
    for (size_t i = 0; i < points.size(); ++i) {
        const auto &p = points[i];
        if (!p.pos.allFinite() || !std::isfinite(p.head_front_radius) ||
            p.head_front_radius <= 0.f || p.pos.cwiseAbs().maxCoeff() > 1e7f ||
            p.head_front_radius > 100.f) {
            ++result.invalid_contacts;
            flagged[i] = true;
            continue;
        }
        valid[i] = true;
        max_radius = std::max(max_radius, double(p.head_front_radius));
        int face = -1;
        Vec3d closest = Vec3d::Zero();
        const Vec3d pos = p.pos.cast<double>();
        const double sq = mesh.squared_distance(pos, face, closest);
        if (!std::isfinite(sq) || sq < 0. || face < 0 || size_t(face) >= mesh.indices().size()) {
            ++result.invalid_contacts;
            flagged[i] = true;
            valid[i] = false;
            continue;
        }
        const double distance = std::sqrt(sq);
        result.worst_surface_distance_mm = std::max(result.worst_surface_distance_mm, distance);
        const Vec3d n = mesh.normal_by_face_id(face);
        // Nearest oriented face is a local sign hint, not a guarantee on an open mesh.
        const double signed_side = n.allFinite() ? (pos-closest).dot(n) : 0.;
        if (distance > contact_tolerance + double(p.head_front_radius) && signed_side >= 0.) {
            ++result.detached_contacts;
            flagged[i] = true;
        } else if (distance > allowed_penetration_mm + contact_tolerance && signed_side < 0.) {
            ++result.deep_contacts;
            flagged[i] = true;
        }
    }

    // Spatial grid limits most overlap comparisons to nearby contacts.
    // Bound pathological duplicates rather than freezing the user's UI.
    using Cell = std::array<int64_t, 3>;
    std::map<Cell, std::vector<size_t>> buckets;
    const double cell_size = std::max(0.1, 2. * max_radius);
    constexpr size_t comparison_limit = 2000000;
    size_t comparisons = 0;
    for (size_t i = 0; i < points.size() && !result.overlap_scan_limited; ++i) {
        if (!valid[i]) continue;
        const Vec3d pos = points[i].pos.cast<double>();
        Cell cell{};
        for (int a=0; a<3; ++a) cell[a] = int64_t(std::floor(pos[a]/cell_size));
        for (int dx=-1; dx<=1 && !result.overlap_scan_limited; ++dx)
            for (int dy=-1; dy<=1 && !result.overlap_scan_limited; ++dy)
                for (int dz=-1; dz<=1 && !result.overlap_scan_limited; ++dz) {
                    const Cell adjacent{cell[0]+dx, cell[1]+dy, cell[2]+dz};
                    const auto it = buckets.find(adjacent);
                    if (it == buckets.end()) continue;
                    for (size_t j : it->second) {
                        if (++comparisons > comparison_limit) { result.overlap_scan_limited = true; break; }
                        const double r = double(points[i].head_front_radius) + double(points[j].head_front_radius);
                        if ((pos - points[j].pos.cast<double>()).squaredNorm() < r*r) {
                            ++result.overlapping_pairs;
                            flagged[i] = flagged[j] = true;
                        }
                    }
                }
        buckets[cell].push_back(i);
    }
    for (size_t i=0; i<flagged.size(); ++i) {
        if(flagged[i] && result.suspect_contact_indices.size()<16)
            result.suspect_contact_indices.push_back(i);
        const auto& pos=points[i].pos;
        if(!pos.allFinite() || pos.cwiseAbs().maxCoeff()>1e7f)continue;
        auto& markers=flagged[i]?result.flagged_contact_markers:result.unflagged_contact_markers;
        if(markers.size()<1000)markers.push_back(pos.cast<double>());
    }

    // Flag only deep samples beyond the permitted tip contact zone, using
    // two independent inside rays to reduce edge/concavity false positives.
    constexpr size_t sample_limit = 4096;
    const size_t count = std::min(sample_limit, support_vertices.size());
    const double depth_limit = allowed_penetration_mm + max_radius + 0.2;
    const Vec3d ray_a = Vec3d(1., 0.371, 0.593).normalized();
    const Vec3d ray_b = Vec3d(-0.283, 1., 0.419).normalized();
    for (size_t k=0; k<count; ++k) {
        const size_t v = count == 1 ? 0 :
            std::min(support_vertices.size()-1, size_t(double(k)*double(support_vertices.size()-1)/double(count-1)));
        const Vec3d p = support_vertices[v].cast<double>();
        if (!p.allFinite()) continue;
        ++result.sampled_vertices;
        const double sq = mesh.squared_distance(p);
        if (!std::isfinite(sq) || sq <= depth_limit*depth_limit) continue;
        const auto a = mesh.query_ray_hit(p, ray_a);
        if (!a.is_inside()) continue;
        const auto b = mesh.query_ray_hit(p, ray_b);
        if (b.is_inside()) ++result.suspected_penetrating_vertices;
    }
    return result;
}

static bool point_on_edge(const Vec3d& p, const Vec3d& e1, const Vec3d& e2,
                          double eps = 0.05)
{
    using Line3D = Eigen::ParametrizedLine<double, 3>;

    auto line = Line3D::Through(e1, e2);
    double d = line.distance(p);
    return std::abs(d) < eps;
}

PointSet normals(const PointSet& points,
                 const IndexedMesh& mesh,
                 double eps,
                 std::function<void()> thr, // throw on cancel
                 const std::vector<unsigned>& pt_indices)
{
    if (points.rows() == 0 || mesh.vertices().empty() || mesh.indices().empty())
        return {};

    std::vector<unsigned> range = pt_indices;
    if (range.empty()) {
        range.resize(size_t(points.rows()), 0);
        std::iota(range.begin(), range.end(), 0);
    }

    PointSet ret(range.size(), 3);

    //    for (size_t ridx = 0; ridx < range.size(); ++ridx)
    ccr::for_each(size_t(0), range.size(),
        [&ret, &mesh, &points, thr, eps, &range](size_t ridx) {
            thr();
            unsigned el = range[ridx];
            auto  eidx   = Eigen::Index(el);
            int   faceid = 0;
            Vec3d p;

            mesh.squared_distance(points.row(eidx), faceid, p);

            auto trindex = mesh.indices(faceid);

            const Vec3d &p1 = mesh.vertices(trindex(0)).cast<double>();
            const Vec3d &p2 = mesh.vertices(trindex(1)).cast<double>();
            const Vec3d &p3 = mesh.vertices(trindex(2)).cast<double>();

            // We should check if the point lies on an edge of the hosting
            // triangle. If it does then all the other triangles using the
            // same two points have to be searched and the final normal should
            // be some kind of aggregation of the participating triangle
            // normals. We should also consider the cases where the support
            // point lies right on a vertex of its triangle. The procedure is
            // the same, get the neighbor triangles and calculate an average
            // normal.

            // mark the vertex indices of the edge. ia and ib marks and edge
            // ic will mark a single vertex.
            int ia = -1, ib = -1, ic = -1;

            if (std::abs((p - p1).norm()) < eps) {
                ic = trindex(0);
            } else if (std::abs((p - p2).norm()) < eps) {
                ic = trindex(1);
            } else if (std::abs((p - p3).norm()) < eps) {
                ic = trindex(2);
            } else if (point_on_edge(p, p1, p2, eps)) {
                ia = trindex(0);
                ib = trindex(1);
            } else if (point_on_edge(p, p2, p3, eps)) {
                ia = trindex(1);
                ib = trindex(2);
            } else if (point_on_edge(p, p1, p3, eps)) {
                ia = trindex(0);
                ib = trindex(2);
            }

            // vector for the neigboring triangles including the detected one.
            std::vector<size_t> neigh;
            if (ic >= 0) { // The point is right on a vertex of the triangle
                for (size_t n = 0; n < mesh.indices().size(); ++n) {
                    thr();
                    Vec3i32 ni = mesh.indices(n);
                    if ((ni(X) == ic || ni(Y) == ic || ni(Z) == ic))
                        neigh.emplace_back(n);
                }
            } else if (ia >= 0 && ib >= 0) { // the point is on and edge
                // now get all the neigboring triangles
                for (size_t n = 0; n < mesh.indices().size(); ++n) {
                    thr();
                    Vec3i32 ni = mesh.indices(n);
                    if ((ni(X) == ia || ni(Y) == ia || ni(Z) == ia) &&
                        (ni(X) == ib || ni(Y) == ib || ni(Z) == ib))
                        neigh.emplace_back(n);
                }
            }

            // Calculate the normals for the neighboring triangles
            std::vector<Vec3d> neighnorms;
            neighnorms.reserve(neigh.size());
            for (size_t &tri_id : neigh)
                neighnorms.emplace_back(mesh.normal_by_face_id(tri_id));

            // Throw out duplicates. They would cause trouble with summing. We
            // will use std::unique which works on sorted ranges. We will sort
            // by the coefficient-wise sum of the normals. It should force the
            // same elements to be consecutive.
            std::sort(neighnorms.begin(), neighnorms.end(),
                      [](const Vec3d &v1, const Vec3d &v2) {
                          return v1.sum() < v2.sum();
                      });

            auto lend = std::unique(neighnorms.begin(), neighnorms.end(),
                                    [](const Vec3d &n1, const Vec3d &n2) {
                                        // Compare normals for equivalence.
                                        // This is controvers stuff.
                                        auto deq = [](double a, double b) {
                                            return std::abs(a - b) < 1e-3;
                                        };
                                        return deq(n1(X), n2(X)) &&
                                               deq(n1(Y), n2(Y)) &&
                                               deq(n1(Z), n2(Z));
                                    });

            if (!neighnorms.empty()) { // there were neighbors to count with
                // sum up the normals and then normalize the result again.
                // This unification seems to be enough.
                Vec3d sumnorm(0, 0, 0);
                sumnorm = std::accumulate(neighnorms.begin(), lend, sumnorm);
                sumnorm.normalize();
                ret.row(long(ridx)) = sumnorm;
            } else { // point lies safely within its triangle
                Eigen::Vector3d U   = p2 - p1;
                Eigen::Vector3d V   = p3 - p1;
                ret.row(long(ridx)) = U.cross(V).normalized();
            }
        });

    return ret;
}

}} // namespace Slic3r::sla
