#ifndef SLIC3R_SLA_SUPPORT_BRUSH_HPP
#define SLIC3R_SLA_SUPPORT_BRUSH_HPP

#include <algorithm>
#include <array>
#include <cmath>
#include <deque>
#include <set>
#include <map>
#include <cstdint>
#include <Eigen/Geometry>
#include "libslic3r/TriangleMesh.hpp"
#include "IndexedMesh.hpp"
#include "SupportPoint.hpp"
#include "libslic3r/Geometry.hpp"

namespace Slic3r::sla {

// The viewport supplies an actual raycast contact in model coordinates.
// Distances are evaluated in physical print millimeters, including model
// scale and orientation. Existing point metadata stays unchanged.
inline bool support_brush_add(SupportPoints& points, const Vec3d& model_pos,
    const Transform3d& to_print, double spacing, double radius)
{
    if (!model_pos.allFinite() || !to_print.matrix().allFinite() ||
        !std::isfinite(spacing) || spacing <= 0. || !std::isfinite(radius) || radius <= 0.)
        return false;
    const Vec3d pos = to_print * model_pos;
    if (!pos.allFinite()) return false;
    for (const auto& point : points) {
        const double limit = std::max(spacing, radius + double(point.head_front_radius));
        if ((to_print * point.pos.cast<double>() - pos).squaredNorm() < limit * limit)
            return false;
    }
    points.emplace_back(model_pos.cast<float>(), float(radius), false);
    return true;
}

// Atomic batch equivalent of repeatedly invoking support_brush_add, but
// physical spatial buckets avoid comparisons against distant manual tips.
// A candidate is checked against existing *stored float* contacts, including
// previously accepted points in original order, exactly as the single add.
struct SupportBrushBatchResult {size_t added=0,comparisons=0;bool invalid=false,limited=false;};
inline SupportBrushBatchResult support_brush_add_batch(SupportPoints& points,
    const std::vector<Vec3d>& candidates,const Transform3d& to_print,double spacing,double radius,
    size_t comparison_limit=8000000)
{
    SupportBrushBatchResult out;
    if(!to_print.matrix().allFinite()||!std::isfinite(spacing)||spacing<.2||spacing>30.||
       !std::isfinite(radius)||radius<=0.||radius>100.){out.invalid=true;return out;}
    if(points.size()>200000||candidates.size()>2048){out.limited=true;return out;}
    double max_radius=std::max(radius,double(float(radius)));
    for(const auto& p:points) {
        if(!p.pos.allFinite()||!std::isfinite(p.head_front_radius)||p.head_front_radius<=0.f||p.head_front_radius>100.f) {
            out.invalid=true;return out;
        }
        max_radius=std::max(max_radius,double(p.head_front_radius));
    }
    // A collision distance is never greater than this pitch, so only the
    // current and 26 neighboring cells can contain conflicting contacts.
    const double pitch=std::max(spacing,radius+max_radius)*(1.+1e-12);
    using Cell=std::array<int64_t,3>;
    auto key=[&](const Vec3d& p){Cell c{};for(int k=0;k<3;++k)c[k]=int64_t(std::floor(p[k]/pitch));return c;};
    auto valid=[](const Vec3d& p){return p.allFinite()&&p.cwiseAbs().maxCoeff()<=1e6;};
    std::map<Cell,std::vector<size_t>> grid;
    std::vector<Vec3d> physical;physical.reserve(points.size()+candidates.size());
    SupportPoints working=points;working.reserve(points.size()+candidates.size());
    for(size_t i=0;i<points.size();++i) {
        const Vec3d p=to_print*points[i].pos.cast<double>();
        if(!valid(p)){out.invalid=true;return out;}
        physical.push_back(p);grid[key(p)].push_back(i);
    }
    for(const auto& local:candidates) {
        const Vec3d pos=to_print*local;
        if(!local.allFinite()||!valid(pos)){out.invalid=true;out.added=0;return out;}
        const Cell c=key(pos);bool conflict=false;
        for(int dx=-1;dx<=1&&!conflict;++dx)for(int dy=-1;dy<=1&&!conflict;++dy)for(int dz=-1;dz<=1&&!conflict;++dz) {
            const auto it=grid.find({c[0]+dx,c[1]+dy,c[2]+dz});
            if(it==grid.end())continue;
            for(size_t i:it->second) {
                if(out.comparisons>=comparison_limit){out.limited=true;out.added=0;return out;}
                ++out.comparisons;
                const double limit=std::max(spacing,radius+double(working[i].head_front_radius));
                if((physical[i]-pos).squaredNorm()<limit*limit){conflict=true;break;}
            }
        }
        if(conflict)continue;
        const Vec3f stored=local.cast<float>();const float stored_radius=float(radius);
        const Vec3d stored_pos=to_print*stored.cast<double>();
        if(!stored.allFinite()||!std::isfinite(stored_radius)||!valid(stored_pos)){out.invalid=true;out.added=0;return out;}
        const size_t index=working.size();
        working.emplace_back(stored,stored_radius,false);physical.push_back(stored_pos);grid[key(stored_pos)].push_back(index);
        ++out.added;
    }
    points.swap(working);return out;
}

template<class Visible>
size_t support_brush_erase(SupportPoints& points, const Vec3d& model_pos,
    const Transform3d& to_print, double radius, Visible&& visible)
{
    if (!model_pos.allFinite() || !to_print.matrix().allFinite() ||
        !std::isfinite(radius) || radius <= 0. || points.size() <= 1)
        return 0;
    const Vec3d pos = to_print * model_pos;
    if (!pos.allFinite()) return 0;
    size_t removed = 0;
    const size_t max_removed = points.size() - 1; // use explicit clear/disable for all
    const auto end = std::remove_if(points.begin(), points.end(), [&](const SupportPoint& p) {
        if (removed >= max_removed ||
            (to_print * p.pos.cast<double>() - pos).squaredNorm() > radius * radius || !visible(p))
            return false;
        ++removed;
        return true;
    });
    points.erase(end, points.end());
    return removed;
}

// Transform a selected set of real contacts about its physical print-space centroid.
// Snap only within a small distance and to a similarly oriented surface.
// An invalid target rejects the whole edit; untouched points and metadata
// are preserved. The BVH belongs to the actual native print mesh.
inline std::optional<SupportPoints> transform_support_contacts(
    const IndexedMesh& mesh, const SupportPoints& points, const std::vector<size_t>& selection,
    const Transform3d& to_print, const Vec3d& delta, double degrees, const Vec3d& axis, double scale)
{
    constexpr double snap = .25;
    if (points.empty() || selection.empty() || selection.size() > 500 ||
        points.size() > 2000000 / selection.size() || mesh.indices().empty() ||
        !delta.allFinite() || delta.cwiseAbs().maxCoeff() > 100. ||
        !std::isfinite(degrees) || std::abs(degrees)>180. || !axis.allFinite() || !std::isfinite(axis.squaredNorm()) || axis.squaredNorm()<1e-10 ||
        !std::isfinite(scale) || scale<.25 || scale>4. ||
        ((std::abs(degrees)>1e-8||std::abs(scale-1.)>1e-8)&&selection.size()<2) ||
        (delta.squaredNorm()<1e-8&&std::abs(degrees)<1e-8&&std::abs(scale-1.)<1e-8) || !to_print.matrix().allFinite() ||
        std::abs(to_print.linear().determinant()) < 1e-10) return {};
    const Transform3d inverse = to_print.inverse();
    if (!inverse.matrix().allFinite()) return {};
    std::vector<bool> selected(points.size(), false);
    for (size_t i : selection) {
        if (i >= points.size() || selected[i]) return {};
        selected[i] = true;
    }
    SupportPoints result = points;
    std::vector<Vec3d> physical;
    physical.reserve(points.size());
    for (const auto& p : points) {
        const Vec3d pos = to_print * p.pos.cast<double>();
        if (!pos.allFinite() || !std::isfinite(p.head_front_radius) || p.head_front_radius <= 0.f) return {};
        physical.push_back(pos);
    }
    Vec3d center=Vec3d::Zero();
    for(size_t i:selection)center+=physical[i];
    center/=double(selection.size());
    const Eigen::AngleAxisd rotation(degrees*std::acos(-1.)/180.,axis.normalized());
    bool changed = false;
    for (size_t i : selection) {
        int before_face=-1, after_face=-1;
        Vec3d before, after;
        const Vec3d target = degrees==0.&&scale==1. ? Vec3d(physical[i]+delta) :
            Vec3d(center+rotation*(scale*(physical[i]-center))+delta);
        if(!target.allFinite()||(target-physical[i]).cwiseAbs().maxCoeff()>100.)return {};
        const double before_d = mesh.squared_distance(physical[i], before_face, before);
        const double after_d = mesh.squared_distance(target, after_face, after);
        if (!std::isfinite(before_d) || !std::isfinite(after_d) ||
            before_d > snap*snap || after_d > snap*snap ||
            before_face < 0 || after_face < 0 ||
            size_t(before_face) >= mesh.indices().size() || size_t(after_face) >= mesh.indices().size() ||
            !before.allFinite() || !after.allFinite()) return {};
        const Vec3d n0=mesh.normal_by_face_id(before_face), n1=mesh.normal_by_face_id(after_face);
        if (!n0.allFinite() || !n1.allFinite() || n0.dot(n1) < .5) return {};
        const Vec3d model_position = inverse * after;
        const Vec3f stored = model_position.cast<float>();
        if (!stored.allFinite()) return {};
        const Vec3d rounded = to_print * stored.cast<double>();
        if (!rounded.allFinite() || (rounded-after).squaredNorm() > 1e-6) return {};
        changed |= (physical[i]-rounded).squaredNorm() > 1e-6;
        result[i].pos = stored;
        physical[i] = rounded;
    }
    if (!changed) return {};
    for (size_t i : selection)
        for (size_t j=0; j<points.size(); ++j) {
            if (i == j) continue;
            const double limit=std::max(.15, double(result[i].head_front_radius)+double(result[j].head_front_radius));
            if ((physical[i]-physical[j]).squaredNorm() < limit*limit) return {};
        }
    return result;
}

// Keep the established translation-only entry point and semantics.
inline std::optional<SupportPoints> translate_support_contacts(
    const IndexedMesh& mesh, const SupportPoints& points, const std::vector<size_t>& selection,
    const Transform3d& to_print, const Vec3d& delta)
{
    return transform_support_contacts(mesh,points,selection,to_print,delta,0.,Vec3d::UnitZ(),1.);
}

// Closed screen-space region and perimeter sampling. The GUI raycasts every
// returned sample onto the selected visible model; this function cannot
// create a point through an empty hole, another object, or off the surface.
// A hard candidate budget avoids freezing on zoomed large selections.
struct SupportBrushRegionSamples {
    std::vector<Vec2d> positions;
    bool coarsened = false;
};

inline bool support_brush_region_contains(const std::vector<Vec2d>& polygon, const Vec2d& p)
{
    if (polygon.size() < 3 || !p.allFinite()) return false;
    bool inside = false;
    for (size_t i = 0, j = polygon.size()-1; i < polygon.size(); j = i++) {
        const Vec2d& a = polygon[j];
        const Vec2d& b = polygon[i];
        if ((a.y() > p.y()) != (b.y() > p.y()) &&
            p.x() < a.x() + (b.x()-a.x()) * (p.y()-a.y())/(b.y()-a.y()))
            inside = !inside;
    }
    return inside;
}

inline SupportBrushRegionSamples support_brush_region_samples(
    const std::vector<Vec2d>& path, bool perimeter, size_t budget = 4096)
{
    SupportBrushRegionSamples result;
    if (path.size() < 3 || budget < 3 ||
        std::any_of(path.begin(), path.end(), [](const Vec2d& p) { return !p.allFinite(); })) return result;
    // The captured coordinates are bounded to the actual wx canvas. Reject
    // malformed/synthetic values before conversions to sample counts.
    Vec2d lo = path.front(), hi = lo;
    for (const auto& p : path) { lo = lo.cwiseMin(p); hi = hi.cwiseMax(p); }
    const Vec2d span = hi - lo;
    if (!span.allFinite() || span.minCoeff() < 4. || span.maxCoeff() > 100000.) return result;
    constexpr double nominal = 5.;
    if (perimeter) {
        std::vector<double> length(path.size());
        double total = 0.;
        for (size_t i = 0; i < path.size(); ++i) {
            length[i] = (path[(i+1)%path.size()]-path[i]).norm();
            total += length[i];
        }
        if (!std::isfinite(total) || total < 12.) return result;
        const double desired = std::max(3., std::ceil(total/nominal));
        const size_t count = size_t(std::min(desired, double(budget)));
        result.coarsened = desired > double(budget);
        result.positions.reserve(count);
        size_t segment = 0;
        double offset = 0.;
        for (size_t i = 0; i < count; ++i) {
            const double distance = total * double(i) / double(count);
            while (segment+1 < path.size() && offset+length[segment] <= distance) {
                offset += length[segment]; ++segment;
            }
            if (length[segment] <= 1e-8) continue;
            const double t = std::clamp((distance-offset)/length[segment],0.,1.);
            result.positions.emplace_back(path[segment] + t*(path[(segment+1)%path.size()]-path[segment]));
        }
        return result;
    }
    // Fill only the odd/even interior, including concave outlines. Increase
    // the grid pitch only when the bounding grid exceeds the raycast budget.
    double pitch = nominal;
    auto count = [&] { return std::ceil(span.x()/pitch) * std::ceil(span.y()/pitch); };
    while (count() > double(budget)) { pitch *= 1.2; result.coarsened = true; }
    const size_t nx = size_t(std::ceil(span.x()/pitch)), ny = size_t(std::ceil(span.y()/pitch));
    result.positions.reserve(std::min(budget,nx*ny));
    // Place centers in equal-width cells instead of missing thin strips at
    // the last row/column when the bounding rectangle is not a pitch multiple.
    const double dx = span.x()/double(nx), dy = span.y()/double(ny);
    for (size_t y = 0; y < ny; ++y)
        for (size_t x = 0; x < nx; ++x) {
            const Vec2d p(lo.x()+(double(x)+0.5)*dx, lo.y()+(double(y)+0.5)*dy);
            if (support_brush_region_contains(path,p)) result.positions.push_back(p);
        }
    return result;
}


// A plane is selected by a real visible facet hit, not by a global Z value.
// Test both distance to its world-space plane and angular agreement to avoid
// jumping onto a nearby parallel surface or a tilted adjacent face.
inline bool support_brush_same_plane(const Vec3d& origin, const Vec3d& seed_normal,
    const Vec3d& hit, const Vec3d& hit_normal, double tolerance_mm = 0.05,
    double min_normal_dot = 0.996194698) // cos(5 degrees)
{
    if (!origin.allFinite() || !seed_normal.allFinite() || !hit.allFinite() ||
        !hit_normal.allFinite() || seed_normal.squaredNorm() < 1e-12 ||
        hit_normal.squaredNorm() < 1e-12 || !(tolerance_mm >= 0.) ||
        !std::isfinite(tolerance_mm)) return false;
    const Vec3d normal = seed_normal.normalized();
    return std::abs(normal.dot(hit-origin)) <= tolerance_mm &&
        normal.dot(hit_normal.normalized()) >= min_normal_dot;
}

// Flood only the connected visible screen-space patch reached from the picked
// face. The callback must perform an actual scene raycast, verifying the same
// selected model instance and coplanarity. It is never called outside bounds.
template<class Accept>
SupportBrushRegionSamples support_brush_plane_samples(const Vec2d& seed, const Vec2d& viewport,
    Accept&& accept, size_t budget = 4096)
{
    SupportBrushRegionSamples result;
    if (!seed.allFinite() || !viewport.allFinite() || viewport.minCoeff() < 1. ||
        viewport.maxCoeff() > 100000. || budget < 5 || seed.x() < 0. || seed.y() < 0. ||
        seed.x() >= viewport.x() || seed.y() >= viewport.y()) return result;
    double pitch = 5.;
    // Upper-bound grid cells before flood traversal, still use a hard raycast
    // budget including rejected (boundary or occluded) cells.
    auto cells = [&] { return (std::ceil(viewport.x()/pitch)+1.)*(std::ceil(viewport.y()/pitch)+1.); };
    while (cells() > double(budget)) { pitch *= 1.2; result.coarsened = true; }
    using Cell = std::pair<int,int>;
    std::deque<Cell> queue{{0,0}};
    std::set<Cell> visited{{0,0}};
    size_t attempts = 0;
    constexpr int offsets[4][2] = {{1,0},{-1,0},{0,1},{0,-1}};
    while (!queue.empty() && attempts < budget) {
        const auto cell = queue.front(); queue.pop_front();
        const Vec2d p = seed + pitch*Vec2d(double(cell.first),double(cell.second));
        if (p.x() < 0. || p.y() < 0. || p.x() >= viewport.x() || p.y() >= viewport.y()) continue;
        ++attempts;
        if (!accept(p)) continue;
        result.positions.push_back(p);
        for (const auto& d : offsets) {
            const Cell neighbor{cell.first+d[0],cell.second+d[1]};
            if (visited.insert(neighbor).second) queue.push_back(neighbor);
        }
    }
    if (!queue.empty()) result.coarsened = true;
    return result;
}


// Camera-independent placement on the original mesh. Only triangles reached
// through an actual shared edge of the seeded physical plane are considered.
// Curved mode instead follows manifold edges with bounded local and total normal
// variation; it retains the physical tangent lattice and true triangle lifting.
// Neither mode invents surface points by filling a bounding box.
struct SupportBrushTopologySamples {
    std::vector<Vec3d> positions; // actual model-local surface positions
    size_t connected_faces=0;
    bool evaluated=false,limited=false;
};

inline SupportBrushTopologySamples support_brush_topology_samples(
    const TriangleMesh& source,const Transform3d& to_print,const Vec3d& local_seed,
    double spacing,size_t budget=2048,size_t work_limit=200000,bool curved=false,bool wrap=false)
{
    SupportBrushTopologySamples out;
    if(source.its.indices.empty() || source.its.vertices.empty() || !to_print.matrix().allFinite() ||
        std::abs(to_print.linear().determinant())<1e-12 || !local_seed.allFinite() ||
        !std::isfinite(spacing) || spacing<.2 || spacing>30. || !budget || !work_limit || (wrap&&!curved))return out;
    if(source.its.indices.size()>1000000 || source.its.vertices.size()>2000000) {out.limited=true;return out;}
    for(const auto& v:source.its.vertices)if(!v.allFinite())return out;
    for(const auto& f:source.its.indices)
        if((f.array()<0).any() || size_t(f.maxCoeff())>=source.its.vertices.size())return out;
    TriangleMesh mesh=source;
    mesh.transform(to_print,true);
    for(const auto& v:mesh.its.vertices)if(!v.allFinite() || v.cwiseAbs().maxCoeff()>1e6f)return out;
    const IndexedMesh index(mesh);
    const Vec3d requested=to_print*local_seed;
    int seed_face=-1;Vec3d seed=Vec3d::Zero();
    const double dist=index.squared_distance(requested,seed_face,seed);
    if(seed_face<0 || size_t(seed_face)>=mesh.its.indices.size() || !seed.allFinite() ||
        !std::isfinite(dist) || dist>.2*.2)return out;
    const Vec3d normal=index.normal_by_face_id(seed_face);
    if(!normal.allFinite() || normal.squaredNorm()<.99)return out;
    const Vec3d u=normal.unitOrthogonal(),v=normal.cross(u).normalized();
    auto project=[&](const Vec3d& p) {const Vec3d delta=p-seed;return Vec2d(delta.dot(u),delta.dot(v));};
    auto vertex=[&](int i){return mesh.its.vertices[size_t(i)].cast<double>().eval();};
    // Compact edge incidence table. Sorting one contiguous array avoids a
    // map node and a separate vector allocation per edge on dense meshes.
    // Each span is indexed by face*3+side, so flood traversal does not need
    // repeated ordered-map lookups. Face order within each group is stable.
    struct EdgeUse { uint64_t key;uint32_t side; };
    struct Span { uint32_t begin=0,end=0; };
    auto edge=[](int a,int b) {
        return (uint64_t(uint32_t(std::min(a,b)))<<32)|uint32_t(std::max(a,b));
    };
    const size_t face_count=mesh.its.indices.size();
    std::vector<EdgeUse> edges;edges.reserve(face_count*3);
    std::vector<Span> spans(face_count*3);
    std::vector<bool> eligible(face_count,false);
    std::vector<Vec3d> normals;
    if(curved)normals.resize(face_count,Vec3d::Zero());
    // All incident faces, including ineligible and degenerate faces, count
    // toward the curved mode manifold-edge barrier.
    constexpr double local_cos=0.8660254037844386; // 30 degrees
    constexpr double seed_cos=0.5; // 60 degrees
    auto add_edges=[&](size_t i,const Vec3i32& f) {
        for(int k=0;k<3;++k)edges.push_back({edge(f[k],f[(k+1)%3]),uint32_t(i*3+size_t(k))});
    };
    for(size_t i=0;i<face_count;++i) {
        const auto& f=mesh.its.indices[i];
        const Vec3d a=vertex(f[0]),b=vertex(f[1]),c=vertex(f[2]);
        const Vec3d cross=(b-a).cross(c-a);
        if(curved) {
            add_edges(i,f);
            if(cross.squaredNorm()<1e-16)continue;
            normals[i]=cross.normalized();
            if(!wrap&&normals[i].dot(normal)<seed_cos-1e-9)continue;
        } else {
            if(cross.squaredNorm()<1e-16 || cross.normalized().dot(normal)<.9998 ||
                std::abs((a-seed).dot(normal))>.05 || std::abs((b-seed).dot(normal))>.05 ||
                std::abs((c-seed).dot(normal))>.05)continue;
            add_edges(i,f);
        }
        eligible[i]=true;
    }
    if(!eligible[size_t(seed_face)])return out;
    std::sort(edges.begin(),edges.end(),[](const EdgeUse& a,const EdgeUse& b) {
        return a.key<b.key||(a.key==b.key&&a.side<b.side);
    });
    for(size_t first=0;first<edges.size();) {
        size_t end=first+1;
        while(end<edges.size()&&edges[end].key==edges[first].key)++end;
        const Span span{uint32_t(first),uint32_t(end)};
        for(size_t i=first;i<end;++i)spans[edges[i].side]=span;
        first=end;
    }
    std::vector<bool> consumed(curved?0:edges.size(),false);
    std::vector<bool> visited(face_count,false);
    // The connected vector doubles as the FIFO. This preserves old
    // deterministic breadth-first ordering with one allocation.
    std::vector<size_t> connected;connected.reserve(std::min(face_count,size_t(32768)));
    connected.push_back(size_t(seed_face));visited[size_t(seed_face)]=true;
    for(size_t head=0;head<connected.size();++head) {
        const size_t face=connected[head];
        for(int k=0;k<3;++k) {
            const Span span=spans[face*3+size_t(k)];
            if(span.begin==span.end)continue;
            if(curved) {
                if(span.end-span.begin!=2)continue;
                const size_t first=edges[span.begin].side/3,second=edges[span.begin+1].side/3;
                if(first==second)continue; // degenerate repeated face edge
                const size_t n=first==face?second:first;
                if(!visited[n]&&eligible[n]&&normals[face].dot(normals[n])>=local_cos-1e-9) {
                    visited[n]=true;connected.push_back(n);
                }
            } else {
                if(consumed[span.begin])continue;
                consumed[span.begin]=true;
                for(uint32_t i=span.begin;i<span.end;++i) {
                    const size_t n=edges[i].side/3;
                    if(!visited[n]){visited[n]=true;connected.push_back(n);}
                }
            }
        }
    }
    // Release heavy edge/normal buffers before potentially expensive grid
    // projection and point insertion. The real transformed mesh is retained.
    std::vector<EdgeUse>().swap(edges);std::vector<Span>().swap(spans);
    std::vector<Vec3d>().swap(normals);std::vector<bool>().swap(consumed);
    out.connected_faces=connected.size();
    out.evaluated=true;
    const auto inverse=to_print.inverse();
    out.positions.push_back(inverse*seed);
    if(wrap) {
        // A single seed tangent projection would fold back over itself on a
        // cylinder or sphere. Sample each true connected triangle directly
        // in physical print space, then enforce physical (not geodesic)
        // spacing across the whole region before handing candidates to the
        // existing atomic support-point batch insert.
        using Cell3=std::array<int64_t,3>;
        std::map<Cell3,std::vector<Vec3d>> grid;
        const double pitch=spacing*(1.+1e-7),minimum2=pitch*pitch;
        auto cell_of=[&](const Vec3d& p){Cell3 c{};for(int k=0;k<3;++k)c[k]=int64_t(std::floor(p[k]/pitch));return c;};
        grid[cell_of(seed)].push_back(seed);
        size_t work=0;
        auto reject=[&]{out.limited=true;out.positions.clear();return out;};
        auto candidate=[&](const Vec3d& physical){
            if(work>=work_limit)return false;
            ++work;
            const auto at=cell_of(physical);
            for(int dx=-1;dx<=1;++dx)for(int dy=-1;dy<=1;++dy)for(int dz=-1;dz<=1;++dz){
                const auto found=grid.find({at[0]+dx,at[1]+dy,at[2]+dz});
                if(found==grid.end())continue;
                for(const auto& old:found->second)if((physical-old).squaredNorm()<minimum2)return true;
            }
            if(out.positions.size()>=budget)return false;
            const Vec3d local=inverse*physical;
            if(!local.allFinite())return false;
            out.positions.push_back(local);grid[at].push_back(physical);return true;
        };
        for(size_t i:connected){
            const auto& face=mesh.its.indices[i];
            const Vec3d a=vertex(face[0]),b=vertex(face[1]),c=vertex(face[2]);
            const double max_edge=std::max({(b-a).norm(),(c-b).norm(),(a-c).norm()});
            const double requested_steps=std::ceil(max_edge/(spacing*.7));
            if(!std::isfinite(requested_steps)||requested_steps>double(work_limit))return reject();
            const size_t steps=std::max<size_t>(1,size_t(requested_steps));
            // The triangular lattice cost is bounded up front, using double
            // before integer multiplication to avoid overflow.
            const double lattice=(double(steps)+1.)*(double(steps)+2.)*.5;
            if(steps==1){
                // Dense mesh: a single real face centroid is sufficient as
                // a candidate; avoid revisiting shared vertices per face.
                if(!candidate((a+b+c)/3.))return reject();
                continue;
            }
            if(lattice>double(work_limit-work))return reject();
            for(size_t j=0;j<=steps;++j)for(size_t k=0;k<=steps-j;++k){
                const double u=double(j)/steps,v=double(k)/steps;
                if(!candidate((1.-u-v)*a+u*b+v*c))return reject();
            }
        }
        return out;
    }
    using Cell=std::pair<int64_t,int64_t>;
    std::set<Cell> accepted{{0,0}};
    size_t visited_cells=0;
    auto too_large=[&] {out.limited=true;out.positions.clear();return out;};
    for(size_t i:connected) {
        const auto& face=mesh.its.indices[i];
        const Vec3d a=vertex(face[0]),b=vertex(face[1]),c=vertex(face[2]);
        const Vec2d x=project(a),y=project(b),z=project(c);
        const Vec2d lo=x.cwiseMin(y).cwiseMin(z),hi=x.cwiseMax(y).cwiseMax(z);
        const Vec2d ab=y-x,ac=z-x;
        const double determinant=ab.x()*ac.y()-ab.y()*ac.x();
        if(std::abs(determinant)<1e-12)continue;
        const int64_t x0=int64_t(std::ceil(lo.x()/spacing-1e-9)),x1=int64_t(std::floor(hi.x()/spacing+1e-9));
        const int64_t y0=int64_t(std::ceil(lo.y()/spacing-1e-9)),y1=int64_t(std::floor(hi.y()/spacing+1e-9));
        if(x1<x0 || y1<y0)continue;
        const double cells=double(x1-x0+1)*double(y1-y0+1);
        if(cells>double(work_limit-visited_cells))return too_large();
        for(int64_t ix=x0;ix<=x1;++ix)for(int64_t iy=y0;iy<=y1;++iy) {
            ++visited_cells;
            const Cell cell{ix,iy};
            if(accepted.count(cell))continue;
            const Vec2d delta=spacing*Vec2d(double(ix),double(iy))-x;
            const double wb=(delta.x()*ac.y()-delta.y()*ac.x())/determinant;
            const double wc=(ab.x()*delta.y()-ab.y()*delta.x())/determinant;
            const double wa=1.-wb-wc;
            if(wa< -1e-8 || wb< -1e-8 || wc< -1e-8)continue;
            const double aa=std::max(0.,wa),bb=std::max(0.,wb),cc=std::max(0.,wc);
            const Vec3d local=inverse*((aa*a+bb*b+cc*c)/(aa+bb+cc));
            if(!local.allFinite() || out.positions.size()>=budget)return too_large();
            accepted.insert(cell);out.positions.push_back(local);
        }
    }
    return out;
}

} // namespace Slic3r::sla
#endif
