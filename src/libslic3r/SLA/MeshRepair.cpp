#include "MeshRepair.hpp"
#include "libslic3r/MeshBoolean.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <map>
#include <set>
#include <tuple>
#include <vector>

namespace Slic3r::sla {
namespace {
constexpr size_t face_limit=1000000,vertex_limit=2000000,fill_face_limit=250000,loop_limit=4096;
constexpr double planar_tolerance=.001;
using EdgeKey=std::pair<int,int>;
struct Edge {size_t count=0;int direction=0,from=0,to=0;};
using Edges=std::map<EdgeKey,Edge>;
struct Work {MeshInspection report;indexed_triangle_set mesh;Edges edges;};

Work collect(const indexed_triangle_set& src,bool deduplicate)
{
    Work w;w.report.faces=src.indices.size();
    if(src.indices.size()>face_limit||src.vertices.size()>vertex_limit){w.report.limited=true;return w;}
    if(src.indices.empty()||src.vertices.empty())return w;
    for(const auto& p:src.vertices)if(!p.allFinite())return w;
    std::map<std::tuple<float,float,float>,int> ids;
    std::vector<int> remap(src.vertices.size(),-1);
    std::set<std::array<int,3>> faces;
    auto id=[&](int v){
        if(remap[size_t(v)]!=-1)return remap[size_t(v)];
        const auto& p=src.vertices[size_t(v)];
        const auto key=std::make_tuple(p.x(),p.y(),p.z());
        auto [it,inserted]=ids.emplace(key,int(w.mesh.vertices.size()));
        if(inserted)w.mesh.vertices.push_back(p);
        return remap[size_t(v)]=it->second;
    };
    for(const auto& f:src.indices){
        for(int k=0;k<3;++k)if(f[k]<0||size_t(f[k])>=src.vertices.size())return Work{};
        const int a=id(f[0]),b=id(f[1]),c=id(f[2]);
        const Vec3d p=w.mesh.vertices[size_t(a)].cast<double>(),
                    q=w.mesh.vertices[size_t(b)].cast<double>(),r=w.mesh.vertices[size_t(c)].cast<double>();
        if(a==b||b==c||c==a||(q-p).cross(r-p).squaredNorm()==0.){++w.report.degenerate;continue;}
        std::array<int,3> key{a,b,c};std::sort(key.begin(),key.end());
        if(!faces.insert(key).second){++w.report.duplicate;if(deduplicate)continue;}
        w.mesh.indices.emplace_back(a,b,c);
        const int vs[]={a,b,c};
        for(int k=0;k<3;++k){
            const int u=vs[k],v=vs[(k+1)%3];
            auto& e=w.edges[{std::min(u,v),std::max(u,v)}];
            if(!e.count){e.from=u;e.to=v;}
            ++e.count;e.direction+=u<v?1:-1;
        }
    }
    w.report.vertices=w.mesh.vertices.size();
    for(const auto& item:w.edges){
        const auto& e=item.second;
        if(e.count==1)++w.report.boundary;
        else if(e.count>2)++w.report.nonmanifold;
        else if(e.direction!=0)++w.report.winding;
    }
    w.report.evaluated=true;
    return w;
}

double cross2(const Vec2d& a,const Vec2d& b,const Vec2d& c)
{
    return (b.x()-a.x())*(c.y()-a.y())-(b.y()-a.y())*(c.x()-a.x());
}
bool segment_crosses(const Vec2d& a,const Vec2d& b,const Vec2d& c,const Vec2d& d)
{
    constexpr double eps=1e-10;
    auto sign=[=](double v){return v>eps?1:v<-eps?-1:0;};
    auto on=[=](const Vec2d& a,const Vec2d& b,const Vec2d& p){
        return p.x()>=std::min(a.x(),b.x())-eps&&p.x()<=std::max(a.x(),b.x())+eps&&
               p.y()>=std::min(a.y(),b.y())-eps&&p.y()<=std::max(a.y(),b.y())+eps;
    };
    const int x=sign(cross2(a,b,c)),y=sign(cross2(a,b,d)),z=sign(cross2(c,d,a)),w=sign(cross2(c,d,b));
    return (x*y<0&&z*w<0)||(!x&&on(a,b,c))||(!y&&on(a,b,d))||(!z&&on(c,d,a))||(!w&&on(c,d,b));
}
struct Loop {std::vector<int> ids;std::vector<Vec3d> xyz;Vec3d lo=Vec3d::Zero(),hi=Vec3d::Zero();};
std::vector<Vec3i32> planar_cap(const Loop& boundary,size_t& work,bool& limited)
{
    const size_t n=boundary.ids.size();
    if(n<3)return {};
    if(n>loop_limit){limited=true;return {};}
    std::vector<int> ids(boundary.ids.rbegin(),boundary.ids.rend());
    std::vector<Vec3d> xyz(boundary.xyz.rbegin(),boundary.xyz.rend());
    const Vec3d origin=xyz.front();
    Vec3d normal=Vec3d::Zero();
    for(size_t i=0;i<n;++i)normal+=(xyz[i]-origin).cross(xyz[(i+1)%n]-origin);
    if(!normal.allFinite()||normal.squaredNorm()<1e-16)return {};
    normal.normalize();
    const Vec3d u=normal.unitOrthogonal(),v=normal.cross(u);
    std::vector<Vec2d> p;p.reserve(n);
    for(const auto& q:xyz){const Vec3d d=q-origin;if(std::abs(d.dot(normal))>planar_tolerance)return {};p.emplace_back(d.dot(u),d.dot(v));}
    double area=0.;
    for(size_t i=0;i<n;++i)area+=p[i].x()*p[(i+1)%n].y()-p[i].y()*p[(i+1)%n].x();
    if(!std::isfinite(area)||std::abs(area)<1e-10)return {};
    const double orientation=area>0.?1.:-1.;
    for(size_t i=0;i<n;++i)for(size_t j=i+1;j<n;++j){
        if(j==i+1||(i==0&&j+1==n))continue;
        if(!work){limited=true;return {};}--work;
        if(segment_crosses(p[i],p[(i+1)%n],p[j],p[(j+1)%n]))return {};
    }
    std::vector<size_t> order(n);for(size_t i=0;i<n;++i)order[i]=i;
    std::vector<Vec3i32> result;result.reserve(n-2);
    constexpr double eps=1e-10;
    while(order.size()>3){
        bool found=false;
        for(size_t i=0;i<order.size();++i){
            const size_t a=order[(i+order.size()-1)%order.size()],b=order[i],c=order[(i+1)%order.size()];
            if(!work){limited=true;return {};}--work;
            if(cross2(p[a],p[b],p[c])*orientation<=eps)continue;
            bool blocked=false;
            for(const size_t k:order)if(k!=a&&k!=b&&k!=c){
                if(!work){limited=true;return {};}--work;
                if(cross2(p[a],p[b],p[k])*orientation>=-eps&&cross2(p[b],p[c],p[k])*orientation>=-eps&&cross2(p[c],p[a],p[k])*orientation>=-eps){blocked=true;break;}
            }
            if(blocked)continue;
            result.emplace_back(ids[a],ids[b],ids[c]);order.erase(order.begin()+i);found=true;break;
        }
        if(!found)return {};
    }
    if(cross2(p[order[0]],p[order[1]],p[order[2]])*orientation<=eps)return {};
    result.emplace_back(ids[order[0]],ids[order[1]],ids[order[2]]);
    return result.size()==n-2?result:std::vector<Vec3i32>{};
}
}

MeshInspection inspect_native_mesh(const indexed_triangle_set& mesh)
{
    return collect(mesh,false).report;
}

MeshRepairResult repair_native_mesh(const indexed_triangle_set& src,const Transform3d& physical,bool fill_planar)
{
    MeshRepairResult out;out.before=inspect_native_mesh(src);
    if(!out.before.evaluated){out.limited=out.before.limited;return out;}
    if(!physical.matrix().allFinite()||std::abs(physical.linear().determinant())<1e-12)return out;
    auto clean=collect(src,true);
    if(!clean.report.evaluated||clean.mesh.indices.empty())return out;
    out.removed_degenerate=clean.report.degenerate;out.removed_duplicate=clean.report.duplicate;
    // Discard vertices referenced only by removed zero-area faces.
    auto compact=collect(clean.mesh,false);
    if(!compact.report.evaluated)return out;
    out.mesh=std::move(compact.mesh);
    out.after=compact.report;
    if(!out.after.evaluated)return MeshRepairResult{};
    out.evaluated=true;out.changed=out.removed_degenerate||out.removed_duplicate;
    if(!fill_planar||!out.after.boundary)return out;
    if(out.after.nonmanifold||out.after.winding){out.fill_blocked=true;return out;}
    if(out.mesh.indices.size()>fill_face_limit){out.limited=true;out.fill_blocked=true;return out;}
    std::map<int,int> outgoing,incoming;
    for(const auto& item:compact.edges){const auto& e=item.second;if(e.count!=1)continue;
        auto [it,ok]=outgoing.emplace(e.from,e.to);if(!ok)it->second=-1;++incoming[e.to];
    }
    std::set<int> seen;std::vector<Loop> loops;
    for(const auto& item:outgoing){
        const int start=item.first;if(seen.count(start))continue;
        Loop loop;int v=start;
        while(!seen.count(v)){
            seen.insert(v);
            const auto it=outgoing.find(v);
            if(it==outgoing.end()||it->second<0||incoming[v]!=1)break;
            loop.ids.push_back(v);v=it->second;
            if(v==start)break;
        }
        if(v!=start||loop.ids.size()<3){++out.skipped_loops;continue;}
        if(loop.ids.size()>loop_limit){out.limited=true;out.fill_blocked=true;return out;}
        for(int id:loop.ids){
            const Vec3d p=physical*out.mesh.vertices[size_t(id)].cast<double>();
            if(!p.allFinite()){out.fill_blocked=true;return out;}
            if(loop.xyz.empty())loop.lo=loop.hi=p;else{loop.lo=loop.lo.cwiseMin(p);loop.hi=loop.hi.cwiseMax(p);}
            loop.xyz.push_back(p);
        }
        loops.push_back(std::move(loop));
    }
    size_t work=8000000,filled=0,filled_edges=0;
    indexed_triangle_set proposed=out.mesh;
    for(size_t i=0;i<loops.size();++i){
        const auto& loop=loops[i];
        bool touching=false;
        for(size_t j=0;j<loops.size();++j)if(i!=j){
            if(!work){out.limited=true;out.fill_blocked=true;return out;}--work;
            const auto& other=loops[j];
            if((loop.lo.array()<=other.hi.array()+planar_tolerance).all()&&(loop.hi.array()+planar_tolerance>=other.lo.array()).all()){touching=true;break;}
        }
        if(touching){++out.skipped_loops;continue;}
        bool limited=false;auto cap=planar_cap(loop,work,limited);
        if(limited){out.limited=true;out.fill_blocked=true;return out;}
        if(cap.empty()){++out.skipped_loops;continue;}
        if(proposed.indices.size()+cap.size()>fill_face_limit){out.limited=true;out.fill_blocked=true;return out;}
        proposed.indices.insert(proposed.indices.end(),cap.begin(),cap.end());
        ++filled;filled_edges+=loop.ids.size();
    }
    if(!filled)return out;
    const auto verified=inspect_native_mesh(proposed);
    if(!verified.evaluated||verified.nonmanifold||verified.winding||verified.duplicate||verified.degenerate||
       verified.boundary+filled_edges!=out.after.boundary){out.fill_blocked=true;return out;}
    // Do not add a cap over intersecting material. CGAL is read-only here;
    // on any unverified/invalid geometry retain only the exact cleanup.
    try{
        const auto candidate_mesh=TriangleMesh(proposed);
        auto solid=MeshBoolean::cgal::triangle_mesh_to_cgal(candidate_mesh);
        if(!solid||MeshBoolean::cgal::does_self_intersect(*solid)||
           (!verified.boundary&&!MeshBoolean::cgal::does_bound_a_volume(*solid))){out.fill_blocked=true;return out;}
    }catch(...){out.fill_blocked=true;return out;}
    out.mesh=std::move(proposed);out.after=verified;out.filled_loops=filled;out.changed=true;
    return out;
}

PlatePreflightReport analyze_native_plate_preflight(const std::vector<PlatePreflightSource>& sources,const Vec3d& plate_lo,const Vec3d& plate_hi)
{
    PlatePreflightReport out;
    if(!plate_lo.allFinite()||!plate_hi.allFinite()||(plate_hi.array()<=plate_lo.array()).any())return out;
    out.evaluated=true;
    if(sources.size()>64){out.limited=true;out.unknown=sources.size();return out;}
    std::map<const indexed_triangle_set*,MeshInspection> inspections;
    std::map<const indexed_triangle_set*,std::vector<unsigned char>> references;
    size_t remaining_faces=1000000,remaining_vertices=4000000;
    for(const auto& s:sources){
        PlatePreflightEntry e;e.object_id=s.object_id;e.instance_id=s.instance_id;e.name=s.name;e.plate_contains=s.plate_contains;
        if(!s.mesh||s.mesh->vertices.empty()||s.mesh->indices.empty()||
            !s.world.matrix().allFinite()||std::abs(s.world.linear().determinant())<1e-12){
            ++out.unknown;out.entries.push_back(std::move(e));continue;
        }
        if(s.mesh->vertices.size()>remaining_vertices){out.limited=true;++out.unknown;out.entries.push_back(std::move(e));continue;}
        remaining_vertices-=s.mesh->vertices.size();
        auto it=inspections.find(s.mesh);
        if(it==inspections.end()){
            if(s.mesh->indices.size()>remaining_faces){out.limited=true;++out.unknown;out.entries.push_back(std::move(e));continue;}
            remaining_faces-=s.mesh->indices.size();
            it=inspections.emplace(s.mesh,inspect_native_mesh(*s.mesh)).first;
        }
        e.topology=it->second;
        if(!e.topology.evaluated){out.limited|=e.topology.limited;++out.unknown;out.entries.push_back(std::move(e));continue;}
        auto ref=references.find(s.mesh);
        if(ref==references.end()){
            std::vector<unsigned char> referenced(s.mesh->vertices.size(),0);
            for(const auto& f:s.mesh->indices)for(int k=0;k<3;++k)referenced[size_t(f[k])]=1;
            ref=references.emplace(s.mesh,std::move(referenced)).first;
        }
        const auto& referenced=ref->second;
        bool first=true,valid=true;
        for(size_t vi=0;vi<s.mesh->vertices.size();++vi){
            if(!referenced[vi])continue;
            const Vec3d p=s.world*s.mesh->vertices[vi].cast<double>();
            if(!p.allFinite()){valid=false;break;}
            if(first){e.lo=e.hi=p;first=false;}else{e.lo=e.lo.cwiseMin(p);e.hi=e.hi.cwiseMax(p);}
        }
        if(!valid||first){++out.unknown;out.entries.push_back(std::move(e));continue;}
        e.checked=true;++out.checked;
        e.outside=(e.lo.array()<plate_lo.array()-.001).any()||(e.hi.array()>plate_hi.array()+.001).any()||!s.plate_contains;
        e.lifted=e.lo.z()>plate_lo.z()+.05;
        out.outside+=e.outside;out.lifted+=e.lifted;
        const auto& q=e.topology;
        if(q.boundary||q.nonmanifold||q.winding||q.degenerate||q.duplicate)++out.topology_risks;
        out.entries.push_back(std::move(e));
    }
    for(size_t i=0;i<out.entries.size();++i)if(out.entries[i].checked)
        for(size_t j=i+1;j<out.entries.size();++j)if(out.entries[j].checked){
            const auto& a=out.entries[i];const auto& b=out.entries[j];
            const Vec3d overlap=a.hi.cwiseMin(b.hi)-a.lo.cwiseMax(b.lo);
            if((overlap.array()>.001).all())out.possible_overlaps.push_back({i,j,overlap});
        }
    return out;
}
}
