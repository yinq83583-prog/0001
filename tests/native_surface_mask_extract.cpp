#include "../src/libslic3r/Connector/SurfaceMaskExtract.hpp"
#include <algorithm>
#include <cassert>
#include <cmath>
#include <iostream>
#include <limits>
#include <map>
#include <tuple>
#include <utility>

using namespace Slic3r::Connector;
static void check_solid(const std::vector<Triangle>& mesh) {
    using K = std::tuple<long long,long long,long long>;
    auto key=[](Vec3 p)->K { return {std::llround(p.x*100000),std::llround(p.y*100000),std::llround(p.z*100000)}; };
    std::map<std::pair<K,K>,std::pair<int,int>> edges;
    double vol6=0;
    assert(!mesh.empty());
    for(const auto& t:mesh) {
        const K a=key(t.a), b=key(t.b), c=key(t.c);
        for(const auto& e:{std::pair<K,K>{a,b},{b,c},{c,a}}) {
            assert(e.first!=e.second);
            auto& use=edges[std::minmax(e.first,e.second)];
            ++use.first;
            use.second+=e.first<e.second?1:-1;
        }
        vol6+=t.a.x*(t.b.y*t.c.z-t.b.z*t.c.y)+t.a.y*(t.b.z*t.c.x-t.b.x*t.c.z)+t.a.z*(t.b.x*t.c.y-t.b.y*t.c.x);
    }
    for(const auto& e:edges) { assert(e.second.first==2); assert(e.second.second==0); }
    assert(vol6>1e-8);
}
static void check_z(const std::vector<Triangle>& mesh,double lo,double hi) {
    double low=1e9,high=-1e9;
    for(const auto& t:mesh) for(const auto& p:{t.a,t.b,t.c}) {
        low=std::min(low,p.z); high=std::max(high,p.z);
    }
    assert(std::abs(low-lo)<1e-8 && std::abs(high-hi)<1e-8);
}
int main() {
    const std::vector<Triangle> flat={{{0,0,5},{10,0,5},{10,10,5}},{{0,0,5},{10,10,5},{0,10,5}}};
    auto a=extract_painted_surface(flat);
    assert(a.regions==1 && a.extracted_regions==1 && a.skipped_regions==0);
    assert(a.triangles.size()==12); check_solid(a.triangles); check_z(a.triangles,5.15,6.35);
    SurfaceExtractOptions o; o.double_sided=true;
    a=extract_painted_surface(flat,o); check_solid(a.triangles); check_z(a.triangles,4.55,5.75);
    o.boundary_smooth=1; a=extract_painted_surface(flat,o); check_solid(a.triangles);
    const std::vector<Triangle> vertical={{{0,0,5},{10,0,5},{10,0,15}},{{0,0,5},{10,0,15},{0,0,15}}};
    a=extract_painted_surface(vertical); assert(a.extracted_regions==1); check_solid(a.triangles);
    const std::vector<Triangle> curved={{{0,0,5},{10,0,5},{10,10,6}},{{0,0,5},{10,10,6},{0,10,5}}};
    a=extract_painted_surface(curved); assert(a.extracted_regions==1); check_solid(a.triangles);
    auto islands=flat; islands.push_back({{30,0,5},{40,0,5},{30,10,5}});
    a=extract_painted_surface(islands); assert(a.extracted_regions==2); check_solid(a.triangles);
    const std::vector<Triangle> bed={{{0,0,0.1},{10,0,0.1},{0,10,0.1}}};
    a=extract_painted_surface(bed,o); assert(a.skipped_regions==1 && a.triangles.empty());
    o.thickness_mm=0; a=extract_painted_surface(flat,o); assert(a.skipped_regions==1 && a.triangles.empty());
    o.thickness_mm=std::numeric_limits<double>::quiet_NaN(); assert(extract_painted_surface(flat,o).triangles.empty());
    assert(extract_painted_surface({}).triangles.empty());
    std::cout<<"Native surface mask extraction tests passed\n";
}
