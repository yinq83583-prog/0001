#pragma once
// Common physical Z schedule for offline variable-layer SLA geometry.
// No exposure, laser power, movement commands, or machine calibration.
#include "libslic3r/Exception.hpp"
#include "libslic3r/TriangleMesh.hpp"
#include "libslic3r/ExPolygon.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <vector>
#include <sstream>
#include <iomanip>
#include <locale>
#include <string>
#include <functional>

namespace Slic3r::sla {
inline constexpr std::array<int,5> variable_sla_heights_um{25,30,50,100,150};
struct VariableSLAZone { double bottom_mm=0.,top_mm=0.,height_mm=.05; };
struct VariableSLAOptions {
    double min_mm=.025,max_mm=.15,base_mm=.05,first_mm=.05,quality=.65;
    size_t adhesion_layers=3,smoothing_radius=2;
    bool keep_minimum=true;
    std::vector<VariableSLAZone> zones;
};
struct VariableSLAFacet { double bottom_mm,top_mm,severity; };
struct VariableSLALayer {
    double bottom_mm,top_mm,sample_mm,height_mm;
    bool adhesion=false,manual=false;
};
struct VariableSLAPlan {
    double total_height_mm=0.;
    std::vector<VariableSLALayer> layers;
};
struct VariableSLASection {
    ExPolygons model,support,pad,merged;
    double model_area_mm2=0.,support_area_mm2=0.,pad_area_mm2=0.,merged_area_mm2=0.;
};
struct VariableSLAStack {
    VariableSLAPlan schedule;
    std::vector<VariableSLASection> sections;
    double model_volume_mm3=0.,support_volume_mm3=0.,pad_volume_mm3=0.,merged_volume_mm3=0.;
    double peak_area_mm2=0.;
    std::string csv() const {
        if(sections.size()!=schedule.layers.size())throw SlicingError("Variable SLA section count mismatch.");
        std::ostringstream out;out.imbue(std::locale::classic());out<<std::fixed<<std::setprecision(6);
        out<<"layer,bottom_mm,top_mm,sample_mm,height_mm,model_area_mm2,support_area_mm2,pad_area_mm2,merged_area_mm2,adhesion,manual,planning_only\n";
        for(size_t i=0;i<sections.size();++i){const auto& l=schedule.layers[i];const auto& s=sections[i];
            out<<i+1<<','<<l.bottom_mm<<','<<l.top_mm<<','<<l.sample_mm<<','<<l.height_mm<<','<<s.model_area_mm2<<','<<s.support_area_mm2<<','<<s.pad_area_mm2<<','<<s.merged_area_mm2<<','<<int(l.adhesion)<<','<<int(l.manual)<<",1\n";
        }return out.str();
    }
};
inline int variable_sla_height_um(double mm)
{
    if(!std::isfinite(mm)||mm<.024999||mm>.150001)
        throw SlicingError("Invalid variable SLA layer height.");
    const int um=int(std::lround(mm*1000.));
    if(std::abs(mm*1000.-um)>1e-5||
       std::find(variable_sla_heights_um.begin(),variable_sla_heights_um.end(),um)==variable_sla_heights_um.end())
        throw SlicingError("Unsupported variable SLA layer height.");
    return um;
}
inline int64_t variable_sla_z_um(double mm)
{
    if(!std::isfinite(mm)||mm<-.000001||mm>1800.)
        throw SlicingError("Invalid variable SLA physical Z.");
    return int64_t(std::llround(std::max(0.,mm)*1000.));
}
// Add actual triangle Z range and inclination in the common physical frame.
// Clipping hole surfaces to the object extent prevents tool meshes increasing Z.
inline void add_variable_sla_facets(std::vector<VariableSLAFacet>& facets,const indexed_triangle_set& mesh,
                                    double bed_z,double cap_mm,double& top_mm,bool grow=true,const std::function<void()>& cancel={})
{
    if(facets.size()>1000000||mesh.indices.size()>1000000-facets.size())
        throw SlicingError("Variable SLA geometry exceeds the triangle budget.");
    size_t processed=0;
    for(const auto& face:mesh.indices) {
        if(cancel&&((processed++&4095)==0))cancel();
        if(face.minCoeff()<0||size_t(face.maxCoeff())>=mesh.vertices.size())
            throw SlicingError("Invalid variable SLA geometry index.");
        const Vec3d a=mesh.vertices[size_t(face.x())].cast<double>(),b=mesh.vertices[size_t(face.y())].cast<double>(),
                    c=mesh.vertices[size_t(face.z())].cast<double>();
        if(!a.allFinite()||!b.allFinite()||!c.allFinite())
            throw SlicingError("Invalid variable SLA geometry vertex.");
        const auto n=(b-a).cross(c-a).eval();
        const double norm=n.norm();
        if(!std::isfinite(norm)||norm<=1e-12)continue;
        const double low=std::max(0.,std::min({a.z(),b.z(),c.z()})-bed_z);
        const double high=std::min(cap_mm,std::max({a.z(),b.z(),c.z()})-bed_z);
        if(high<low)continue;
        if(grow)top_mm=std::max(top_mm,high);
        facets.push_back({low,high,std::clamp(std::abs(n.z())/norm,0.,1.)});
    }
}
inline VariableSLAPlan plan_variable_sla(double total_height_mm,const std::vector<VariableSLAFacet>& facets,
                                       const VariableSLAOptions& o,const std::vector<double>& physical_boundaries={},const std::function<void()>& cancel={})
{
    const int lo=variable_sla_height_um(o.min_mm),hi=variable_sla_height_um(o.max_mm),
              base=variable_sla_height_um(o.base_mm),first=variable_sla_height_um(o.first_mm);
    const int64_t top=variable_sla_z_um(total_height_mm);
    if(top<=0||lo>hi||base<lo||base>hi||first<lo||first>hi||
       !std::isfinite(o.quality)||o.quality<0.||o.quality>1.||o.adhesion_layers>100||
       o.smoothing_radius>16||o.zones.size()>100||physical_boundaries.size()>4096||facets.size()>1000000)
        throw SlicingError("Invalid variable SLA layer planning configuration.");
    struct Zone {int64_t bottom,top;int height;};
    std::vector<Zone> zones;std::vector<int64_t> events{top};
    for(const auto& zone:o.zones) {
        const int64_t b=variable_sla_z_um(zone.bottom_mm),t=variable_sla_z_um(zone.top_mm);
        const int h=variable_sla_height_um(zone.height_mm);
        // Explicit zones do not silently override the fixed adhesion prefix.
        const int64_t adhesion_top=first+int64_t(o.adhesion_layers>0?o.adhesion_layers-1:0)*base;
        if(b<adhesion_top)throw SlicingError("Manual SLA zone overlaps fixed adhesion layers.");
        if(b>=t||t>top||h<lo||h>hi)throw SlicingError("Invalid manual SLA layer height zone.");
        zones.push_back({b,t,h});events.push_back(b);events.push_back(t);
    }
    std::sort(zones.begin(),zones.end(),[](const Zone& a,const Zone& b){return a.bottom<b.bottom;});
    for(size_t i=1;i<zones.size();++i)if(zones[i].bottom<zones[i-1].top)
        throw SlicingError("Overlapping manual SLA layer height zones.");
    for(double boundary:physical_boundaries) {
        const auto z=variable_sla_z_um(boundary);
        if(z>0&&z<top)events.push_back(z);
    }
    std::sort(events.begin(),events.end());events.erase(std::unique(events.begin(),events.end()),events.end());
    // Range-max tree: actual triangle inclination, bounded logarithmic updates.
    constexpr int bins=256;
    std::array<double,2*bins> severity{};
    const auto bin=[&](double z){return std::clamp(int(z/total_height_mm*bins),0,bins-1);};
    size_t reviewed=0;
    for(const auto& face:facets) {
        if(cancel&&((reviewed++&4095)==0))cancel();
        if(!std::isfinite(face.bottom_mm)||!std::isfinite(face.top_mm)||!std::isfinite(face.severity)||
           face.bottom_mm<0.||face.top_mm<face.bottom_mm||face.severity<0.||face.severity>1.)
            throw SlicingError("Invalid variable SLA triangle profile.");
        if(face.bottom_mm>total_height_mm)continue;
        for(int l=bin(face.bottom_mm)+bins,r=bin(std::min(total_height_mm,face.top_mm))+bins;l<=r;l/=2,r/=2) {
            if(l%2==1) {severity[l]=std::max(severity[l],face.severity);++l;}
            if(r%2==0) {severity[r]=std::max(severity[r],face.severity);--r;}
        }
    }
    for(int i=1;i<bins;++i) {
        severity[2*i]=std::max(severity[2*i],severity[i]);severity[2*i+1]=std::max(severity[2*i+1],severity[i]);
    }
    std::array<int,bins> target{};
    auto snap=[&](double h){int selected=lo;for(int v:variable_sla_heights_um)if(v>=lo&&v<=hi&&v<=h+1e-7)selected=v;return selected;};
    const double tolerance=lo+(1.-o.quality)*(hi-lo)*.45;
    for(int i=0;i<bins;++i) target[i]=snap(std::clamp(tolerance/std::max(.05,severity[i+bins]),double(lo),double(hi)));
    const auto original=target;
    for(int i=0;i<bins;++i) {
        const int l=std::max(0,i-int(o.smoothing_radius)),r=std::min(bins-1,i+int(o.smoothing_radius));
        int min_h=hi,sum=0;
        for(int j=l;j<=r;++j){min_h=std::min(min_h,original[j]);sum+=original[j];}
        target[i]=o.keep_minimum?min_h:snap(double(sum)/(r-l+1));
    }
    // At most one discrete option step between automatic neighbours.
    auto larger_step=[](int h){auto i=std::find(variable_sla_heights_um.begin(),variable_sla_heights_um.end(),h);return i+1==variable_sla_heights_um.end()?*i:*(i+1);};
    for(int i=1;i<bins;++i)target[i]=std::min(target[i],larger_step(target[i-1]));
    for(int i=bins-2;i>=0;--i)target[i]=std::min(target[i],larger_step(target[i+1]));
    VariableSLAPlan result;result.total_height_mm=top*.001;
    size_t zone_index=0,event_index=0;int previous=first;int64_t bottom=0;
    while(bottom<top) {
        if(cancel&&((result.layers.size()&255)==0))cancel();
        if(result.layers.size()>=72000)throw SlicingError("Variable SLA layer count exceeds the planning budget.");
        while(event_index<events.size()&&events[event_index]<=bottom)++event_index;
        while(zone_index<zones.size()&&zones[zone_index].top<=bottom)++zone_index;
        const bool adhesion=result.layers.size()<o.adhesion_layers||result.layers.empty();
        const bool manual=!adhesion&&zone_index<zones.size()&&bottom>=zones[zone_index].bottom&&bottom<zones[zone_index].top;
        const int64_t boundary=event_index<events.size()?events[event_index]:top;
        int height=result.layers.empty()?first:adhesion?base:manual?zones[zone_index].height:target[bin(bottom*.001)];
        if(!adhesion&&!manual) {
            height=std::min(height,larger_step(previous));
            // Look ahead over the entire proposed slab so a surface cannot be
            // lost simply because its steep triangle starts inside the slab.
            const int l=bin(bottom*.001),r=bin(std::min(boundary,bottom+height)*.001);
            for(int i=l;i<=r;++i)height=std::min(height,target[i]);
            // Decreases may exceed one step at an exact manual boundary;
            // never increase a conservative geometry limit just to smooth.
            height=std::max(lo,height);
        }
        const int64_t end=std::min({top,boundary,bottom+height});
        if(end<=bottom)throw SlicingError("Variable SLA layer failed to advance.");
        result.layers.push_back({bottom*.001,end*.001,(bottom+end)*.0005,(end-bottom)*.001,adhesion,manual});
        bottom=end;previous=height;
    }
    return result;
}
 // Separate nominal fixed reference grid used only for offline ARC recipe
 // candidates. Preserve a real terminal cross-section sample within the
 // actual geometric extent when its nominal final slab rounds upward.
inline VariableSLAPlan plan_arc_reference_grid(double actual_height_mm,double regular_mm)
{
    const int64_t actual=variable_sla_z_um(actual_height_mm);
    const int regular=variable_sla_height_um(regular_mm);
    if(actual<=100||actual>180000||(regular!=30&&regular!=50))
        throw SlicingError("ARC reference grid requires actual height above 0.10 mm and observed 0.03 or 0.05 mm regular step.");
    const int64_t layers=1+(actual-100+regular-1)/regular;
    const int64_t nominal=100+(layers-1)*regular;
    if(layers>12000||nominal>180000)throw SlicingError("ARC reference nominal grid exceeds source profile bounds.");
    VariableSLAPlan plan;plan.total_height_mm=nominal*.001;
    for(int64_t i=0;i<layers;++i){
        const int64_t bottom=i?100+(i-1)*regular:0,top=100+i*regular,actual_top=std::min(top,actual);
        if(actual_top<=bottom)throw SlicingError("Empty ARC reference layer sample.");
        plan.layers.push_back({bottom*.001,top*.001,(bottom+actual_top)*.0005,(top-bottom)*.001,i==0,false});
    }
    return plan;
}

}
