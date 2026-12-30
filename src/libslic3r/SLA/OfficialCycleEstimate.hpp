#pragma once
// Adapted from fixed PrusaSlicer 2.9.7 SLATimeEstimate.cpp and
// SLAPrintSteps.cpp create_exposure_profile, AGPL-3.0-or-later.
// Pure offline, official profile-based cycle estimation. No firmware commands.
#include "libslic3r/Config.hpp"
#include "libslic3r/Exception.hpp"
#include "libslic3r/I18N.hpp"
#include <array>
#include <optional>
#include <string>
#include <string_view>
#include <cmath>
#include <algorithm>

namespace Slic3r::sla {
inline constexpr std::array<const char*,26> official_timing_keys{
    "delay_before_exposure",
    "delay_after_exposure",
    "delay_to_reflood",
    "tower_hop_height",
    "tower_speed",
    "tilt_down_initial_speed",
    "tilt_down_finish_speed",
    "tilt_up_initial_speed",
    "tilt_up_finish_speed",
    "tilt_down_initial_speed_slx",
    "tilt_down_finish_speed_slx",
    "tilt_up_initial_speed_slx",
    "tilt_up_finish_speed_slx",
    "dynamic_delay_before_profile",
    "dynamic_delay_before_timeout",
    "dynamic_tilt_up_profile",
    "dynamic_tilt_down_profile",
    "use_tilt",
    "tilt_down_offset_steps",
    "tilt_down_offset_delay",
    "tilt_down_cycles",
    "tilt_down_delay",
    "tilt_up_offset_steps",
    "tilt_up_offset_delay",
    "tilt_up_cycles",
    "tilt_up_delay"
};
inline std::string official_timing_model(const DynamicPrintConfig& cfg)
{
    if(const auto* model=cfg.option<ConfigOptionString>("printer_model")){
        if(model->value=="SL1"||model->value=="SL1S"||model->value=="M1"||model->value=="SLX")return model->value;
    }
    return {};
}
inline bool is_official_timing_key(const std::string& key)
{
    if(key=="printer_model")return true;
    return std::any_of(official_timing_keys.begin(),official_timing_keys.end(),[&](const char* p){return key==p;});
}
struct OfficialSlaExposureProfile {
    int delay_before_ms=0,delay_after_ms=0,reflood_ms=0,hop_nm=0,tower_rate=0;
    int down_initial=0,down_finish=0,up_initial=0,up_finish=0;
    int down_offset=0,down_cycles=1,down_offset_delay_ms=0,down_delay_ms=0;
    int up_offset=0,up_cycles=1,up_offset_delay_ms=0,up_delay_ms=0;
    bool use_tilt=true,dynamic=false;
};
struct OfficialSlaCycleProfile {
    bool slx=false,dynamic=false;
    std::array<OfficialSlaExposureProfile,2> profiles{};
};
inline void bad_official_profile(const char* key)
{
    throw SlicingError(I18N::translate("Invalid or missing official SLA timing profile: ")+std::string(key));
}
inline std::optional<OfficialSlaCycleProfile> official_sla_cycle_profile(const DynamicPrintConfig& cfg)
{
    const auto model=official_timing_model(cfg);if(model.empty())return {};
    OfficialSlaCycleProfile out;out.slx=(model=="SLX");
    // Exact published PrusaSlicer mappings for its own known machine models.
    constexpr std::array<int,11> tower{800,1600,2400,3200,4000,6400,8800,11200,14400,17600,19200};
    constexpr std::array<int,14> tilt{120,200,300,400,600,800,1000,1250,1500,1750,2000,2250,5120,8000};
    constexpr std::array<int,10> slx{160,1600,3040,4480,5920,7360,8800,10240,11680,13120};
    for(size_t slot=0;slot<2;++slot){
        auto read_float=[&](const char* key,double lo,double hi){
            const auto* o=cfg.option<ConfigOptionFloats>(key);
            if(!o||o->values.size()!=2||!std::isfinite(o->values[slot])||o->values[slot]<lo||o->values[slot]>hi)bad_official_profile(key);
            return o->values[slot];
        };
        auto read_int=[&](const char* key,int lo,int hi){
            const auto* o=cfg.option<ConfigOptionInts>(key);
            if(!o||o->values.size()!=2||o->values[slot]<lo||o->values[slot]>hi)bad_official_profile(key);
            return o->values[slot];
        };
        auto read_enum=[&](const char* key,size_t count){
            const auto* o=cfg.option<ConfigOptionEnumsGeneric>(key);
            if(!o||o->values.size()!=2||o->values[slot]<0||size_t(o->values[slot])>=count)bad_official_profile(key);
            return size_t(o->values[slot]);
        };
        auto& x=out.profiles[slot];
        x.delay_before_ms=int(1000*read_float("delay_before_exposure",0,300));
        x.delay_after_ms=int(1000*read_float("delay_after_exposure",0,30));
        x.reflood_ms=int(1000*read_float("delay_to_reflood",0,300));
        x.hop_nm=int(1000000*read_float("tower_hop_height",0,100));
        x.tower_rate=tower[read_enum("tower_speed",tower.size())];
        const auto down_i=read_enum("tilt_down_initial_speed",tilt.size()),down_f=read_enum("tilt_down_finish_speed",tilt.size());
        const auto up_i=read_enum("tilt_up_initial_speed",tilt.size()),up_f=read_enum("tilt_up_finish_speed",tilt.size());
        const auto down_i_slx=read_enum("tilt_down_initial_speed_slx",slx.size()),down_f_slx=read_enum("tilt_down_finish_speed_slx",slx.size());
        const auto up_i_slx=read_enum("tilt_up_initial_speed_slx",slx.size()),up_f_slx=read_enum("tilt_up_finish_speed_slx",slx.size());
        x.down_initial=out.slx?slx[down_i_slx]:tilt[down_i];x.down_finish=out.slx?slx[down_f_slx]:tilt[down_f];
        x.up_initial=out.slx?slx[up_i_slx]:tilt[up_i];x.up_finish=out.slx?slx[up_f_slx]:tilt[up_f];
        const auto* use=cfg.option<ConfigOptionBools>("use_tilt");
        if(!use||use->values.size()!=2||use->values[slot]>1)bad_official_profile("use_tilt");
        x.use_tilt=use->values[slot]!=0;
        const int max_steps=out.slx?10000:4959;
        x.down_offset=read_int("tilt_down_offset_steps",0,max_steps);
        x.up_offset=read_int("tilt_up_offset_steps",0,max_steps);
        x.down_cycles=read_int("tilt_down_cycles",0,10);x.up_cycles=read_int("tilt_up_cycles",0,10);
        if(x.use_tilt&&!out.slx&&(x.down_cycles<1||x.up_cycles<1))bad_official_profile("tilt_down/up_cycles");
        x.down_offset_delay_ms=int(1000*read_float("tilt_down_offset_delay",0,20));x.down_delay_ms=int(1000*read_float("tilt_down_delay",0,20));
        x.up_offset_delay_ms=int(1000*read_float("tilt_up_offset_delay",0,20));x.up_delay_ms=int(1000*read_float("tilt_up_delay",0,20));
        const auto db=read_enum("dynamic_delay_before_profile",2),du=read_enum("dynamic_tilt_up_profile",2),dd=read_enum("dynamic_tilt_down_profile",2);
        read_float("dynamic_delay_before_timeout",0,120);
        // Official fixed estimator cannot predict live sensor decisions.
        x.dynamic=db!=0||du!=0||dd!=0;out.dynamic|=x.dynamic;
    }
    return out;
}
inline int official_move_ms(int length,int steprate,bool tower)
{
    if(length<=0||steprate<=0)return 0;
    constexpr double delay=.121;
    const double compensation=tower?double((steprate+length)/20000):.1;
    // Retain upstream integer quantization: tower's numerator division is integer.
    return int((int(length/(steprate*delay)+compensation)+1)*(delay*1000.));
}
inline double official_sla_mechanical_seconds(const OfficialSlaCycleProfile& profile,bool fast,double thickness_mm)
{
    if(!std::isfinite(thickness_mm)||thickness_mm<=0.||thickness_mm>100.)bad_official_profile("layer_height");
    const auto& p=profile.profiles[fast?0:1];
    const int tilt_height=profile.slx?12096:4959;
    constexpr int profile_change=20,sleep=2;
    int tilt=0,tower=0;
    if(p.use_tilt){
        tilt+=profile_change+official_move_ms(p.down_offset,p.down_initial,false);
        if(!profile.slx)tilt+=p.down_offset_delay_ms+sleep;
        tilt+=profile_change;
        if(profile.slx)tilt+=official_move_ms(tilt_height-p.down_offset,p.down_finish,false);
        else tilt+=p.down_cycles*(official_move_ms((tilt_height-p.down_offset)/p.down_cycles,p.down_finish,false)+p.down_delay_ms+sleep);
        tilt+=profile_change+official_move_ms(tilt_height-p.up_offset,p.up_initial,false);
        if(!profile.slx)tilt+=p.up_offset_delay_ms+sleep;
        tilt+=profile_change;
        if(profile.slx)tilt+=official_move_ms(p.up_offset,p.up_finish,false);
        else tilt+=p.up_cycles*(official_move_ms(p.up_offset/p.up_cycles,p.up_finish,false)+p.up_delay_ms+sleep);
    }
    if(profile.slx&&p.reflood_ms)tilt+=p.reflood_ms+sleep;
    const int layer_nm=int(thickness_mm*1000000.);
    if(p.hop_nm>0)tower+=official_move_ms((p.hop_nm+layer_nm)/1250,p.tower_rate,true)+official_move_ms(p.hop_nm/1250,p.tower_rate,true);
    else tower+=official_move_ms(layer_nm/1250,p.tower_rate,true);
    tower+=profile_change;
    return (tilt+tower+p.delay_before_ms+(profile.slx?0:p.delay_after_ms)+124)*.001;
}
}
