#pragma once
// Reference-derived framing recipe for offline lexical candidates only.
// Entire original source is validated against the inferred pattern before
// any new layer count is allowed. It is not a firmware implementation.
#include "ArcSlaFrame.hpp"
namespace Slic3r {
inline std::string arc_recipe_line_end(std::string_view s){return s.size()>=2&&s.substr(s.size()-2)=="\r\n"?"\r\n":"\n";}
inline std::string arc_recipe_z(double z,bool fixed){
    std::ostringstream out;out.imbue(std::locale::classic());out<<std::fixed<<std::setprecision(3)<<z;auto s=out.str();
    if(!fixed){while(!s.empty()&&s.back()=='0')s.pop_back();if(!s.empty()&&s.back()=='.')s.pop_back();}
    return s;
}
inline std::string arc_recipe_rewrite_prefix(const std::string& raw,size_t index,double z)
{
    std::string out;size_t pos=0,markers=0,zs=0;
    while(pos<raw.size()){
        auto end=raw.find('\n',pos);if(end==std::string::npos)throw std::runtime_error("Original ARC prefix is not line terminated.");
        const std::string_view line(raw.data()+pos,end-pos+1),s=arc_frame_text(line);
        if(s.rfind(";LAYER:",0)==0){out+=";LAYER:"+std::to_string(index)+arc_recipe_line_end(line);++markers;}
        else if(s.rfind("G0 F",0)==0&&s.find(" Z")!=std::string_view::npos){
            const auto at=s.find(" Z");arc_frame_decimal(s.substr(at+2));out+=std::string(s.substr(0,at+2))+arc_recipe_z(z,true)+arc_recipe_line_end(line);++zs;
        }else out+=line;
        pos=end+1;
    }
    if(markers!=1||zs!=1)throw std::runtime_error("Unverified regular ARC prefix shape.");return out;
}
inline std::string arc_recipe_rewrite_ending(const std::string& raw,double z)
{
    std::string out;size_t pos=0,changed=0;
    while(pos<raw.size()){
        auto end=raw.find('\n',pos);if(end==std::string::npos)throw std::runtime_error("Original ARC ending is not line terminated.");
        const std::string_view line(raw.data()+pos,end-pos+1),s=arc_frame_text(line);
        if(s.rfind("G0 Z",0)==0){arc_frame_decimal(s.substr(4));out+="G0 Z"+arc_recipe_z(z,false)+arc_recipe_line_end(line);++changed;}
        else out+=line;pos=end+1;
    }
    if(changed!=1)throw std::runtime_error("Unverified ARC ending shape.");return out;
}
inline std::string arc_recipe_rewrite_header(const std::string& raw,size_t count)
{
    const auto end=raw.find('\n');if(end==std::string::npos)throw std::runtime_error("Missing ARC source header.");
    const std::string_view first(raw.data(),end+1);const auto s=arc_frame_text(first);
    if(s.rfind("G5 L",0)!=0)throw std::runtime_error("Unsupported ARC source layer declaration.");
    arc_frame_decimal(s.substr(4));return "G5 L"+std::to_string(count)+arc_recipe_line_end(first)+raw.substr(end+1);
}
inline std::string arc_recipe_shape(std::string_view source)
{
    std::istringstream lines{std::string(source)};std::string line,shape;
    while(std::getline(lines,line)){
        const auto s=arc_frame_text(line);
        if(s.rfind(";LAYER:",0)==0){arc_frame_decimal(s.substr(7));shape+="LAYER|";continue;}
        std::istringstream fields{std::string(s)};std::string cmd,token;
        if(!(fields>>cmd)||cmd.size()<2||cmd.front()!='G')throw std::runtime_error("Unsupported original ARC recipe control syntax.");
        arc_frame_decimal(std::string_view(cmd).substr(1));shape+=cmd;
        while(fields>>token){if(token.size()<2||token.front()<'A'||token.front()>'Z')throw std::runtime_error("Unsupported ARC recipe raw control field.");
            arc_frame_decimal(std::string_view(token).substr(1));shape+=token.front();}
        shape+='|';
    }return shape;
}
struct ArcReferenceRecipe {
    double step_mm=0.,first_mm=.1,end_offset=.5;
    std::string original_header,first_prefix,first_suffix,last_suffix;
    std::array<std::string,4> regular_prefix; // regular odd/even, then observed 11-cycle odd/even
    std::array<ArcFrameGroup,3> first_groups,regular_groups;
    size_t verified_source_layers=0,verified_source_groups=0,exceptional_source_layers=0;
    double nominal_top(size_t one_based)const{return first_mm+double(one_based-1)*step_mm;}
    std::string header(size_t count)const{
        if(count<2||count>12000||nominal_top(count)>180.000001)throw std::runtime_error("ARC reference recipe layer count or nominal height exceeds observed profile.");
        return arc_recipe_rewrite_header(original_header,count);
    }
    std::string prefix(size_t index)const{
        if(index==1)return first_prefix;
        const bool cyclic=(index-1)%11==0;
        return arc_recipe_rewrite_prefix(regular_prefix[(cyclic?2:0)+(index%2?1:0)],index,nominal_top(index));
    }
    std::string suffix(size_t index,size_t count)const{
        if(index==1)return first_suffix;
        if(index==count)return arc_recipe_rewrite_ending(last_suffix,nominal_top(index)+end_offset);
        return {};
    }
    ArcFrameLayer frame(size_t index,size_t count,const std::vector<ArcFrameDraftGroup>& native)const{
        if(index<1||index>count||native.empty())throw std::runtime_error("Incomplete native ARC reference-recipe layer.");
        ArcFrameLayer out;out.prefix=prefix(index);out.suffix=suffix(index,count);out.raw_z=nominal_top(index);
        size_t j=0;while(j+3<=native.size()&&native[j].label=="WALL-INNER"&&native[j+1].label=="WALL-OUTER"&&native[j+2].label=="FILL"){
            for(size_t k=0;k<3;++k){
                auto g=(index==1?first_groups:regular_groups)[k];
                if(index==1&&j>0){g.start_reference.clear();g.first_scan_reference.clear();}
                out.groups.push_back(std::move(g));
            }j+=3;
        }
        // Source evidence contains a rare trailing outer-only or outer/fill
        // island after a normal triplet, no new E/F or separator on that tail.
        if(j<native.size()){
            const size_t left=native.size()-j;
            if(index==1||j==0||left>2||native[j].label!="WALL-OUTER"||(left==2&&native[j+1].label!="FILL"))
                throw std::runtime_error("Native group sequence is outside observed ARC reference-recipe patterns.");
            for(size_t k=0;k<left;++k){auto g=regular_groups[k+1];g.start_reference.clear();g.first_scan_reference.clear();g.separator.clear();out.groups.push_back(std::move(g));}
        }
        if(out.groups.size()!=native.size())throw std::runtime_error("ARC recipe group mismatch.");return out;
    }
};
inline ArcReferenceRecipe extract_arc_reference_recipe(const std::string& path,const std::function<bool(uint64_t,uint64_t)>& progress={})
{
    const auto src=inspect_arc_sla_job(path,[&](uint64_t d,uint64_t t){return !progress||progress(t?std::min(d,t)*1000/t:0,2000);});if(src.canceled)throw std::runtime_error("ARC reference recipe verification canceled.");const size_t n=src.layers.size();
    if(n<23||!src.observed_terminal_at_end||src.partial_xy_records||src.unlayered_xy_records)
        throw std::runtime_error("ARC reference recipe needs a complete original sample covering both observed cycle parities.");
    ArcReferenceRecipe r;const auto first=inspect_arc_frame_layer(path,src,0),second=inspect_arc_frame_layer(path,src,1),
        third=inspect_arc_frame_layer(path,src,2),twelfth=inspect_arc_frame_layer(path,src,11),twentythird=inspect_arc_frame_layer(path,src,22),last=inspect_arc_frame_layer(path,src,n-1);
    if(!first.raw_z||!second.raw_z||!last.raw_z||first.groups.size()<3||second.groups.size()<3)
        throw std::runtime_error("Incomplete ARC original recipe source.");
    const auto close=[](double a,double b){return std::abs(a-b)<1.e-7;};
    r.step_mm=*second.raw_z-*first.raw_z;
    if(close(r.step_mm,.03))r.step_mm=.03;else if(close(r.step_mm,.05))r.step_mm=.05;else throw std::runtime_error("Only observed 0.03 or 0.05 mm ARC reference layer steps are supported.");
    if(!close(*first.raw_z,.1))throw std::runtime_error("Only observed 0.10 mm first raw layer reference is supported.");
    r.original_header=read_arc_frame_window(path,src,0,src.layers.front().start_offset);r.first_prefix=first.prefix;r.first_suffix=first.suffix;r.last_suffix=last.suffix;
    // Confirm the observed first/ordinary H references and last raw Z delta.
    const std::string regular_h="G5 H"+std::to_string(std::llround(r.step_mm*1000.));
    if(r.original_header.find(regular_h+"\n")==std::string::npos&&r.original_header.find(regular_h+"\r\n")==std::string::npos)
        throw std::runtime_error("Original ARC header does not match observed regular raw H reference.");
    if(r.original_header.find("G5 H100\n")==std::string::npos&&r.original_header.find("G5 H100\r\n")==std::string::npos)
        throw std::runtime_error("Original ARC header does not match observed first raw H reference.");
    if(arc_frame_text(r.first_suffix)!=regular_h||r.last_suffix.rfind("G0 Z",0)!=0)
        throw std::runtime_error("Unverified ARC first or last control reference.");
    const auto e=r.last_suffix.find('\n');if(!close(arc_frame_decimal(arc_frame_text(std::string_view(r.last_suffix).substr(4,e-4))),*last.raw_z+.5))
        throw std::runtime_error("Original ARC ending Z differs from observed relative reference.");
    r.regular_prefix={second.prefix,third.prefix,twelfth.prefix,twentythird.prefix};
    const std::string normal="LAYER|G0FZ|G4S|G29F|G4S|G0FE|G4S|",cycle="LAYER|G0FZ|G30PS|G4S|G29F|G4S|G0FE|G4S|";
    if(arc_recipe_shape(r.original_header)!="G5L|G5H|G21|G90|G30PS|G28P|G0FP|G28EZ|G5H|G6LSOC|"||
       arc_recipe_shape(r.first_prefix)!="LAYER|G0FZ|G4S|G0FE|G0FE|G0FZ|G4S|G29F|G4S|"||
       arc_recipe_shape(r.regular_prefix[0])!=normal||arc_recipe_shape(r.regular_prefix[1])!=normal||
       arc_recipe_shape(r.regular_prefix[2])!=cycle||arc_recipe_shape(r.regular_prefix[3])!=cycle||
       arc_recipe_shape(r.last_suffix)!="G0Z|G28EZ|G92Z|G28P|G100|")
        throw std::runtime_error("Original ARC control shape is outside the observed source recipe.");
    for(size_t i=0;i<3;++i){r.first_groups[i]=first.groups[i];r.regular_groups[i]=second.groups[i];
        // Retain only source reference token and literal label/separator metadata.
        r.first_groups[i].original.clear();r.regular_groups[i].original.clear();}
    if(r.first_groups[0].label!="WALL-INNER"||r.first_groups[1].label!="WALL-OUTER"||r.first_groups[2].label!="FILL"||
       r.regular_groups[0].label!="WALL-INNER"||r.regular_groups[1].label!="WALL-OUTER"||r.regular_groups[2].label!="FILL"||
       r.first_groups[0].start_reference.empty()||r.regular_groups[0].first_scan_reference.empty()||r.regular_groups[2].first_scan_reference.empty()||
       arc_frame_text(r.first_groups[1].separator)!="G6 Y"||arc_frame_text(r.regular_groups[1].separator)!="G6 Y")
        throw std::runtime_error("Original ARC source does not match observed triplet reference pattern.");
    uint64_t hash=arc_frame_hash(14695981039346656037ULL,r.original_header);
    for(size_t i=0;i<n;++i){
        if(progress&&!progress(1000+i*1000/n,2000))throw std::runtime_error("ARC reference recipe verification canceled.");
        const auto actual=inspect_arc_frame_layer(path,src,i);
        hash=arc_frame_hash(hash,actual.reconstruct_original());
        if(!actual.raw_z||!close(*actual.raw_z,r.nominal_top(i+1)))throw std::runtime_error("Original ARC physical raw Z recipe mismatch.");
        std::vector<ArcFrameDraftGroup> labels;for(const auto& group:actual.groups)labels.push_back({group.label,{}});
        const auto predicted=r.frame(i+1,n,labels);
        if(!arc_frame_controls_equal(actual,predicted))throw std::runtime_error("Original ARC literal cycle/group recipe mismatch at layer "+std::to_string(i+1));
        r.verified_source_groups+=actual.groups.size();if(actual.groups.size()%3)++r.exceptional_source_layers;
    }
    if(hash!=src.file_fingerprint||r.header(n)!=r.original_header)throw std::runtime_error("Original ARC reference recipe source roundtrip mismatch.");
    r.verified_source_layers=n;return r;
}
}
