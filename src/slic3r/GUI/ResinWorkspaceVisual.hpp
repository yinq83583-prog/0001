#pragma once
// Native, theme-aware SVG glyphs shared by the resin workspace ribbon and tool cards.
#include <wx/button.h>
#include <wx/bmpbndl.h>
#include <wx/settings.h>
#include <wx/colour.h>
#include <wx/image.h>
#include <wx/tooltip.h>
#include <wx/dialog.h>
#include <wx/scrolwin.h>
#include <wx/dcmemory.h>
#include <wx/statbmp.h>
#include <wx/stattext.h>
#include <wx/textctrl.h>
#include <wx/grid.h>
#include <wx/listbox.h>
#include <wx/checkbox.h>
#include <wx/choice.h>
#include <wx/panel.h>
#include <wx/spinctrl.h>
#include <wx/msgdlg.h>
#include <sstream>
#include <tuple>
#include <locale>
#include <wx/sizer.h>
#include <wx/display.h>
#include <wx/wrapsizer.h>
#include <functional>
#include <initializer_list>
#include <cmath>
#include <algorithm>
#include <limits>
#include "I18N.hpp"
#include "GUI_App.hpp"
#include <map>
#include <vector>
#include <array>
#include "nanosvg/nanosvg.h"
#include "nanosvg/nanosvgrast.h"
#include <string>
#include <string_view>
namespace Slic3r::GUI::resin_ui {
// Do not translate machine tokens, file paths or stored configuration.
// Only localize human-readable diagnostics at their GUI presentation boundary.
inline bool contains_han(const wxString& label)
{
    for(size_t i=0;i<label.size();++i){
        const wxUniChar ch=label[i];
        if(ch.GetValue()>=0x3400&&ch.GetValue()<=0x9fff)return true;
    }
    return false;
}
inline wxString localize_diagnostic(const std::string& message)
{
    if(message.empty())return _L("Unknown error");
    const wxString raw=wxString::FromUTF8(message.c_str());
    const wxString translated=wxGetTranslation(raw);
    if(translated!=raw||contains_han(raw))return translated;
    // Some library errors include a raw layer index or an original key.
    // Translate the known prefix but preserve the precise source details.
    for(const char* prefix:{"ARC template layer ","ARC reference candidate layer ","SL1 metadata is missing or invalid: ","Cannot decode SLA exposure layer: "}) {
        const wxString p=wxString::FromUTF8(prefix);
        if(raw.StartsWith(p))return wxGetTranslation(p)+raw.Mid(p.length());
    }
    const wxString caption=_L("Technical details (original text)");
    return caption=="Technical details (original text)"?raw:caption+": "+raw;
}
inline void localize_stock_button(wxButton* button)
{
    const wxString label=button->GetLabelText();
    // Never replace a custom action such as Apply table values that shares wxID_OK.
    if(button->GetId()==wxID_OK&&(label.CmpNoCase("OK")==0||label==_L("OK")))button->SetLabel(_L("Confirm"));
    else if(button->GetId()==wxID_CANCEL&&label.CmpNoCase("Cancel")==0)button->SetLabel(_L("Cancel"));
    else if(button->GetId()==wxID_CLOSE&&label.CmpNoCase("Close")==0)button->SetLabel(_L("Close"));
    else if(button->GetId()==wxID_APPLY&&label.CmpNoCase("Apply")==0)button->SetLabel(_L("Apply"));
    else if(button->GetId()==wxID_YES&&label.CmpNoCase("Yes")==0)button->SetLabel(_L("Yes"));
    else if(button->GetId()==wxID_NO&&label.CmpNoCase("No")==0)button->SetLabel(_L("No"));
    else if(button->GetId()==wxID_SAVE&&label.CmpNoCase("Save")==0)button->SetLabel(_L("Save"));
    else if(button->GetId()==wxID_OPEN&&label.CmpNoCase("Open")==0)button->SetLabel(_L("Open"));
    else if(button->GetId()==wxID_DELETE&&label.CmpNoCase("Delete")==0)button->SetLabel(_L("Delete"));
}

inline bool dark_palette(){return GUI_App::dark_mode();}
inline wxColour panel_background(){return dark_palette()?wxColour(43,43,43):wxSystemSettings::GetColour(wxSYS_COLOUR_WINDOW);}
inline wxColour panel_foreground(){return dark_palette()?wxColour(250,250,250):wxSystemSettings::GetColour(wxSYS_COLOUR_WINDOWTEXT);}

// Modal live preset navigator; jumps to native editable fields.
void show_parameter_atlas(wxWindow* parent);
inline wxBitmapBundle glyph(const char* id, int dip=24,int palette=-1)
{
    struct Art {const char* id;const char* path;};
    static constexpr Art art[]={
        {"fdm","M4 19h16 M7 16l3-5h4l3 5 M10 4h4v6h-4Z"},
        {"laser","M3 4h9v5H3Z M8 9l6 8 M14 17l5-1 M14 17l-1 5 M17 12l4-2 M18 20l3 2"},
        {"lcd","M3 16h18v5H3Z M4 12h16v4H4Z M6 3h12v5H6Z M7 9v2 M12 9v2 M17 9v2"},
        {"model","M12 2l9 5v10l-9 5-9-5V7Z M3 7l9 5 9-5 M12 12v10"},
        {"supports","M3 5l9-3 9 3v5l-9 3-9-3Z M7 11v8 M12 13v6 M17 11v8 M4 20h16"},
        {"design","M7 4l5-2 5 2-5 3Z M12 7v11 M9 18h6l3 3H6Z M2 8v10 M1 8h3 M1 18h3 M20 9v8 M18 9h4 M18 17h4"},
        {"hollow","M12 2l9 5v10l-9 5-9-5V7Z M12 6l5 3v6l-5 3-5-3V9Z M12 2v4 M21 7l-4 2 M21 17l-4-2"},
        {"inspect","M11 3a7 7 0 1 0 0 14a7 7 0 0 0 0-14Z M16 16l5 5 M7 10l3 3 4-5"},
        {"output","M5 3h10l4 4v15H5Z M15 3v5h4 M12 10v8 M8 14l4 4 4-4"},
        {"orientation","M7 6l5-3 5 3v6l-5 3-5-3Z M7 6l5 3 5-3 M12 9v6 M3 14a9 9 0 0 0 17 2 M20 20v-4h-4"},
        {"cut","M3 5l9-3 9 3v12l-9 5-9-5Z M2 13l20-5 M12 2v10 M12 16v6"},
        {"boolean","M3 4h11v13H3Z M10 8h11v13H10Z M10 8h4v9h-4Z"},
        {"preflight","M5 3h14v18H5Z M9 8l2 2 4-4 M9 15l2 2 4-4"},
        {"mesh","M3 17L12 3l9 14-9 4Z M3 17l9-6 9 6 M12 3v18 M3 17h18"},
        {"layers","M12 3l10 5-10 5L2 8Z M2 12l10 5 10-5 M2 16l10 5 10-5"},
        {"autopoints","M4 5h16 M6 5v13 M12 5v13 M18 5v13 M3 20h18 M12 2v4 M10 4h4"},
        {"edit","M3 4h18 M6 4v15 M12 4v13 M18 4v9 M15 17l5-5 2 2-5 5-3 1Z"},
        {"brush","M19 3l3 3-11 11-4-4Z M7 14c-5 0-2 5-5 7 5 1 9-2 9-5"},
        {"regions","M3 3h18v18H3Z M3 12h18 M12 3v18 M5 5h5v5H5Z M14 14h5v5h-5Z"},
        {"mini","M3 3h7v8H3Z M14 13h7v8h-7Z M8 11l6 3 M10 9l6 4"},
        {"cross","M2 3h8v6H2Z M14 15h8v6h-8Z M10 6l8 9 M7 9l7 9 M9 17l-2 4 M15 7l2-4"},
        {"diagram","M5 4l7-2 7 2-7 3Z M12 7v10 M8 17h8l3 4H5Z M2 6v15 M1 6h3 M1 21h3 M20 9h3 M20 16h3 M22 9v7"},
        {"branch","M12 3v7 M5 4l7 6 7-6 M12 10v8 M7 18h10l3 3H4Z M5 2v4 M19 2v4"},
        {"base","M12 3v12 M10 15h4l5 5H5Z M3 22h18 M3 20v3 M21 20v3"},
        {"head","M12 3l5 8-3 3v6h-4v-6l-3-3Z M5 5h14 M5 3v4 M19 3v4"},
        {"contacts","M4 4h16 M6 4v15 M12 4v15 M18 4v15 M4 20h16 M6 2v4 M10 2h4v4h-4Z M16 2l4 4 M20 2l-4 4"},
        {"solid","M5 3h4v17H5Z M13 3h6l-1 17h-4Z M3 21h8 M12 21h9"},
        {"section","M3 5l9-3 9 3v12l-9 5-9-5Z M3 12h18 M8 12v8 M16 12v8 M8 5l4-1 4 1v5H8Z"},
        {"cavity","M12 2l9 5v10l-9 5-9-5V7Z M8 8h8v8H8Z M12 8V2 M16 12h5"},
        {"drain","M4 3h16v13H4Z M9 16v-4h6v4 M12 16v5 M9 19l3 3 3-3"},
        {"plug","M8 3h8v7H8Z M5 10h14v4H5Z M8 14h8v7H8Z M12 2v-1"},
        {"pad","M3 15l9-5 9 5-9 6Z M3 15v3l9 5 9-5v-3 M6 7h12 M8 7v6 M16 7v6"},
        {"quality","M4 4h16v16H4Z M7 13l3 3 7-8 M7 6h4"},
        {"walls","M3 4h18v16H3Z M7 8h10v8H7Z M3 12h4 M17 12h4"},
        {"islands","M3 19h18 M5 16l2-4 3 4Z M14 9l3-5 4 5Z M17 10v4 M15 12h4"},
        {"repair","M3 19h18 M5 16l2-4 3 4Z M14 9l3-5 4 5Z M17 10v9 M14 14h6 M17 11v6"},
        {"archive","M4 3h16v18H4Z M10 3v3h4V3 M10 7v3h4V7 M10 11v3h4v-3 M9 17h6"},
        {"ctb","M4 3h11l5 5v13H4Z M15 3v5h5 M7 11h10v7H7Z M9 13h6 M9 16h6"},
        {"goo","M5 3h14v18H5Z M8 7h8v10H8Z M10 9h4v6h-4Z"},
        {"sl1","M4 4h16v16H4Z M7 8l5-2 5 2-5 2Z M7 12l5 2 5-2 M7 16l5 2 5-2"},
        {"exposure","M3 14h18v7H3Z M8 5l4-3 4 3 M12 5v6 M6 8l3 3 M18 8l-3 3"},
        {"report","M4 3h16v18H4Z M8 16v-4 M12 16V8 M16 16v-6 M7 18h10"},
        {"vector","M3 19L8 4l13 15Z M5 15h12 M6 12h10 M7 9h6"},
        {"variable","M3 4h18 M3 8h18 M3 10h18 M3 15h18 M3 21h18 M19 4v17 M17 4h4 M17 21h4"},
        {"arc","M4 3h16v18H4Z M8 7h8 M8 11h8 M8 15h4 M14 17l4-4 M14 13v4h4"},
        {"config","M5 4h14 M5 12h14 M5 20h14 M8 2v4 M15 10v4 M10 18v4"},
        {"hub","M3 3h8v8H3Z M13 3h8v8h-8Z M3 13h8v8H3Z M13 13h8v8h-8Z"},
        {"notes","M5 3h14v18H5Z M8 7h8 M8 11h8 M8 15h6"},
        {"accept","M4 12l5 5L20 6"},
        {"close","M5 5l14 14 M19 5L5 19"},
        {"refresh","M20 11a8 8 0 1 0-2 7 M20 4v7h-7"},
        {"import","M4 4h16v16H4Z M12 3v11 M8 10l4 4 4-4"},
        {"save","M4 3h13l4 4v14H4Z M8 3v7h9V3 M8 21v-7h9v7"},
        {"delete","M4 6h16 M8 6V3h8v3 M6 6l1 15h10l1-15 M10 10v7 M14 10v7"},
        {"plus","M12 4v16 M4 12h16"},
        {"minus","M4 12h16"},
        {"next","M5 12h14 M13 6l6 6-6 6"},
        {"previous","M19 12H5 M11 6l-6 6 6 6"},
        {"play","M6 3l15 9-15 9Z"},
        {"stop","M5 5h14v14H5Z"},
        {"geometry","M12 2l8 4v9l-8 4-8-4V6Z M4 6l8 4 8-4 M12 10v9 M12 21h10 M19 18l3 3-3 3"},
    };
    const char* path=art[0].path;
    for(const auto& a:art)if(std::string_view(a.id)==id){path=a.path;break;}
    const char* ink=(palette<0?dark_palette():palette!=0)?"#64CAE9":"#186B92";
    std::string svg=std::string("<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"24\" height=\"24\" viewBox=\"0 0 24 24\"><path d=\"")+path+"\" fill=\"none\" stroke=\""+ink+"\" stroke-width=\"1.55\" stroke-linecap=\"round\" stroke-linejoin=\"round\"/></svg>";
    // Orca's wxWidgets is built without wxUSE_NANOSVG. Reuse its
    // already-linked NanoSVG renderer instead of enabling another dependency.
    NSVGimage* parsed=nsvgParse(svg.data(),"px",96.0f);
    if(!parsed)return {};
    NSVGrasterizer* raster=nsvgCreateRasterizer();
    if(!raster){nsvgDelete(parsed);return {};}
    auto bitmap=[&](int side){
        std::vector<unsigned char> rgba(size_t(side)*side*4,0);
        nsvgRasterize(raster,parsed,0,0,float(side)/24.f,rgba.data(),side,side,side*4);
        wxImage img(side,side,false);img.InitAlpha();
        for(size_t i=0;i<size_t(side)*side;++i){
            for(size_t ch=0;ch<3;++ch)img.GetData()[3*i+ch]=rgba[4*i+ch];
            img.GetAlpha()[i]=rgba[4*i+3];
        }
        return wxBitmap(img);
    };
    const wxBitmap normal=bitmap(dip),retina=bitmap(dip*2);
    nsvgDeleteRasterizer(raster);nsvgDelete(parsed);
    return wxBitmapBundle::FromBitmaps(normal,retina);
}
struct GlyphReference {std::string id;int dip;};
inline std::map<wxButton*,GlyphReference>& decorated_buttons()
{
    static std::map<wxButton*,GlyphReference> buttons;
    return buttons;
}
inline void apply_glyph(wxButton* button,const GlyphReference& reference)
{
    button->SetBitmap(glyph(reference.id.c_str(),reference.dip));
    button->SetBitmapMargins(button->FromDIP(4),button->FromDIP(3));
}
inline void decorate(wxButton* button,const char* id,int dip=24)
{
    auto& registry=decorated_buttons();
    if(registry.find(button)==registry.end()){
        button->Bind(wxEVT_DESTROY,[button](wxWindowDestroyEvent& event){
            if(event.GetEventObject()==button)decorated_buttons().erase(button);
            event.Skip();
        });
    }
    auto& reference=registry.insert_or_assign(button,GlyphReference{id,dip}).first->second;
    apply_glyph(button,reference);
    if(!button->GetToolTip())button->SetToolTip(button->GetLabelText());
}
inline void refresh_glyph_tree(wxWindow* window)
{
    if(!window)return;
#ifdef __WXMSW__
    wxGetApp().UpdateDarkUI(window);
#endif
    if(auto* button=dynamic_cast<wxButton*>(window)){
        const auto it=decorated_buttons().find(button);
        if(it!=decorated_buttons().end())apply_glyph(button,it->second);
    }
    for(auto* child:window->GetChildren())refresh_glyph_tree(child);
}
// Precise toolbar geometry for compact controls, without changing the native
// button handlers or hiding long localized captions. Bitmap positions are
// native wxWidgets controls (keyboard and focus behavior are preserved).
inline void size_ribbon_category(wxButton* button)
{
    button->SetBitmapPosition(wxLEFT);
    const auto label=button->GetTextExtent(button->GetLabelText());
    button->SetMinSize(wxSize(std::max(button->FromDIP(86),label.x+button->FromDIP(38)),button->FromDIP(30)));
}
inline void size_ribbon_action(wxButton* button)
{
    button->SetBitmapPosition(wxTOP);
    button->SetBitmapMargins(button->FromDIP(2),button->FromDIP(1));
    const auto label=button->GetTextExtent(button->GetLabelText());
    button->SetMinSize(wxSize(std::max(button->FromDIP(104),label.x+button->FromDIP(18)),button->FromDIP(56)));
}
inline void rescale_workspace_ribbon(wxWindow* root)
{
    if(!root)return;
    if(auto* bar=dynamic_cast<wxScrolledWindow*>(wxWindow::FindWindowByName("entropy-resin-category-bar",root))){
        bar->SetScrollRate(bar->FromDIP(12),0);
        for(auto* item:bar->GetChildren())if(auto* b=dynamic_cast<wxButton*>(item))size_ribbon_category(b);
    }
    if(auto* bar=dynamic_cast<wxScrolledWindow*>(wxWindow::FindWindowByName("entropy-resin-action-bar",root))){
        bar->SetScrollRate(bar->FromDIP(12),0);
        for(auto* panel:bar->GetChildren())for(auto* item:panel->GetChildren())if(auto* b=dynamic_cast<wxButton*>(item))size_ribbon_action(b);
    }
}
inline void apply_workspace_ribbon_palette(wxWindow* root)
{
    if(!root)return;
    const bool dark=dark_palette();
    const wxColour navigation=dark?wxColour(30,43,58):wxColour(222,234,246);
    const wxColour canvas=dark?wxColour(18,29,43):wxColour(242,247,252);
    root->SetBackgroundColour(canvas);
    if(auto* nav=wxWindow::FindWindowByName("entropy-resin-category-bar",root))nav->SetBackgroundColour(navigation);
    if(auto* strip=wxWindow::FindWindowByName("entropy-resin-action-bar",root)){
        strip->SetBackgroundColour(canvas);
        for(auto* group:strip->GetChildren())group->SetBackgroundColour(canvas);
    }
}
inline void layout_workspace_ribbon(wxScrolledWindow* root)
{
    if(!root||!root->GetSizer())return;
    auto* categories=dynamic_cast<wxScrolledWindow*>(wxWindow::FindWindowByName("entropy-resin-category-bar",root));
    auto* actions=dynamic_cast<wxScrolledWindow*>(wxWindow::FindWindowByName("entropy-resin-action-bar",root));
    if(!categories||!actions||!categories->GetSizer()||!actions->GetSizer())return;
    // The category bar and native tool strip scroll independently. Allocate
    // actual scrollbar space only when the content is wider than the viewport.
    const int available=std::max(root->FromDIP(80),root->GetClientSize().x-root->FromDIP(8));
    for(auto* child:actions->GetChildren())if(child->IsShown())child->Layout();
    const int reserve=root->FromDIP(18);
    const int cat_h=root->FromDIP(34)+(categories->GetSizer()->GetMinSize().x>available?reserve:0);
    const int act_h=root->FromDIP(62)+(actions->GetSizer()->GetMinSize().x>available?reserve:0);
    categories->SetMinSize(wxSize(root->FromDIP(80),cat_h));
    actions->SetMinSize(wxSize(root->FromDIP(80),act_h));
    const wxSize desired(root->FromDIP(80),cat_h+(actions->IsShown()?act_h:0));
    const bool changed=root->GetMinSize()!=desired;
    if(changed)root->SetMinSize(desired);
    root->Layout();
    categories->Layout();categories->FitInside();
    if(actions->IsShown()){actions->Layout();actions->FitInside();}
    if(changed&&root->GetParent())root->GetParent()->Layout();
}
inline wxString compact_tool_label(const char* glyph_id,const wxString& original)
{
    const std::string key(glyph_id);
    if(key=="orientation")return _L("Orient model");
    if(key=="cut")return _L("Cut");
    if(key=="boolean")return _L("Boolean");
    if(key=="mesh")return _L("Mesh repair");
    if(key=="preflight")return _L("Preflight");
    if(key=="layers")return _L("Slice mode");
    if(key=="autopoints")return _L("Automatic supports");
    if(key=="edit")return _L("Edit contacts");
    if(key=="regions")return _L("Support regions");
    if(key=="cross")return _L("Cross-model links");
    if(key=="design")return _L("Parameter center");
    if(key=="diagram")return _L("Support diagram");
    if(key=="branch")return _L("Branch profile");
    if(key=="base")return _L("Base size");
    if(key=="head")return _L("Tip shape");
    if(key=="contacts")return _L("Contact categories");
    if(key=="solid")return _L("Solid categories");
    if(key=="section")return _L("Hollow section");
    if(key=="cavity")return _L("Cavity options");
    if(key=="plug")return _L("Drain plugs");
    if(key=="quality")return _L("Support quality");
    if(key=="walls")return _L("Wall and cavity");
    if(key=="islands")return _L("Island check");
    if(key=="repair")return _L("Repair islands");
    if(key=="archive")return "PHZ";
    if(key=="ctb")return "CTB / PWS";
    if(key=="goo")return "GOO";
    if(key=="sl1")return "SL1";
    if(key=="exposure")return _L("Exposure PNG");
    if(key=="report")return _L("Print report");
    if(key=="hub")return _L("Laser analysis");
    if(key=="geometry")return _L("Geometry export");
    return original;
}

// Style only native named resin dialogs; platform file dialogs and FDM are untouched.
inline const char* action_glyph(const wxButton* b)
{
    switch(b->GetId()){
    case wxID_OK:case wxID_APPLY:case wxID_YES:return "accept";
    case wxID_CANCEL:case wxID_CLOSE:case wxID_NO:return "close";
    case wxID_SAVE:return "save";
    case wxID_OPEN:return "import";
    case wxID_DELETE:return "delete";
    default:break;
    }
    const wxString id=b->GetName().Lower()+" "+b->GetLabelText().Lower();
    auto any=[&](std::initializer_list<const char*> list){for(auto s:list)if(id.Contains(wxString::FromUTF8(s)))return true;return false;};
    if(any({"delete","remove","erase","clear","删除","清除","移除"}))return "delete";
    if(any({"export","download","输出","导出","下载"}))return "output";
    if(any({"save","保存"}))return "save";
    if(any({"import","open","load","导入","打开","读取"}))return "import";
    if(any({"cancel","close","取消","关闭"}))return "close";
    if(any({"previous","prev","上一个","上一层"}))return "previous";
    if(any({"next","下一个","下一层"}))return "next";
    if(any({"restore","refresh","reset","reload","重置","还原","刷新"}))return "refresh";
    if(any({"add","new","insert","新增","添加"}))return "plus";
    if(any({"stop","pause","停止","暂停"}))return "stop";
    if(any({"play","start","执行","播放"}))return "play";
    if(any({"edit","adjust","configure","修改","编辑","配置"}))return "edit";
    if(any({"preview","view","inspect","review","check","compare","检查","预览","对比"}))return "inspect";
    if(any({"apply","confirm","确定","应用","确认"}))return "accept";
    if(any({"calculate","analy","statistics","计算","分析","统计"}))return "report";
    if(any({"select","选择","选中"}))return "regions";
    return "diagram";
}
inline void decorate_dialog_tree(wxWindow* parent)
{
    for(auto* child:parent->GetChildren()){
        if(auto* button=dynamic_cast<wxButton*>(child)){
            localize_stock_button(button);
            if(!button->GetBitmap().IsOk())decorate(button,action_glyph(button),16);
        }
        if(!child->GetChildren().IsEmpty())decorate_dialog_tree(child);
    }
}
// Compose the real pre-existing controls next to their drawing. Select a
// stacked layout on narrow displays instead of hiding fields or the footer.
inline bool parameter_horizontal(wxWindow* parent,int requested)
{
    int display=wxDisplay::GetFromWindow(parent);if(display==wxNOT_FOUND)display=0;
    return unsigned(display)<wxDisplay::GetCount()&&wxDisplay(unsigned(display)).GetClientArea().width>=requested+parent->FromDIP(36);
}
inline wxSizer* parameter_pair(wxWindow* parent,wxWindow* diagram,wxSizer* controls)
{
    const bool wide=parameter_horizontal(parent,diagram->GetMinSize().x+controls->GetMinSize().x+parent->FromDIP(36));
    auto* pair=new wxBoxSizer(wide?wxHORIZONTAL:wxVERTICAL);
    pair->Add(diagram,0,(wide?wxALIGN_CENTER_VERTICAL:wxALIGN_CENTER_HORIZONTAL)|wxALL,parent->FromDIP(6));
    pair->Add(controls,1,wxEXPAND|wxALL,parent->FromDIP(6));return pair;
}
inline wxSizer* parameter_pair(wxWindow* parent,wxWindow* diagram,wxWindow* controls)
{
    auto* right=new wxBoxSizer(wxVERTICAL);right->Add(controls,1,wxEXPAND);return parameter_pair(parent,diagram,right);
}
inline bool has_parameter_schematic(wxWindow* root)
{
    if(!root)return false;
    if(root->GetName().StartsWith("entropy-resin-tool-diagram-")||root->GetName()=="entropy-sla-manual-preview-bitmap")return true;
    for(auto* child:root->GetChildren())if(has_parameter_schematic(child))return true;
    return false;
}
inline void apply_parameter_palette(wxWindow* root)
{
    if(!root)return;
    const wxColour canvas(18,28,43),field(27,40,56),ink(225,239,250);
    if(dynamic_cast<wxDialog*>(root)||dynamic_cast<wxPanel*>(root)||dynamic_cast<wxScrolledWindow*>(root)||dynamic_cast<wxStaticText*>(root)||dynamic_cast<wxCheckBox*>(root)){
        root->SetBackgroundColour(canvas);root->SetForegroundColour(ink);
    }else if(auto* button=dynamic_cast<wxButton*>(root)){
        button->SetBackgroundColour(button->GetId()==wxID_OK||button->GetId()==wxID_APPLY?wxColour(35,112,181):field);button->SetForegroundColour(ink);
    }else if(dynamic_cast<wxTextCtrl*>(root)||dynamic_cast<wxChoice*>(root)||dynamic_cast<wxListBox*>(root)||dynamic_cast<wxSpinCtrl*>(root)||dynamic_cast<wxSpinCtrlDouble*>(root)){
        root->SetBackgroundColour(field);root->SetForegroundColour(ink);
    }
    if(auto* grid=dynamic_cast<wxGrid*>(root)){
        grid->SetDefaultCellBackgroundColour(field);grid->SetDefaultCellTextColour(ink);
        grid->SetLabelBackgroundColour(canvas);grid->SetLabelTextColour(ink);
        grid->SetGridLineColour(wxColour(48,67,86));grid->SetSelectionBackground(wxColour(33,87,133));grid->SetSelectionForeground(ink);
    }
    for(auto* child:root->GetChildren())apply_parameter_palette(child);
}
inline int show_dialog(wxDialog& dialog)
{
    if(dialog.GetName().StartsWith("entropy-")&&dialog.GetSizer()){
        wxGetApp().UpdateDlgDarkUI(&dialog);
        decorate_dialog_tree(&dialog);
        const auto name=dialog.GetName();
        if(has_parameter_schematic(&dialog)||name=="entropy-resin-reference-table"||name=="entropy-sla-laser-dialog"||
           name=="entropy-sla-variable-dialog"||name=="entropy-sla-variable-process-dialog"||name=="entropy-sla-variable-offline-dialog"||
           name=="entropy-laser-machine-dialog"||name=="entropy-sla-arc-draft-dialog")apply_parameter_palette(&dialog);
        // Honor an existing resizable dialog's dimensions. Grow only when the
        // control minimum fits the actual display; do not clamp a legacy
        // fixed form to a size that would conceal buttons.
        dialog.Layout();
        const wxSize desired=dialog.GetSizer()->GetMinSize();
        const wxSize current=dialog.GetClientSize();
        int display=wxDisplay::GetFromWindow(&dialog);if(display==wxNOT_FOUND)display=0;
        if(unsigned(display)<wxDisplay::GetCount()){
            const wxSize work=wxDisplay(unsigned(display)).GetClientArea().GetSize();
            const wxSize border=dialog.GetSize()-current;
            const wxSize limit(work.x-border.x-dialog.FromDIP(24),work.y-border.y-dialog.FromDIP(24));
            wxSize next=current;
            if(desired.x<=limit.x)next.x=std::max(next.x,desired.x);
            if(desired.y<=limit.y)next.y=std::max(next.y,desired.y);
            if(next!=current)dialog.SetClientSize(next);
        }
        dialog.Layout();
    }
    return dialog.ShowModal();
}

inline double read_numeric(wxTextCtrl* ctrl){double v=0.;return ctrl&&ctrl->GetValue().ToDouble(&v)?v:std::numeric_limits<double>::quiet_NaN();}
// Small native live tool schematic. Geometry is deliberately illustrative,
// but dimension labels are read from the exact visible controls on every edit.
class ToolDiagram final : public wxStaticBitmap {
    std::string kind_;
    std::function<std::vector<double>()> values_;
    std::array<wxWindow*,3> dimension_targets_{};
    std::array<int,3> dimension_y_{{-1,-1,-1}};
public:
    ToolDiagram(wxWindow* parent,const char* kind,std::function<std::vector<double>()> values)
        :wxStaticBitmap(parent,wxID_ANY,wxBitmap(1,1)),kind_(kind),values_(std::move(values)){
        SetName("entropy-resin-tool-diagram-"+wxString::FromUTF8(kind));
        SetMinSize(FromDIP(kind_=="brace"?wxSize(320,124):wxSize(390,151)));
        SetToolTip(_L("Live tool parameter schematic; not a generated model."));
        Bind(wxEVT_LEFT_DOWN,[this](wxMouseEvent& event){
            if(event.GetX()>=FromDIP(kind_=="brace"?126:153))for(size_t i=0;i<dimension_targets_.size();++i){
                if(dimension_y_[i]<0||std::abs(event.GetY()-dimension_y_[i])>FromDIP(13))continue;
                auto* control=dimension_targets_[i];if(control&&control->IsEnabled()){control->SetFocus();if(auto* text=dynamic_cast<wxTextCtrl*>(control))text->SelectAll();return;}
            }
            event.Skip();
        });
        refresh();
    }
    void set_dimension_targets(std::array<wxWindow*,3> targets){dimension_targets_=targets;SetToolTip(_L("Live tool parameter schematic; click gold values to select editable parameters. Not actual generated geometry."));}
    void refresh(){
        dimension_y_.fill(-1);
        const auto values=values_();
        auto v=[&](size_t i,double fallback=0.){return i<values.size()&&std::isfinite(values[i])?values[i]:fallback;};
        const auto size=FromDIP(kind_=="brace"?wxSize(320,124):wxSize(390,151));wxBitmap bmp(size.x,size.y,24);wxMemoryDC dc(bmp);
        const wxColour bg(15,28,43),fg(224,238,248);
        const wxColour cyan(39,133,211),cyanlight(66,169,226),amber(246,198,92),red(229,85,92);
        dc.SetBackground(wxBrush(bg));dc.Clear();dc.SetTextForeground(fg);dc.SetFont(GetFont());
        const double factor=size.x/320.;
        auto p=[&](double a){return int(std::lround(a*factor));};
        dc.SetPen(wxPen(wxColour(29,46,64),1));for(int x=0;x<320;x+=10)dc.DrawLine(p(x),0,p(x),size.y);for(int y=0;y<124;y+=10)dc.DrawLine(0,p(y),size.x,p(y));
        auto font=GetFont();font.SetPointSize(std::max(9,int(std::lround(font.GetPointSize()*factor*.9))));dc.SetFont(font);
        auto line=[&](double x,double y,double xx,double yy,const wxColour& c,int weight=1){dc.SetPen(wxPen(c,std::max(1,p(weight))));dc.DrawLine(p(x),p(y),p(xx),p(yy));};
        auto rect=[&](double x,double y,double w,double h,const wxColour& c){dc.SetPen(wxPen(c));dc.SetBrush(wxBrush(c));dc.DrawRectangle(p(x),p(y),std::max(1,p(w)),std::max(1,p(h)));};
        auto circle=[&](double x,double y,double r,const wxColour& c,bool filled){dc.SetPen(wxPen(c,std::max(1,p(1))));dc.SetBrush(filled?wxBrush(c):*wxTRANSPARENT_BRUSH);dc.DrawCircle(p(x),p(y),std::max(1,p(r)));};
        auto label=[&](const wxString& s,double x,double y){dc.DrawText(s,p(x),p(y));};
        auto dim=[&](double x,double y,double xx,double yy){line(x,y,xx,yy,amber);if(x==xx){line(x-3,y,x+3,y,amber);line(x-3,yy,x+3,yy,amber);}else{line(x,y-3,x,y+3,amber);line(xx,yy-3,xx,yy+3,amber);}};
        auto value=[&](const wxString& name,double n,const wxString& unit,double y){
            label(name,126,y);const auto amount=wxString::Format("%.2f",n)+unit;dimension_y_[y<25?0:y<65?1:2]=p(y+22);dc.SetPen(wxPen(amber,1));dc.SetBrush(wxBrush(wxColour(61,49,31)));
            dc.DrawRoundedRectangle(p(126),p(y+16),std::min(p(188),dc.GetTextExtent(amount).x+p(8)),p(15),p(2));
            dc.SetTextForeground(amber);label(amount,130,y+16);dc.SetTextForeground(fg);
        };
        if(values.empty()||std::any_of(values.begin(),values.end(),[](double x){return !std::isfinite(x);})){
            label(_L("Invalid or incomplete input"),10,42);
        }else if(kind_=="brush"){
            const int mode=int(v(0));const double spacing=v(1,1),diameter=v(2,.9);
            const double sep=std::clamp(8.+spacing*3.,9.,36.);
            const double radius=std::clamp(diameter*2.4,.8,6.);
            if(mode==0){line(20,20,93,100,fg,2);line(93,20,20,100,fg,2);}
            else if(mode==1||mode==2){
                if(mode==2)circle(56,56,std::clamp(12.+spacing*2.,13.,45.),red,false);
                for(double y=29;y<=91;y+=sep)for(double x=24;x<=93;x+=sep)circle(x,y,radius,mode==2&&std::hypot(x-56,y-56)<22?red:cyan,true);
                dim(24,12,24+sep,12);
            }else if(mode==3||mode==4){
                line(20,92,52,16,cyan,2);line(52,16,100,85,cyan,2);line(100,85,20,92,cyan,2);
                for(double y=35;y<88;y+=sep)for(double x=29;x<91;x+=sep){
                    const bool inside=x>=20+(92-y)*32/76.&&x<=100-(85-y)*48/69.;
                    if((mode==4&&inside)||(mode==3&&std::abs(x-(20+(92-y)*32/76.))<sep))circle(x,y,radius,cyan,true);
                }
            }else{
                for(int i=0;i<4;++i){line(13,22+i*24,108,22+i*24,cyanlight);line(13+i*30,22,13+i*30,94,cyanlight);}
                for(int i=0;i<4;++i)for(int j=0;j<3;++j)if(mode>=7||i+j<4)circle(18+i*27,26+j*30,radius,cyan,true);
            }
            value(mode==2?_L("Erase brush radius"):_L("Minimum point spacing"),spacing," mm",7);
            value(_L("Support tip diameter"),diameter," mm",48);
            label(_L("Schematic, not actual contacts"),10,106);
        }else if(kind_=="cut"){
            const double tilt=std::clamp(v(0),0.,90.),azimuth=v(1),height=v(2),span=std::max(.01,v(3,1));
            const double cy=95-70*std::clamp(height/span,0.,1.),a=tilt*3.141592653589793/180.;
            dc.SetPen(wxPen(cyan));dc.SetBrush(*wxTRANSPARENT_BRUSH);dc.DrawRectangle(p(17),p(15),p(92),p(84));
            const double len=45;line(63-len*std::cos(a),cy+len*std::sin(a),63+len*std::cos(a),cy-len*std::sin(a),amber,2);
            dim(9,99,9,cy);value(_L("Plane tilt"),tilt,"°",3);value(_L("Plane azimuth"),azimuth,"°",41);value(_L("Cut distance"),height," mm",79);
        }else if(kind_=="lattice"){
            const double pitch=std::max(.1,v(0,8)),width=std::max(0.,v(1,1.5));
            const bool enabled=v(2)>0.5;const double spacing=std::clamp(pitch*2.,14.,40.);
            const wxColour ink=width>pitch/3.?red:cyan;
            dc.SetPen(wxPen(cyan));dc.SetBrush(*wxTRANSPARENT_BRUSH);dc.DrawRectangle(p(12),p(15),p(100),p(90));
            if(enabled)for(double x=18;x<106;x+=spacing){rect(x,16,std::max(1.,spacing*width/pitch),88,ink);}
            if(enabled)for(double y=21;y<101;y+=spacing){rect(13,y,98,std::max(1.,spacing*width/pitch),ink);}
            dim(18,9,18+spacing,9);value(_L("Lattice pitch"),pitch," mm",3);value(_L("Lattice strut width"),width," mm",41);
            label(enabled?(width>pitch/3.?_L("Width exceeds one third of pitch"):_L("Open lattice")):_L("Lattice disabled"),126,85);
        }else if(kind_=="base-size"){
            const double dia=std::max(.01,v(0)),height=std::max(.01,v(1)),top=std::max(.01,v(2)),pillar=std::max(.01,v(3)),boss=std::max(0.,v(5)),bossd=v(6)>0?v(6):dia;
            const double unit=std::min(86./std::max({dia,bossd,top,pillar}),68./std::max(.01,height+boss));
            const double basey=102-boss*unit,up=basey-height*unit,rd=dia*unit/2,rt=top*unit/2,rp=pillar*unit/2;
            wxPoint pts[4]={{p(60-rd),p(basey)},{p(60+rd),p(basey)},{p(60+rt),p(up)},{p(60-rt),p(up)}};
            dc.SetPen(wxPen(cyan));dc.SetBrush(wxBrush(cyanlight));dc.DrawPolygon(4,pts);
            rect(60-rp,std::max(10.,up-24),2*rp,std::min(24.,up-10),cyan);
            if(boss>0)rect(60-bossd*unit/2,basey,bossd*unit,boss*unit,amber);
            dim(60-rd,109,60+rd,109);dim(7,up,7,basey);
            value(v(4)>0.5?_L("Requested square side"):_L("Requested base diameter"),dia," mm",3);
            value(_L("Requested base height"),height," mm",41);
            value(_L("Requested boss height"),boss," mm",79);
        }else if(kind_=="head-width"){
            const double width=std::max(0.,v(0)),lower=std::max(0.,v(1)),upper=std::max(0.,v(2));const int shape=int(v(3));
            const double rl=lower==0?13.:std::clamp(lower*8.,2.,28.),ru=upper==0?8.:std::clamp(upper*8.,2.,28.);
            const double length=std::clamp(20.+width*13.,20.,72.),y=94-length;
            wxPoint pts[4]={{p(57-rl),p(94)},{p(57+rl),p(94)},{p(57+ru),p(y)},{p(57-ru),p(y)}};
            dc.SetPen(wxPen(cyan));dc.SetBrush(wxBrush(cyanlight));dc.DrawPolygon(4,pts);
            if(shape==0)circle(57,y,ru,cyan,true);
            else if(shape==1||shape==2){wxPoint tip[3]={{p(57-ru),p(y)},{p(57+ru),p(y)},{p(57),p(y-std::min(14.,y))}};dc.DrawPolygon(3,tip);}
            else rect(57-ru,y-std::min(10.,y),ru*2,std::min(10.,y),cyan);
            dim(57-rl,103,57+rl,103);dim(8,y,8,94);value(_L("Head connecting width"),width," mm",3);
            if(lower==0){label(_L("Lower diameter: automatic"),126,42);}else value(_L("Lower connecting diameter"),lower," mm",41);
            if(upper==0){label(_L("Upper diameter: automatic"),126,79);}else value(_L("Upper connecting diameter"),upper," mm",79);
        }else if(kind_=="mini"){
            const double gap=std::max(.01,v(0)),shaft=std::max(.01,v(1)),tip=std::max(.01,v(2)),lower=v(5)>0?v(5):tip;
            const double sep=std::clamp(gap*14.,36.,82.),center=62.,yt=center-sep/2,yb=center+sep/2;
            rect(10,yt-7,104,7,cyanlight);rect(10,yb,104,7,cyanlight);
            const double r=std::clamp(shaft*8.,2.,20.),rt=std::clamp(tip*8.,2.,20.),rb=std::clamp(lower*8.,2.,20.);
            const double head1=v(6)>0?std::clamp(v(6)*10.,4.,sep/3):sep/5,head2=v(7)>0?std::clamp(v(7)*10.,4.,sep/3):sep/5;
            rect(62-r,yt+head1,2*r,std::max(1.,sep-head1-head2),cyan);
            line(62-rt,yt,62-r,yt+head1,cyan,3);line(62+rt,yt,62+r,yt+head1,cyan,3);
            line(62-r,yb-head2,62-rb,yb,cyan,3);line(62+r,yb-head2,62+rb,yb,cyan,3);dim(5,yt,5,yb);
            value(_L("Maximum gap"),gap," mm",3);value(_L("Miniature shaft diameter"),shaft," mm",41);
            label(_L("Upper / lower tip diameter"),126,79);label(wxString::Format("%.2f / %.2f mm",tip,lower),126,95);
        }else if(kind_=="branch"){
            const double diam=std::max(.01,v(0)),tip=std::max(.01,v(1)),base=std::max(.01,v(2)),sh=std::max(.01,v(3));
            const double r=std::clamp(diam*4.,2.,13.);rect(61-r,48,r*2,46,cyan);
            line(61,48,25,15,cyan,std::max(1,int(r)));line(61,48,94,15,cyan,std::max(1,int(r)));
            circle(25,15,std::clamp(tip*4.,1.,7.),amber,true);circle(94,15,std::clamp(tip*4.,1.,7.),amber,true);
            const double bd=std::clamp(base*7.,4.,91.);rect(61-bd/2,94,bd,std::clamp(sh*9.,1.,12.),cyanlight);
            dim(61-bd/2,111,61+bd/2,111);value(_L("Pillar diameter"),diam," mm",3);value(_L("Tip diameter"),tip," mm",41);value(_L("Base diameter"),base," mm",79);
        }else if(kind_=="contact-edit"){
            const int op=int(v(0));const double diameter=std::max(0.,v(1)),dx=v(2),dy=v(3),dz=v(4),angle=v(5),scale=v(6);
            const double r=std::clamp(diameter*5.,2.,12.);for(int i=0;i<3;++i)circle(25+i*35,65,r,cyan,true);
            if(op==0){line(18,15,100,100,red,2);line(100,15,18,100,red,2);label(_L("Delete selected contacts"),126,12);}
            else if(op==1){dim(25-r,45,25+r,45);value(_L("Support tip diameter"),diameter," mm",3);}
            else if(op==2){const double tx=60+std::clamp(dx*5.,-30.,30.),ty=60-std::clamp(dy*5.,-30.,30.);line(60,60,tx,ty,amber,3);circle(tx,ty,r,amber,false);
                value(_L("X offset"),dx," mm",3);value(_L("Y offset"),dy," mm",41);value(_L("Z offset"),dz," mm",79);}
            else{const double a=angle*3.141592653589793/180.,rs=std::clamp(scale/100.,.2,2.);line(60,60,60+30*std::cos(a)*rs,60-30*std::sin(a)*rs,amber,3);value(_L("Rotation angle"),angle,"°",3);value(_L("Contact layout scale"),scale,"%",41);}
        }else if(kind_=="plug"){
            const double entry=std::max(.01,v(0)),inner=std::max(.01,v(1)),clear=std::max(0.,v(2)),length=std::max(.01,v(3));
            const double r1=std::clamp(entry*5.,4.,34.),r2=std::clamp(inner*5.,4.,34.),h=std::clamp(length*5.,10.,80.);
            dc.SetPen(wxPen(cyan));dc.SetBrush(*wxTRANSPARENT_BRUSH);dc.DrawRectangle(p(16),p(12),p(92),p(90));
            const double pa=std::max(1.,r1-clear*5.),pb=std::max(1.,(v(4)>0.5?r2:r1)-clear*5.);
            wxPoint plug[4]={{p(62-pa),p(16)},{p(62+pa),p(16)},{p(62+pb),p(16+h)},{p(62-pb),p(16+h)}};
            dc.SetPen(wxPen(amber));dc.SetBrush(wxBrush(amber));dc.DrawPolygon(4,plug);dim(7,16,7,16+h);
            value(_L("Hole entry diameter"),entry," mm",3);value(_L("Radial plug clearance"),clear," mm",41);value(_L("Maximum plug length"),length," mm",79);
        }else if(kind_=="boolean"){
            const int operation=int(v(0));rect(13,23,62,62,cyanlight);rect(43,42,62,62,amber);
            if(operation==0){label(_L("Union"),126,28);}
            else if(operation==1){rect(43,42,32,43,bg);rect(75,42,30,62,bg);rect(43,85,32,19,bg);label(_L("Difference"),126,28);}
            else{rect(13,23,30,62,bg);rect(43,23,32,19,bg);rect(75,42,30,62,bg);rect(43,85,32,19,bg);label(_L("Intersection"),126,28);}
            label(_L("Illustrative operands"),126,59);
        }else if(kind_=="slice-mode"){
            const int mode=int(v(0));circle(61,62,42,cyan,true);circle(61,62,19,mode==2?cyan:bg,true);
            if(mode==0)label(_L("Regular"),126,28);else if(mode==1)label(_L("Even-odd"),126,28);else label(_L("Close holes"),126,28);
            label(_L("Illustrative slice topology"),126,59);
        }else if(kind_=="region"){
            rect(10,20,95,82,cyanlight);rect(10,20,46,82,cyan);rect(59,20,46,82,red);
            const int mode=int(v(0));label(mode==2?_L("Enforced regions only"):mode==1?_L("Automatic with exclusions"):_L("Inherit print profile"),126,7);
            value(_L("Enforcer volumes"),v(1),"",40);value(_L("Blocker volumes"),v(2),"",79);
        }else if(kind_=="island"){
            line(10,91,112,91,cyan,2);rect(27,26,74,9,amber);
            const int count=std::clamp(int(v(0)),1,8);
            for(int i=0;i<count;++i){const double x=count==1?64:29+70.*i/(count-1);circle(x,35,2.5,cyan,true);line(x,36,x,91,cyan,2);}
            value(_L("Maximum contacts per island"),count,"",3);value(_L("Minimum XY contact spacing"),v(1)," mm",41);
            if(v(2)>0.5)value(_L("Minimum layer contact"),v(3),"%",79);
        }else if(kind_=="brace"){
            const double a=std::clamp(v(0),0.,100.),b=std::clamp(v(1),0.,100.),diam=std::clamp(v(2),0.,100.);
            const int repeat=std::clamp(int(v(3)),1,5);const double step=v(4),joint=v(5),offset=v(6);
            rect(18,12,7,96,cyanlight);rect(104,12,7,96,cyanlight);
            for(int i=0;i<repeat;++i){
                const double a2=a+step*i,b2=b+step*i;if(a2<0.||a2>100.||b2<0.||b2>100.)continue;
                const double y1=108-.96*a2,y2=108-.96*b2;const int weight=std::clamp(int(diam/22.),1,5);
                if(joint>0.){
                    const double xj=25+(104-25)*std::clamp(joint/100.,0.,1.);
                    const double yj=std::clamp(y1+(y2-y1)*joint/100.-offset*7.,7.,110.);
                    line(25,y1,xj,yj,cyan,weight);line(xj,yj,104,y2,cyan,weight);circle(xj,yj,3.,amber,true);
                }else line(25,y1,104,y2,cyan,weight);
            }
            value(_L("First position along axis"),a,"%",3);value(_L("Second position along axis"),b,"%",41);value(_L("Diameter relative to smaller pillar"),diam,"%",79);
        }else if(kind_=="drain"){
            const double entry=std::max(0.,v(0)),inner=std::max(0.,v(1)),depth=std::max(0.,v(2)),tilt=v(3);
            const double r1=std::clamp(entry*5.,4.,35.),r2=std::clamp(inner*5.,4.,35.);
            const bool automatic=v(4)>0.5,relative=v(5,1)>0.5;const double len=automatic?56.:std::clamp(depth*4.,12.,77.);
            rect(12,15,100,90,cyanlight);
            dc.SetPen(wxPen(bg));dc.SetBrush(wxBrush(bg));wxPoint verts[4]={{p(62-r1),p(15)},{p(62+r1),p(15)},{p(62+r2),p(15+len)},{p(62-r2),p(15+len)}};dc.DrawPolygon(4,verts);
            dim(62-r1,7,62+r1,7);dim(10,15,10,15+len);
            value(_L("Entry diameter"),entry," mm",3);value(_L("Inner diameter"),inner," mm",40);
            if(automatic){label(_L("Automatic depth"),126,77);label(_L("Calculated on surface"),126,93);}else value(_L("Hole depth"),depth," mm",77);
            if(relative)label(wxString::Format(L"%.1f°",tilt),70,108);
        }
        dc.SelectObject(wxNullBitmap);SetBitmap(bmp);Refresh(false);
    }
};

// The actual reference text remains the single persisted state. This editor
// mirrors only its whitespace/comma-separated tokens and runs the existing
// parser before any explicit Apply. No inferred missing values or hardware
// changes. Cancel preserves the original text bit-for-bit.
inline void edit_reference_table(wxWindow* parent,wxTextCtrl* target,const wxString& title,
    const std::vector<wxString>& columns,size_t maxrows,const std::function<void(const wxString&)>& validate)
{
    if(!parent||!target||columns.empty()||maxrows==0)return;
    const wxString original=target->GetValue();
    const auto utf8=original.ToUTF8();if(!utf8&& !original.empty())return;
    const std::string raw=utf8?std::string(utf8.data(),utf8.length()):std::string{};
    std::vector<std::vector<wxString>> initial;
    std::istringstream lines(raw);lines.imbue(std::locale::classic());std::string line;
    while(std::getline(lines,line)){
        std::replace(line.begin(),line.end(),',',' ');
        std::istringstream input(line);input.imbue(std::locale::classic());std::string token;
        std::vector<wxString> row;
        while(input>>token)row.push_back(wxString::FromUTF8(token.c_str()));
        if(row.empty())continue;
        if(row.size()>columns.size()||initial.size()>=maxrows){
            wxMessageBox(_L("Reference text has too many columns or rows. Correct the original text before opening the table."),title,wxOK|wxICON_WARNING,parent);return;
        }
        row.resize(columns.size());initial.push_back(std::move(row));
    }
    wxDialog dialog(parent,wxID_ANY,title,wxDefaultPosition,parent->FromDIP(wxSize(870,450)),wxDEFAULT_DIALOG_STYLE|wxRESIZE_BORDER);
    dialog.SetName("entropy-resin-reference-table");
    auto* layout=new wxBoxSizer(wxVERTICAL);
    auto* help=new wxStaticText(&dialog,wxID_ANY,_L("Enter exact reference values. A hyphen means unknown or inherited only where the original parser permits it; blank is not zero. Apply checks the existing native parser. No device settings are applied."));
    help->Wrap(dialog.FromDIP(750));layout->Add(help,0,wxEXPAND|wxALL,dialog.FromDIP(8));
    auto* grid=new wxGrid(&dialog,wxID_ANY);grid->SetName("entropy-resin-reference-table-grid");
    grid->CreateGrid(int(initial.size()),int(columns.size()));grid->SetRowLabelSize(dialog.FromDIP(38));
    for(size_t c=0;c<columns.size();++c){grid->SetColLabelValue(int(c),columns[c]);grid->SetColSize(int(c),dialog.FromDIP(c==0?100:115));}
    for(size_t row=0;row<initial.size();++row)for(size_t col=0;col<columns.size();++col)grid->SetCellValue(int(row),int(col),initial[row][col]);
    layout->Add(grid,1,wxEXPAND|wxALL,dialog.FromDIP(6));auto* actions=new wxBoxSizer(wxHORIZONTAL);
    auto* add=new wxButton(&dialog,wxID_ANY,_L("Add row"));add->SetName("entropy-resin-reference-add");actions->Add(add,0,wxALL,dialog.FromDIP(4));
    auto* remove=new wxButton(&dialog,wxID_ANY,_L("Remove selected row"));remove->SetName("entropy-resin-reference-remove");actions->Add(remove,0,wxALL,dialog.FromDIP(4));
    auto* status=new wxStaticText(&dialog,wxID_ANY,"");actions->Add(status,1,wxALIGN_CENTER_VERTICAL|wxALL,dialog.FromDIP(4));layout->Add(actions,0,wxEXPAND);
    auto* footer=new wxBoxSizer(wxHORIZONTAL);footer->AddStretchSpacer();
    auto* apply=new wxButton(&dialog,wxID_OK,_L("Apply table values"));apply->SetName("entropy-resin-reference-apply");footer->Add(apply,0,wxALL,dialog.FromDIP(4));footer->Add(new wxButton(&dialog,wxID_CANCEL,_L("Cancel")),0,wxALL,dialog.FromDIP(4));layout->Add(footer,0,wxEXPAND);
    auto update_buttons=[&]{add->Enable(size_t(grid->GetNumberRows())<maxrows);remove->Enable(grid->GetNumberRows()>0);};
    add->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){if(size_t(grid->GetNumberRows())<maxrows){grid->AppendRows(1);grid->SetGridCursor(grid->GetNumberRows()-1,0);update_buttons();}});
    remove->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){grid->SaveEditControlValue();grid->DisableCellEditControl();const int row=grid->GetGridCursorRow();if(row>=0&&row<grid->GetNumberRows())grid->DeleteRows(row,1);update_buttons();});
    wxString replacement;
    apply->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){
        grid->SaveEditControlValue();grid->DisableCellEditControl();
        std::vector<std::vector<wxString>> collected;wxString normalized;
        for(int row=0;row<grid->GetNumberRows();++row){
            std::vector<wxString> cells;bool any=false;
            for(int col=0;col<grid->GetNumberCols();++col){
                wxString value=grid->GetCellValue(row,col);value.Trim(true).Trim(false);
                if(value.Find(',')!=wxNOT_FOUND||value.Find(' ')!=wxNOT_FOUND||value.Find('\t')!=wxNOT_FOUND||value.Find('\n')!=wxNOT_FOUND){
                    status->SetLabel(_L("Each cell must contain exactly one reference token."));return;
                }
                any|=!value.empty();cells.push_back(value);
            }
            if(!any)continue;
            if(std::any_of(cells.begin(),cells.end(),[](const auto& cell){return cell.empty();})){status->SetLabel(_L("Complete each populated row. Use '-' only where allowed."));return;}
            if(!normalized.empty())normalized+="\n";
            for(size_t c=0;c<cells.size();++c){if(c)normalized+=",";normalized+=cells[c];}
            collected.push_back(std::move(cells));
        }
        try{replacement=collected==initial?original:normalized;validate(replacement);dialog.EndModal(wxID_OK);}
        catch(const std::exception& e){status->SetLabel(localize_diagnostic(e.what()));dialog.Layout();}
    });
    update_buttons();dialog.SetSizer(layout);dialog.SetMinSize(dialog.FromDIP(wxSize(600,340)));dialog.CentreOnParent();
    if(show_dialog(dialog)==wxID_OK&&replacement!=original)target->SetValue(replacement);
}
inline wxBitmap metric_bars(wxWindow* parent,const std::vector<std::pair<wxString,double>>& data,const wxString& unit)
{
    // The chart follows the actual dialog width instead of forcing 680 DIP
    // onto a small tool dialog and hiding the corresponding numeric values.
    const int width=std::clamp(parent->GetClientSize().x-parent->FromDIP(44),parent->FromDIP(310),parent->FromDIP(680));
    const wxSize size(width,parent->FromDIP(int(14+26*std::max<size_t>(1,data.size()))));
    wxBitmap bitmap(size.x,size.y,24);wxMemoryDC dc(bitmap);const auto bg=panel_background(),fg=panel_foreground();
    dc.SetBackground(wxBrush(bg));dc.Clear();dc.SetTextForeground(fg);dc.SetFont(parent->GetFont());
    double maximum=1.;for(const auto& row:data)if(std::isfinite(row.second))maximum=std::max(maximum,row.second);
    static const wxColour colors[]={wxColour(39,151,185),wxColour(217,149,43),wxColour(66,166,132),wxColour(164,112,209),wxColour(205,73,80)};
    auto p=[&](int dip){return parent->FromDIP(dip);};
    auto value_text=[&](double value){return !std::isfinite(value)||value<0.?_L("Unknown"):
        unit.empty()?wxString::Format("%.0f",value):wxString::Format("%.2f",value)+" "+unit;};
    int max_value=p(46);for(const auto& row:data)max_value=std::max(max_value,dc.GetTextExtent(value_text(row.second)).x);
    const int value_x=size.x-p(6)-max_value,bar_start=std::min(p(235),std::max(p(92),size.x*42/100));
    const int bar_width=std::max(p(8),value_x-bar_start-p(7));
    for(size_t i=0;i<data.size();++i){
        const int y=p(6+26*int(i));auto label=data[i].first;
        const int label_limit=bar_start-p(12);
        if(dc.GetTextExtent(label).x>label_limit){
            while(!label.empty()&&dc.GetTextExtent(label+"...").x>label_limit)label=label.Left(label.size()-1);
            label+="...";
        }
        dc.DrawText(label,p(6),y);
        const auto value=data[i].second;
        if(std::isfinite(value)&&value>0.){
            const auto color=colors[i%5];dc.SetPen(wxPen(color));dc.SetBrush(wxBrush(color));
            dc.DrawRectangle(bar_start,y+p(2),std::max(1,int(std::lround(bar_width*value/maximum))),p(16));
        }
        dc.DrawText(value_text(value),value_x,y);
    }
    dc.SelectObject(wxNullBitmap);return bitmap;
}

inline wxBitmap compare_metrics(wxWindow* parent,const std::vector<std::tuple<wxString,double,double>>& data)
{
    const auto size=parent->FromDIP(wxSize(680,22+int(34*std::max<size_t>(1,data.size()))));
    wxBitmap bitmap(size.x,size.y,24);wxMemoryDC dc(bitmap);
    const auto bg=panel_background(),fg=panel_foreground();
    dc.SetBackground(wxBrush(bg));dc.Clear();dc.SetTextForeground(fg);dc.SetFont(parent->GetFont());
    const double scale=size.x/680.;auto p=[&](double x){return int(std::lround(x*scale));};
    const wxColour before(128,143,158),after(38,154,190);
    dc.DrawText(_L("Original / proposed (per metric)"),p(8),p(2));
    for(size_t i=0;i<data.size();++i){
        const auto& [label,x,y]=data[i];const int row=p(22+34*i);
        wxString clipped=label;while(clipped.size()>4&&dc.GetTextExtent(clipped).x>p(208))clipped=clipped.Left(clipped.size()-2)+"…";
        dc.DrawText(clipped,p(6),row+p(7));
        if(!std::isfinite(x)||!std::isfinite(y)||x<0.||y<0.){dc.DrawText(_L("Unknown"),p(222),row);continue;}
        const double max=std::max({1.,x,y});
        if(x>0.){dc.SetPen(wxPen(before));dc.SetBrush(wxBrush(before));dc.DrawRectangle(p(225),row,p(315*x/max),p(12));}
        if(y>0.){dc.SetPen(wxPen(after));dc.SetBrush(wxBrush(after));dc.DrawRectangle(p(225),row+p(14),p(315*y/max),p(12));}
        dc.DrawText(wxString::Format("%.0f / %.0f",x,y),p(548),row+p(7));
    }
    dc.SelectObject(wxNullBitmap);return bitmap;
}
inline wxBitmap area_plot(wxWindow* parent,const std::vector<std::pair<double,double>>& layers)
{
    // Plot directly at the report's usable client width; vertical scrolling
    // remains available for the other report charts, not for hidden values.
    const int width=std::clamp(parent->GetClientSize().x-parent->FromDIP(52),parent->FromDIP(340),parent->FromDIP(680));
    const wxSize size(width,parent->FromDIP(184));wxBitmap bitmap(size.x,size.y,24);wxMemoryDC dc(bitmap);
    const auto bg=panel_background(),fg=panel_foreground();
    dc.SetBackground(wxBrush(bg));dc.Clear();dc.SetTextForeground(fg);dc.SetFont(parent->GetFont());
    auto p=[&](int v){return parent->FromDIP(v);};
    auto title=_L("Merged layer area / disconnected area (mm²)");
    if(dc.GetTextExtent(title).x>width-p(16)){while(!title.empty()&&dc.GetTextExtent(title+"...").x>width-p(16))title=title.Left(title.size()-1);title+="...";}
    dc.DrawText(title,p(8),p(3));
    if(layers.empty()){dc.DrawText(_L("No completed layer data"),p(10),p(45));dc.SelectObject(wxNullBitmap);return bitmap;}
    double peak=1e-8;
    for(const auto& [merged,island]:layers)if(std::isfinite(merged)&&std::isfinite(island))peak=std::max({peak,merged,island});
    constexpr int bins_max=600;const size_t bins=std::min<size_t>(bins_max,layers.size());
    const auto peak_label=wxString::Format("%.2f",peak);
    const int left=std::max(p(52),dc.GetTextExtent(peak_label).x+p(10)),right=width-p(17),bottom=p(146);
    dc.SetPen(wxPen(fg));dc.DrawLine(left,p(25),left,bottom);dc.DrawLine(left,bottom,right,bottom);
    dc.DrawText(peak_label,p(4),p(26));dc.DrawText("0",std::max(p(4),left-p(23)),p(130));
    const wxColour blue(39,151,185),amber(218,149,43);
    for(size_t i=0;i<bins;++i){
        const size_t start=i*layers.size()/bins,end=(i+1)*layers.size()/bins;
        double a=0.,b=0.;
        for(size_t k=start;k<end;++k){if(std::isfinite(layers[k].first))a=std::max(a,layers[k].first);
            if(std::isfinite(layers[k].second))b=std::max(b,layers[k].second);}
        const int x=left+1+int(std::lround(std::max(1,right-left-2)*double(i)/std::max<size_t>(1,bins-1)));
        dc.SetPen(wxPen(blue));dc.DrawLine(x,bottom,x,bottom-int(std::lround(p(117)*a/peak)));
        if(b>0.){dc.SetPen(wxPen(amber,std::max(1,p(2))));dc.DrawLine(x,bottom,x,bottom-int(std::lround(p(117)*b/peak)));}
    }
    dc.DrawText("1",left,p(149));const auto last=wxString::Format("%llu",static_cast<unsigned long long>(layers.size()));
    dc.DrawText(last,right-dc.GetTextExtent(last).x,p(149));
    const auto label=layers.size()>bins?_L("Peak in each plotted layer bin"):_L("Physical layer index");
    dc.DrawText(label,std::max(p(6),(width-dc.GetTextExtent(label).x)/2),p(165));
    dc.SelectObject(wxNullBitmap);return bitmap;
}

inline wxStaticBitmap* metric_panel(wxWindow* parent,wxSizer* layout,const wxString& name,const wxBitmap& image,int height=150)
{
    auto* scroll=new wxScrolledWindow(parent,wxID_ANY,wxDefaultPosition,wxDefaultSize,wxHSCROLL|wxVSCROLL);
    scroll->SetScrollRate(parent->FromDIP(8),parent->FromDIP(8));scroll->SetMinSize(parent->FromDIP(wxSize(420,height)));
    auto* content=new wxBoxSizer(wxVERTICAL);scroll->SetSizer(content);
    auto* chart=new wxStaticBitmap(scroll,wxID_ANY,image);chart->SetName(name);
    content->Add(chart,0,wxALL,parent->FromDIP(2));scroll->FitInside();layout->Add(scroll,0,wxEXPAND|wxALL,parent->FromDIP(4));return chart;
}
inline void update_metric_panel(wxStaticBitmap* chart,const wxBitmap& image)
{
    chart->SetBitmap(image);
    if(auto* scroll=dynamic_cast<wxScrolledWindow*>(chart->GetParent())){scroll->Layout();scroll->FitInside();}
}
}
