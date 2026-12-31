#pragma once
// Native, theme-aware SVG glyphs shared by the resin workspace ribbon and tool cards.
#include <wx/button.h>
#include <wx/bmpbndl.h>
#include <wx/settings.h>
#include <wx/colour.h>
#include <wx/image.h>
#include <wx/tooltip.h>
#include <vector>
#include "nanosvg/nanosvg.h"
#include "nanosvg/nanosvgrast.h"
#include <string>
#include <string_view>
namespace Slic3r::GUI::resin_ui {
// Modal live preset navigator; jumps to native editable fields.
void show_parameter_atlas(wxWindow* parent);
inline wxBitmapBundle glyph(const char* id, int dip=24)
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
        {"geometry","M12 2l8 4v9l-8 4-8-4V6Z M4 6l8 4 8-4 M12 10v9 M12 21h10 M19 18l3 3-3 3"},
    };
    const char* path=art[0].path;
    for(const auto& a:art)if(std::string_view(a.id)==id){path=a.path;break;}
    const wxColour bg=wxSystemSettings::GetColour(wxSYS_COLOUR_BTNFACE);
    const char* ink=(int(bg.Red())+int(bg.Green())+int(bg.Blue())<390)?"#64CAE9":"#186B92";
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
inline void decorate(wxButton* button,const char* id,int dip=24)
{
    button->SetBitmap(glyph(id,dip));
    button->SetBitmapMargins(button->FromDIP(4),button->FromDIP(3));
    if(!button->GetToolTip())button->SetToolTip(button->GetLabelText());
}
}
