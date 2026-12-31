#include "libslic3r/SLA/MeshRepair.hpp"
#include "libslic3r/SLA/VariableScenePreview.hpp"
#include "libslic3r/SLA/VariableWorkspaceState.hpp"
#include "libslic3r/SLA/LaserMachineProfile.hpp"
#include "libslic3r/SLA/VariableWorkStatistics.hpp"
#include "libslic3r/SLA/LaserOriginalHandoff.hpp"
#include "libslic3r/SLA/VariableArcScanDraft.hpp"
#include "libslic3r/SLA/VariableArcFrameDraft.hpp"
#include "libslic3r/SLA/ArcReferenceRecipeDraft.hpp"
#include "libslic3r/SLA/ArcReferenceRecipeDraft.hpp"
#include <wx/grid.h>
#include "libslic3r/SLA/VariableSLAGeometrySnapshot.hpp"
#include <thread>
#include <atomic>
#include <wx/gauge.h>
#include <locale>
#include <cctype>
#include "MainFrame.hpp"
#include "ResinWorkspaceVisual.hpp"

#include <wx/scrolwin.h>
#include <wx/slider.h>
#include <wx/timer.h>
#include <wx/event.h>
#include <wx/button.h>
#include <wx/dialog.h>
#include <wx/textctrl.h>
#include <wx/stattext.h>
#include <wx/statbox.h>
#include <wx/treectrl.h>
#include <wx/choicdlg.h>
#include <wx/choice.h>
#include <wx/checklst.h>
#include <wx/checkbox.h>
#include <wx/textdlg.h>
#include <cmath>
#include <limits>
#include <wx/msgdlg.h>
#include "slic3r/GUI/Event.hpp"
#include <wx/gdicmn.h>
#include <wx/dcclient.h>
#include <wx/dcmemory.h>
#include <fstream>
#include "libslic3r/Utils.hpp"
#include "slic3r/GUI/GUI_Utils.hpp"
#include <wx/filehistory.h>
#include "slic3r/GUI/BBLTopbar.hpp"
#include "libslic3r/Format/bbs_3mf.hpp"
#include "libslic3r/Format/SL1.hpp"
#include "libslic3r/Format/GOO.hpp"
#include "libslic3r/Format/CTB.hpp"
#include "libslic3r/Format/PHZ.hpp"
#include "libslic3r/Format/ArcSlaJob.hpp"
#include "libslic3r/Format/ArcSlaConfig.hpp"
#include <boost/lexical_cast.hpp>
#include <optional>
#include "slic3r/GUI/GLToolbar.hpp"
#include "libslic3r/Preset.hpp"
#include <functional>
#include <memory>
#include <wx/busycursor.h>
#include <cstddef>
#include "slic3r/GUI/Project.hpp"
#include <wx/bookctrl.h>
#include "slic3r/GUI/LazyPage.hpp"
#include "slic3r/GUI/Monitor.hpp"
#include "slic3r/GUI/PrinterWebView.hpp"
#include "slic3r/GUI/MultiMachinePage.hpp"
#include "slic3r/GUI/CalibrationPanel.hpp"
#include "slic3r/GUI/ReleaseNote.hpp"
#include "slic3r/GUI/GUI.hpp"
#include <vector>
#include "libslic3r/PublishSettings.hpp"
#include "libslic3r/Config.hpp"
#include "slic3r/GUI/Widgets/StateColor.hpp"
#include <wx/colour.h>
#include "slic3r/GUI/FilamentGroupPopup.hpp"
#include "slic3r/GUI/Widgets/SideMenuPopup.hpp"
#include <utility>
#include "libslic3r/libslic3r.h"
#include <nlohmann/json.hpp>
#include <algorithm>
#include <wx/dirdlg.h>
#include <exception>
#include <stdexcept>
#include <wx/filedlg.h>
#include "slic3r/GUI/Lazy.hpp"
#include <wx/filefn.h>
#include <string>
#include <sstream>
#include <wx/base64.h>
#include <ctime>
#include <boost/filesystem/operations.hpp>
#include "slic3r/GUI/calib_dlg.hpp"
#include "slic3r/GUI/ParamsPanel.hpp"
#include "slic3r/GUI/UnsavedChangesDialog.hpp"
#include "slic3r/GUI/Widgets/SideButton.hpp"
#include <wx/panel.h>
#include <wx/settings.h>
#include <wx/textentry.h>
#include <wx/spinctrl.h>
#include <wx/statbmp.h>
#include <wx/image.h>
#include <wx/notebook.h>
#include <wx/listbook.h>
#include <wx/simplebook.h>
#include <wx/icon.h>
#include <wx/sizer.h>
#include <wx/menu.h>
#include <wx/progdlg.h>
#include <wx/tooltip.h>
//#include <wx/glcanvas.h>
#include <wx/filename.h>
#include <wx/debug.h>
#include <wx/toplevel.h>
#include <wx/utils.h>

#include <boost/algorithm/string/predicate.hpp>
#include <boost/log/trivial.hpp>
#include <boost/property_tree/ptree.hpp>
#include <wx/webview.h>

#include "libslic3r/Print.hpp"
#include "libslic3r/Polygon.hpp"
#include "libslic3r/PrintConfig.hpp"
#include "libslic3r/SLAPrint.hpp"
#include <boost/uuid/random_generator.hpp>
#include <boost/uuid/uuid_io.hpp>
#include "libslic3r/SLA/SupportBrush.hpp"
#include "libslic3r/SLA/Rotfinder.hpp"
#include "libslic3r/PresetBundle.hpp"

#include "Tab.hpp"
#include "ProgressStatusBar.hpp"
#include "3DScene.hpp"
#include "ParamsDialog.hpp"
#include "PrintHostDialogs.hpp"
#include "libslic3r_version.h"
#include "wxExtensions.hpp"
#include "GUI_ObjectList.hpp"
#include "Mouse3DController.hpp"
//#include "RemovableDriveManager.hpp"
#include "InstanceCheck.hpp"
#include "I18N.hpp"
#include "GLCanvas3D.hpp"
#include "Plater.hpp"
#include "BackgroundSlicingProcess.hpp"
#ifdef SLIC3R_CAD
#include "slic3r/GUI/CAD/DesignPanel.hpp"
#include "slic3r/GUI/CAD/McpControl.hpp"
#endif
#include "WebViewDialog.hpp"
#include "../Utils/Process.hpp"
// BBS
#include "PartPlate.hpp"
#include "Preferences.hpp"
#include "Widgets/Button.hpp"
#include "Widgets/ProgressDialog.hpp"
#include "Widgets/StaticBox.hpp"
#include "BindDialog.hpp"
#include "../Utils/MacDarkMode.hpp"
#include "../Utils/NetworkAgentFactory.hpp"
#include "../Utils/PrintHost.hpp"

#include "GUI_App.hpp"
#include "ImGuiWrapper.hpp"
#include "OpenGLManager.hpp"
#include "Shortcuts.hpp"
#include "UnsavedChangesDialog.hpp"
#include "PublishSettingsDialog.hpp"
#include "MsgDialog.hpp"
#include "Notebook.hpp"
#include "GUI_Factories.hpp"
#include "NotificationManager.hpp"
#include "MarkdownTip.hpp"
#include "NetworkTestDialog.hpp"
#include "SceneBenchmark.hpp"
#include "ConfigWizard.hpp"
#include "Widgets/WebView.hpp"
#include "DailyTips.hpp"
#include "FilamentMapDialog.hpp"

#include "DeviceCore/DevManager.h"

#ifdef _WIN32
#include <dbt.h>
#include <shlobj.h>
#include <shellapi.h>
#endif // _WIN32

#ifdef __WXGTK__
#include <gtk/gtk.h>
#include <wx/glcanvas.h>
#endif // __WXGTK__
#include <slic3r/GUI/CreatePresetsDialog.hpp>
#include "libslic3r/AppConfig.hpp"
#include "libslic3r/Model.hpp"
#include "libslic3r/CutUtils.hpp"
#include "libslic3r/MeshBoolean.hpp"
#include "slic3r/GUI/DeviceManager.hpp"
#include "slic3r/GUI/Gizmos/GLGizmosManager.hpp"
#include "slic3r/GUI/IdleScheduler.hpp"
#include "slic3r/GUI/ImGuiWrapper.hpp"
#include "slic3r/GUI/Jobs/Worker.hpp"
#include "slic3r/GUI/KeyChord.hpp"
#include "slic3r/GUI/ParamsPanel.hpp"
#include "slic3r/GUI/Tabbook.hpp"
#include "slic3r/GUI/Widgets/SideButton.hpp"
#include "slic3r/plugin/host/PluginPages.hpp"
#include "slic3r/Utils/NetworkAgent.hpp"
#include <wx/defs.h>
#include <cassert>
#include <wx/display.h>
#include <wx/window.h>


using json = nlohmann::json;

namespace Slic3r {
namespace GUI {

wxDEFINE_EVENT(EVT_SELECT_TAB, wxCommandEvent);
wxDEFINE_EVENT(EVT_HTTP_ERROR, wxCommandEvent);
wxDEFINE_EVENT(EVT_USER_LOGIN, wxCommandEvent);
wxDEFINE_EVENT(EVT_USER_LOGIN_HANDLE, wxCommandEvent);
wxDEFINE_EVENT(EVT_CHECK_PRIVACY_VER, wxCommandEvent);
wxDEFINE_EVENT(EVT_CHECK_PRIVACY_SHOW, wxCommandEvent);
wxDEFINE_EVENT(EVT_SHOW_IP_DIALOG, wxCommandEvent);
wxDEFINE_EVENT(EVT_UPDATE_MACHINE_LIST, wxCommandEvent);
wxDEFINE_EVENT(EVT_UPDATE_PRESET_CB, SimpleEvent);



// BBS: backup
wxDEFINE_EVENT(EVT_BACKUP_POST, wxCommandEvent);
wxDEFINE_EVENT(EVT_LOAD_URL, wxCommandEvent);
wxDEFINE_EVENT(EVT_LOAD_PRINTER_URL, LoadPrinterViewEvent);

enum class ERescaleTarget
{
    Mainframe,
    SettingsDialog
};

namespace {

bool focus_is_text_field(wxWindow* focus)
{
    if (dynamic_cast<wxTextEntryBase*>(focus) || dynamic_cast<wxWebView*>(focus))
        return true; // a web page can have its own text fields
    if (dynamic_cast<wxSpinCtrl*>(focus) || dynamic_cast<wxSpinCtrlDouble*>(focus))
        return true; // the native Windows spin control is not a wxTextEntry
    return false;
}

// Only a scene canvas draws ImGui, and a hidden one can keep the wx focus after a tab switch.
const ImGuiWrapper* focused_canvas_imgui(wxWindow* focus)
{
    if (!OpenGLManager::is_scene_canvas(focus) || !focus->IsShownOnScreen())
        return nullptr;
    return wxGetApp().imgui();
}

// Space opens the speed dial, but it is the activation key for buttons, checkboxes and other
// controls, so only take Space when the focused window has no keyboard-activation meaning of its
// own. Canvases (GLCanvas3D) and panels are not controls and fall through to "open"; the Notebook
// itself does too, so Space still opens the dial on any page.
bool focus_keeps_space(wxWindow* focus)
{
    if (!focus)
        return false;
    if (dynamic_cast<::Button*>(focus))
        return true; // custom button: Space clicks it (it is a wxWindow, not a wxControl)
    if (dynamic_cast<StaticBox*>(focus))
        return true; // custom composites (ComboBox, SpinInput, ...) activate with Space and are wxWindow
    if (dynamic_cast<wxControl*>(focus) && !dynamic_cast<Notebook*>(focus))
        return true; // stock button/checkbox/choice/list/etc. keep Space
    return false;
}

} // namespace

#ifdef __WXGTK__
// A thin transparent panel placed at a window edge to handle resize.
// Works regardless of underlying content (GLCanvas3D, wxWebView, etc.)
// because these panels are Raise()'d above all siblings, so their GDK
// windows receive pointer events even over WebKit2GTK or GL surfaces.
class ResizeEdgePanel : public wxPanel
{
public:
    enum Edge { Bottom, Left, Right };

    static constexpr int BORDER_PX = 5;

    ResizeEdgePanel(MainFrame* frame, Edge edge)
        : wxPanel(frame, wxID_ANY, wxDefaultPosition, wxDefaultSize,
                  wxBORDER_NONE)
        , m_frame(frame)
        , m_edge(edge)
    {
        SetBackgroundStyle(wxBG_STYLE_TRANSPARENT);
        Bind(wxEVT_MOTION,       &ResizeEdgePanel::OnCursorUpdate, this);
        Bind(wxEVT_ENTER_WINDOW, &ResizeEdgePanel::OnCursorUpdate, this);
        Bind(wxEVT_LEFT_DOWN,    &ResizeEdgePanel::OnLeftDown,     this);
        Bind(wxEVT_LEAVE_WINDOW, &ResizeEdgePanel::OnLeave,        this);
        Bind(wxEVT_PAINT,        &ResizeEdgePanel::OnPaint,        this);
    }

private:
    void OnPaint(wxPaintEvent&)
    {
        wxPaintDC dc(this);
        // Transparent — draw nothing
    }

    GdkWindowEdge get_gdk_edge(const wxPoint& pos) const
    {
        wxSize size = GetSize();
        switch (m_edge) {
        case Bottom:
            if (pos.x < BORDER_PX)           return GDK_WINDOW_EDGE_SOUTH_WEST;
            if (pos.x > size.x - BORDER_PX)  return GDK_WINDOW_EDGE_SOUTH_EAST;
            return GDK_WINDOW_EDGE_SOUTH;
        case Left:
            if (pos.y < BORDER_PX)            return GDK_WINDOW_EDGE_NORTH_WEST;
            if (pos.y > size.y - BORDER_PX)   return GDK_WINDOW_EDGE_SOUTH_WEST;
            return GDK_WINDOW_EDGE_WEST;
        case Right:
            if (pos.y < BORDER_PX)            return GDK_WINDOW_EDGE_NORTH_EAST;
            if (pos.y > size.y - BORDER_PX)   return GDK_WINDOW_EDGE_SOUTH_EAST;
            return GDK_WINDOW_EDGE_EAST;
        }
        return GDK_WINDOW_EDGE_SOUTH;
    }

    void OnCursorUpdate(wxMouseEvent& evt)
    {
        GdkWindowEdge edge = get_gdk_edge(evt.GetPosition());
        const char* name;
        switch (edge) {
        case GDK_WINDOW_EDGE_NORTH:       name = "n-resize";  break;
        case GDK_WINDOW_EDGE_SOUTH:       name = "s-resize";  break;
        case GDK_WINDOW_EDGE_WEST:        name = "w-resize";  break;
        case GDK_WINDOW_EDGE_EAST:        name = "e-resize";  break;
        case GDK_WINDOW_EDGE_NORTH_WEST:  name = "nw-resize"; break;
        case GDK_WINDOW_EDGE_NORTH_EAST:  name = "ne-resize"; break;
        case GDK_WINDOW_EDGE_SOUTH_WEST:  name = "sw-resize"; break;
        case GDK_WINDOW_EDGE_SOUTH_EAST:  name = "se-resize"; break;
        default:                          name = "s-resize";  break;
        }
        if (name == m_last_cursor_name) return;
        m_last_cursor_name = name;

        GdkDisplay* display = gtk_widget_get_display(m_widget);
        GdkCursor*  cursor  = gdk_cursor_new_from_name(display, name);
        if (cursor) {
            gdk_window_set_cursor(gtk_widget_get_window(m_widget), cursor);
            g_object_unref(cursor);
        }
    }

    void OnLeave(wxMouseEvent&)
    {
        m_last_cursor_name = nullptr;
        gdk_window_set_cursor(gtk_widget_get_window(m_widget), nullptr);
    }

    void OnLeftDown(wxMouseEvent& evt)
    {
        if (m_frame->IsMaximized() || m_frame->IsFullScreen())
            return;

        GdkWindowEdge edge = get_gdk_edge(evt.GetPosition());
        wxPoint mouse = ClientToScreen(evt.GetPosition());

        gtk_window_begin_resize_drag(
            GTK_WINDOW(m_frame->m_widget),
            edge,
            1,  // left button
            mouse.x, mouse.y,
            gtk_get_current_event_time());
    }

    MainFrame*    m_frame;
    Edge          m_edge;
    const char*   m_last_cursor_name{nullptr};
};
#endif // __WXGTK__

#ifdef __APPLE__
class OrcaSlicerTaskBarIcon : public wxTaskBarIcon
{
public:
    OrcaSlicerTaskBarIcon(wxTaskBarIconType iconType = wxTBI_DEFAULT_TYPE) : wxTaskBarIcon(iconType) {}
    wxMenu *CreatePopupMenu() override {
        wxMenu *menu = new wxMenu;
        if (wxGetApp().app_config->get("single_instance") == "false") {
            // Only allow opening a new PrusaSlicer instance on OSX if "single_instance" is disabled,
            // as starting new instances would interfere with the locking mechanism of "single_instance" support.
            append_menu_item(menu, wxID_ANY, _L("New Window"), _L("Open a new window"),
            [](wxCommandEvent&) { start_new_slicer(); }, "", nullptr);
        }
//        append_menu_item(menu, wxID_ANY, _L("G-code Viewer") + dots, _L("Open G-code Viewer"),
//            [](wxCommandEvent&) { start_new_gcodeviewer_open_file(); }, "", nullptr);
        return menu;
    }
};
/*class GCodeViewerTaskBarIcon : public wxTaskBarIcon
{
public:
    GCodeViewerTaskBarIcon(wxTaskBarIconType iconType = wxTBI_DEFAULT_TYPE) : wxTaskBarIcon(iconType) {}
    wxMenu *CreatePopupMenu() override {
        wxMenu *menu = new wxMenu;
        append_menu_item(menu, wxID_ANY, _L("Open PrusaSlicer"), _L("Open a new PrusaSlicer"),
            [](wxCommandEvent&) { start_new_slicer(nullptr, true); }, "", nullptr);
        //append_menu_item(menu, wxID_ANY, _L("G-code Viewer") + dots, _L("Open new G-code Viewer"),
        //    [](wxCommandEvent&) { start_new_gcodeviewer_open_file(); }, "", nullptr);
        return menu;
    }
};*/
#endif // __APPLE__

// Load the icon either from the exe, or from the ico file.
static wxIcon main_frame_icon(GUI_App::EAppMode app_mode)
{
#if _WIN32
    std::wstring path(size_t(MAX_PATH), wchar_t(0));
    int len = int(::GetModuleFileName(nullptr, path.data(), MAX_PATH));
    if (len > 0 && len < MAX_PATH) {
        path.erase(path.begin() + len, path.end());
        //BBS: remove GCodeViewer as seperate APP logic
        /*if (app_mode == GUI_App::EAppMode::GCodeViewer) {
            // Only in case the slicer was started with --gcodeviewer parameter try to load the icon from prusa-gcodeviewer.exe
            // Otherwise load it from the exe.
            for (const std::wstring_view exe_name : { std::wstring_view(L"prusa-slicer.exe"), std::wstring_view(L"prusa-slicer-console.exe") })
                if (boost::iends_with(path, exe_name)) {
                    path.erase(path.end() - exe_name.size(), path.end());
                    path += L"prusa-gcodeviewer.exe";
                    break;
                }
        }*/
    }
    return wxIcon(path, wxBITMAP_TYPE_ICO);
#else // _WIN32
    return wxIcon(Slic3r::var("OrcaSlicer_128px.png"), wxBITMAP_TYPE_PNG);
#endif // _WIN32
}

// BBS
#ifndef __APPLE__
#define BORDERLESS_FRAME_STYLE (wxRESIZE_BORDER | wxMINIMIZE_BOX | wxMAXIMIZE_BOX | wxCLOSE_BOX)
#else
#define BORDERLESS_FRAME_STYLE (wxMINIMIZE_BOX | wxMAXIMIZE_BOX | wxCLOSE_BOX)
#endif

wxDEFINE_EVENT(EVT_SYNC_CLOUD_PRESET,     SimpleEvent);

MainFrame::~MainFrame() = default;

MainFrame::MainFrame() :
DPIFrame(NULL, wxID_ANY, "", wxDefaultPosition, wxDefaultSize, BORDERLESS_FRAME_STYLE, "mainframe")
    , m_printhost_queue_dlg(new PrintHostQueueDialog(this))
    // BBS
    , m_recent_projects(18)
    , m_settings_dialog(this)
    , m_idle([] { return wxGetApp().input_idle_ms(); })
    , m_diff_dialog(std::make_unique<Lazy<DiffPresetDialog>>("compare_presets", 100, [this] { return make_diff_dialog(); }))
{
#ifdef __WXOSX__
    set_miniaturizable(GetHandle());
#endif

#ifdef __WXGTK__
    m_gdkDecor = 0;

    m_edge_bottom = new ResizeEdgePanel(this, ResizeEdgePanel::Bottom);
    m_edge_left   = new ResizeEdgePanel(this, ResizeEdgePanel::Left);
    m_edge_right  = new ResizeEdgePanel(this, ResizeEdgePanel::Right);
#endif

#ifdef __WXMSW__
    if (HWND hWnd = GetHandle(); hWnd != nullptr) {
        LONG_PTR style = GetWindowLongPtr(hWnd, GWL_STYLE);
        if ((style & WS_CAPTION) != 0) {
            SetWindowLongPtr(hWnd, GWL_STYLE, style & ~WS_CAPTION);
            SetWindowPos(hWnd, nullptr, 0, 0, 0, 0,
                         SWP_NOACTIVATE | SWP_NOMOVE | SWP_NOSIZE | SWP_NOZORDER | SWP_FRAMECHANGED);
        }
    }
#endif

    if (!wxGetApp().app_config->has("user_mode")) {
        wxGetApp().app_config->set("user_mode", "simple");
        wxGetApp().app_config->set_bool("developer_mode", false);
        wxGetApp().app_config->save();
    }

    wxGetApp().app_config->set_bool("internal_developer_mode", false);

    wxString max_recent_count_str = wxGetApp().app_config->get("max_recent_count");
    long max_recent_count = 18;
    if (max_recent_count_str.ToLong(&max_recent_count))
        set_max_recent_count((int)max_recent_count);

    //reset log level
    auto loglevel = wxGetApp().app_config->get("log_severity_level");
    Slic3r::set_logging_level(Slic3r::level_string_to_boost(loglevel));

    // BBS
    m_recent_projects.SetMenuPathStyle(wxFH_PATH_SHOW_ALWAYS);
    MarkdownTip::Recreate(this);

    // Fonts were created by the DPIFrame constructor for the monitor, on which the window opened.
    wxGetApp().update_fonts(this);

#ifndef __APPLE__
    m_topbar         = new BBLTopbar(this);
#else
    auto panel_topbar = new wxPanel(this, wxID_ANY);
    panel_topbar->SetBackgroundColour(wxColour(38, 46, 48));
    auto sizer_tobar = new wxBoxSizer(wxVERTICAL);
    panel_topbar->SetSizer(sizer_tobar);
    panel_topbar->Layout();
#endif

    //wxAuiToolBar* toolbar = new wxAuiToolBar();
/*
#ifndef __WXOSX__ // Don't call SetFont under OSX to avoid name cutting in ObjectList
    this->SetFont(this->normal_font());
#endif
    // Font is already set in DPIFrame constructor
*/

#ifdef __APPLE__
	m_reset_title_text_colour_timer = new wxTimer();
	m_reset_title_text_colour_timer->SetOwner(this);
	Bind(wxEVT_TIMER, [this](auto& e) {
		set_title_colour_after_set_title(GetHandle());
		m_reset_title_text_colour_timer->Stop();
	});
	this->Bind(wxEVT_FULLSCREEN, [this](wxFullScreenEvent& e) {
		set_tag_when_enter_full_screen(e.IsFullScreen());
		if (!e.IsFullScreen()) {
            if (m_reset_title_text_colour_timer) {
                m_reset_title_text_colour_timer->Stop();
                m_reset_title_text_colour_timer->Start(500);
            }
            m_mac_fullscreen = false;
        } else {
            m_mac_fullscreen = true;
        }
        auto int_event = new IntEvent(EVT_NOTICE_FULL_SCREEN_CHANGED, e.IsFullScreen() ? 1 : 0);
        wxQueueEvent(wxGetApp().plater(), int_event);
		e.Skip();
	});
#endif

#ifdef __APPLE__
    // Initialize the docker task bar icon.
    switch (wxGetApp().get_app_mode()) {
    default:
    case GUI_App::EAppMode::Editor:
        m_taskbar_icon = std::make_unique<OrcaSlicerTaskBarIcon>(wxTBI_DOCK);
        m_taskbar_icon->SetIcon(wxIcon(Slic3r::var("OrcaSlicer-mac_256px.ico"), wxBITMAP_TYPE_ICO), "OrcaSlicer");
        break;
    case GUI_App::EAppMode::GCodeViewer:
        break;
    }
#endif // __APPLE__

    // Load the icon either from the exe, or from the ico file.
    SetIcon(main_frame_icon(wxGetApp().get_app_mode()));

    // initialize tabpanel and menubar
    init_tabpanel();
    if (wxGetApp().is_gcode_viewer())
        init_menubar_as_gcodeviewer();
    else
        init_menubar_as_editor();

    // BBS
#if 0
    // This is needed on Windows to fake the CTRL+# of the window menu when using the numpad
    wxAcceleratorEntry entries[6];
    entries[0].Set(wxACCEL_CTRL, WXK_NUMPAD1, wxID_HIGHEST + 1);
    entries[1].Set(wxACCEL_CTRL, WXK_NUMPAD2, wxID_HIGHEST + 2);
    entries[2].Set(wxACCEL_CTRL, WXK_NUMPAD3, wxID_HIGHEST + 3);
    entries[3].Set(wxACCEL_CTRL, WXK_NUMPAD4, wxID_HIGHEST + 4);
    entries[4].Set(wxACCEL_CTRL, WXK_NUMPAD5, wxID_HIGHEST + 5);
    entries[5].Set(wxACCEL_CTRL, WXK_NUMPAD6, wxID_HIGHEST + 6);
    wxAcceleratorTable accel(6, entries);
    SetAcceleratorTable(accel);
#endif // _WIN32

    // BBS
    //wxAcceleratorEntry entries[13];
    //int index = 0;
    //entries[index++].Set(wxACCEL_CTRL, (int)'N', wxID_HIGHEST + wxID_NEW);
    //entries[index++].Set(wxACCEL_CTRL, (int)'O', wxID_HIGHEST + wxID_OPEN);
    //entries[index++].Set(wxACCEL_CTRL, (int)'S', wxID_HIGHEST + wxID_SAVE);
    //entries[index++].Set(wxACCEL_CTRL | wxACCEL_SHIFT, (int)'S', wxID_HIGHEST + wxID_SAVEAS);
    //entries[index++].Set(wxACCEL_CTRL, (int)'X', wxID_HIGHEST + wxID_CUT);
    ////entries[index++].Set(wxACCEL_CTRL, (int)'I', wxID_HIGHEST + wxID_ADD);
    //entries[index++].Set(wxACCEL_CTRL, (int)'A', wxID_HIGHEST + wxID_SELECTALL);
    //entries[index++].Set(wxACCEL_NORMAL, (int)27 /* escape */, wxID_HIGHEST + wxID_CANCEL);
    //entries[index++].Set(wxACCEL_CTRL, (int)'Z', wxID_HIGHEST + wxID_UNDO);
    //entries[index++].Set(wxACCEL_CTRL, (int)'Y', wxID_HIGHEST + wxID_REDO);
    //entries[index++].Set(wxACCEL_CTRL, (int)'C', wxID_HIGHEST + wxID_COPY);
    //entries[index++].Set(wxACCEL_CTRL, (int)'V', wxID_HIGHEST + wxID_PASTE);
    //entries[index++].Set(wxACCEL_CTRL, (int)'P', wxID_HIGHEST + wxID_PREFERENCES);
    //entries[index++].Set(wxACCEL_CTRL, (int)'I', wxID_HIGHEST + wxID_FILE6);
    //wxAcceleratorTable accel(sizeof(entries) / sizeof(entries[0]), entries);
    //SetAcceleratorTable(accel);

    //Bind(wxEVT_MENU, [this](wxCommandEvent&) { m_plater->new_project(); }, wxID_HIGHEST + wxID_NEW);
    //Bind(wxEVT_MENU, [this](wxCommandEvent&) { m_plater->load_project(); }, wxID_HIGHEST + wxID_OPEN);
    //// BBS: close save project
    //Bind(wxEVT_MENU, [this](wxCommandEvent&) { if (m_plater) m_plater->save_project(); }, wxID_HIGHEST + wxID_SAVE);
    //Bind(wxEVT_MENU, [this](wxCommandEvent&) { if (m_plater) m_plater->save_project(true); }, wxID_HIGHEST + wxID_SAVEAS);
    ////Bind(wxEVT_MENU, [this](wxCommandEvent&) { if (m_plater) m_plater->add_model(); }, wxID_HIGHEST + wxID_ADD);
    ////Bind(wxEVT_MENU, [this](wxCommandEvent&) { m_plater->remove_selected(); }, wxID_HIGHEST + wxID_DELETE);
    //Bind(wxEVT_MENU, [this](wxCommandEvent&) {
    //        if (!can_add_models())
    //            return;
    //        if (m_plater) {
    //            m_plater->add_model();
    //        }
    //    }, wxID_HIGHEST + wxID_FILE6);
    //Bind(wxEVT_MENU, [this](wxCommandEvent&) { m_plater->select_all(); }, wxID_HIGHEST + wxID_SELECTALL);
    //Bind(wxEVT_MENU, [this](wxCommandEvent&) { m_plater->deselect_all(); }, wxID_HIGHEST + wxID_CANCEL);
    //Bind(wxEVT_MENU, [this](wxCommandEvent&) {
    //    if (m_plater->is_view3D_shown())
    //        m_plater->undo();
    //    }, wxID_HIGHEST + wxID_UNDO);
    //Bind(wxEVT_MENU, [this](wxCommandEvent&) {
    //    if (m_plater->is_view3D_shown())
    //        m_plater->redo();
    //    }, wxID_HIGHEST + wxID_REDO);
    //Bind(wxEVT_MENU, [this](wxCommandEvent&) { m_plater->copy_selection_to_clipboard(); }, wxID_HIGHEST + wxID_COPY);
    //Bind(wxEVT_MENU, [this](wxCommandEvent&) { m_plater->paste_from_clipboard(); }, wxID_HIGHEST + wxID_PASTE);
    //Bind(wxEVT_MENU, [this](wxCommandEvent&) { m_plater->cut_selection_to_clipboard(); }, wxID_HIGHEST + wxID_CUT);
    Bind(wxEVT_SIZE, [this](wxSizeEvent&) {
            BOOST_LOG_TRIVIAL(trace) << "mainframe: size changed, is maximized = " << this->IsMaximized();
#ifndef __APPLE__
            if (this->IsMaximized()) {
                m_topbar->SetWindowSize();
            } else {
                m_topbar->SetMaximizedSize();
            }
#endif
        Refresh();
        Layout();
#ifdef __WXGTK__
        update_edge_panels();
#endif
        wxQueueEvent(wxGetApp().plater(), new SimpleEvent(EVT_NOTICE_CHILDE_SIZE_CHANGED));

        fit_tab_labels(); // ORCA on resize
        // Restarts the idle build so a hidden Prepare page is laid out at the new size.
        if (m_prebuild_started)
            m_idle.start();
    });

    //BBS
    Bind(EVT_SELECT_TAB, [this](wxCommandEvent& evt) {
        m_tabpanel->SelectPageByName(evt.GetString());
    });

    Bind(EVT_SYNC_CLOUD_PRESET, &MainFrame::on_select_default_preset, this);

//    Bind(wxEVT_MENU,
//        [this](wxCommandEvent&)
//        {
//            PreferencesDialog dlg(this);
//            dlg.ShowModal();
//#if ENABLE_GCODE_LINES_ID_IN_H_SLIDER
//            if (dlg.seq_top_layer_only_changed() || dlg.seq_seq_top_gcode_indices_changed())
//#else
//            if (dlg.seq_top_layer_only_changed())
//#endif // ENABLE_GCODE_LINES_ID_IN_H_SLIDER
//                plater()->refresh_print();
//        }, wxID_HIGHEST + wxID_PREFERENCES);


    // set default tooltip timer in msec
    // SetAutoPop supposedly accepts long integers but some bug doesn't allow for larger values
    // (SetAutoPop is not available on GTK.)
    wxToolTip::SetAutoPop(32767);

    m_loaded = true;

    // initialize layout
    m_main_sizer = new wxBoxSizer(wxVERTICAL);
    wxSizer* sizer = new wxBoxSizer(wxVERTICAL);
#ifndef __APPLE__
     sizer->Add(m_topbar, 0, wxEXPAND);
#else
     sizer->Add(panel_topbar, 0, wxEXPAND);
#endif // __WINDOWS__


    if (wxGetApp().is_editor()) {
        m_entropy_laser_sla_workspace=wxGetApp().app_config->get("entropy_resin_workspace")=="laser";
        auto* selector = new wxPanel(this, wxID_ANY);
        selector->SetName("entropy-workspace-selector");
        auto* selector_sizer = new wxBoxSizer(wxHORIZONTAL);
        auto* workspace = new wxScrolledWindow(this, wxID_ANY,wxDefaultPosition,wxDefaultSize,wxHSCROLL|wxBORDER_NONE);
        workspace->SetName("entropy-resin-tools");
        workspace->SetScrollRate(FromDIP(12),0);
        workspace->SetMinSize(wxSize(FromDIP(80),FromDIP(100)));
        auto* workspace_sizer = new wxBoxSizer(wxVERTICAL);
        auto* category_bar=new wxPanel(workspace,wxID_ANY);
        category_bar->SetName("entropy-resin-category-bar");
        auto* category_sizer=new wxBoxSizer(wxHORIZONTAL);
        category_bar->SetSizer(category_sizer);
        workspace_sizer->Add(category_bar,0,wxEXPAND|wxLEFT|wxRIGHT,FromDIP(4));
        enum Group { ModelTools, SupportTools, SupportParameters, HollowTools, InspectTools, OutputTools, GroupCount };
        const std::array<wxString,GroupCount> categories={_L("Model preparation"),_L("Support editing"),_L("Support parameters"),_L("Hollow and drainage"),_L("Print inspection"),_L("Slice and output")};
        const std::array<const char*,GroupCount> group_names={"model","supports","design","hollow","inspect","output"};
        std::array<wxPanel*,GroupCount> groups{};
        std::array<wxBoxSizer*,GroupCount> group_sizers{};
        std::array<wxButton*,GroupCount> group_buttons{};
        for(size_t i=0;i<GroupCount;++i){
            group_buttons[i]=new wxButton(category_bar,wxID_ANY,categories[i]);
            group_buttons[i]->SetName(wxString("entropy-resin-category-")+wxString::FromUTF8(group_names[i]));
            resin_ui::decorate(group_buttons[i],group_names[i],20);
            category_sizer->Add(group_buttons[i],0,wxALL,FromDIP(2));
            groups[i]=new wxPanel(workspace,wxID_ANY);
            groups[i]->SetName(wxString("entropy-resin-group-")+wxString::FromUTF8(group_names[i]));
            group_sizers[i]=new wxBoxSizer(wxHORIZONTAL);
            groups[i]->SetSizer(group_sizers[i]);
            workspace_sizer->Add(groups[i],0,wxEXPAND|wxLEFT|wxRIGHT,FromDIP(4));
            groups[i]->Show(i==ModelTools);
            group_buttons[i]->Enable(i!=ModelTools);
        }
        auto active_group=std::make_shared<size_t>(ModelTools);
        for(size_t i=0;i<GroupCount;++i)group_buttons[i]->Bind(wxEVT_BUTTON,[workspace,groups,group_buttons,active_group,i](wxCommandEvent&){
            *active_group=i;
            for(size_t j=0;j<GroupCount;++j){
                groups[j]->Show(j==i);group_buttons[j]->Enable(j!=i);
            }
            groups[i]->UpdateWindowUI(wxUPDATE_UI_RECURSE);
            workspace->Layout();workspace->FitInside();workspace->Scroll(0,0);
        });
        auto add_tool=[this,&group_sizers](wxButton* button,Group group,const char* glyph){
            resin_ui::decorate(button,glyph);
            group_sizers[group]->Add(button,0,wxALIGN_CENTER_VERTICAL|wxALL,FromDIP(3));
        };
        auto can_switch=[this](){
            return m_plater&&wxGetApp().preset_bundle&&!m_plater->is_background_process_slicing()
                &&!m_plater->is_export_gcode_scheduled()&&!m_plater->only_gcode_mode()&&!m_plater->using_exported_file()
                &&m_plater->get_ui_job_worker().is_idle();
        };
        auto add_workspace = [this,selector,selector_sizer,workspace,can_switch](const wxString& label, const wxString& name, PrinterTechnology target,bool laser) {
            auto* button = new wxButton(selector, wxID_ANY, label);
            button->SetName(name);
            resin_ui::decorate(button,target==ptFFF?"fdm":laser?"laser":"lcd",20);
            selector_sizer->Add(button, 0, wxALIGN_CENTER_VERTICAL | wxALL, FromDIP(4));
            auto active=[this,target,laser](){
                return m_plater&&m_plater->printer_technology()==target&&(target!=ptSLA||m_entropy_laser_sla_workspace==laser);
            };
            button->Bind(wxEVT_UPDATE_UI,[can_switch,active](wxUpdateUIEvent& event){event.Enable(can_switch()&&!active());});
            button->Bind(wxEVT_BUTTON,[this,target,laser,active,can_switch,selector,workspace](wxCommandEvent&){
                if(!can_switch()||active()||!can_add_models())return;
                // Same native resin geometry; switching the output workspace never
                // changes model/support objects, preset, active plate or slice cache.
                if(m_plater->printer_technology()==ptSLA&&target==ptSLA){
                    if(auto* canvas=m_plater->get_view3D_canvas3D())
                        if(canvas->get_gizmos_manager().is_in_editing_mode(false))return;
                    m_entropy_laser_sla_workspace=laser;
                    wxGetApp().app_config->set("entropy_resin_workspace",laser?"laser":"lcd");
                    refresh_entropy_workspace_actions();
                    selector->UpdateWindowUI(wxUPDATE_UI_RECURSE);
                    workspace->UpdateWindowUI(wxUPDATE_UI_RECURSE);
                    workspace->FitInside();workspace->Scroll(0,0);
                    Layout();
                    return;
                }
                auto* printer_tab=wxGetApp().get_tab(Preset::TYPE_PRINTER);
                if(!printer_tab)return;
                if (target == ptSLA && !wxGetApp().may_switch_to_SLA_preset(_L("Print technology")))
                    return;
                wxArrayString labels;
                std::vector<std::string> names;
                for (const auto& preset : wxGetApp().preset_bundle->printers.get_presets()) {
                    if (preset.is_visible && !preset.is_default && preset.printer_technology() == target) {
                        labels.Add(from_u8(preset.name));
                        names.push_back(preset.name);
                    }
                }
                auto& printers = wxGetApp().preset_bundle->printers;
                Preset* fallback = nullptr;
                if (names.empty()) {
                    fallback = &printers.default_preset(target == ptSLA ? 1 : 0);
                    if (fallback->printer_technology() != target)
                        return;
                    names.push_back(fallback->name);
                }
                int selected = 0;
                wxString smoke_test;
                const bool smoke = wxGetEnv("ENTROPY_WORKSPACE_GUI_SMOKE", &smoke_test) && smoke_test == "1";
                if (names.size() > 1 && !smoke) {
                    wxSingleChoiceDialog dialog(this, _L("Select a printer for the workspace"),
                        _L("Print technology"), labels);
                    if (resin_ui::show_dialog(dialog) != wxID_OK)
                        return;
                    selected = dialog.GetSelection();
                }
                if (selected < 0 || static_cast<std::size_t>(selected) >= names.size() || !can_add_models() ||
                    !m_plater->get_ui_job_worker().is_idle())
                    return;
                const bool was_visible = fallback && fallback->is_visible;
                if (fallback)
                    fallback->is_visible = true;
                // Close active FDM painting tools while their original
                // preset and hardware configuration still exist.
                if (auto* canvas = m_plater->get_view3D_canvas3D())
                    canvas->reset_all_gizmos();
                // Leave Preview before selecting a printer. Its old G-code/SL1
                // controls must not refresh while the backend is being replaced.
                if (m_tabpanel)
                    m_tabpanel->SelectPageByName(TAB_ID_PREPARE);
                BOOST_LOG_TRIVIAL(info) << "Workspace switch: select target printer technology " << int(target);
                if (!printer_tab->select_preset(names[static_cast<std::size_t>(selected)])) {
                    if (fallback)
                        fallback->is_visible = was_visible;
                    return;
                }
                if (printers.get_edited_preset().printer_technology() != target)
                    return;
                if(target == ptSLA){
                    m_entropy_laser_sla_workspace=laser;
                    wxGetApp().app_config->set("entropy_resin_workspace",laser?"laser":"lcd");
                }
                BOOST_LOG_TRIVIAL(info) << "Workspace switch: preset selected; apply configuration";
                wxGetApp().preset_bundle->physical_printers.unselect_printer();
                m_plater->on_config_change(wxGetApp().preset_bundle->full_config());
                BOOST_LOG_TRIVIAL(info) << "Workspace switch: full configuration applied";
                if (auto* object_list = wxGetApp().obj_list())
                    object_list->update_object_list_by_printer_technology();
                BOOST_LOG_TRIVIAL(info) << "Workspace switch: object list refreshed";
                m_plater->update();
                BOOST_LOG_TRIVIAL(info) << "Workspace switch: scene refreshed";
                if (m_tabpanel)
                    m_tabpanel->SelectPageByName(TAB_ID_PREPARE);
                refresh_entropy_workspace_actions();
                selector->UpdateWindowUI(wxUPDATE_UI_RECURSE);
                workspace->UpdateWindowUI(wxUPDATE_UI_RECURSE);
                workspace->FitInside();workspace->Scroll(0,0);
                BOOST_LOG_TRIVIAL(info) << "Workspace switch: complete";
            });
        };
        add_workspace(_L("FDM"),"entropy-workspace-fdm",ptFFF,false);
        add_workspace(_L("SLA laser"),"entropy-workspace-sla",ptSLA,true);
        add_workspace(_L("LCD resin"),"entropy-workspace-lcd",ptSLA,false);
        auto* mode_text=new wxStaticText(selector,wxID_ANY,"");
        mode_text->SetName("entropy-workspace-mode-status");
        selector_sizer->Add(mode_text,1,wxALIGN_CENTER_VERTICAL|wxLEFT,FromDIP(8));
        mode_text->Bind(wxEVT_UPDATE_UI,[this,selector,mode_text,workspace](wxUpdateUIEvent&){
            const wxString mode=!m_plater||m_plater->printer_technology()!=ptSLA?_L("FDM workspace"):
                is_entropy_laser_sla_workspace()?_L("SLA laser workspace: geometry and offline planning only"):_L("LCD workspace: raster exposure and printer files");
            const bool resin=m_plater&&m_plater->printer_technology()==ptSLA;
            if(workspace->IsShown()!=resin){workspace->Show(resin);Layout();}
            if(mode_text->GetLabel()!=mode){mode_text->SetLabel(mode);selector->Layout();}
        });
        selector->SetSizer(selector_sizer);sizer->Add(selector,0,wxEXPAND);
        // Invoke the existing native resin backend on the selected model.
        auto add_resin_action = [this, workspace,&groups,&add_tool](const wxString& label, bool supports) {
            const auto group=supports?SupportTools:HollowTools;
            auto* button = new wxButton(groups[group],wxID_ANY,label);
            button->SetName(supports?"entropy-sla-auto-supports":"entropy-sla-hollow-action");
            add_tool(button,group,supports?"autopoints":"hollow");
            auto ready = [this]() {
                return m_plater && m_plater->printer_technology() == ptSLA &&
                    m_plater->is_view3D_shown() && can_add_models() &&
                    !m_plater->is_export_gcode_scheduled() &&
                    !m_plater->background_process().running() &&
                    !m_plater->is_background_process_update_scheduled() &&
                    m_plater->get_ui_job_worker().is_idle() &&
                    !m_plater->get_view3D_canvas3D()->get_gizmos_manager().is_in_editing_mode(false);
            };
            button->Bind(wxEVT_UPDATE_UI, [this, ready, workspace](wxUpdateUIEvent& event) {
                const bool visible = m_plater && m_plater->printer_technology() == ptSLA;
                auto* control = static_cast<wxWindow*>(event.GetEventObject());
                if (control && control->IsShown() != visible) {
                    control->Show(visible);
                    workspace->Layout();workspace->FitInside();
                }
                event.Enable(ready());
            });
            button->Bind(wxEVT_BUTTON, [this, ready, supports](wxCommandEvent&) {
                if (!ready()) return;
                const int index = m_plater->get_selection().get_object_idx();
                auto& objects = m_plater->model().objects;
                if (!m_plater->get_selection().is_from_single_object() || index < 0 || static_cast<std::size_t>(index) >= objects.size()) {
                    wxMessageBox(_L("Select one model in the 3D view first."),
                        _L("SLA / LCD"), wxOK | wxICON_INFORMATION, this);
                    return;
                }
                const auto object_id = objects[static_cast<std::size_t>(index)]->id();
                if (supports && objects[static_cast<std::size_t>(index)]->sla_points_status == sla::PointsStatus::UserModified &&
                    wxMessageBox(_L("Replace manually edited support points with automatic supports?"),
                        _L("Automatic supports"), wxYES_NO | wxNO_DEFAULT | wxICON_QUESTION, this) != wxYES)
                    return;
                // The confirmation dialog may process pending UI events; revalidate
                // selection and worker state before mutating the shared project.
                if (!ready() || !m_plater->get_selection().is_from_single_object() ||
                    m_plater->get_selection().get_object_idx() != index ||
                    static_cast<std::size_t>(index) >= objects.size() ||
                    !(objects[static_cast<std::size_t>(index)]->id() == object_id))
                    return;
                auto& object = *objects[static_cast<std::size_t>(index)];
                m_plater->take_snapshot(supports ? "Automatic SLA supports" : "SLA hollowing");
                if (supports) {
                    object.config.set_key_value("supports_enable", new ConfigOptionBool(true));
                    object.sla_support_points.clear();
                    object.sla_points_status = sla::PointsStatus::NoPoints;
                    m_plater->reslice_SLA_supports(object);
                } else {
                    object.config.set_key_value("hollowing_enable", new ConfigOptionBool(true));
                    m_plater->reslice_SLA_hollowing(object);
                }
            });
        };
        add_resin_action(_L("Automatic supports"), true);
        add_resin_action(_L("Hollowing"), false);
        // First native manual editing operation: remove selected support points
        // from a completed support set, preserving the remaining point geometry.
        auto* edit_points = new wxButton(groups[SupportTools], wxID_ANY, _L("Edit support points"));
        edit_points->SetName("entropy-sla-edit-points");
        edit_points->SetToolTip(_L("Generate supports, select the model, and hold Ctrl+Alt to show points. Click an empty surface to add, drag a tip or click a tip and then its new location to move. Hold Shift and click to remove a tip, or drag a box to batch edit visible tip diameters or delete the tips. Esc cancels."));
        add_tool(edit_points,SupportTools,"edit");
        auto points_ready = [this]() {
            return m_plater && m_plater->printer_technology() == ptSLA &&
                m_plater->is_view3D_shown() && can_add_models() &&
                !m_plater->is_export_gcode_scheduled() &&
                !m_plater->background_process().running() &&
                !m_plater->is_background_process_update_scheduled() &&
                m_plater->get_ui_job_worker().is_idle() &&
                !m_plater->get_view3D_canvas3D()->get_gizmos_manager().is_in_editing_mode(false);
        };
        auto* parameter_atlas=new wxButton(groups[SupportParameters],wxID_ANY,_L("Resin visual parameter center"));
        parameter_atlas->SetName("entropy-resin-parameter-atlas-open");add_tool(parameter_atlas,SupportParameters,"design");
        parameter_atlas->Bind(wxEVT_UPDATE_UI,[this](wxUpdateUIEvent& e){e.Enable(m_plater&&m_plater->printer_technology()==ptSLA);});
        parameter_atlas->Bind(wxEVT_BUTTON,[this](wxCommandEvent&){resin_ui::show_parameter_atlas(this);});
        auto* support_diagram=new wxButton(groups[SupportParameters],wxID_ANY,_L("Support parameter diagram"));
        support_diagram->SetName("entropy-sla-open-support-parameter-diagram");
        add_tool(support_diagram,SupportParameters,"diagram");
        support_diagram->Bind(wxEVT_UPDATE_UI,[this,support_diagram,workspace](wxUpdateUIEvent& e){
            const bool visible=m_plater&&m_plater->printer_technology()==ptSLA;
            if(support_diagram->IsShown()!=visible){support_diagram->Show(visible);workspace->Layout();workspace->FitInside();}
            e.Enable(visible&&wxGetApp().get_tab(Preset::TYPE_SLA_PRINT)!=nullptr);
        });
        support_diagram->Bind(wxEVT_BUTTON,[this](wxCommandEvent&){
            if(!m_plater||m_plater->printer_technology()!=ptSLA)return;
            if(auto* tab=dynamic_cast<TabSLAPrint*>(wxGetApp().get_tab(Preset::TYPE_SLA_PRINT)))tab->show_support_parameter_diagram(this);
        });
        auto* orientation_advice=new wxButton(groups[ModelTools],wxID_ANY,_L("SLA orientation comparison"));
        orientation_advice->SetName("entropy-sla-orientation-advice");add_tool(orientation_advice,ModelTools,"orientation");
        auto orientation_ready=[this,points_ready]{
            if(!points_ready()||!m_plater->get_selection().is_single_full_instance())return false;
            const int i=m_plater->get_selection().get_object_idx();
            const auto& objects=m_plater->model().objects;
            const int instance=m_plater->get_selection().get_instance_idx();
            return i>=0&&size_t(i)<objects.size()&&instance>=0&&size_t(instance)<objects[size_t(i)]->instances.size();
        };
        orientation_advice->Bind(wxEVT_UPDATE_UI,[this,workspace,orientation_advice,orientation_ready](wxUpdateUIEvent& evt){
            const bool visible=m_plater&&m_plater->printer_technology()==ptSLA;
            if(orientation_advice->IsShown()!=visible){orientation_advice->Show(visible);workspace->Layout();workspace->FitInside();}
            evt.Enable(orientation_ready());
        });
        orientation_advice->Bind(wxEVT_BUTTON,[this,orientation_ready](wxCommandEvent&){
            if(!orientation_ready())return;
            const size_t idx=size_t(m_plater->get_selection().get_object_idx());
            auto* original=m_plater->model().objects[idx];
            const size_t instance_index=size_t(m_plater->get_selection().get_instance_idx());
            const auto object_id=original->id();const auto instance_id=original->instances[instance_index]->id();
            const Transform3d before=original->instances[instance_index]->get_matrix();
            try{
                sla::OrientationAdvice report;
                {wxBusyCursor busy;report=sla::analyze_orientation_options(original->raw_mesh(),before);}
                if(!report.evaluated){
                    wxMessageBox(_L("Orientation comparison unavailable: invalid mesh or geometry work limit."),_L("SLA orientation comparison"),wxOK|wxICON_WARNING,this);return;
                }
                wxDialog dialog(this,wxID_ANY,_L("SLA orientation comparison"),wxDefaultPosition,FromDIP(wxSize(790,700)),wxDEFAULT_DIALOG_STYLE|wxRESIZE_BORDER);
                dialog.SetName("entropy-sla-orientation-advice-dialog");
                auto* layout=new wxBoxSizer(wxVERTICAL);
                auto* intro=new wxStaticText(&dialog,wxID_ANY,_L("Compare only the selected physical instance with its scale and mirror. Other copies stay unchanged. Downward-facing area above 45° is a geometric proxy, not generated support or suction analysis."));
                intro->Wrap(FromDIP(700));layout->Add(intro,0,wxALL|wxEXPAND,FromDIP(8));
                const std::array<wxString,5> names{_L("Current orientation"),_L("Lowest model height"),_L("Lowest downward-facing area"),_L("Balanced height and downward area"),_L("Example 30° tilt around X")};
                auto* options=new wxChoice(&dialog,wxID_ANY);options->SetName("entropy-sla-orientation-option");
                for(const auto& name:names)options->Append(name);options->SetSelection(3);
                layout->Add(options,0,wxALL|wxEXPAND,FromDIP(8));
                auto* details=new wxTextCtrl(&dialog,wxID_ANY,"",wxDefaultPosition,FromDIP(wxSize(720,180)),wxTE_MULTILINE|wxTE_READONLY);
                details->SetName("entropy-sla-orientation-detail");
                wxString info=_L("Compared physical orientations")+wxString::Format(": %llu",static_cast<unsigned long long>(report.candidates));
                if(report.coarse)info+=" | "+_L("Reduced candidate grid by geometry work budget");
                info+="\n"+_L("Model height (mm) | downward area (mm²) | XY bounding area (mm²)")+"\n";
                for(size_t i=0;i<names.size();++i){
                    const auto& option=report.options[i];
                    info+=names[i]+wxString::Format(": %.3f | %.3f | %.3f",option.height_mm,option.downward_area_mm2,option.xy_box_area_mm2)+"\n";
                }
                details->ChangeValue(info);layout->Add(details,1,wxALL|wxEXPAND,FromDIP(8));
                constexpr int w=630,h=124;
                wxBitmap chart(w,h,24);
                if(chart.IsOk()){
                    double max_height=0.,max_area=0.;
                    for(const auto& o:report.options){max_height=std::max(max_height,o.height_mm);max_area=std::max(max_area,o.downward_area_mm2);}
                    {
                        wxMemoryDC dc(chart);dc.SetBackground(wxBrush(wxColour(20,28,39)));dc.Clear();
                        for(size_t i=0;i<names.size();++i){
                            const auto& o=report.options[i];const int x=20+int(i)*120,bottom=h-18;
                            const int height=int(std::lround((h-30.)*o.height_mm/std::max(1.e-9,max_height)));
                            const int area=int(std::lround((h-30.)*o.downward_area_mm2/std::max(1.e-9,max_area)));
                            dc.SetPen(*wxTRANSPARENT_PEN);dc.SetBrush(wxBrush(wxColour(56,216,237)));dc.DrawRectangle(x,bottom-height,32,height);
                            dc.SetBrush(wxBrush(wxColour(244,123,61)));dc.DrawRectangle(x+36,bottom-area,32,area);
                            dc.SetTextForeground(wxColour(219,230,238));dc.DrawText(wxString::Format("%llu",static_cast<unsigned long long>(i+1)),x+28,bottom+2);
                        }
                        dc.SelectObject(wxNullBitmap);
                    }
                }
                auto* bitmap=new wxStaticBitmap(&dialog,wxID_ANY,chart);bitmap->SetName("entropy-sla-orientation-chart");
                layout->Add(bitmap,0,wxALIGN_CENTER|wxALL,FromDIP(6));
                auto* key=new wxStaticText(&dialog,wxID_ANY,_L("Cyan: relative model height. Orange: relative downward-facing area. Each series has its own scale."));
                key->Wrap(FromDIP(700));layout->Add(key,0,wxALL|wxEXPAND,FromDIP(4));
                auto* compare_sections=new wxButton(&dialog,wxID_ANY,_L("Compare actual sampled layer areas"));
                compare_sections->SetName("entropy-sla-orientation-sections");layout->Add(compare_sections,0,wxALL|wxEXPAND,FromDIP(6));
                auto* section_chart=new wxStaticBitmap(&dialog,wxID_ANY,wxNullBitmap);section_chart->SetName("entropy-sla-orientation-section-chart");
                layout->Add(section_chart,0,wxALIGN_CENTER|wxALL,FromDIP(4));section_chart->Hide();
                compare_sections->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){
                    section_chart->SetBitmap(wxNullBitmap);section_chart->Hide();details->ChangeValue(info);
                    const auto& current=m_plater->model().objects;
                    if(idx>=current.size()||current[idx]->id()!=object_id||instance_index>=current[idx]->instances.size()||
                       current[idx]->instances[instance_index]->id()!=instance_id||
                       !current[idx]->instances[instance_index]->get_matrix().matrix().isApprox(before.matrix(),1.e-8)){
                        details->ChangeValue(info+"\n"+_L("Selected instance changed. Reopen orientation comparison."));dialog.Layout();return;
                    }
                    try{
                        sla::OrientationSectionAdvice sections;
                        {wxBusyCursor busy;sections=sla::analyze_orientation_sections(current[idx]->raw_mesh(),before,report);}
                        if(!sections.evaluated){
                            details->ChangeValue(info+"\n"+(sections.open_mesh?_L("Section sampling requires a closed input mesh."):_L("Section sampling unavailable or exceeded its work budget.")));dialog.Layout();return;
                        }
                        wxString result=info+"\n"+_L("Physical sections sampled per orientation")+wxString::Format(": %llu\n",static_cast<unsigned long long>(sections.samples_per_option))+
                            _L("Sampled peak area (mm²) | mean area (mm²) | peak height above model bottom (mm)")+"\n";
                        for(size_t i=0;i<names.size();++i){
                            const auto& option=sections.options[i];
                            result+=names[i]+wxString::Format(": %.3f | %.3f | %.3f\n",option.peak_mm2,option.mean_mm2,option.peak_z_mm);
                        }
                        result+=_L("Lowest sampled peak area")+": "+names[sections.best_option]+"\n"+
                            _L("Real model-only section samples; not every print layer, supports, suction force or actual separation load.");
                        details->ChangeValue(result);
                        constexpr int sw=630,sh=100;wxBitmap bm(sw,sh,24);
                        if(bm.IsOk()){
                            double max_area=0.;for(const auto& option:sections.options)max_area=std::max(max_area,option.peak_mm2);
                            {
                                wxMemoryDC dc(bm);dc.SetBackground(wxBrush(wxColour(20,28,39)));dc.Clear();
                                dc.SetPen(*wxTRANSPARENT_PEN);dc.SetTextForeground(wxColour(219,230,238));
                                for(size_t i=0;i<names.size();++i){
                                    const auto& o=sections.options[i];const int x=28+int(i)*120,bottom=sh-18;
                                    const int height=int(std::lround((sh-26.)*o.peak_mm2/std::max(1.e-9,max_area)));
                                    dc.SetBrush(wxBrush(i==sections.best_option?wxColour(92,214,143):wxColour(172,125,255)));
                                    if(height>0)dc.DrawRectangle(x,bottom-height,55,height);
                                    dc.DrawText(wxString::Format("%llu",static_cast<unsigned long long>(i+1)),x+22,bottom+2);
                                }
                                dc.SelectObject(wxNullBitmap);
                            }
                            section_chart->SetBitmap(bm);section_chart->Show();dialog.Layout();
                        }
                    }catch(const std::exception& ex){details->ChangeValue(info+"\n"+from_u8(ex.what()));dialog.Layout();}
                });
                auto* profile_row=new wxBoxSizer(wxHORIZONTAL);
                auto* layer_pitch=new wxChoice(&dialog,wxID_ANY);layer_pitch->SetName("entropy-sla-orientation-profile-pitch");
                for(const auto* pitch:{"0.05 mm","0.10 mm","0.20 mm","0.50 mm"})layer_pitch->Append(pitch);
                layer_pitch->SetSelection(1);profile_row->Add(layer_pitch,0,wxALL|wxALIGN_CENTER_VERTICAL,FromDIP(4));
                auto* profile_button=new wxButton(&dialog,wxID_ANY,_L("Analyze selected orientation at nominal layer pitch"));
                profile_button->SetName("entropy-sla-orientation-profile");profile_row->Add(profile_button,1,wxALL|wxEXPAND,FromDIP(4));layout->Add(profile_row,0,wxEXPAND);
                auto clear_profile=[&](wxCommandEvent&){section_chart->SetBitmap(wxNullBitmap);section_chart->Hide();details->ChangeValue(info);dialog.Layout();};
                layer_pitch->Bind(wxEVT_CHOICE,clear_profile);options->Bind(wxEVT_CHOICE,clear_profile);
                profile_button->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){
                    section_chart->SetBitmap(wxNullBitmap);section_chart->Hide();details->ChangeValue(info);
                    const auto& current=m_plater->model().objects;
                    if(idx>=current.size()||current[idx]->id()!=object_id||instance_index>=current[idx]->instances.size()||
                       current[idx]->instances[instance_index]->id()!=instance_id||
                       !current[idx]->instances[instance_index]->get_matrix().matrix().isApprox(before.matrix(),1.e-8)){
                        details->ChangeValue(info+"\n"+_L("Selected instance changed. Reopen orientation comparison."));dialog.Layout();return;
                    }
                    const int selected=options->GetSelection(),pitch_index=layer_pitch->GetSelection();
                    const std::array<double,4> pitches{.05,.1,.2,.5};
                    if(selected<0||selected>=int(names.size())||pitch_index<0||pitch_index>=int(pitches.size()))return;
                    try{
                        sla::OrientationLayerProfile profile;
                        {wxBusyCursor busy;profile=sla::analyze_orientation_layer_profile(current[idx]->raw_mesh(),before,report.options[size_t(selected)],pitches[size_t(pitch_index)]);}
                        if(!profile.evaluated){details->ChangeValue(info+"\n"+(profile.open_mesh?_L("Section sampling requires a closed input mesh."):_L("Section sampling unavailable or exceeded its work budget.")));dialog.Layout();return;}
                        wxString result=info+"\n"+names[size_t(selected)]+"\n"+_L("Nominal model-only layers")+wxString::Format(": %llu | %.2f mm\n",static_cast<unsigned long long>(profile.layers.size()),pitches[size_t(pitch_index)])+
                            _L("Peak area (mm²) and layer")+wxString::Format(": %.3f | %llu\n",profile.peak_mm2,static_cast<unsigned long long>(profile.peak_layer+1))+
                            _L("Largest adjacent area change (mm²)")+wxString::Format(": %.3f\n",profile.largest_change_mm2)+
                            _L("Integrated model section volume (mm³)")+wxString::Format(": %.3f\n",profile.volume_mm3)+
                            _L("Cyan: maximum model area per chart column. Orange: peak area layer. Nominal mid-layer sections, not actual printer exposure, supports, or separation force.");
                        result+="\n"+(profile.connectivity_evaluated?
                            _L("Model-only isolated regions | affected layers | peak isolated area (mm²)")+wxString::Format(": %llu | %llu | %.3f\n",static_cast<unsigned long long>(profile.island_regions),static_cast<unsigned long long>(profile.island_layers),profile.peak_island_mm2)+
                            _L("Peak area without previous-layer overlap (mm²)")+wxString::Format(": %.3f\n",profile.peak_uncovered_mm2)+
                            _L("Magenta: isolated model-only area. First nominal layer excluded. Supports and raft not included; screening is not final print viability.")
                            :_L("Model-only connectivity could not be fully checked; area profile remains available."));
                        details->ChangeValue(result);
                        constexpr int pw=630,ph=100;wxBitmap bm(pw,ph,24);
                        if(bm.IsOk()){
                            {wxMemoryDC dc(bm);dc.SetBackground(wxBrush(wxColour(20,28,39)));dc.Clear();dc.SetPen(*wxTRANSPARENT_PEN);
                            constexpr int columns=600,bottom=ph-8;
                            std::array<double,columns> heights{};
                            for(size_t j=0;j<profile.layers.size();++j){const size_t x=j*columns/profile.layers.size();heights[x]=std::max(heights[x],profile.layers[j].area_mm2);}
                            dc.SetBrush(wxBrush(wxColour(56,216,237)));
                            for(size_t x=0;x<heights.size();++x){const int height=int(std::lround((ph-16.)*heights[x]/profile.peak_mm2));if(height>0)dc.DrawRectangle(15+int(x),bottom-height,1,height);}
                            if(profile.connectivity_evaluated){std::array<double,columns> risks{};
                                for(size_t j=0;j<profile.layers.size();++j){const size_t x=j*columns/profile.layers.size();risks[x]=std::max(risks[x],profile.layers[j].island_mm2);}
                                dc.SetBrush(wxBrush(wxColour(220,76,189)));
                                for(size_t x=0;x<risks.size();++x)if(risks[x]>0.)dc.DrawRectangle(15+int(x),bottom-std::max(1,int(std::lround((ph-16.)*risks[x]/profile.peak_mm2))),1,std::max(1,int(std::lround((ph-16.)*risks[x]/profile.peak_mm2))));
                            }
                            dc.SetBrush(wxBrush(wxColour(244,123,61)));const int peak_x=15+int(profile.peak_layer*columns/profile.layers.size());dc.DrawRectangle(peak_x,bottom-(ph-16),2,ph-16);
                            dc.SelectObject(wxNullBitmap);}
                            section_chart->SetBitmap(bm);section_chart->Show();dialog.Layout();
                        }
                    }catch(const std::exception& ex){details->ChangeValue(info+"\n"+from_u8(ex.what()));dialog.Layout();}
                });
                auto* compare_risks=new wxButton(&dialog,wxID_ANY,_L("Compare all orientations at nominal layer pitch"));
                compare_risks->SetName("entropy-sla-orientation-risk-comparison");layout->Add(compare_risks,0,wxALL|wxEXPAND,FromDIP(4));
                compare_risks->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){
                    section_chart->SetBitmap(wxNullBitmap);section_chart->Hide();details->ChangeValue(info);
                    const auto& current=m_plater->model().objects;
                    if(idx>=current.size()||current[idx]->id()!=object_id||instance_index>=current[idx]->instances.size()||
                       current[idx]->instances[instance_index]->id()!=instance_id||
                       !current[idx]->instances[instance_index]->get_matrix().matrix().isApprox(before.matrix(),1.e-8)){
                        details->ChangeValue(info+"\n"+_L("Selected instance changed. Reopen orientation comparison."));dialog.Layout();return;
                    }
                    const std::array<double,4> pitches{.05,.1,.2,.5};const int selected=layer_pitch->GetSelection();
                    if(selected<0||selected>=int(pitches.size()))return;
                    try{
                        sla::OrientationLayerRiskComparison comparison;
                        {wxBusyCursor busy;comparison=sla::compare_orientation_layer_risks(current[idx]->raw_mesh(),before,report,pitches[size_t(selected)]);}
                        if(!comparison.evaluated){details->ChangeValue(info+"\n"+_L("Not every orientation completed its model-only layer connectivity check. No recommendation."));dialog.Layout();return;}
                        wxString result=info+"\n"+_L("Complete model-only nominal layer risk comparison")+wxString::Format(" (%.2f mm)\n",pitches[size_t(selected)])+
                            _L("Layers | isolated regions | peak island area | peak uncovered area | peak section area (mm²)")+"\n";
                        for(size_t j=0;j<names.size();++j){const auto& o=comparison.options[j];
                            result+=names[j]+wxString::Format(": %llu | %llu | %.3f | %.3f | %.3f\n",static_cast<unsigned long long>(o.layer_count),static_cast<unsigned long long>(o.island_regions),o.peak_island_mm2,o.peak_uncovered_mm2,o.peak_mm2);}
                        result+=_L("Recommended model-only orientation")+": "+names[comparison.best_option]+"\n"+
                            _L("Magenta: peak isolated area. Cyan: peak uncovered area. Green marker: lowest island peak, then island count, uncovered peak and section peak. Not actual supports or device exposure.");
                        details->ChangeValue(result);
                        constexpr int rw=630,rh=100;wxBitmap bm(rw,rh,24);
                        if(bm.IsOk()){
                            double max_risk=0.;for(const auto& o:comparison.options)max_risk=std::max(max_risk,o.peak_uncovered_mm2);
                            {wxMemoryDC dc(bm);dc.SetBackground(wxBrush(wxColour(20,28,39)));dc.Clear();dc.SetPen(*wxTRANSPARENT_PEN);dc.SetTextForeground(wxColour(219,230,238));
                            for(size_t j=0;j<names.size();++j){const auto& o=comparison.options[j];const int x=20+int(j)*120,bottom=rh-18;
                                const int island=int(std::lround((rh-35.)*o.peak_island_mm2/std::max(1.e-9,max_risk))),uncovered=int(std::lround((rh-35.)*o.peak_uncovered_mm2/std::max(1.e-9,max_risk)));
                                dc.SetBrush(wxBrush(wxColour(220,76,189)));if(island>0)dc.DrawRectangle(x,bottom-island,32,island);
                                dc.SetBrush(wxBrush(wxColour(56,216,237)));if(uncovered>0)dc.DrawRectangle(x+36,bottom-uncovered,32,uncovered);
                                if(j==comparison.best_option){dc.SetBrush(wxBrush(wxColour(92,214,143)));dc.DrawRectangle(x,4,68,5);}
                                dc.DrawText(wxString::Format("%llu",static_cast<unsigned long long>(j+1)),x+28,bottom+2);}
                            dc.SelectObject(wxNullBitmap);}
                            section_chart->SetBitmap(bm);section_chart->Show();dialog.Layout();
                        }
                    }catch(const std::exception& ex){details->ChangeValue(info+"\n"+from_u8(ex.what()));dialog.Layout();}
                });
                layout->Add(dialog.CreateButtonSizer(wxOK|wxCANCEL),0,wxEXPAND|wxALL,FromDIP(8));dialog.SetSizer(layout);dialog.CentreOnParent();
                if(resin_ui::show_dialog(dialog)!=wxID_OK||!orientation_ready())return;
                const int choice=options->GetSelection();
                if(choice<=0||choice>=int(report.options.size()))return;
                const auto& proposal=report.options[size_t(choice)];if(std::abs(proposal.radians)<1.e-10)return;
                const auto& objects=m_plater->model().objects;
                if(idx>=objects.size()||objects[idx]->id()!=object_id||instance_index>=objects[idx]->instances.size()||
                   objects[idx]->instances[instance_index]->id()!=instance_id||
                   !objects[idx]->instances[instance_index]->get_matrix().matrix().isApprox(before.matrix(),1.e-8)||
                   m_plater->get_selection().get_object_idx()!=int(idx)||m_plater->get_selection().get_instance_idx()!=int(instance_index))return;
                if(!m_plater->apply_sla_orientation_option(idx,instance_index,proposal,before))
                    wxMessageBox(_L("Selected instance orientation could not be validated. Other copies were not changed."),_L("SLA orientation comparison"),wxOK|wxICON_WARNING,this);
            }catch(const std::exception& e){wxMessageBox(from_u8(e.what()),_L("SLA orientation comparison"),wxOK|wxICON_ERROR,this);}
        });
        auto* precise_cut=new wxButton(groups[ModelTools],wxID_ANY,_L("Precise SLA cut"));
        precise_cut->SetName("entropy-sla-precise-cut");
        precise_cut->SetToolTip(_L("Split one closed model with an exact horizontal or inclined physical plane."));
        add_tool(precise_cut,ModelTools,"cut");
        auto cut_ready=[this,points_ready]() {
            if(!points_ready() || !m_plater->get_selection().is_single_full_instance())return false;
            const int i=m_plater->get_selection().get_object_idx();
            const auto& objects=m_plater->model().objects;
            if(i<0 || size_t(i)>=objects.size())return false;
            const auto* o=objects[size_t(i)];
            return o && o->instances.size()==1 && o->volumes.size()==1 &&
                o->volumes.front()->is_model_part() && o->cut_connectors.empty();
        };
        precise_cut->Bind(wxEVT_UPDATE_UI,[this,workspace,precise_cut,cut_ready](wxUpdateUIEvent& e) {
            const bool visible=m_plater && m_plater->printer_technology()==ptSLA;
            if(precise_cut->IsShown()!=visible){precise_cut->Show(visible);workspace->Layout();workspace->FitInside();}
            e.Enable(cut_ready());
        });
        precise_cut->Bind(wxEVT_BUTTON,[this,cut_ready](wxCommandEvent&) {
            if(!cut_ready())return;
            const int index=m_plater->get_selection().get_object_idx();
            auto& objects=m_plater->model().objects;
            const auto* original=objects[size_t(index)];
            const auto id=original->id(),vid=original->volumes.front()->id();
            const auto pose=original->instances.front()->get_matrix();
            const auto box=original->instance_bounding_box(0);
            if(!box.defined || box.size().z()<=.02)return;
            const auto physical=original->mesh();
            if(physical.its.vertices.empty() || physical.its.vertices.size()>2000000)return;
            wxDialog dialog(this,wxID_ANY,_L("Precise SLA cut"),wxDefaultPosition,wxDefaultSize,
                wxDEFAULT_DIALOG_STYLE|wxRESIZE_BORDER);
            dialog.SetName("entropy-sla-precise-cut-dialog");
            auto* layout=new wxBoxSizer(wxVERTICAL);
            auto* desc=new wxStaticText(&dialog,wxID_ANY,
                _L("Cut the original closed model, not the support tree, pad or hollowing preview. Both cut pieces are retained. Manual support contacts, drain holes and individual support-member edits are cleared on the new geometry; normal process settings remain. Arrange the pieces before slicing."));
            desc->Wrap(FromDIP(430));layout->Add(desc,0,wxALL|wxEXPAND,FromDIP(8));
            auto* angle_grid=new wxFlexGridSizer(2,FromDIP(8),FromDIP(8));
            angle_grid->Add(new wxStaticText(&dialog,wxID_ANY,_L("Plane tilt from horizontal (0–90°)")),0,wxALIGN_CENTER_VERTICAL);
            auto* tilt=new wxTextCtrl(&dialog,wxID_ANY,"0");tilt->SetName("entropy-sla-precise-cut-tilt");
            angle_grid->Add(tilt,1,wxEXPAND);
            angle_grid->Add(new wxStaticText(&dialog,wxID_ANY,_L("Plane azimuth from +X (0–360°)")),0,wxALIGN_CENTER_VERTICAL);
            auto* azimuth=new wxTextCtrl(&dialog,wxID_ANY,"0");azimuth->SetName("entropy-sla-precise-cut-azimuth");
            angle_grid->Add(azimuth,1,wxEXPAND);angle_grid->AddGrowableCol(1);
            layout->Add(angle_grid,0,wxALL|wxEXPAND,FromDIP(8));
            auto* range=new wxStaticText(&dialog,wxID_ANY,"");
            layout->Add(range,0,wxLEFT|wxRIGHT|wxTOP,FromDIP(8));
            auto* height=new wxTextCtrl(&dialog,wxID_ANY,wxString::Format("%.3f",box.size().z()*.5));
            height->SetName("entropy-sla-precise-cut-height");layout->Add(height,0,wxALL|wxEXPAND,FromDIP(8));
            auto calculate=[&](Vec3d& normal,double& span) {
                double t=0.,a=0.;
                if(!tilt->GetValue().ToDouble(&t) || !azimuth->GetValue().ToDouble(&a) ||
                    !std::isfinite(t)||!std::isfinite(a)||t<0.||t>90.||a<0.||a>360.)return false;
                const double radians=std::acos(-1.)/180.;
                const double r=t*radians,q=a*radians;
                normal=Vec3d(std::sin(r)*std::cos(q),std::sin(r)*std::sin(q),std::cos(r));
                double lo=std::numeric_limits<double>::infinity(),hi=-lo;
                for(const auto& point:physical.its.vertices){
                    if(!point.allFinite())return false;
                    const double z=normal.dot(point.cast<double>());lo=std::min(lo,z);hi=std::max(hi,z);
                }
                span=hi-lo;return std::isfinite(span)&&span>.02;
            };
            auto* cut_diagram=new resin_ui::ToolDiagram(&dialog,"cut",[&]{
                Vec3d normal;double span=0.,t=0.,az=0.,h=0.;
                if(!calculate(normal,span)||!tilt->GetValue().ToDouble(&t)||!azimuth->GetValue().ToDouble(&az)||!height->GetValue().ToDouble(&h))
                    return std::vector<double>{};
                return std::vector<double>{t,az,h,span};
            });
            layout->Add(cut_diagram,0,wxALIGN_CENTER_HORIZONTAL|wxALL,FromDIP(6));
            auto update_range=[&]{
                Vec3d normal;double span=0.;
                range->SetLabel(calculate(normal,span)?_L("Distance from the lowest projection along the plane normal (mm)")+
                    wxString::Format(": 0.01 - %.3f",span-.01):_L("Enter valid plane angles."));
                range->Wrap(FromDIP(430));cut_diagram->refresh();dialog.Layout();
            };
            tilt->Bind(wxEVT_TEXT,[&](wxCommandEvent&){update_range();});
            azimuth->Bind(wxEVT_TEXT,[&](wxCommandEvent&){update_range();});
            height->Bind(wxEVT_TEXT,[&](wxCommandEvent&){cut_diagram->refresh();});
            update_range();
            layout->Add(dialog.CreateSeparatedButtonSizer(wxOK|wxCANCEL),0,wxALL|wxEXPAND,FromDIP(8));
            dialog.SetSizerAndFit(layout);
            if(resin_ui::show_dialog(dialog)!=wxID_OK)return;
            double h=0.,span=0.;Vec3d normal;
            if(!calculate(normal,span) || !height->GetValue().ToDouble(&h) || !std::isfinite(h) || h<=.01 || h>=span-.01) {
                wxMessageBox(_L("Enter a height strictly inside the selected model."),_L("Precise SLA cut"),wxOK|wxICON_INFORMATION,this);return;
            }
            if(!cut_ready() || m_plater->get_selection().get_object_idx()!=index ||
               size_t(index)>=objects.size() || objects[size_t(index)]->id()!=id ||
               objects[size_t(index)]->volumes.front()->id()!=vid ||
               !objects[size_t(index)]->instances.front()->get_matrix().matrix().isApprox(pose.matrix()))return;
            try {
                wxBusyCursor busy;
                auto result=sla_precise_plane_cut(*objects[size_t(index)],normal,h);
                if(!result.valid) {
                    wxMessageBox(_L("The native cut did not produce two closed, finite-volume pieces with matching total volume. The original model was not changed."),
                        _L("Precise SLA cut"),wxOK|wxICON_WARNING,this);return;
                }
                Plater::TakeSnapshot snapshot(m_plater,"Precise SLA plane cut");
                m_plater->apply_cut_object_to_model(size_t(index),result.pieces);
            } catch(const std::exception& e) {
                wxMessageBox(_L("Native SLA cut failed")+": "+from_u8(e.what()),_L("Precise SLA cut"),wxOK|wxICON_WARNING,this);
            }
        });
        auto* boolean_button=new wxButton(groups[ModelTools],wxID_ANY,_L("SLA solid Boolean"));
        boolean_button->SetName("entropy-sla-solid-boolean");
        boolean_button->SetToolTip(_L("Union, difference or intersection of two original model parts; keep inputs and create a new result plate."));
        add_tool(boolean_button,ModelTools,"boolean");
        auto boolean_ready=[this,points_ready]() {
            return points_ready() && m_plater->can_add_plate();
        };
        boolean_button->Bind(wxEVT_UPDATE_UI,[this,workspace,boolean_button,boolean_ready](wxUpdateUIEvent& e) {
            const bool visible=m_plater && m_plater->printer_technology()==ptSLA;
            if(boolean_button->IsShown()!=visible){boolean_button->Show(visible);workspace->Layout();workspace->FitInside();}
            e.Enable(boolean_ready());
        });
        boolean_button->Bind(wxEVT_BUTTON,[this,boolean_ready](wxCommandEvent&) {
            if(!boolean_ready())return;
            const int plate_index=m_plater->get_partplate_list().get_curr_plate_index();
            auto* plate=m_plater->get_partplate_list().get_curr_plate();
            if(!plate)return;
            struct Operand { size_t oi,vi,oid,vid;Transform3d world; };
            std::vector<Operand> operands;
            wxArrayString labels;
            auto& objects=m_plater->model().objects;
            for(size_t oi=0;oi<objects.size();++oi) {
                const auto* o=objects[oi];
                if(!o || o->instances.size()!=1 || !plate->contain_instance_totally(int(oi),0))continue;
                for(size_t vi=0;vi<o->volumes.size();++vi) {
                    const auto* v=o->volumes[vi];
                    if(!v || !v->is_model_part() || v->is_cut_connector() || v->mesh().empty())continue;
                    operands.push_back({oi,vi,o->id().id,v->id().id,
                        o->instances.front()->get_matrix()*v->get_matrix()});
                    labels.Add(wxString::Format("%llu / %llu  ",static_cast<unsigned long long>(oi+1),static_cast<unsigned long long>(vi+1))+
                        from_u8(o->name)+" / "+from_u8(v->name));
                }
            }
            if(operands.size()<2) {
                wxMessageBox(_L("Place at least two original model parts on the current plate; one instance per object is required."),
                    _L("SLA solid Boolean"),wxOK|wxICON_INFORMATION,this);return;
            }
            wxDialog dialog(this,wxID_ANY,_L("SLA solid Boolean"),wxDefaultPosition,wxDefaultSize,
                wxDEFAULT_DIALOG_STYLE|wxRESIZE_BORDER);
            dialog.SetName("entropy-sla-solid-boolean-dialog");
            auto* layout=new wxBoxSizer(wxVERTICAL);
            auto* help=new wxStaticText(&dialog,wxID_ANY,_L("Use the two original solid model parts at their actual relative position. Union, first minus second, or intersection. The verified result is placed on a new plate; both inputs and their support and hole data are preserved."));
            help->Wrap(FromDIP(470));layout->Add(help,0,wxALL|wxEXPAND,FromDIP(8));
            auto* grid=new wxFlexGridSizer(2,FromDIP(8),FromDIP(8));
            wxArrayString operations;operations.Add(_L("Union"));operations.Add(_L("Difference"));operations.Add(_L("Intersection"));
            auto choose=[&](const wxString& label,const wxArrayString& options,const char* id,int selected) {
                grid->Add(new wxStaticText(&dialog,wxID_ANY,label),0,wxALIGN_CENTER_VERTICAL);
                auto* control=new wxChoice(&dialog,wxID_ANY,wxDefaultPosition,wxDefaultSize,options);
                control->SetName(id);control->SetSelection(selected);grid->Add(control,1,wxEXPAND);
                return control;
            };
            auto* first=choose(_L("First model part"),labels,"entropy-sla-boolean-first",0);
            auto* second=choose(_L("Second model part"),labels,"entropy-sla-boolean-second",1);
            auto* operation=choose(_L("Boolean operation"),operations,"entropy-sla-boolean-operation",0);
            grid->AddGrowableCol(1,1);layout->Add(grid,0,wxEXPAND|wxALL,FromDIP(8));
            auto* visual=new resin_ui::ToolDiagram(&dialog,"boolean",[&]{return std::vector<double>{double(operation->GetSelection())};});
            layout->Add(visual,0,wxALIGN_CENTER_HORIZONTAL|wxALL,FromDIP(5));
            operation->Bind(wxEVT_CHOICE,[&](wxCommandEvent&){visual->refresh();});
            layout->Add(dialog.CreateSeparatedButtonSizer(wxOK|wxCANCEL),0,wxEXPAND|wxALL,FromDIP(8));
            dialog.SetSizerAndFit(layout);
            if(resin_ui::show_dialog(dialog)!=wxID_OK || !boolean_ready() ||
               m_plater->get_partplate_list().get_curr_plate_index()!=plate_index)return;
            const int i=first->GetSelection(),j=second->GetSelection(),op=operation->GetSelection();
            if(i<0 || j<0 || i==j || op<0 || op>2 || size_t(i)>=operands.size() || size_t(j)>=operands.size())return;
            auto valid_operand=[&](const Operand& item) {
                if(item.oi>=objects.size())return false;
                const auto* o=objects[item.oi];
                if(!o || o->id().id!=item.oid || item.vi>=o->volumes.size() || o->instances.size()!=1)return false;
                const auto* v=o->volumes[item.vi];
                return v && v->id().id==item.vid && v->is_model_part() && !v->is_cut_connector() &&
                    (o->instances.front()->get_matrix()*v->get_matrix()).matrix().isApprox(item.world.matrix());
            };
            const auto& a=operands[size_t(i)];const auto& b=operands[size_t(j)];
            if(!valid_operand(a) || !valid_operand(b))return;
            try {
                wxBusyCursor busy;
                TriangleMesh ma=objects[a.oi]->volumes[a.vi]->mesh(),mb=objects[b.oi]->volumes[b.vi]->mesh();
                ma.transform(a.world,true);mb.transform(b.world,true);
                auto result=MeshBoolean::sla_validated_boolean(ma,mb,static_cast<MeshBoolean::SLABooleanOperation>(op));
                if(!result.valid) {
                    wxMessageBox(_L("The Boolean operation could not verify a closed, non-self-intersecting result within the geometry limits. Inputs were not changed."),
                        _L("SLA solid Boolean"),wxOK|wxICON_WARNING,this);return;
                }
                if(result.empty) {
                    wxMessageBox(_L("The Boolean result has no solid volume. Inputs were kept."),_L("SLA solid Boolean"),wxOK|wxICON_INFORMATION,this);return;
                }
                if(m_plater->create_sla_boolean_result_plate(std::move(result.mesh))<0)
                    wxMessageBox(_L("No result plate created. Check printable area and plate limit."),
                        _L("SLA solid Boolean"),wxOK|wxICON_WARNING,this);
            } catch(const std::exception& e) {
                wxMessageBox(from_u8(e.what()),_L("SLA solid Boolean"),wxOK|wxICON_WARNING,this);
            }
        });
        auto* plate_preflight=new wxButton(groups[InspectTools],wxID_ANY,_L("SLA plate preflight"));
        plate_preflight->SetName("entropy-sla-plate-preflight");
        add_tool(plate_preflight,InspectTools,"preflight");
        plate_preflight->Bind(wxEVT_UPDATE_UI,[this,plate_preflight,workspace,points_ready](wxUpdateUIEvent& e){
            const bool visible=m_plater&&m_plater->printer_technology()==ptSLA;
            if(plate_preflight->IsShown()!=visible){plate_preflight->Show(visible);workspace->Layout();workspace->FitInside();}
            e.Enable(points_ready()&&!m_plater->model().objects.empty());
        });
        plate_preflight->Bind(wxEVT_BUTTON,[this,points_ready](wxCommandEvent&){
            if(!points_ready())return;
            auto& plates=m_plater->get_partplate_list();auto* plate=plates.get_curr_plate();if(!plate)return;
            const auto bed=plate->get_build_volume();
            if(!bed.defined)return;
            size_t unassigned=0,remaining_faces=1000000,remaining_vertices=2000000;
            std::vector<std::unique_ptr<TriangleMesh>> meshes;
            std::vector<sla::PlatePreflightSource> sources;
            try{
                wxBusyCursor busy;
                const auto& objects=m_plater->model().objects;
                for(size_t oi=0;oi<objects.size();++oi){
                    const auto* object=objects[oi];if(!object)continue;
                    const indexed_triangle_set* raw=nullptr;bool built=false;
                    for(size_t ii=0;ii<object->instances.size();++ii){
                        if(!plate->contain_instance(int(oi),int(ii))){
                            if(plates.find_instance(int(oi),int(ii))<0)++unassigned;
                            continue;
                        }
                        if(!built){
                            built=true;size_t faces=0,vertices=0;
                            for(const auto* vol:object->volumes)if(vol&&vol->is_model_part()){
                                faces+=vol->mesh().its.indices.size();vertices+=vol->mesh().its.vertices.size();
                            }
                            if(sources.size()<64&&faces<=remaining_faces&&vertices<=remaining_vertices){
                                remaining_faces-=faces;remaining_vertices-=vertices;
                                meshes.push_back(std::make_unique<TriangleMesh>(object->raw_mesh()));
                                raw=&meshes.back()->its;
                            }
                        }
                        const auto* instance=object->instances[ii];
                        if(!instance)continue;
                        sources.push_back({object->id().id,instance->id().id,object->name+" #"+std::to_string(ii+1),raw,instance->get_matrix(),plate->contain_instance_totally(int(oi),int(ii))});
                    }
                }
            }catch(const std::exception& e){wxMessageBox(from_u8(e.what()),_L("SLA plate preflight"),wxOK|wxICON_WARNING,this);return;}
            const auto result=sla::analyze_native_plate_preflight(sources,bed.min.cast<double>(),bed.max.cast<double>());
            if(!result.evaluated)return;
            auto count=[](const wxString& key,size_t n){return key+wxString::Format(": %llu\n",static_cast<unsigned long long>(n));};
            wxString content=_L("Current print plate")+wxString::Format(": %d\n",plates.get_curr_plate_index()+1)+
                count(_L("Registered current-plate instances"),sources.size())+count(_L("Checked source instances"),result.checked)+
                count(_L("Unverified source instances"),result.unknown)+count(_L("Unassigned project instances"),unassigned)+
                count(_L("Outside or not fully contained"),result.outside)+count(_L("Elevated source models"),result.lifted)+
                count(_L("Models with mesh topology findings"),result.topology_risks)+count(_L("Possible bounding-box overlaps"),result.possible_overlaps.size());
            for(const auto& entry:result.entries){
                content+="\n"+from_u8(entry.name)+"\n";
                if(!entry.checked){content+=_L("Source geometry could not be verified.")+"\n";continue;}
                const Vec3d size=entry.hi-entry.lo;
                content+=wxString::Format("%.2f × %.2f × %.2f mm\n",size.x(),size.y(),size.z());
                if(entry.outside)content+=_L("Risk: exceeds the build volume or is not fully contained on the actual plate.")+"\n";
                if(entry.lifted)content+=_L("Risk: source model is elevated. Check supports.")+wxString::Format(" %.2f mm\n",entry.lo.z()-bed.min.z());
                const auto& q=entry.topology;
                content+=count(_L("Triangles"),q.faces)+count(_L("Open boundary edges"),q.boundary)+count(_L("Non-manifold edges"),q.nonmanifold)+
                    count(_L("Conflicting edge orientation"),q.winding)+count(_L("Degenerate triangles"),q.degenerate)+count(_L("Duplicate triangles"),q.duplicate);
            }
            for(const auto& pair:result.possible_overlaps)
                content+="\n"+_L("Possible bounding-box overlap")+": "+from_u8(result.entries[pair.first].name)+" / "+from_u8(result.entries[pair.second].name)+
                    wxString::Format(" (%.2f × %.2f × %.2f mm)\n",pair.positive_overlap.x(),pair.positive_overlap.y(),pair.positive_overlap.z());
            if(result.limited)content+="\n"+_L("Preflight work limit reached; unverified geometry is not reported as safe.");
            content+="\n"+_L("This is source geometry before slicing, not an exact collision, support or print validation. Use the existing native print report after slicing.");
            wxDialog dialog(this,wxID_ANY,_L("SLA plate preflight"),wxDefaultPosition,FromDIP(wxSize(620,560)),wxDEFAULT_DIALOG_STYLE|wxRESIZE_BORDER);
            dialog.SetName("entropy-sla-plate-preflight-dialog");
            auto* layout=new wxBoxSizer(wxVERTICAL);
            auto* detail=new wxTextCtrl(&dialog,wxID_ANY,content,wxDefaultPosition,wxDefaultSize,wxTE_MULTILINE|wxTE_READONLY);
            detail->SetName("entropy-sla-plate-preflight-details");layout->Add(detail,1,wxEXPAND|wxALL,FromDIP(8));
            auto* row=new wxBoxSizer(wxHORIZONTAL);
            auto* follow=new wxButton(&dialog,wxID_MORE,_L("Open sliced print report"));follow->SetName("entropy-sla-plate-preflight-sliced");
            auto* report_button=wxWindow::FindWindowByName("entropy-sla-print-report",this);
            if(report_button)report_button->UpdateWindowUI();follow->Enable(report_button&&report_button->IsEnabled());
            follow->Bind(wxEVT_BUTTON,[&dialog](wxCommandEvent&){dialog.EndModal(wxID_MORE);});
            row->Add(follow,0,wxALL,FromDIP(5));row->AddStretchSpacer();row->Add(new wxButton(&dialog,wxID_OK,_L("Close")),0,wxALL,FromDIP(5));
            layout->Add(row,0,wxEXPAND|wxALL,FromDIP(4));dialog.SetSizer(layout);dialog.CentreOnParent();
            if(resin_ui::show_dialog(dialog)!=wxID_MORE)return;
            report_button=wxWindow::FindWindowByName("entropy-sla-print-report",this);
            if(report_button){report_button->UpdateWindowUI();if(report_button->IsEnabled()){wxCommandEvent e(wxEVT_BUTTON,report_button->GetId());e.SetEventObject(report_button);report_button->GetEventHandler()->ProcessEvent(e);}}
        });
        auto* mesh_review=new wxButton(groups[ModelTools],wxID_ANY,_L("SLA mesh inspection and repair"));
        mesh_review->SetName("entropy-sla-mesh-repair");
        add_tool(mesh_review,ModelTools,"mesh");
        mesh_review->Bind(wxEVT_UPDATE_UI,[this,mesh_review,workspace,points_ready](wxUpdateUIEvent& e){
            const bool visible=m_plater&&m_plater->printer_technology()==ptSLA;
            if(mesh_review->IsShown()!=visible){mesh_review->Show(visible);workspace->Layout();workspace->FitInside();}
            e.Enable(points_ready()&&m_plater->get_selection().is_from_single_object());
        });
        mesh_review->Bind(wxEVT_BUTTON,[this,points_ready](wxCommandEvent&){
            if(!points_ready()||!m_plater->get_selection().is_from_single_object())return;
            const int index=m_plater->get_selection().get_object_idx();
            const int instance=m_plater->get_selection().get_instance_idx();
            auto& objects=m_plater->model().objects;
            if(index<0||size_t(index)>=objects.size()||instance<0)return;
            auto* object=objects[size_t(index)];
            if(object->volumes.size()!=1||!object->volumes.front()->is_model_part()||size_t(instance)>=object->instances.size()){
                wxMessageBox(_L("Select one actual model part and physical instance for mesh inspection."),_L("SLA mesh inspection and repair"),wxOK|wxICON_INFORMATION,this);return;
            }
            auto* volume=object->volumes.front();
            const auto object_id=object->id(),volume_id=volume->id(),instance_id=object->instances[size_t(instance)]->id();
            const Transform3d physical=object->instances[size_t(instance)]->get_matrix()*volume->get_matrix();
            if(volume->mesh().its.indices.size()>1000000||volume->mesh().its.vertices.size()>2000000){
                wxMessageBox(_L("Mesh inspection exceeded the bounded work limit."),_L("SLA mesh inspection and repair"),wxOK|wxICON_INFORMATION,this);return;
            }
            const auto original=volume->mesh().its;
            auto safe_replace=[](const ModelObject& o){
                if(o.instances.size()!=1||o.sla_points_status==sla::PointsStatus::UserModified||!o.sla_drain_holes.empty())return false;
                for(const char* key:{"support_crossbrace_width_overrides","support_crossbrace_suppressions","support_manual_crossbrace_links","support_manual_mini_links","support_manual_head_widths"}){
                    const auto* opt=o.config.get().option<ConfigOptionString>(key);if(opt&&!opt->value.empty())return false;
                }
                return true;
            };
            const bool mutable_source=safe_replace(*object);
            sla::MeshInspection initial;
            try{initial=sla::inspect_native_mesh(original);}catch(const std::exception& e){
                wxMessageBox(from_u8(e.what()),_L("SLA mesh inspection and repair"),wxOK|wxICON_WARNING,this);return;
            }
            auto format=[](const sla::MeshInspection& q){
                if(!q.evaluated)return q.limited?_L("Mesh inspection exceeded the bounded work limit."):_L("Mesh data is empty or invalid; no repair can be applied.");
                auto count=[](const wxString& key,size_t value){return key+wxString::Format(": %llu\n",static_cast<unsigned long long>(value));};
                return count(_L("Triangles"),q.faces)+count(_L("Unique referenced vertices"),q.vertices)+
                    count(_L("Open boundary edges"),q.boundary)+count(_L("Non-manifold edges"),q.nonmanifold)+
                    count(_L("Conflicting edge orientation"),q.winding)+count(_L("Degenerate triangles"),q.degenerate)+count(_L("Duplicate triangles"),q.duplicate);
            };
            wxDialog dialog(this,wxID_ANY,_L("SLA mesh inspection and repair"),wxDefaultPosition,FromDIP(wxSize(600,550)),wxDEFAULT_DIALOG_STYLE|wxRESIZE_BORDER);
            dialog.SetName("entropy-sla-mesh-repair-dialog");
            auto* layout=new wxBoxSizer(wxVERTICAL);
            auto* hint=new wxStaticText(&dialog,wxID_ANY,_L("Exact duplicate and zero-area triangle cleanup preserves the remaining vertices. Planar repair closes only isolated, simple, verified openings; design holes may be closed. Review the result before applying."));
            hint->Wrap(FromDIP(540));layout->Add(hint,0,wxEXPAND|wxALL,FromDIP(8));
            wxArrayString actions;actions.Add(_L("Clean duplicate and degenerate triangles"));actions.Add(_L("Clean and fill verified planar openings"));
            auto* operation=new wxChoice(&dialog,wxID_ANY,wxDefaultPosition,wxDefaultSize,actions);
            operation->SetName("entropy-sla-mesh-repair-mode");operation->SetSelection(0);layout->Add(operation,0,wxEXPAND|wxALL,FromDIP(8));
            auto* details=new wxTextCtrl(&dialog,wxID_ANY,_L("Original mesh")+":\n"+format(initial),wxDefaultPosition,wxDefaultSize,wxTE_MULTILINE|wxTE_READONLY);
            details->SetName("entropy-sla-mesh-repair-details");layout->Add(details,1,wxEXPAND|wxALL,FromDIP(8));
            auto* row=new wxBoxSizer(wxHORIZONTAL);
            auto* preview=new wxButton(&dialog,wxID_ANY,_L("Review proposed repair"));preview->SetName("entropy-sla-mesh-repair-preview");preview->Enable(initial.evaluated);
            row->Add(preview,0,wxALL,FromDIP(5));
            row->AddStretchSpacer();
            auto* apply=new wxButton(&dialog,wxID_OK,_L("Apply mesh repair"));apply->SetName("entropy-sla-mesh-repair-apply");apply->Enable(false);
            row->Add(apply,0,wxALL,FromDIP(5));row->Add(new wxButton(&dialog,wxID_CANCEL,_L("Cancel")),0,wxALL,FromDIP(5));layout->Add(row,0,wxEXPAND|wxALL,FromDIP(4));
            auto* protection=new wxStaticText(&dialog,wxID_ANY,_L("Models with multiple copies, manual support edits or saved drain holes are inspection-only. Make an independent unedited model first to protect existing data."));
            protection->Wrap(FromDIP(540));if(!mutable_source)layout->Add(protection,0,wxEXPAND|wxALL,FromDIP(8));else protection->Hide();
            std::optional<sla::MeshRepairResult> plan;
            operation->Bind(wxEVT_CHOICE,[&plan,apply,details,initial,format](wxCommandEvent&){plan.reset();apply->Enable(false);details->SetValue(_L("Original mesh")+":\n"+format(initial));});
            preview->Bind(wxEVT_BUTTON,[&plan,&original,physical,operation,apply,details,initial,format,mutable_source](wxCommandEvent&){
                wxBusyCursor busy;
                try{plan=sla::repair_native_mesh(original,physical,operation->GetSelection()==1);}catch(...){
                    plan.reset();apply->Enable(false);details->SetValue(_L("No verified repair result; original is retained."));return;
                }
                wxString text=_L("Original mesh")+":\n"+format(initial);
                if(!plan->evaluated)text+="\n"+_L("No verified repair result; original is retained.");
                else{
                    text+="\n"+_L("Proposed repair")+":\n"+format(plan->after);
                    text+=_L("Filled isolated planar openings")+wxString::Format(": %llu\n",static_cast<unsigned long long>(plan->filled_loops));
                    text+=_L("Skipped or ambiguous openings")+wxString::Format(": %llu\n",static_cast<unsigned long long>(plan->skipped_loops));
                    if(plan->fill_blocked)text+=_L("Planar fill was blocked by topology, intersection verification or work limit; only verified cleanup is proposed.")+"\n";
                }
                details->SetValue(text);apply->Enable(mutable_source&&plan->evaluated&&plan->changed);
            });
            dialog.SetSizer(layout);dialog.CentreOnParent();
            if(resin_ui::show_dialog(dialog)!=wxID_OK||!plan||!plan->evaluated||!plan->changed||!points_ready())return;
            if(index<0||size_t(index)>=objects.size())return;
            object=objects[size_t(index)];
            if(object->id()!=object_id||object->volumes.size()!=1||object->instances.size()!=1||!safe_replace(*object))return;
            volume=object->volumes.front();
            if(volume->id()!=volume_id||object->instances.front()->id()!=instance_id||
               !(object->instances.front()->get_matrix()*volume->get_matrix()).matrix().isApprox(physical.matrix(),1e-9)||
               volume->mesh().its.indices!=original.indices||volume->mesh().its.vertices!=original.vertices)return;
            m_plater->take_snapshot("SLA mesh repair");
            volume->set_mesh(TriangleMesh(std::move(plan->mesh)));volume->set_new_unique_id();
            volume->calculate_convex_hull();volume->invalidate_convex_hull_2d();object->invalidate_bounding_box();
            object->sla_support_points.clear();object->sla_points_status=sla::PointsStatus::NoPoints;
            m_plater->changed_mesh(index);
        });
        auto* hollow_inspect=new wxButton(groups[HollowTools],wxID_ANY,_L("Inspect hollow section"));
        hollow_inspect->SetName("entropy-sla-hollow-inspect");
        add_tool(hollow_inspect,HollowTools,"section");
        hollow_inspect->Bind(wxEVT_UPDATE_UI,[this,hollow_inspect,workspace,points_ready](wxUpdateUIEvent& e){
            const bool visible=m_plater&&m_plater->printer_technology()==ptSLA;
            if(hollow_inspect->IsShown()!=visible){hollow_inspect->Show(visible);workspace->Layout();workspace->FitInside();}
            e.Enable(points_ready()&&m_plater->get_selection().is_from_single_object());
        });
        hollow_inspect->Bind(wxEVT_BUTTON,[this,points_ready](wxCommandEvent&){
            if(!points_ready())return;
            if(auto* existing=wxWindow::FindWindowByName("entropy-sla-hollow-inspect-dialog")){existing->Raise();return;}
            auto* view=m_plater->get_view3D_canvas3D();
            const auto bounds=view?view->begin_sla_hollow_section():std::optional<SLAHollowSectionBounds>{};
            if(!bounds){
                wxMessageBox(_L("Select a single prepared hollow model with its actual native shell ready (up to 1,000,000 displayed faces). Exit other editing tools first."),_L("Inspect hollow section"),wxOK|wxICON_INFORMATION,this);return;
            }
            // Modeless: the user may orbit the actual clipped scene while
            // adjusting physical height. This is only a view operation.
            auto* dialog=new wxDialog(this,wxID_ANY,_L("Inspect hollow section"),wxDefaultPosition,FromDIP(wxSize(440,245)),wxDEFAULT_DIALOG_STYLE|wxRESIZE_BORDER|wxSTAY_ON_TOP);
            dialog->SetName("entropy-sla-hollow-inspect-dialog");
            auto* layout=new wxBoxSizer(wxVERTICAL);
            auto* help=new wxStaticText(dialog,wxID_ANY,_L("Display-only horizontal cut of the visible scene. Height is measured from the selected actual hollow model bottom; supports, slices and project geometry are not modified."));
            help->Wrap(FromDIP(410));layout->Add(help,0,wxEXPAND|wxALL,FromDIP(8));
            auto* status=new wxStaticText(dialog,wxID_ANY,wxEmptyString);status->SetName("entropy-sla-hollow-inspect-value");layout->Add(status,0,wxEXPAND|wxLEFT|wxRIGHT|wxBOTTOM,FromDIP(8));
            auto* slider=new wxSlider(dialog,wxID_ANY,500,0,1000,wxDefaultPosition,wxDefaultSize,wxSL_HORIZONTAL);
            slider->SetName("entropy-sla-hollow-inspect-height");layout->Add(slider,0,wxEXPAND|wxALL,FromDIP(8));
            auto* row=new wxBoxSizer(wxHORIZONTAL);
            auto* play=new wxButton(dialog,wxID_ANY,_L("Play section sweep"));play->SetName("entropy-sla-hollow-inspect-play");
            play->Enable(bounds->faces<=200000);row->Add(play,0,wxALL,FromDIP(4));
            auto* close=new wxButton(dialog,wxID_CLOSE,_L("Restore full view"));close->SetName("entropy-sla-hollow-inspect-close");row->AddStretchSpacer();row->Add(close,0,wxALL,FromDIP(4));
            layout->Add(row,0,wxEXPAND|wxALL,FromDIP(4));
            if(bounds->faces>200000){auto* large_note=new wxStaticText(dialog,wxID_ANY,_L("Sweep animation is limited to 200,000 displayed faces; manual height remains available."));large_note->Wrap(FromDIP(410));layout->Add(large_note,0,wxEXPAND|wxALL,FromDIP(5));}
            auto timer=std::make_shared<wxTimer>(dialog);
            auto apply=[this,view,bounds,slider,status,timer,play](){
                if(!m_plater||m_plater->printer_technology()!=ptSLA||m_plater->get_view3D_canvas3D()!=view||
                    !view->set_sla_hollow_section_fraction(double(slider->GetValue())/1000.)){
                    timer->Stop();play->Enable(false);slider->Enable(false);
                    status->SetLabel(_L("The selected hollow geometry changed. Close and reopen inspection."));return false;
                }
                const double h=(bounds->top_z-bounds->bottom_z)*slider->GetValue()/1000.;
                status->SetLabel(_L("Height above model bottom")+wxString::Format(": %.2f mm | ",h)+_L("World Z")+wxString::Format(": %.2f mm",bounds->bottom_z+h));return true;
            };
            slider->Bind(wxEVT_SLIDER,[timer,play,apply](wxCommandEvent&){timer->Stop();play->SetLabel(_L("Play section sweep"));apply();});
            play->Bind(wxEVT_BUTTON,[slider,timer,play,apply](wxCommandEvent&){
                if(timer->IsRunning()){timer->Stop();play->SetLabel(_L("Play section sweep"));return;}
                slider->SetValue(1000);if(apply()){play->SetLabel(_L("Pause section sweep"));timer->Start(100);}
            });
            dialog->Bind(wxEVT_TIMER,[slider,timer,play,apply](wxTimerEvent&){
                slider->SetValue(std::max(50,slider->GetValue()-40));
                if(!apply()||slider->GetValue()<=50){timer->Stop();play->SetLabel(_L("Play section sweep"));}
            },timer->GetId());
            close->Bind(wxEVT_BUTTON,[dialog](wxCommandEvent&){dialog->Close();});
            dialog->Bind(wxEVT_CLOSE_WINDOW,[this,dialog,view,timer](wxCloseEvent&){
                timer->Stop();
                if(m_plater&&m_plater->get_view3D_canvas3D()==view)view->clear_sla_hollow_section();
                dialog->Destroy();
            });
            dialog->SetSizer(layout);dialog->SetMinSize(FromDIP(wxSize(420,250)));dialog->Layout();
            apply();dialog->CentreOnParent();dialog->Show();
        });
        auto* main_cavity=new wxButton(groups[HollowTools],wxID_ANY,_L("Hollow cavity options"));
        main_cavity->SetName("entropy-sla-main-cavity");
        add_tool(main_cavity,HollowTools,"cavity");
        main_cavity->Bind(wxEVT_UPDATE_UI,[this,main_cavity,workspace,points_ready](wxUpdateUIEvent& e) {
            const bool visible=m_plater && m_plater->printer_technology()==ptSLA;
            if(main_cavity->IsShown()!=visible){main_cavity->Show(visible);workspace->Layout();workspace->FitInside();}
            e.Enable(points_ready() && m_plater->get_selection().is_from_single_object());
        });
        main_cavity->Bind(wxEVT_BUTTON,[this,points_ready](wxCommandEvent&) {
            if(!points_ready() || !m_plater->get_selection().is_from_single_object())return;
            const int index=m_plater->get_selection().get_object_idx();
            auto& objects=m_plater->model().objects;
            if(index<0 || size_t(index)>=objects.size())return;
            const auto id=objects[size_t(index)]->id();
            const auto* printed=m_plater->sla_print().get_print_object_by_model_object_id(id);
            const auto* local=objects[size_t(index)]->config.get().option<ConfigOptionBool>("hollowing_keep_largest_cavity");
            const auto* enabled=objects[size_t(index)]->config.get().option<ConfigOptionBool>("hollowing_enable");
            const auto full=wxGetApp().preset_bundle->full_config();
            const auto* preset=full.option<ConfigOptionBool>("hollowing_keep_largest_cavity");
            const auto* preset_enabled=full.option<ConfigOptionBool>("hollowing_enable");
            const bool keep=local?local->value:(printed?printed->config().hollowing_keep_largest_cavity.value:(preset && preset->value));
            const bool active=enabled?enabled->value:(printed?printed->config().hollowing_enable.value:(preset_enabled && preset_enabled->value));
            const auto* local_lattice=objects[size_t(index)]->config.get().option<ConfigOptionBool>("hollowing_lattice_enable");
            const auto* preset_lattice=full.option<ConfigOptionBool>("hollowing_lattice_enable");
            const bool lattice=local_lattice?local_lattice->value:(printed?printed->config().hollowing_lattice_enable.value:(preset_lattice && preset_lattice->value));
            auto effective_float=[&](const char* key,double fallback,double printed_value) {
                const auto* override=objects[size_t(index)]->config.get().option<ConfigOptionFloat>(key);
                if(override)return override->value;
                if(printed)return printed_value;
                const auto* value=full.option<ConfigOptionFloat>(key);
                return value?value->value:fallback;
            };
            const double pitch_before=effective_float("hollowing_lattice_pitch",8.,printed?printed->config().hollowing_lattice_pitch.value:8.);
            const double width_before=effective_float("hollowing_lattice_width",1.5,printed?printed->config().hollowing_lattice_width.value:1.5);
            wxDialog dialog(this,wxID_ANY,_L("Hollow cavity options"),wxDefaultPosition,
                FromDIP(wxSize(560,470)),wxDEFAULT_DIALOG_STYLE|wxRESIZE_BORDER);
            dialog.SetName("entropy-sla-main-cavity-dialog");
            auto* box=new wxBoxSizer(wxVERTICAL);
            auto* choice=new wxCheckBox(&dialog,wxID_ANY,_L("Keep only largest hollow cavity"));
            choice->SetName("entropy-sla-main-cavity-keep");choice->SetValue(keep);
            box->Add(choice,0,wxALL,FromDIP(10));
            auto* hint=new wxStaticText(&dialog,wxID_ANY,_L("When enabled, retain the largest verified closed cavity by volume and leave the other cavities solid. Unclear or nested cavity boundaries are refused. This applies to every instance of the selected object. Review existing drain holes after rebuilding."));
            hint->Wrap(FromDIP(510));box->Add(hint,0,wxEXPAND|wxLEFT|wxRIGHT|wxBOTTOM,FromDIP(10));
            auto* lattice_check=new wxCheckBox(&dialog,wxID_ANY,_L("Open internal lattice"));
            lattice_check->SetName("entropy-sla-hollow-lattice");lattice_check->SetValue(lattice);
            box->Add(lattice_check,0,wxALL,FromDIP(10));
            auto* grid=new wxFlexGridSizer(2,2,FromDIP(6),FromDIP(8));
            grid->AddGrowableCol(1,1);
            auto* pitch=new wxSpinCtrlDouble(&dialog,wxID_ANY,wxEmptyString,wxDefaultPosition,wxDefaultSize,
                wxSP_ARROW_KEYS,6.,30.,std::isfinite(pitch_before)?std::clamp(pitch_before,6.,30.):8.,.5);
            pitch->SetDigits(1);pitch->SetName("entropy-sla-hollow-lattice-pitch");
            auto* width=new wxSpinCtrlDouble(&dialog,wxID_ANY,wxEmptyString,wxDefaultPosition,wxDefaultSize,
                wxSP_ARROW_KEYS,1.,4.,std::isfinite(width_before)?std::clamp(width_before,1.,4.):1.5,.1);
            width->SetDigits(1);width->SetName("entropy-sla-hollow-lattice-width");
            grid->Add(new wxStaticText(&dialog,wxID_ANY,_L("Lattice pitch (mm)")),0,wxALIGN_CENTER_VERTICAL);
            grid->Add(pitch,1,wxEXPAND);
            grid->Add(new wxStaticText(&dialog,wxID_ANY,_L("Lattice strut width (mm)")),0,wxALIGN_CENTER_VERTICAL);
            grid->Add(width,1,wxEXPAND);
            box->Add(grid,0,wxEXPAND|wxALL,FromDIP(10));
            auto* lattice_diagram=new resin_ui::ToolDiagram(&dialog,"lattice",[&]{
                return std::vector<double>{pitch->GetValue(),width->GetValue(),lattice_check->GetValue()?1.:0.};
            });
            box->Add(lattice_diagram,0,wxALIGN_CENTER_HORIZONTAL|wxALL,FromDIP(5));
            auto set_lattice_controls=[&](){pitch->Enable(lattice_check->GetValue());width->Enable(lattice_check->GetValue());lattice_diagram->refresh();};
            pitch->Bind(wxEVT_SPINCTRLDOUBLE,[&](wxSpinDoubleEvent&){lattice_diagram->refresh();});
            width->Bind(wxEVT_SPINCTRLDOUBLE,[&](wxSpinDoubleEvent&){lattice_diagram->refresh();});
            lattice_check->Bind(wxEVT_CHECKBOX,[&](wxCommandEvent&){set_lattice_controls();});set_lattice_controls();
            auto* lattice_hint=new wxStaticText(&dialog,wxID_ANY,_L("Native X/Y/Z ribs are clipped to the hollow interior. Strut width must not exceed one third of the pitch. Check remaining drainage paths and supports after slicing; an open grid is not a flow or strength guarantee."));
            lattice_hint->Wrap(FromDIP(510));box->Add(lattice_hint,0,wxEXPAND|wxLEFT|wxRIGHT|wxBOTTOM,FromDIP(10));
            if(printed && printed->is_step_done(slaposHollowing) && !printed->hollowed_interior_mesh().empty()) {
                const auto& mesh=printed->hollowed_interior_mesh();
                const auto status=_L("Current generated cavity mesh")+
                    wxString::Format(": %.2f mm³",std::abs(double(its_volume(mesh))));
                box->Add(new wxStaticText(&dialog,wxID_ANY,status),0,wxALL,FromDIP(10));
            }
            box->Add(dialog.CreateButtonSizer(wxOK|wxCANCEL),0,wxEXPAND|wxALL,FromDIP(8));
            dialog.SetSizerAndFit(box);dialog.CentreOnParent();
            if(resin_ui::show_dialog(dialog)!=wxID_OK || !points_ready() ||
               !m_plater->get_selection().is_from_single_object() || m_plater->get_selection().get_object_idx()!=index ||
               size_t(index)>=objects.size() || objects[size_t(index)]->id()!=id)return;
            const bool requested=choice->GetValue(),lattice_requested=lattice_check->GetValue();
            const double new_pitch=pitch->GetValue(),new_width=width->GetValue();
            if(lattice_requested && (!std::isfinite(new_pitch) || !std::isfinite(new_width) || new_width>new_pitch/3.)) {
                wxMessageBox(_L("Lattice strut width must not exceed one third of pitch."),_L("Hollow cavity options"),wxOK|wxICON_WARNING,this);return;
            }
            if(active && requested==keep && lattice_requested==lattice &&
               (!lattice_requested || (new_pitch==pitch_before && new_width==width_before)))return;
            auto& object=*objects[size_t(index)];
            m_plater->take_snapshot("SLA hollow cavity options");
            object.config.set_key_value("hollowing_enable",new ConfigOptionBool(true));
            object.config.set_key_value("hollowing_keep_largest_cavity",new ConfigOptionBool(requested));
            object.config.set_key_value("hollowing_lattice_enable",new ConfigOptionBool(lattice_requested));
            if(lattice_requested) {
                object.config.set_key_value("hollowing_lattice_pitch",new ConfigOptionFloat(new_pitch));
                object.config.set_key_value("hollowing_lattice_width",new ConfigOptionFloat(new_width));
            }
            m_plater->reslice_SLA_hollowing(object);
        });
        // Actual native object-local slice winding mode, independent of FDM
        // UI and global profile. Inherit clears the object override.
        auto* sla_slice_mode=new wxButton(groups[ModelTools],wxID_ANY,_L("Object SLA slicing mode"));
        sla_slice_mode->SetName("entropy-sla-slice-mode");add_tool(sla_slice_mode,ModelTools,"layers");
        sla_slice_mode->Bind(wxEVT_UPDATE_UI,[this,sla_slice_mode,workspace,points_ready](wxUpdateUIEvent& e){
            const bool visible=m_plater&&m_plater->printer_technology()==ptSLA;
            if(sla_slice_mode->IsShown()!=visible){sla_slice_mode->Show(visible);workspace->Layout();workspace->FitInside();}
            e.Enable(points_ready()&&m_plater->get_selection().is_from_single_object());
        });
        sla_slice_mode->Bind(wxEVT_BUTTON,[this,points_ready](wxCommandEvent&){
            if(!points_ready()||!m_plater->get_selection().is_from_single_object())return;
            const int index=m_plater->get_selection().get_object_idx();
            auto& objects=m_plater->model().objects;
            if(index<0||size_t(index)>=objects.size())return;
            const auto id=objects[size_t(index)]->id();
            const auto* original=objects[size_t(index)]->config.get().option<ConfigOptionEnum<SlicingMode>>("slicing_mode");
            const auto full=wxGetApp().preset_bundle->full_config();
            const auto* global=full.option<ConfigOptionEnum<SlicingMode>>("slicing_mode");
            const auto effective=original?original->value:(global?global->value:SlicingMode::Regular);
            const int current=original?1+int(original->value):0;
            if(current<0||current>3||int(effective)<0||int(effective)>2)return;
            wxDialog dialog(this,wxID_ANY,_L("Object SLA slicing mode"),wxDefaultPosition,FromDIP(wxSize(480,270)),wxDEFAULT_DIALOG_STYLE|wxRESIZE_BORDER);
            dialog.SetName("entropy-sla-slice-mode-dialog");
            auto* box=new wxBoxSizer(wxVERTICAL);
            auto* mode=new wxChoice(&dialog,wxID_ANY);mode->SetName("entropy-sla-slice-mode-choice");
            mode->Append(_L("Inherit print profile"));mode->Append(_L("Regular"));mode->Append(_L("Even-odd"));mode->Append(_L("Close holes"));mode->SetSelection(current);
            box->Add(mode,0,wxEXPAND|wxALL,FromDIP(10));
            auto* visual=new resin_ui::ToolDiagram(&dialog,"slice-mode",[&]{return std::vector<double>{double(mode->GetSelection()==0?int(effective):mode->GetSelection()-1)};});
            box->Add(visual,0,wxALIGN_CENTER_HORIZONTAL|wxALL,FromDIP(5));
            mode->Bind(wxEVT_CHOICE,[&](wxCommandEvent&){visual->refresh();});
            wxString effective_name=effective==SlicingMode::Regular?_L("Regular"):effective==SlicingMode::EvenOdd?_L("Even-odd"):_L("Close holes");
            box->Add(new wxStaticText(&dialog,wxID_ANY,_L("Current effective slicing mode")+": "+effective_name),0,wxALL,FromDIP(10));
            auto* note=new wxStaticText(&dialog,wxID_ANY,_L("Controls slice polygon winding for this object and all its instances. Hollowing interior and drain geometry retain their own subtraction rules. Reslicing may change layer geometry; review before printing."));
            note->Wrap(FromDIP(445));box->Add(note,0,wxEXPAND|wxALL,FromDIP(10));
            box->Add(dialog.CreateButtonSizer(wxOK|wxCANCEL),0,wxEXPAND|wxALL,FromDIP(10));dialog.SetSizerAndFit(box);dialog.CentreOnParent();
            if(resin_ui::show_dialog(dialog)!=wxID_OK||!points_ready()||!m_plater->get_selection().is_from_single_object()||
               m_plater->get_selection().get_object_idx()!=index||size_t(index)>=objects.size()||objects[size_t(index)]->id()!=id)return;
            const int selected=mode->GetSelection();if(selected<0||selected>3||selected==current)return;
            auto& object=*objects[size_t(index)];m_plater->take_snapshot("SLA object slicing mode");
            if(selected)object.config.set_key_value("slicing_mode",new ConfigOptionEnum<SlicingMode>(SlicingMode(selected-1)));
            else object.config.erase("slicing_mode");
            m_plater->reslice_SLA_supports(object);
        });
        auto* branch_profile=new wxButton(groups[SupportParameters],wxID_ANY,_L("SLA branching support profile"));
        branch_profile->SetName("entropy-sla-branch-profile");
        add_tool(branch_profile,SupportParameters,"branch");
        branch_profile->Bind(wxEVT_UPDATE_UI,[this,branch_profile,workspace,points_ready](wxUpdateUIEvent& e){
            const bool visible=m_plater&&m_plater->printer_technology()==ptSLA;
            if(branch_profile->IsShown()!=visible){branch_profile->Show(visible);workspace->Layout();workspace->FitInside();}
            e.Enable(points_ready()&&m_plater->get_selection().is_from_single_object());
        });
        branch_profile->Bind(wxEVT_BUTTON,[this,points_ready](wxCommandEvent&){
            if(!points_ready()||!m_plater->get_selection().is_from_single_object())return;
            const int index=m_plater->get_selection().get_object_idx();auto& objects=m_plater->model().objects;
            if(index<0||size_t(index)>=objects.size())return;
            auto& target=*objects[size_t(index)];const auto id=target.id();
            const auto full=wxGetApp().preset_bundle->full_config();
            const auto* local_mode=target.config.get().option<ConfigOptionEnum<SLASupportTreeType>>("support_tree_type");
            const auto* global_mode=full.option<ConfigOptionEnum<SLASupportTreeType>>("support_tree_type");
            const int current_mode=local_mode?1+int(local_mode->value):0;
            if(current_mode<0||current_mode>2)return;
            wxDialog dialog(this,wxID_ANY,_L("SLA branching support profile"),wxDefaultPosition,FromDIP(wxSize(630,720)),wxDEFAULT_DIALOG_STYLE|wxRESIZE_BORDER);
            dialog.SetName("entropy-sla-branch-profile-dialog");
            auto* layout=new wxBoxSizer(wxVERTICAL);
            auto* mode=new wxChoice(&dialog,wxID_ANY);mode->SetName("entropy-sla-branch-profile-mode");
            mode->Append(_L("Inherit print profile"));mode->Append(_L("Standard supports"));mode->Append(_L("Branching supports (experimental)"));mode->SetSelection(current_mode);
            layout->Add(mode,0,wxEXPAND|wxALL,FromDIP(10));
            const bool effective=local_mode?local_mode->value==slastBranching:global_mode&&global_mode->value==slastBranching;
            layout->Add(new wxStaticText(&dialog,wxID_ANY,_L("Current effective support tree")+": "+(effective?_L("Branching supports (experimental)"):_L("Standard supports"))),0,wxALL,FromDIP(6));
            auto* note=new wxStaticText(&dialog,wxID_ANY,_L("Check an object override to edit its independent value. Unchecked values inherit the print profile. Model anchor weight is a geometric length metric, not material strength. All changes regenerate native supports."));
            note->Wrap(FromDIP(580));layout->Add(note,0,wxEXPAND|wxALL,FromDIP(8));
            enum Kind{Number,Integer,Percent,Boolean,Connection};
            struct Spec{const char* key;Kind kind;const char* label;};
            const std::array<Spec,18> specs={{
                {"support_max_weight_on_model",Number,"标准模型锚点几何权重"},
                {"branchingsupport_head_front_diameter",Number,"分支接触尖端直径"},
                {"branchingsupport_head_penetration",Number,"分支尖端嵌入深度"},
                {"branchingsupport_head_width",Number,"分支接触头连接宽度"},
                {"branchingsupport_pillar_diameter",Number,"分支立柱直径"},
                {"branchingsupport_small_pillar_diameter_percent",Percent,"分支细柱直径比例"},
                {"branchingsupport_max_bridges_on_pillar",Integer,"分支节点最大直接杆数"},
                {"branchingsupport_pillar_connection_mode",Connection,"分支立柱交叉连接方式"},
                {"branchingsupport_buildplate_only",Boolean,"分支仅平台支撑"},
                {"branchingsupport_max_weight_on_model",Number,"模型锚点最大分支几何权重"},
                {"branchingsupport_pillar_widening_factor",Number,"分支合并增粗系数"},
                {"branchingsupport_base_diameter",Number,"分支底座直径"},
                {"branchingsupport_base_height",Number,"分支底座高度"},
                {"branchingsupport_base_safety_distance",Number,"分支底座模型安全间隙"},
                {"branchingsupport_critical_angle",Number,"分支临界角"},
                {"branchingsupport_max_bridge_length",Number,"分支最大连接杆长度"},
                {"branchingsupport_max_pillar_link_distance",Number,"分支立柱最大交叉连接间距"},
                {"branchingsupport_object_elevation",Number,"分支模型抬高距离"}
            }};
            struct Field{Spec spec;const ConfigOptionDef* def;wxCheckBox* override_box;wxTextCtrl* text=nullptr;wxChoice* choice=nullptr;};
            std::vector<Field> fields;fields.reserve(specs.size());
            auto* scroll=new wxScrolledWindow(&dialog,wxID_ANY);scroll->SetScrollRate(0,FromDIP(12));
            auto* grid=new wxFlexGridSizer(0,3,FromDIP(7),FromDIP(12));grid->AddGrowableCol(2,1);
            for(const auto& spec:specs){
                const auto* def=print_config_def.get(spec.key);
                const auto* local=target.config.get().option(spec.key);
                const auto* value=local?local:full.option(spec.key);
                if(!value&&def)value=def->default_value.get();
                if(!def||!value)return;
                auto* check=new wxCheckBox(scroll,wxID_ANY,_L("Override"));
                check->SetName("entropy-sla-branch-override-"+wxString::FromUTF8(spec.key));check->SetValue(local!=nullptr);
                grid->Add(check,0,wxALIGN_CENTER_VERTICAL);
                wxString label=wxString::FromUTF8(spec.label);
                if(!def->sidetext.empty())label+=" ("+from_u8(def->sidetext)+")";
                grid->Add(new wxStaticText(scroll,wxID_ANY,label),0,wxALIGN_CENTER_VERTICAL);
                Field f{spec,def,check};
                if(spec.kind==Boolean||spec.kind==Connection){
                    f.choice=new wxChoice(scroll,wxID_ANY);
                    const auto token=value->serialize();
                    if(spec.kind==Boolean){f.choice->Append(_L("No"));f.choice->Append(_L("Yes"));f.choice->SetSelection(value->getBool()?1:0);}
                    else {f.choice->Append(_L("Zig-Zag"));f.choice->Append(_L("Cross"));f.choice->Append(_L("Dynamic"));f.choice->SetSelection(token=="zigzag"?0:token=="cross"?1:2);}
                    f.choice->SetName("entropy-sla-branch-value-"+wxString::FromUTF8(spec.key));f.choice->Enable(check->GetValue());grid->Add(f.choice,1,wxEXPAND);
                    check->Bind(wxEVT_CHECKBOX,[choice=f.choice,check](wxCommandEvent&){choice->Enable(check->GetValue());});
                }else{
                    wxString shown=spec.kind==Percent?from_u8(ConfigOptionFloat(value->getFloat()).serialize()):from_u8(value->serialize());
                    f.text=new wxTextCtrl(scroll,wxID_ANY,shown);
                    f.text->SetName("entropy-sla-branch-value-"+wxString::FromUTF8(spec.key));f.text->Enable(check->GetValue());grid->Add(f.text,1,wxEXPAND);
                    check->Bind(wxEVT_CHECKBOX,[text=f.text,check](wxCommandEvent&){text->Enable(check->GetValue());});
                }
                fields.push_back(f);
            }
            auto* visual=new resin_ui::ToolDiagram(&dialog,"branch",[&]{
                auto get=[&](const char* key){
                    for(const auto& f:fields)if(std::string(f.spec.key)==key&&f.text&&f.override_box->GetValue())return resin_ui::read_numeric(f.text);
                    const auto* value=full.option(key);return value?value->getFloat():std::numeric_limits<double>::quiet_NaN();
                };
                return std::vector<double>{get("branchingsupport_pillar_diameter"),get("branchingsupport_head_front_diameter"),get("branchingsupport_base_diameter"),get("branchingsupport_base_height")};
            });
            layout->Add(visual,0,wxALIGN_CENTER_HORIZONTAL|wxALL,FromDIP(4));
            for(auto& f:fields){
                if(f.text)f.text->Bind(wxEVT_TEXT,[&](wxCommandEvent& e){visual->refresh();e.Skip();});
                f.override_box->Bind(wxEVT_CHECKBOX,[&](wxCommandEvent& e){visual->refresh();e.Skip();});
            }
            scroll->SetSizer(grid);scroll->FitInside();scroll->SetMinSize(FromDIP(wxSize(570,330)));
            layout->Add(scroll,1,wxALL|wxEXPAND,FromDIP(10));
            auto* inherit=new wxButton(&dialog,wxID_ANY,_L("Clear all object branching overrides"));inherit->SetName("entropy-sla-branch-inherit-all");
            inherit->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){mode->SetSelection(0);for(auto& f:fields){f.override_box->SetValue(false);if(f.text)f.text->Enable(false);if(f.choice)f.choice->Enable(false);}visual->refresh();});
            layout->Add(inherit,0,wxALL,FromDIP(8));layout->Add(dialog.CreateButtonSizer(wxOK|wxCANCEL),0,wxEXPAND|wxALL,FromDIP(8));
            dialog.SetSizer(layout);dialog.CentreOnParent();
            if(resin_ui::show_dialog(dialog)!=wxID_OK||!points_ready()||!m_plater->get_selection().is_from_single_object()||
               m_plater->get_selection().get_object_idx()!=index||size_t(index)>=objects.size()||objects[size_t(index)]->id()!=id)return;
            const int selected=mode->GetSelection();if(selected<0||selected>2)return;
            std::vector<std::unique_ptr<ConfigOption>> values;values.reserve(fields.size());
            auto invalid=[&](const wxString& field){wxMessageBox(_L("Invalid support parameters")+": "+field,_L("SLA branching support profile"),wxOK|wxICON_WARNING,this);};
            for(const auto& f:fields){
                std::unique_ptr<ConfigOption> value;
                if(f.override_box->GetValue()){
                    if(f.spec.kind==Boolean)value=std::make_unique<ConfigOptionBool>(f.choice->GetSelection()==1);
                    else if(f.spec.kind==Connection){
                        const int n=f.choice->GetSelection();if(n<0||n>2){invalid(wxString::FromUTF8(f.spec.label));return;}
                        value=std::make_unique<ConfigOptionEnum<SLAPillarConnectionMode>>(SLAPillarConnectionMode(n));
                    }else {
                        double v=0.;if(!f.text->GetValue().ToDouble(&v)||!std::isfinite(v)||v<f.def->min||v>f.def->max||
                           (f.spec.kind==Integer&&std::floor(v)!=v)){invalid(wxString::FromUTF8(f.spec.label));return;}
                        if(f.spec.kind==Integer)value=std::make_unique<ConfigOptionInt>(int(v));
                        else if(f.spec.kind==Percent)value=std::make_unique<ConfigOptionPercent>(v);
                        else value=std::make_unique<ConfigOptionFloat>(v);
                    }
                }
                values.emplace_back(std::move(value));
            }
            const bool branch_selected=selected==2||(selected==0&&global_mode&&global_mode->value==slastBranching);
            if(branch_selected){
                auto number=[&](const char* key){
                    for(size_t i=0;i<fields.size();++i)if(std::string(fields[i].spec.key)==key){
                        const ConfigOption* opt=values[i]?values[i].get():full.option(key);
                        if(!opt)opt=fields[i].def->default_value.get();
                        return opt?opt->getFloat():0.;
                    }
                    return 0.;
                };
                const double tip=number("branchingsupport_head_front_diameter"),pillar=number("branchingsupport_pillar_diameter"),
                    pen=number("branchingsupport_head_penetration"),width=number("branchingsupport_head_width"),
                    angle=number("branchingsupport_critical_angle");
                if(tip<=0.||pillar<tip||pen>width||tip+width+pillar-pen<=0.||
                   number("branchingsupport_base_diameter")<=0.||number("branchingsupport_base_height")<=0.||
                   number("branchingsupport_max_bridge_length")<=0.||angle<=0.||angle>=90.){
                    invalid(_L("Branching support diameter, width, base and angle"));return;
                }
            }
            auto& object=*objects[size_t(index)];bool changed=selected!=current_mode;
            for(size_t i=0;i<fields.size();++i){
                const auto* old=object.config.get().option(fields[i].spec.key);
                if(bool(old)!=bool(values[i])||(old&&values[i]&&old->serialize()!=values[i]->serialize()))changed=true;
            }
            if(!changed)return;
            m_plater->take_snapshot("SLA object branching support profile");
            if(selected)object.config.set_key_value("support_tree_type",new ConfigOptionEnum<SLASupportTreeType>(SLASupportTreeType(selected-1)));
            else object.config.erase("support_tree_type");
            for(size_t i=0;i<fields.size();++i){
                if(values[i])object.config.set_key_value(fields[i].spec.key,values[i].release());
                else object.config.erase(fields[i].spec.key);
            }
            m_plater->reslice_SLA_supports(object);
        });
        auto* support_regions=new wxButton(groups[SupportTools],wxID_ANY,_L("Automatic support regions"));
        support_regions->SetName("entropy-sla-support-regions");add_tool(support_regions,SupportTools,"regions");
        support_regions->Bind(wxEVT_UPDATE_UI,[this,support_regions,workspace,points_ready](wxUpdateUIEvent& e){
            const bool visible=m_plater&&m_plater->printer_technology()==ptSLA;
            if(support_regions->IsShown()!=visible){support_regions->Show(visible);workspace->Layout();workspace->FitInside();}
            e.Enable(points_ready()&&m_plater->get_selection().is_from_single_object());
        });
        support_regions->Bind(wxEVT_BUTTON,[this,points_ready](wxCommandEvent&){
            if(!points_ready()||!m_plater->get_selection().is_from_single_object())return;
            const int index=m_plater->get_selection().get_object_idx();auto& objects=m_plater->model().objects;
            if(index<0||size_t(index)>=objects.size())return;
            auto& target=*objects[size_t(index)];const auto id=target.id();
            const auto* local=target.config.get().option<ConfigOptionBool>("support_enforcers_only");const int current=local?(local->value?2:1):0;
            size_t enforcers=0,blockers=0;for(const auto* vol:target.volumes){enforcers+=vol->is_support_enforcer()?1:0;blockers+=vol->is_support_blocker()?1:0;}
            wxDialog dialog(this,wxID_ANY,_L("Automatic support regions"),wxDefaultPosition,FromDIP(wxSize(510,325)),wxDEFAULT_DIALOG_STYLE|wxRESIZE_BORDER);
            dialog.SetName("entropy-sla-support-regions-dialog");auto* box=new wxBoxSizer(wxVERTICAL);
            auto* mode=new wxChoice(&dialog,wxID_ANY);mode->SetName("entropy-sla-support-region-mode");mode->Append(_L("Inherit print profile"));mode->Append(_L("Automatic with region exclusions"));mode->Append(_L("Support only in enforced regions"));mode->SetSelection(current);box->Add(mode,0,wxEXPAND|wxALL,FromDIP(10));
            auto* visual=new resin_ui::ToolDiagram(&dialog,"region",[&]{return std::vector<double>{double(mode->GetSelection()),double(enforcers),double(blockers)};});
            box->Add(visual,0,wxALIGN_CENTER_HORIZONTAL|wxALL,FromDIP(5));
            mode->Bind(wxEVT_CHOICE,[&](wxCommandEvent&){visual->refresh();});
            box->Add(new wxStaticText(&dialog,wxID_ANY,_L("Enforcer / blocker volumes")+wxString::Format(": %llu / %llu",static_cast<unsigned long long>(enforcers),static_cast<unsigned long long>(blockers))),0,wxALL,FromDIP(8));
            auto* hint=new wxStaticText(&dialog,wxID_ANY,_L("Nonprinting region volumes filter automatic contact candidates; enforced regions take priority. No enforcer means no automatic points in enforced-only mode. Manual contacts are unchanged."));
            hint->Wrap(FromDIP(480));box->Add(hint,0,wxEXPAND|wxALL,FromDIP(8));
            auto* row=new wxBoxSizer(wxHORIZONTAL);auto* add_enf=new wxButton(&dialog,wxID_ANY,_L("Add enforcer box"));auto* add_blk=new wxButton(&dialog,wxID_ANY,_L("Add blocker box"));
            add_enf->SetName("entropy-sla-add-enforcer-box");add_blk->SetName("entropy-sla-add-blocker-box");row->Add(add_enf,1,wxALL|wxEXPAND,FromDIP(4));row->Add(add_blk,1,wxALL|wxEXPAND,FromDIP(4));box->Add(row,0,wxEXPAND|wxALL,FromDIP(4));
            auto* box_hint=new wxStaticText(&dialog,wxID_ANY,_L("A box covers half of the model in local X and the full local Y/Z. Move or scale its separate region volume in the object list to adjust."));
            box_hint->Wrap(FromDIP(480));box->Add(box_hint,0,wxEXPAND|wxALL,FromDIP(8));
            const int enforce_id=add_enf->GetId(),block_id=add_blk->GetId();
            add_enf->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){dialog.EndModal(enforce_id);});add_blk->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){dialog.EndModal(block_id);});
            box->Add(dialog.CreateButtonSizer(wxOK|wxCANCEL),0,wxEXPAND|wxALL,FromDIP(8));dialog.SetSizerAndFit(box);dialog.CentreOnParent();
            const int action=resin_ui::show_dialog(dialog);
            if((action!=wxID_OK&&action!=enforce_id&&action!=block_id)||!points_ready()||!m_plater->get_selection().is_from_single_object()||
               m_plater->get_selection().get_object_idx()!=index||size_t(index)>=objects.size()||objects[size_t(index)]->id()!=id)return;
            auto& object=*objects[size_t(index)];
            if(action==wxID_OK){
                const int selected=mode->GetSelection();if(selected<0||selected>2||selected==current)return;
                m_plater->take_snapshot("SLA automatic support region mode");
                if(selected)object.config.set_key_value("support_enforcers_only",new ConfigOptionBool(selected==2));
                else object.config.erase("support_enforcers_only");
                m_plater->reslice_SLA_supports(object);return;
            }
            const auto bb=object.raw_mesh_bounding_box();const Vec3d sz=bb.size();
            if(!bb.min.allFinite()||!bb.max.allFinite()||!sz.allFinite()||sz.minCoeff()<=1.e-6)return;
            auto mesh=make_cube(sz.x()*.5+.25,sz.y()+.5,sz.z()+.5);
            mesh.translate(float(bb.min.x()-.25),float(bb.min.y()-.25),float(bb.min.z()-.25));
            m_plater->take_snapshot("Add native SLA support region");
            auto* modifier=object.add_volume(std::move(mesh),action==enforce_id?ModelVolumeType::SUPPORT_ENFORCER:ModelVolumeType::SUPPORT_BLOCKER,false);
            modifier->name=into_u8(action==enforce_id?_L("SLA enforcer region"):_L("SLA blocker region"));modifier->source.is_from_builtin_objects=true;
            object.invalidate_bounding_box();
            if(auto* object_list=wxGetApp().obj_list())object_list->add_volumes_to_object_in_list(size_t(index));
            m_plater->changed_object(index);m_plater->reslice_SLA_supports(object);
        });
        edit_points->Bind(wxEVT_UPDATE_UI, [this, edit_points, workspace, points_ready](wxUpdateUIEvent& event) {
            const bool visible = m_plater && m_plater->printer_technology() == ptSLA;
            if (edit_points->IsShown() != visible) {
                edit_points->Show(visible);
                workspace->Layout();workspace->FitInside();
            }
            event.Enable(points_ready());
        });
        edit_points->Bind(wxEVT_BUTTON, [this, points_ready](wxCommandEvent&) {
            if (!points_ready()) return;
            const int index = m_plater->get_selection().get_object_idx();
            auto& objects = m_plater->model().objects;
            if (!m_plater->get_selection().is_from_single_object() || index < 0 || static_cast<size_t>(index) >= objects.size()) {
                wxMessageBox(_L("Select one model in the 3D view first."), _L("Edit support points"), wxOK | wxICON_INFORMATION, this);
                return;
            }
            auto* object = objects[static_cast<size_t>(index)];
            const auto object_id = object->id();
            // Read the authoritative support set in model coordinates. The
            // automatic set belongs to the backend until the first manual edit.
            auto read_points = [this](const ModelObject& current) {
                sla::SupportPoints points;
                for (const auto* printed : m_plater->sla_print().objects()) {
                    if (!printed || !(printed->model_object()->id() == current.id()) ||
                        !printed->is_step_done(slaposSupportPoints) ||
                        !printed->config().supports_enable.getBool())
                        continue;
                    if (current.sla_points_status == sla::PointsStatus::UserModified)
                        return current.sla_support_points;
                    points = printed->get_support_points();
                    const auto inverse = Transform3f(printed->trafo().inverse().cast<float>());
                    for (auto& point : points)
                        point.pos = inverse * point.pos;
                    break;
                }
                return points;
            };
            const auto original_status = object->sla_points_status;
            const auto points = read_points(*object);
            if (points.empty()) {
                wxMessageBox(_L("Generate supports before editing support points."), _L("Edit support points"), wxOK | wxICON_INFORMATION, this);
                return;
            }
            wxArrayString labels;
            for (size_t i = 0; i < points.size(); ++i) {
                const auto& p = points[i];
                labels.Add(wxString::Format("%u: X %.3f  Y %.3f  Z %.3f  D %.3f mm",
                    static_cast<unsigned>(i + 1), double(p.pos.x()), double(p.pos.y()), double(p.pos.z()),
                    double(p.head_front_radius * 2.f))+"  • "+(p.is_new_island?_L("Native island flag"):_L("Other / unclassified")));
            }
            // Present all point edits in one native dialog rather than an
            // overlapping stack of modal dialogs. Selection and values remain
            // provisional until the one OK action.
            wxDialog dialog(this,wxID_ANY,_L("Edit support points"));
            dialog.SetName("entropy-sla-contact-editor");
            auto* layout=new wxBoxSizer(wxVERTICAL);
            layout->Add(new wxStaticText(&dialog,wxID_ANY,_L("Select support points to edit (model coordinates).")),0,wxEXPAND|wxALL,FromDIP(8));
            auto* list=new wxCheckListBox(&dialog,wxID_ANY,wxDefaultPosition,wxSize(FromDIP(520),FromDIP(230)),labels);
            list->SetName("entropy-sla-contact-list");
            const auto class_counts=sla::contact_class_counts(points);
            auto* quick=new wxBoxSizer(wxHORIZONTAL);
            auto* island_select=new wxButton(&dialog,wxID_ANY,_L("Native island flag")+wxString::Format(" (%llu)",static_cast<unsigned long long>(class_counts[0])));
            island_select->SetName("entropy-sla-select-island-contacts");
            auto* other_select=new wxButton(&dialog,wxID_ANY,_L("Other / unclassified")+wxString::Format(" (%llu)",static_cast<unsigned long long>(class_counts[1])));
            other_select->SetName("entropy-sla-select-other-contacts");
            auto* all_select=new wxButton(&dialog,wxID_ANY,_L("Select all"));
            auto* clear_select=new wxButton(&dialog,wxID_ANY,_L("Clear selection"));
            quick->Add(island_select,1,wxALL,FromDIP(2));quick->Add(other_select,1,wxALL,FromDIP(2));
            quick->Add(all_select,0,wxALL,FromDIP(2));quick->Add(clear_select,0,wxALL,FromDIP(2));
            layout->Add(quick,0,wxEXPAND|wxLEFT|wxRIGHT,FromDIP(8));
            layout->Add(list,1,wxEXPAND|wxLEFT|wxRIGHT|wxBOTTOM,FromDIP(8));
            wxArrayString operations;
            operations.Add(_L("Delete selected support points"));
            operations.Add(_L("Change selected support tip diameters"));
            operations.Add(_L("Precisely translate selected support tips"));
            operations.Add(_L("Rotate or scale selected support contacts"));
            auto* operation=new wxChoice(&dialog,wxID_ANY,wxDefaultPosition,wxDefaultSize,operations);
            operation->SetName("entropy-sla-contact-operation");
            operation->SetSelection(1);
            layout->Add(operation,0,wxEXPAND|wxALL,FromDIP(8));
            auto* grid=new wxFlexGridSizer(7,2,FromDIP(6),FromDIP(6));
            grid->Add(new wxStaticText(&dialog,wxID_ANY,_L("Support tip diameter in mm (0.05 - 5.0)")),0,wxALIGN_CENTER_VERTICAL);
            auto* diameter_field=new wxTextCtrl(&dialog,wxID_ANY,wxString::Format("%.3f",double(points.front().head_front_radius*2.f)));
            diameter_field->SetName("entropy-sla-contact-diameter");grid->Add(diameter_field,1,wxEXPAND);
            std::array<wxTextCtrl*,3> fields{};
            const std::array<wxString,3> axes={_L("X offset (mm)"),_L("Y offset (mm)"),_L("Z offset (mm)")};
            const std::array<const char*,3> names={"entropy-sla-contact-dx","entropy-sla-contact-dy","entropy-sla-contact-dz"};
            for(size_t i=0;i<3;++i) {
                grid->Add(new wxStaticText(&dialog,wxID_ANY,axes[i]),0,wxALIGN_CENTER_VERTICAL);
                fields[i]=new wxTextCtrl(&dialog,wxID_ANY,"0");
                fields[i]->SetName(names[i]);grid->Add(fields[i],1,wxEXPAND);
            }
            grid->Add(new wxStaticText(&dialog,wxID_ANY,_L("Print-space rotation axis")),0,wxALIGN_CENTER_VERTICAL);
            wxArrayString axis_labels;axis_labels.Add("X");axis_labels.Add("Y");axis_labels.Add("Z");
            auto* rot_axis=new wxChoice(&dialog,wxID_ANY,wxDefaultPosition,wxDefaultSize,axis_labels);
            rot_axis->SetName("entropy-sla-contact-axis");rot_axis->SetSelection(2);grid->Add(rot_axis,1,wxEXPAND);
            grid->Add(new wxStaticText(&dialog,wxID_ANY,_L("Rotation angle (degrees)")),0,wxALIGN_CENTER_VERTICAL);
            auto* angle_field=new wxTextCtrl(&dialog,wxID_ANY,"0");
            angle_field->SetName("entropy-sla-contact-angle");grid->Add(angle_field,1,wxEXPAND);
            grid->Add(new wxStaticText(&dialog,wxID_ANY,_L("Contact layout scale (%)")),0,wxALIGN_CENTER_VERTICAL);
            auto* scale_field=new wxTextCtrl(&dialog,wxID_ANY,"100");
            scale_field->SetName("entropy-sla-contact-scale");grid->Add(scale_field,1,wxEXPAND);
            grid->AddGrowableCol(1);layout->Add(grid,0,wxEXPAND|wxALL,FromDIP(8));
            auto* info=new wxStaticText(&dialog,wxID_ANY,_L("Physical print-space offsets in mm. All selected contacts must remain within 0.25 mm of a similarly oriented real model surface, with no overlapping tips. The entire edit is rejected otherwise."));
            info->Wrap(FromDIP(500));layout->Add(info,0,wxEXPAND|wxALL,FromDIP(8));
            auto* visual=new resin_ui::ToolDiagram(&dialog,"contact-edit",[&]{
                return std::vector<double>{double(operation->GetSelection()),resin_ui::read_numeric(diameter_field),resin_ui::read_numeric(fields[0]),resin_ui::read_numeric(fields[1]),resin_ui::read_numeric(fields[2]),resin_ui::read_numeric(angle_field),resin_ui::read_numeric(scale_field)};
            });
            layout->Add(visual,0,wxALIGN_CENTER_HORIZONTAL|wxALL,FromDIP(5));
            for(auto* field:fields)field->Bind(wxEVT_TEXT,[&](wxCommandEvent&){visual->refresh();});
            for(auto* field:{diameter_field,angle_field,scale_field})field->Bind(wxEVT_TEXT,[&](wxCommandEvent&){visual->refresh();});
            auto update=[&] {
                const int mode=operation->GetSelection();
                diameter_field->Enable(mode==1);
                for(auto* field:fields)field->Enable(mode==2);
                rot_axis->Enable(mode==3);angle_field->Enable(mode==3);scale_field->Enable(mode==3);
                info->SetLabel(mode==3?_L("Rotate or uniformly scale at least two selected contacts around their physical centroid. Tip diameters remain unchanged. All contacts must stay within 0.25 mm of a similarly oriented real surface and not overlap."):_L("Physical print-space offsets in mm. All selected contacts must remain within 0.25 mm of a similarly oriented real model surface, with no overlapping tips. The entire edit is rejected otherwise."));
                info->Wrap(FromDIP(500));info->Enable(mode==2||mode==3);visual->refresh();dialog.Layout();
            };
            operation->Bind(wxEVT_CHOICE,[&](wxCommandEvent&){update();});
            auto select_class=[&](int mode){
                size_t selected=0,last=0;
                for(size_t i=0;i<points.size();++i){
                    const bool include=mode==2||(mode>=0&&size_t(mode)==size_t(sla::contact_class(points[i])));
                    list->Check(unsigned(i),include);if(include){++selected;last=i;}
                }
                if(selected==1)diameter_field->SetValue(wxString::Format("%.3f",double(points[last].head_front_radius*2.f)));
            };
            island_select->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){select_class(0);});
            other_select->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){select_class(1);});
            all_select->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){select_class(2);});
            clear_select->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){select_class(-1);});
            list->Bind(wxEVT_CHECKLISTBOX,[&](wxCommandEvent& event) {
                const int i=event.GetInt();
                if(i>=0 && size_t(i)<points.size() && list->IsChecked(unsigned(i))) {
                    size_t checked=0;for(unsigned j=0;j<list->GetCount();++j)checked+=list->IsChecked(j);
                    if(checked==1)diameter_field->SetValue(wxString::Format("%.3f",double(points[size_t(i)].head_front_radius*2.f)));
                }
            });
            update();
            layout->Add(dialog.CreateSeparatedButtonSizer(wxOK|wxCANCEL),0,wxEXPAND|wxALL,FromDIP(8));
            dialog.SetSizerAndFit(layout);
            if(resin_ui::show_dialog(dialog)!=wxID_OK)return;
            wxArrayInt selected;for(unsigned i=0;i<list->GetCount();++i)if(list->IsChecked(i))selected.Add(int(i));
            if(selected.empty())return;
            const bool resize=operation->GetSelection()==1;
            const bool translate=operation->GetSelection()==2;
            const bool transform=operation->GetSelection()==3;
            Vec3d delta=Vec3d::Zero(),axis=Vec3d::UnitZ();double angle=0.,scale=1.;
            if(transform){
                double percent=100.;const int choice=rot_axis->GetSelection();
                if(selected.size()<2||choice<0||choice>2||!angle_field->GetValue().ToDouble(&angle)||!std::isfinite(angle)||std::abs(angle)>180.||
                   !scale_field->GetValue().ToDouble(&percent)||!std::isfinite(percent)||percent<25.||percent>400.){
                    wxMessageBox(_L("Select at least two contacts, an axis, an angle from -180 to 180 degrees and scale from 25 to 400 percent."),_L("Rotate or scale selected support contacts"),wxOK|wxICON_WARNING,this);return;
                }
                axis=Vec3d::Unit(choice);scale=percent/100.;
            }
            if(translate) {
                for(size_t i=0;i<3;++i) {
                    double value=0.;
                    if(!fields[i]->GetValue().ToDouble(&value)||!std::isfinite(value)||std::abs(value)>100.) {
                        wxMessageBox(_L("Enter finite offsets between -100 and 100 mm."),_L("Precise support tip translation"),wxOK|wxICON_WARNING,this);
                        return;
                    }
                    delta[int(i)]=value;
                }
            }
            double diameter=0.;
            if(resize && (!diameter_field->GetValue().ToDouble(&diameter)||!std::isfinite(diameter)||diameter<.05||diameter>5.)) {
                wxMessageBox(_L("Enter a valid diameter between 0.05 and 5.0 mm."),_L("Support tip diameter"),wxOK|wxICON_WARNING,this);
                return;
            }
            if (!resize && !translate && !transform && static_cast<size_t>(selected.size()) >= points.size()) {
                wxMessageBox(_L("Keep at least one support point, or disable supports in the process settings."),
                    _L("Edit support points"), wxOK | wxICON_INFORMATION, this);
                return;
            }
            if (!points_ready() || !m_plater->get_selection().is_from_single_object() ||
                m_plater->get_selection().get_object_idx() != index ||
                static_cast<size_t>(index) >= objects.size() || !(objects[static_cast<size_t>(index)]->id() == object_id))
                return;
            object = objects[static_cast<size_t>(index)];
            if (object->sla_points_status != original_status || read_points(*object) != points) {
                wxMessageBox(_L("Support points changed. Select them again."),
                    _L("Edit support points"), wxOK | wxICON_WARNING, this);
                return;
            }
            if(translate||transform) {
                const auto* printed=m_plater->sla_print().get_print_object_by_model_object_id(object_id);
                if(!printed || !printed->is_step_done(slaposSupportPoints) || printed->get_mesh_to_print().empty())return;
                std::vector<size_t> indices;indices.reserve(selected.size());
                for(int i:selected) {
                    if(i<0 || size_t(i)>=points.size())return;
                    indices.push_back(size_t(i));
                }
                std::optional<sla::SupportPoints> moved;
                {
                    wxBusyCursor busy;
                    const sla::IndexedMesh surface(printed->get_mesh_to_print().its);
                    moved=sla::transform_support_contacts(surface,points,indices,printed->trafo(),delta,angle,axis,scale);
                }
                if(!moved) {
                    wxMessageBox(transform?_L("Support layout transformation rejected: no valid non-overlapping surface contacts."):_L("Support translation rejected: no valid non-overlapping surface contacts at these offsets."),transform?_L("Rotate or scale selected support contacts"):_L("Precise support tip translation"),wxOK|wxICON_WARNING,this);
                    return;
                }
                m_plater->take_snapshot(transform?"Transform SLA support contacts":"Translate SLA support points");
                object->replace_sla_support_points(std::move(*moved));
                m_plater->reslice_SLA_supports(*object);
                return;
            }
            std::vector<bool> remove(points.size(), false);
            for (int i : selected)
                if (i >= 0 && static_cast<size_t>(i) < points.size()) remove[static_cast<size_t>(i)] = true;
            sla::SupportPoints kept;
            kept.reserve(points.size());
            for (size_t i = 0; i < points.size(); ++i)
                if (resize || !remove[i]) {
                    auto point = points[i];
                    if (resize && remove[i])
                        point.head_front_radius = static_cast<float>(diameter * 0.5);
                    kept.push_back(point);
                }
            if (kept == points)
                return;
            m_plater->take_snapshot("Edit SLA support points");
            object->sla_support_points = std::move(kept);
            object->sla_points_status = sla::PointsStatus::UserModified;
            m_plater->reslice_SLA_supports(*object);
        });
        auto* mini_button=new wxButton(groups[SupportTools],wxID_ANY,_L("Miniature model-to-model supports"));
        mini_button->SetName("entropy-sla-mini-supports");
        add_tool(mini_button,SupportTools,"mini");
        mini_button->Bind(wxEVT_UPDATE_UI,[this,mini_button,workspace,points_ready](wxUpdateUIEvent& e){
            const bool visible=m_plater&&m_plater->printer_technology()==ptSLA;
            if(mini_button->IsShown()!=visible){mini_button->Show(visible);workspace->Layout();workspace->FitInside();}
            e.Enable(points_ready()&&m_plater->get_selection().is_single_full_instance());
            if(visible){
                const auto* canvas=m_plater->get_view3D_canvas3D();
                const wxString label=canvas&&canvas->sla_mini_support_tool()?_L("Miniature supports: click mode"):_L("Miniature model-to-model supports");
                if(mini_button->GetLabel()!=label){mini_button->SetLabel(label);workspace->Layout();workspace->FitInside();}
            }
        });
        mini_button->Bind(wxEVT_BUTTON,[this,points_ready](wxCommandEvent&){
            if(!points_ready()||!m_plater->get_selection().is_single_full_instance())return;
            auto* canvas=m_plater->get_view3D_canvas3D();if(!canvas)return;
            if(canvas->sla_mini_support_tool()){canvas->configure_sla_mini_support_tool(false,{3.,.5,.35,.08,.08});return;}
            const int oi=m_plater->get_selection().get_object_idx(),ii=m_plater->get_selection().get_instance_idx();
            auto& objects=m_plater->model().objects;
            if(oi<0||ii!=0||size_t(oi)>=objects.size()||objects[size_t(oi)]->instances.size()!=1){
                wxMessageBox(_L("Select one independent physical model for miniature supports."),_L("Miniature model-to-model supports"),wxOK|wxICON_INFORMATION,this);return;
            }
            auto* object=objects[size_t(oi)];const auto id=object->id();const size_t inst=object->instances.front()->id().id;
            const auto* saved=object->config.get().option<ConfigOptionString>("support_manual_mini_links");
            const std::string original=saved?saved->value:std::string{};
            std::vector<sla::MiniSupportRequest> existing;
            const bool metadata_valid=sla::parse_mini_support_requests(original,existing);
            const auto* po=m_plater->sla_print().get_print_object_by_model_object_id(id);
            const bool ready=po&&po->config().supports_enable.getBool()&&po->is_step_done(slaposSupportTree)&&!po->get_mesh_to_print().empty()&&po->trafo().matrix().allFinite()&&std::abs(po->trafo().linear().determinant())>1e-12;
            const size_t stamp=ready?po->step_state_with_timestamp(slaposSupportTree).timestamp:0;
            wxDialog dialog(this,wxID_ANY,_L("Miniature model-to-model supports"),wxDefaultPosition,wxDefaultSize,wxDEFAULT_DIALOG_STYLE|wxRESIZE_BORDER);
            dialog.SetName("entropy-sla-mini-dialog");auto* layout=new wxBoxSizer(wxVERTICAL);
            auto* note=new wxStaticText(&dialog,wxID_ANY,_L("Short supports connect verified opposed planar model faces, never the build plate. Sloped patches up to 60 degrees require sufficient vertical tip penetration and head clearance. Zero lower tip diameter inherits the upper diameter; zero head length uses the original automatic length. Requested head lengths are exposed axial lengths and must leave an actual shaft. Unverified contacts and overlaps are rejected."));
            note->Wrap(FromDIP(520));layout->Add(note,0,wxEXPAND|wxALL,FromDIP(7));
            auto* input=new wxFlexGridSizer(8,2,FromDIP(5),FromDIP(5));input->AddGrowableCol(1);
            const std::array<wxString,8> labels={_L("Maximum gap (mm)"),_L("Miniature shaft diameter (mm)"),_L("Upper tip diameter (mm)"),_L("Upper penetration (mm)"),_L("Lower penetration (mm)"),
                _L("Lower tip diameter (0 = inherit)"),_L("Upper exposed head length (0 = auto)"),_L("Lower exposed head length (0 = auto)")};
            const std::array<wxString,8> defaults={"3","0.5","0.35","0.08","0.08","0","0","0"};
            std::array<wxTextCtrl*,8> fields{};
            const std::array<const char*,8> field_names={"entropy-sla-mini-gap","entropy-sla-mini-shaft","entropy-sla-mini-tip","entropy-sla-mini-upper-depth","entropy-sla-mini-lower-depth",
                "entropy-sla-mini-lower-tip","entropy-sla-mini-upper-head","entropy-sla-mini-lower-head"};
            for(size_t i=0;i<fields.size();++i){input->Add(new wxStaticText(&dialog,wxID_ANY,labels[i]),0,wxALIGN_CENTER_VERTICAL);fields[i]=new wxTextCtrl(&dialog,wxID_ANY,defaults[i]);fields[i]->SetName(field_names[i]);input->Add(fields[i],1,wxEXPAND);}
            auto* visual=new resin_ui::ToolDiagram(&dialog,"mini",[&]{
                std::vector<double> values;for(auto* field:fields)values.push_back(resin_ui::read_numeric(field));return values;
            });
            auto* parameters=new wxWrapSizer(wxHORIZONTAL);parameters->Add(input,0,wxALL,FromDIP(7));parameters->Add(visual,0,wxALL,FromDIP(7));
            layout->Add(parameters,0,wxEXPAND|wxALL,FromDIP(4));
            for(auto* field:fields)field->Bind(wxEVT_TEXT,[&](wxCommandEvent& e){visual->refresh();e.Skip();});
            auto* status=new wxStaticText(&dialog,wxID_ANY,metadata_valid?_L("Saved miniature supports")+wxString::Format(": %llu",static_cast<unsigned long long>(existing.size())):_L("Invalid saved miniature supports. Clear or repair their settings."));
            status->SetName("entropy-sla-mini-status");layout->Add(status,0,wxEXPAND|wxALL,FromDIP(7));
            if(!ready)layout->Add(new wxStaticText(&dialog,wxID_ANY,_L("Generate and verify native supports before adding miniature supports. Saved requests can still be cleared.")),0,wxEXPAND|wxALL,FromDIP(7));
            constexpr int replace_mini_result=wxID_HIGHEST+225,remove_mini_result=wxID_HIGHEST+226;
            auto* saved_choice=new wxChoice(&dialog,wxID_ANY);saved_choice->SetName("entropy-sla-mini-saved-choice");
            for(size_t i=0;i<existing.size();++i){
                const auto& r=existing[i];
                saved_choice->Append(wxString::Format("#%llu  X %.3f  Y %.3f  Z %.3f",static_cast<unsigned long long>(i+1),r.upper.x(),r.upper.y(),r.upper.z()));
            }
            auto* saved_row=new wxBoxSizer(wxHORIZONTAL);
            auto* load_saved=new wxButton(&dialog,wxID_ANY,_L("Load selected miniature"));load_saved->SetName("entropy-sla-mini-load-saved");
            auto* replace_saved=new wxButton(&dialog,wxID_ANY,_L("Apply selected dimensions"));replace_saved->SetName("entropy-sla-mini-replace-saved");
            auto* remove_saved=new wxButton(&dialog,wxID_ANY,_L("Remove selected miniature"));remove_saved->SetName("entropy-sla-mini-remove-saved");
            saved_row->Add(saved_choice,1,wxEXPAND|wxALL,FromDIP(3));saved_row->Add(load_saved,0,wxALL,FromDIP(3));
            saved_row->Add(replace_saved,0,wxALL,FromDIP(3));saved_row->Add(remove_saved,0,wxALL,FromDIP(3));
            saved_choice->Enable(metadata_valid&&!existing.empty());load_saved->Disable();replace_saved->Disable();remove_saved->Disable();
            layout->Add(saved_row,0,wxEXPAND|wxALL,FromDIP(4));
            auto* list=new wxCheckListBox(&dialog,wxID_ANY,wxDefaultPosition,FromDIP(wxSize(520,150)));list->SetName("entropy-sla-mini-candidates");
            layout->Add(list,1,wxEXPAND|wxALL,FromDIP(7));
            auto* row=new wxBoxSizer(wxHORIZONTAL);
            auto* preview=new wxButton(&dialog,wxID_ANY,_L("Find automatic candidates"));preview->SetName("entropy-sla-mini-preview");
            auto* apply=new wxButton(&dialog,wxID_ANY,_L("Apply selected candidates"));apply->SetName("entropy-sla-mini-apply");
            auto* manual=new wxButton(&dialog,wxID_ANY,_L("Enable manual click"));manual->SetName("entropy-sla-mini-manual");
            auto* clear=new wxButton(&dialog,wxID_ANY,_L("Clear saved miniature supports"));clear->SetName("entropy-sla-mini-clear");
            preview->Enable(ready&&metadata_valid);manual->Enable(ready&&metadata_valid&&existing.size()<64);apply->Enable(false);clear->Enable(!original.empty());
            row->Add(preview,0,wxALL,FromDIP(3));row->Add(apply,0,wxALL,FromDIP(3));row->Add(manual,0,wxALL,FromDIP(3));
            layout->Add(row,0,wxEXPAND|wxALL,FromDIP(4));auto* bottom=new wxBoxSizer(wxHORIZONTAL);bottom->Add(clear,0,wxALL,FromDIP(3));bottom->AddStretchSpacer();bottom->Add(new wxButton(&dialog,wxID_CANCEL,_L("Cancel")),0,wxALL,FromDIP(3));layout->Add(bottom,0,wxEXPAND|wxALL,FromDIP(4));
            std::array<double,8> selected_dimensions{};std::vector<sla::MiniSupportPlan> candidates;std::vector<sla::MiniSupportRequest> proposed;
            auto read=[&](std::array<double,8>& dims)->std::optional<sla::MiniSupportRequest>{
                for(size_t i=0;i<dims.size();++i)if(!fields[i]->GetValue().ToDouble(&dims[i])||!std::isfinite(dims[i]))return {};
                sla::MiniSupportRequest r;r.max_gap=dims[0];r.shaft_diameter=dims[1];r.tip_diameter=dims[2];r.upper_penetration=dims[3];r.lower_penetration=dims[4];
                r.lower_tip_diameter=dims[5];r.upper_head_length=dims[6];r.lower_head_length=dims[7];
                return sla::valid_mini_support_request(r)?std::optional<sla::MiniSupportRequest>{r}:std::nullopt;
            };
            auto current=[&]()->const SLAPrintObject*{
                if(!points_ready()||!m_plater->get_selection().is_single_full_instance()||m_plater->get_selection().get_object_idx()!=oi||
                    m_plater->get_selection().get_instance_idx()!=ii||size_t(oi)>=objects.size()||!(objects[size_t(oi)]->id()==id)||
                    objects[size_t(oi)]->instances.size()!=1||objects[size_t(oi)]->instances.front()->id().id!=inst)return nullptr;
                const auto* now=m_plater->sla_print().get_print_object_by_model_object_id(id);
                return now&&now->is_step_done(slaposSupportTree)&&now->step_state_with_timestamp(slaposSupportTree).timestamp==stamp?now:nullptr;
            };
            int loaded_saved=wxNOT_FOUND;
            auto can_choose=[&](){return metadata_valid&&saved_choice->GetSelection()!=wxNOT_FOUND&&size_t(saved_choice->GetSelection())<existing.size();};
            saved_choice->Bind(wxEVT_CHOICE,[&](wxCommandEvent&){
                loaded_saved=wxNOT_FOUND;replace_saved->Disable();load_saved->Enable(can_choose());remove_saved->Enable(can_choose());
            });
            load_saved->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){
                if(!can_choose())return;loaded_saved=saved_choice->GetSelection();const auto& r=existing[size_t(loaded_saved)];
                const std::array<double,8> values={r.max_gap,r.shaft_diameter,r.tip_diameter,r.upper_penetration,r.lower_penetration,r.lower_tip_diameter,r.upper_head_length,r.lower_head_length};
                for(size_t i=0;i<values.size();++i)fields[i]->ChangeValue(wxString::Format("%.17g",values[i]));visual->refresh();
                list->Clear();candidates.clear();apply->Disable();
                const auto* now=current();replace_saved->Enable(now&&now->miniature_base_support_mesh());
                status->SetLabel(_L("Selected miniature dimensions loaded; changing fields does not change the project."));
            });
            auto verified_replacement=[&](const SLAPrintObject* now,const std::vector<sla::MiniSupportRequest>& requests){
                if(!now||requests.empty()||requests.size()>64)return false;
                const auto* base=now->miniature_base_support_mesh();
                if(!base||base->indices.size()>1000000)return false;
                wxBusyCursor busy;const sla::IndexedMesh model(now->get_mesh_to_print().its);
                std::unique_ptr<sla::IndexedMesh> ordinary;
                if(!base->indices.empty())ordinary=std::make_unique<sla::IndexedMesh>(*base);
                const auto& cfg=now->config();const bool around=cfg.pad_enable.getBool()&&cfg.pad_around_object.getBool();
                const double ground=model.ground_level()+(around?cfg.pad_wall_thickness.getFloat():-cfg.support_object_elevation.getFloat());
                std::vector<sla::MiniSupportPlan> plans;plans.reserve(requests.size());
                for(auto r:requests){
                    r.upper=now->trafo()*r.upper;
                    const auto plan=sla::plan_mini_support(model,r,ground);
                    if(!plan||(ordinary&&!sla::mini_support_clear_of_support_mesh(*plan,*ordinary,.03)))return false;
                    for(const auto& prior:plans)if(!sla::mini_support_pair_clear(prior,*plan,.03))return false;
                    plans.push_back(*plan);
                }
                return true;
            };
            replace_saved->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){
                if(!can_choose()||loaded_saved!=saved_choice->GetSelection())return;
                std::array<double,8> dims{};auto r=read(dims);const auto* now=current();
                if(!r||!now){status->SetLabel(_L("Invalid miniature support settings or source changed."));return;}
                proposed=existing;r->upper=existing[size_t(loaded_saved)].upper;proposed[size_t(loaded_saved)]=*r;
                const auto encoded=sla::serialize_mini_support_requests(proposed);
                if(encoded.empty()||encoded==original||!verified_replacement(now,proposed)){
                    status->SetLabel(_L("Selected edit was not applied: no change or the complete miniature set has no verified clearance."));return;
                }
                dialog.EndModal(replace_mini_result);
            });
            remove_saved->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){
                if(!can_choose())return;
                // Explicit selected removal is immediately reversible as one
                // native project snapshot; the separate Clear All action still asks.
                proposed=existing;proposed.erase(proposed.begin()+saved_choice->GetSelection());
                if(!proposed.empty()&&sla::serialize_mini_support_requests(proposed).empty())return;
                dialog.EndModal(remove_mini_result);
            });
            preview->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){
                list->Clear();candidates.clear();apply->Disable();
                const auto dimensions=read(selected_dimensions);const auto* now=current();
                if(!dimensions||!now||existing.size()>=64){status->SetLabel(_L("Invalid miniature support settings or source changed."));return;}
                if(now->support_mesh().its.indices.size()>1000000){status->SetLabel(_L("Miniature support clearance review exceeded the mesh limit."));return;}
                wxBusyCursor busy;
                const sla::IndexedMesh model(now->get_mesh_to_print().its);std::unique_ptr<sla::IndexedMesh> support;
                if(!now->support_mesh().empty())support=std::make_unique<sla::IndexedMesh>(now->support_mesh().its);
                const auto& cfg=now->config();const bool around=cfg.pad_enable.getBool()&&cfg.pad_around_object.getBool();
                const double ground=model.ground_level()+(around?cfg.pad_wall_thickness.getFloat():-cfg.support_object_elevation.getFloat());
                auto result=sla::find_mini_support_candidates(model,*dimensions,ground,support.get(),2.,64-existing.size());
                candidates=std::move(result.plans);
                for(const auto& plan:candidates){const Vec3d local=now->trafo().inverse()*plan.upper;
                    list->Append(wxString::Format("X %.3f  Y %.3f  Z %.3f  |  %.2f mm",local.x(),local.y(),local.z(),plan.gap));
                    list->Check(list->GetCount()-1,true);
                }
                status->SetLabel(_L("Verified automatic candidates")+wxString::Format(": %llu",static_cast<unsigned long long>(candidates.size()))+(result.limited?wxString("  ")+_L("Search limited"):wxString{}));
                apply->Enable(!candidates.empty());dialog.Layout();
            });
            manual->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){if(!read(selected_dimensions)||!current()){status->SetLabel(_L("Invalid miniature support settings or source changed."));return;}dialog.EndModal(wxID_APPLY);});
            apply->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){
                std::array<double,8> dims{};auto r=read(dims);const auto* now=current();
                if(!r||dims!=selected_dimensions||!now){status->SetLabel(_L("Parameters or source changed. Find candidates again."));return;}
                proposed=existing;
                for(size_t i=0;i<candidates.size();++i)if(list->IsChecked(unsigned(i))){r->upper=now->trafo().inverse()*candidates[i].upper;proposed.push_back(*r);}
                if(proposed.size()==existing.size()||sla::serialize_mini_support_requests(proposed).empty())return;
                dialog.EndModal(wxID_OK);
            });
            clear->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){
                if(wxMessageBox(_L("Clear all saved miniature support requests? Other supports are unchanged."),_L("Miniature model-to-model supports"),wxYES_NO|wxNO_DEFAULT|wxICON_QUESTION,&dialog)==wxYES)dialog.EndModal(wxID_DELETE);
            });
            dialog.SetSizerAndFit(layout);dialog.CentreOnParent();
            const int result=resin_ui::show_dialog(dialog);if(result!=wxID_OK&&result!=wxID_APPLY&&result!=wxID_DELETE&&result!=replace_mini_result&&result!=remove_mini_result)return;
            if(!points_ready()||!m_plater->get_selection().is_single_full_instance()||m_plater->get_selection().get_object_idx()!=oi||
                m_plater->get_selection().get_instance_idx()!=ii||size_t(oi)>=objects.size()||!(objects[size_t(oi)]->id()==id)||
                objects[size_t(oi)]->instances.size()!=1||objects[size_t(oi)]->instances.front()->id().id!=inst)return;
            object=objects[size_t(oi)];
            const auto* unchanged=object->config.get().option<ConfigOptionString>("support_manual_mini_links");
            if((unchanged?unchanged->value:std::string{})!=original)return;
            if(result==wxID_APPLY){
                if(!current())return;canvas->configure_sla_mini_support_tool(true,selected_dimensions);
                if(auto* notifications=wxGetApp().notification_manager())notifications->push_notification(NotificationType::CustomNotification,NotificationManager::NotificationLevel::RegularNotificationLevel,
                    _u8L("Ctrl+Alt+click a visible downward model face to add one verified miniature support; Esc cancels."));
                return;
            }
            if((result==wxID_OK||result==replace_mini_result)&&!current())return;
            if(result==replace_mini_result&&!verified_replacement(current(),proposed))return;
            const auto encoded=result==wxID_DELETE?std::string{}:sla::serialize_mini_support_requests(proposed);
            if((result==wxID_OK||result==replace_mini_result||(result==remove_mini_result&&!proposed.empty()))&&encoded.empty())return;
            if(encoded==original)return;
            m_plater->take_snapshot(result==wxID_DELETE?"Clear SLA miniature supports":result==replace_mini_result?"Edit SLA miniature support dimensions":result==remove_mini_result?"Remove SLA miniature support":"Add SLA miniature supports");
            object->config.set_key_value("support_manual_mini_links",new ConfigOptionString(encoded));m_plater->reslice_SLA_supports(*object);
        });
        auto* cross_mini=new wxButton(groups[SupportTools],wxID_ANY,_L("Cross-model miniature candidate review"));
        cross_mini->SetName("entropy-sla-cross-mini-review");add_tool(cross_mini,SupportTools,"cross");
        cross_mini->Bind(wxEVT_UPDATE_UI,[this,cross_mini,workspace,points_ready](wxUpdateUIEvent& e){
            const bool visible=m_plater&&m_plater->printer_technology()==ptSLA;
            if(cross_mini->IsShown()!=visible){cross_mini->Show(visible);workspace->Layout();workspace->FitInside();}
            e.Enable(points_ready()&&m_plater->get_selection().is_single_full_instance());
        });
        cross_mini->Bind(wxEVT_BUTTON,[this,points_ready](wxCommandEvent&){
            if(!points_ready()||!m_plater->get_selection().is_single_full_instance())return;
            auto* view=m_plater->get_view3D_canvas3D();if(!view)return;
            const int oi=m_plater->get_selection().get_object_idx(),ii=m_plater->get_selection().get_instance_idx();
            auto& objects=m_plater->model().objects;
            if(oi<0||ii<0||size_t(oi)>=objects.size()||size_t(ii)>=objects[size_t(oi)]->instances.size())return;
            const auto id=objects[size_t(oi)]->id();const size_t instance=objects[size_t(oi)]->instances[size_t(ii)]->id().id;
            wxDialog dialog(this,wxID_ANY,_L("Cross-model miniature candidate review"),wxDefaultPosition,wxDefaultSize,wxDEFAULT_DIALOG_STYLE|wxRESIZE_BORDER);
            dialog.SetName("entropy-sla-cross-mini-dialog");auto* layout=new wxBoxSizer(wxVERTICAL);
            auto* note=new wxStaticText(&dialog,wxID_ANY,_L("Review actual current-plate model, support and pad geometry. Preview or export a candidate without changing the project, or explicitly add a verified cross-model support to native slicing. Saved links are revalidated on every complete slice."));
            note->Wrap(FromDIP(600));layout->Add(note,0,wxEXPAND|wxALL,FromDIP(8));
            auto* grid=new wxFlexGridSizer(8,2,FromDIP(4),FromDIP(6));grid->AddGrowableCol(1);
            const std::array<wxString,8> labels={_L("Maximum gap (mm)"),_L("Miniature shaft diameter (mm)"),_L("Upper tip diameter (mm)"),_L("Upper penetration (mm)"),_L("Lower penetration (mm)"),
                _L("Lower tip diameter (0 = inherit)"),_L("Upper exposed head length (0 = auto)"),_L("Lower exposed head length (0 = auto)")};
            const std::array<const char*,8> names={"entropy-sla-cross-mini-gap","entropy-sla-cross-mini-shaft","entropy-sla-cross-mini-tip","entropy-sla-cross-mini-upper-depth","entropy-sla-cross-mini-lower-depth",
                "entropy-sla-cross-mini-lower-tip","entropy-sla-cross-mini-upper-head","entropy-sla-cross-mini-lower-head"};
            const std::array<wxString,8> defaults={"3","0.5","0.35","0.08","0.08","0","0","0"};
            std::array<wxTextCtrl*,8> fields{};
            for(size_t i=0;i<fields.size();++i){
                grid->Add(new wxStaticText(&dialog,wxID_ANY,labels[i]),0,wxALIGN_CENTER_VERTICAL);
                fields[i]=new wxTextCtrl(&dialog,wxID_ANY,defaults[i]);fields[i]->SetName(names[i]);grid->Add(fields[i],1,wxEXPAND);
            }
            auto* visual=new resin_ui::ToolDiagram(&dialog,"mini",[&]{
                std::vector<double> values;for(auto* field:fields)values.push_back(resin_ui::read_numeric(field));return values;
            });
            auto* parameters=new wxWrapSizer(wxHORIZONTAL);parameters->Add(grid,0,wxALL,FromDIP(6));parameters->Add(visual,0,wxALL,FromDIP(6));
            layout->Add(parameters,0,wxEXPAND|wxALL,FromDIP(4));
            for(auto* field:fields)field->Bind(wxEVT_TEXT,[&](wxCommandEvent& e){visual->refresh();e.Skip();});
            auto* action=new wxButton(&dialog,wxID_ANY,_L("Find cross-model candidates"));action->SetName("entropy-sla-cross-mini-find");layout->Add(action,0,wxEXPAND|wxALL,FromDIP(6));
            auto* status=new wxStaticText(&dialog,wxID_ANY,_L("Review actual current-plate geometry."));status->SetName("entropy-sla-cross-mini-status");
            status->Wrap(FromDIP(610));layout->Add(status,0,wxEXPAND|wxALL,FromDIP(6));
            auto* list=new wxListBox(&dialog,wxID_ANY,wxDefaultPosition,FromDIP(wxSize(610,140)));list->SetName("entropy-sla-cross-mini-list");layout->Add(list,1,wxEXPAND|wxALL,FromDIP(6));
            auto* details=new wxTextCtrl(&dialog,wxID_ANY,wxEmptyString,wxDefaultPosition,FromDIP(wxSize(610,115)),wxTE_MULTILINE|wxTE_READONLY);
            details->SetName("entropy-sla-cross-mini-details");layout->Add(details,0,wxEXPAND|wxALL,FromDIP(6));
            auto* export_solid=new wxButton(&dialog,wxID_ANY,_L("Export reverified short-support solid (STL)"));
            export_solid->SetName("entropy-sla-cross-mini-export");export_solid->Disable();layout->Add(export_solid,0,wxEXPAND|wxALL,FromDIP(6));
            auto* mutation=new wxBoxSizer(wxHORIZONTAL);
            auto* add_link=new wxButton(&dialog,wxID_ANY,_L("Add selected cross-model support to project"));
            add_link->SetName("entropy-sla-cross-mini-add");add_link->Disable();mutation->Add(add_link,1,wxEXPAND|wxALL,FromDIP(3));
            auto* clear_links=new wxButton(&dialog,wxID_ANY,_L("Remove this model's saved cross-model supports"));
            clear_links->SetName("entropy-sla-cross-mini-clear");mutation->Add(clear_links,1,wxEXPAND|wxALL,FromDIP(3));
            const auto* saved=objects[size_t(oi)]->config.get().option<ConfigOptionString>("support_cross_mini_links");
            clear_links->Enable(saved&&!saved->value.empty());
            layout->Add(mutation,0,wxEXPAND|wxALL,FromDIP(3));
            layout->Add(dialog.CreateSeparatedButtonSizer(wxOK),0,wxEXPAND|wxALL,FromDIP(6));
            std::optional<SLACrossMiniAudit> audit;std::optional<sla::MiniSupportRequest> audited_dimensions;
            auto selected_source=[&](){
                return points_ready()&&m_plater->get_selection().is_single_full_instance()&&m_plater->get_selection().get_object_idx()==oi&&
                    m_plater->get_selection().get_instance_idx()==ii&&size_t(oi)<objects.size()&&objects[size_t(oi)]->id()==id&&
                    size_t(ii)<objects[size_t(oi)]->instances.size()&&objects[size_t(oi)]->instances[size_t(ii)]->id().id==instance;
            };
            auto label=[&](size_t target){
                if(audit)for(const auto& p:audit->labels)if(p.first==target)return from_u8(p.second);
                return wxString::Format("#%llu",static_cast<unsigned long long>(target));
            };
            action->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){
                audit.reset();audited_dimensions.reset();export_solid->Disable();add_link->Disable();list->Clear();details->Clear();view->clear_sla_member_inspection();
                std::array<double,8> dims{};
                for(size_t i=0;i<dims.size();++i)if(!fields[i]->GetValue().ToDouble(&dims[i])||!std::isfinite(dims[i])){
                    status->SetLabel(_L("Invalid miniature support settings or source changed."));return;
                }
                sla::MiniSupportRequest request;request.max_gap=dims[0];request.shaft_diameter=dims[1];request.tip_diameter=dims[2];request.upper_penetration=dims[3];request.lower_penetration=dims[4];
                request.lower_tip_diameter=dims[5];request.upper_head_length=dims[6];request.lower_head_length=dims[7];
                if(!selected_source()||!sla::valid_mini_support_request(request)){status->SetLabel(_L("Invalid miniature support settings or source changed."));return;}
                try{
                    wxBusyCursor busy;audit=m_plater->sla_print().review_cross_mini_candidates(id,instance,request);audited_dimensions=request;
                    const auto& result=audit->review;
                    status->SetLabel(_L("Verified cross-model candidates")+wxString::Format(": %llu | ",static_cast<unsigned long long>(result.candidates.size()))+
                        _L("Current plate instances")+wxString::Format(": %llu | ",static_cast<unsigned long long>(result.instances))+
                        _L("Unavailable geometry")+wxString::Format(": %llu",static_cast<unsigned long long>(result.unavailable))+
                        (result.limited?wxString(" | ")+_L("Search limited"):wxString{})+(result.evaluated?wxString{}:wxString(" | ")+_L("Review not verified")));
                    for(const auto& c:result.candidates)list->Append(label(c.upper_instance)+" → "+label(c.lower_instance)+wxString::Format(" | %.3f mm",c.plan.gap));
                    dialog.Layout();
                }catch(const std::exception& e){status->SetLabel(from_u8(e.what()));}
            });
            // A saved row is not geometry authority. Replay its exact upper
            // point and lower owner/point against the complete live plate.
            auto replay_solid=[&](int index)->TriangleMesh{
                if(!audit||!audited_dimensions||!selected_source()||index<0||size_t(index)>=audit->review.candidates.size())return {};
                const auto& prior=audit->review.candidates[size_t(index)];
                auto request=*audited_dimensions;request.upper=prior.plan.upper;
                const sla::CrossMiniExactRequest exact{prior.lower_instance,prior.plan.lower};
                const auto replay=m_plater->sla_print().review_cross_mini_candidates(id,instance,request,2.,1,&exact);
                if(!replay.review.evaluated||replay.review.candidates.size()!=1)return {};
                return sla::make_cross_mini_solid(replay.review.candidates.front().plan);
            };
            list->Bind(wxEVT_LISTBOX,[&](wxCommandEvent&){
                view->clear_sla_member_inspection();export_solid->Disable();add_link->Disable();
                const int index=list->GetSelection();
                if(!audit||!selected_source()||index<0||size_t(index)>=audit->review.candidates.size())return;
                const auto& c=audit->review.candidates[size_t(index)];const auto& p=c.plan;
                details->SetValue(_L("Upper actual instance")+": "+label(c.upper_instance)+wxString::Format("\nX %.3f Y %.3f Z %.3f mm\n",p.upper.x(),p.upper.y(),p.upper.z())+
                    _L("Lower actual instance")+": "+label(c.lower_instance)+wxString::Format("\nX %.3f Y %.3f Z %.3f mm\n",p.lower.x(),p.lower.y(),p.lower.z())+
                    _L("Verified vertical gap")+wxString::Format(": %.3f mm\n",p.gap)+_L("Read-only preview; no support added."));
                try{
                    auto solid=replay_solid(index);
                    if(!solid.empty()){
                        details->AppendText("\n"+_L("Reverified closed solid volume")+wxString::Format(": %.4f mm³",solid.volume()));
                        export_solid->Enable();add_link->Enable();
                    }else details->AppendText("\n"+_L("Exact candidate no longer verified."));
                }catch(const std::exception& e){details->AppendText("\n"+from_u8(e.what()));}
                const auto* now=m_plater->sla_print().get_print_object_by_model_object_id(id);
                if(now&&now->is_step_done(slaposSupportTree)&&now->step_state_with_timestamp(slaposSupportTree).timestamp==audit->selected_support_stamp){
                    Pointf3s lines;for(const auto& segment:p.segments){auto outline=sla::support_member_outline(segment);for(const auto& v:outline)lines.emplace_back(audit->plate_to_selected*v);}
                    if(lines.size()==222){view->set_sla_member_inspection(id.id,instance,audit->selected_support_stamp,std::move(lines));view->set_as_dirty();}
                }
            });
            export_solid->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){
                const int index=list->GetSelection();if(index<0)return;
                wxFileDialog file(&dialog,_L("Export reverified short-support solid (STL)"),"","cross-mini-support.stl",
                    _L("STL file (*.stl)")+"|*.stl",wxFD_SAVE|wxFD_OVERWRITE_PROMPT);
                if(file.ShowModal()!=wxID_OK)return;
                const auto dest=into_path(file.GetPath());
                const auto temp=dest.parent_path()/boost::filesystem::unique_path("cross-mini-%%%%-%%%%-%%%%.stl");
                try{
                    wxBusyCursor busy;auto solid=replay_solid(index);
                    if(solid.empty())throw std::runtime_error(into_u8(_L("Exact candidate no longer verified.")));
                    if(!solid.write_binary(temp.string().c_str()))throw std::runtime_error(into_u8(_L("Failed to write SLA component STL.")));
                    const auto error=Slic3r::rename_file(temp.string(),dest.string());if(error)throw std::runtime_error(error.message());
                    status->SetLabel(_L("Closed support solid exported in current plate coordinates; no support added."));dialog.Layout();
                }catch(const std::exception& e){boost::system::error_code ignored;boost::filesystem::remove(temp,ignored);status->SetLabel(from_u8(e.what()));}
            });
            auto identity=[](const ModelObject& object){
                const auto* value=object.config.get().option<ConfigOptionString>("support_cross_mini_identity");
                return value?value->value:std::string{};
            };
            auto fresh_identity=[&](){
                for(int attempt=0;attempt<8;++attempt){
                    std::string value=boost::uuids::to_string(boost::uuids::random_generator()());
                    value.erase(std::remove(value.begin(),value.end(),'-'),value.end());
                    if(sla::valid_cross_mini_identity(value)&&std::none_of(objects.begin(),objects.end(),[&](const auto* object){return object&&identity(*object)==value;}))return value;
                }
                return std::string{};
            };
            add_link->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){
                const int index=list->GetSelection();
                if(!audit||!audited_dimensions||!selected_source()||index<0||size_t(index)>=audit->review.candidates.size())return;
                const auto candidate=audit->review.candidates[size_t(index)];
                auto* source=objects[size_t(oi)];ModelObject* target=nullptr;size_t target_index=0,matches=0;
                for(size_t i=0;i<objects.size();++i)if(objects[i]&&objects[i]!=source)
                    for(const auto* copy:objects[i]->instances)if(copy&&copy->id().id==candidate.lower_instance){target=objects[i];target_index=i;++matches;}
                if(source->instances.size()!=1||matches!=1||!target||target->instances.size()!=1){
                    status->SetLabel(_L("Cross-model support writing requires two unique single-instance objects."));return;
                }
                try{
                    auto verified=replay_solid(index);if(verified.empty())throw std::runtime_error(into_u8(_L("Exact candidate no longer verified.")));
                    const auto upper_transform=m_plater->sla_print().cross_mini_local_to_plate(id,instance);
                    const auto lower_transform=m_plater->sla_print().cross_mini_local_to_plate(target->id(),candidate.lower_instance);
                    if(!upper_transform||!lower_transform)throw std::runtime_error(into_u8(_L("Cross-model support geometry does not match its actual print layers.")));
                    for(const auto& solid:m_plater->sla_print().cross_mini_plate_solids())
                        if(!sla::mini_support_clear_of_support_mesh(candidate.plan,sla::IndexedMesh(solid),.03))
                            throw std::runtime_error(into_u8(_L("Saved cross-model supports intersect or lack clearance.")));
                    auto source_id=identity(*source),target_id=identity(*target);
                    auto unique=[&](const std::string& value){
                        return sla::valid_cross_mini_identity(value)&&std::count_if(objects.begin(),objects.end(),[&](const auto* object){return object&&identity(*object)==value;})==1;
                    };
                    if((!source_id.empty()&&!unique(source_id))||(!target_id.empty()&&!unique(target_id)))
                        throw std::runtime_error(into_u8(_L("Invalid or ambiguous saved cross-model support source.")));
                    if(source_id.empty())source_id=fresh_identity();if(target_id.empty())target_id=fresh_identity();
                    if(!sla::valid_cross_mini_identity(source_id)||!sla::valid_cross_mini_identity(target_id)||source_id==target_id)
                        throw std::runtime_error(into_u8(_L("Invalid cross-model support identity.")));
                    std::vector<sla::CrossMiniSavedLink> links;
                    const auto* original=source->config.get().option<ConfigOptionString>("support_cross_mini_links");
                    if(original&&!sla::parse_cross_mini_links(original->value,links))
                        throw std::runtime_error(into_u8(_L("Invalid or ambiguous saved cross-model support source.")));
                    auto request=*audited_dimensions;request.upper=upper_transform->inverse()*candidate.plan.upper;
                    links.push_back({target_id,request,lower_transform->inverse()*candidate.plan.lower});
                    const auto encoded=sla::serialize_cross_mini_links(links);
                    if(encoded.empty())throw std::runtime_error(into_u8(_L("Saved cross-model supports intersect or lack clearance.")));
                    m_plater->take_snapshot("Add cross-model SLA support");
                    source->config.set_key_value("support_cross_mini_identity",new ConfigOptionString(source_id));
                    target->config.set_key_value("support_cross_mini_identity",new ConfigOptionString(target_id));
                    source->config.set_key_value("support_cross_mini_links",new ConfigOptionString(encoded));
                    dialog.EndModal(wxID_OK);
                    m_plater->changed_objects({size_t(oi),target_index});m_plater->reslice_SLA_supports(*source);
                }catch(const std::exception& e){status->SetLabel(from_u8(e.what()));dialog.Layout();}
            });
            clear_links->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){
                if(!selected_source())return;
                auto* source=objects[size_t(oi)];
                const auto* value=source->config.get().option<ConfigOptionString>("support_cross_mini_links");
                if(!value||value->value.empty())return;
                m_plater->take_snapshot("Remove cross-model SLA supports");
                source->config.set_key_value("support_cross_mini_links",new ConfigOptionString(""));
                dialog.EndModal(wxID_OK);m_plater->changed_objects({size_t(oi)});m_plater->reslice_SLA_supports(*source);
            });
            dialog.SetSizerAndFit(layout);dialog.CentreOnParent();resin_ui::show_dialog(dialog);
            view->clear_sla_member_inspection();
        });
        auto* base_sizes=new wxButton(groups[SupportParameters],wxID_ANY,_L("Individual support base sizes"));
        base_sizes->SetName("entropy-sla-base-sizes");
        add_tool(base_sizes,SupportParameters,"base");
        base_sizes->Bind(wxEVT_UPDATE_UI,[this,base_sizes,workspace,points_ready](wxUpdateUIEvent& e){
            const bool visible=m_plater&&m_plater->printer_technology()==ptSLA;
            if(base_sizes->IsShown()!=visible){base_sizes->Show(visible);workspace->Layout();workspace->FitInside();}
            e.Enable(points_ready()&&m_plater->get_selection().is_single_full_instance());
        });
        base_sizes->Bind(wxEVT_BUTTON,[this,points_ready](wxCommandEvent&){
            if(!points_ready()||!m_plater->get_selection().is_single_full_instance())return;
            const int oi=m_plater->get_selection().get_object_idx(),ii=m_plater->get_selection().get_instance_idx();
            auto& objects=m_plater->model().objects;
            if(oi<0||ii!=0||size_t(oi)>=objects.size()||objects[size_t(oi)]->instances.size()!=1){
                wxMessageBox(_L("Select one independent physical model for individual base sizes."),_L("Individual support base sizes"),wxOK|wxICON_INFORMATION,this);return;
            }
            auto* object=objects[size_t(oi)];const auto id=object->id();const size_t instance=object->instances.front()->id().id;
            const auto* printed=m_plater->sla_print().get_print_object_by_model_object_id(id);
            if(!printed||!printed->is_step_done(slaposSupportTree)||!printed->config().supports_enable.getBool()){
                wxMessageBox(_L("Generate supports before editing support points."),_L("Individual support base sizes"),wxOK|wxICON_INFORMATION,this);return;
            }
            const size_t stamp=printed->step_state_with_timestamp(slaposSupportTree).timestamp;
            const auto report=printed->pedestal_size_report();
            const std::string original=printed->config().support_crossbrace_width_overrides.value;
            std::vector<sla::CrossbraceWidthOverride> entries;
            if(!sla::parse_crossbrace_width_overrides(original,entries)){
                wxMessageBox(_L("Invalid saved member or pedestal size metadata."),_L("Individual support base sizes"),wxOK|wxICON_WARNING,this);return;
            }
            wxDialog dialog(this,wxID_ANY,_L("Individual support base sizes"),wxDefaultPosition,wxDefaultSize,wxDEFAULT_DIALOG_STYLE|wxRESIZE_BORDER);
            dialog.SetName("entropy-sla-base-sizes-dialog");
            auto* layout=new wxBoxSizer(wxVERTICAL);
            auto* note=new wxStaticText(&dialog,wxID_ANY,_L("Resize or change the cross-section of one actual ground-facing pedestal, 50–150%. A square uses the nominal diameter as its side length. Its physical position and top size stay unchanged. All square corners or enlarged geometry are checked against actual model/support geometry; blocked requests retain the round nominal base. Verify printing strength separately."));
            note->Wrap(FromDIP(570));layout->Add(note,0,wxEXPAND|wxALL,FromDIP(8));
            auto* status=new wxStaticText(&dialog,wxID_ANY,_L("Verified generated bases")+wxString::Format(": %llu | %llu/%llu",static_cast<unsigned long long>(report.bases.size()),static_cast<unsigned long long>(report.applied),static_cast<unsigned long long>(report.requested))+(report.limited?wxString(" | ")+_L("Review limited"):wxString{})+
                (report.applied!=report.requested?wxString(" | ")+_L("Blocked requests keep nominal base geometry."):wxString{}));
            status->SetName("entropy-sla-base-status");layout->Add(status,0,wxEXPAND|wxALL,FromDIP(8));
            auto* select=new wxChoice(&dialog,wxID_ANY);select->SetName("entropy-sla-base-choice");
            for(size_t i=0;i<report.bases.size();++i){
                const auto& b=report.bases[i];select->Append(wxString::Format("#%llu  X %.2f  Y %.2f  Z %.2f | ",
                    static_cast<unsigned long long>(i+1),b.base.x(),b.base.y(),b.base.z())+
                    (b.actual_square?_L("Square side")+wxString::Format(" %.2f × %.2f mm",b.actual_diameter,b.actual_height):wxString::Format("Ø %.2f × %.2f mm",b.actual_diameter,b.actual_height)));
            }
            layout->Add(select,0,wxEXPAND|wxALL,FromDIP(8));
            auto* dimensions=new wxStaticText(&dialog,wxID_ANY,wxEmptyString);dimensions->SetName("entropy-sla-base-dimensions");
            layout->Add(dimensions,0,wxEXPAND|wxALL,FromDIP(8));
            auto* grid=new wxFlexGridSizer(5,2,FromDIP(6),FromDIP(8));grid->AddGrowableCol(1);
            grid->Add(new wxStaticText(&dialog,wxID_ANY,_L("Base bottom diameter (%)")),0,wxALIGN_CENTER_VERTICAL);
            auto* diameter=new wxSpinCtrl(&dialog,wxID_ANY,"100",wxDefaultPosition,FromDIP(wxSize(100,-1)),wxSP_ARROW_KEYS,50,150,100);diameter->SetName("entropy-sla-base-diameter-percent");grid->Add(diameter,1,wxEXPAND);
            grid->Add(new wxStaticText(&dialog,wxID_ANY,_L("Base height (%)")),0,wxALIGN_CENTER_VERTICAL);
            auto* height=new wxSpinCtrl(&dialog,wxID_ANY,"100",wxDefaultPosition,FromDIP(wxSize(100,-1)),wxSP_ARROW_KEYS,50,150,100);height->SetName("entropy-sla-base-height-percent");grid->Add(height,1,wxEXPAND);
            grid->Add(new wxStaticText(&dialog,wxID_ANY,_L("Base cross-section shape")),0,wxALIGN_CENTER_VERTICAL);
            auto* shape=new wxChoice(&dialog,wxID_ANY);shape->SetName("entropy-sla-base-shape");
            shape->Append(_L("Round base"));shape->Append(_L("Square base"));shape->SetSelection(0);grid->Add(shape,1,wxEXPAND);
            grid->Add(new wxStaticText(&dialog,wxID_ANY,_L("Bottom boss height (mm)")),0,wxALIGN_CENTER_VERTICAL);
            auto* boss_height=new wxSpinCtrlDouble(&dialog,wxID_ANY,"0",wxDefaultPosition,FromDIP(wxSize(100,-1)),wxSP_ARROW_KEYS,0.,10.,0.,.1);boss_height->SetDigits(2);boss_height->SetName("entropy-sla-boss-height");grid->Add(boss_height,1,wxEXPAND);
            grid->Add(new wxStaticText(&dialog,wxID_ANY,_L("Bottom boss diameter (mm, 0 automatic)")),0,wxALIGN_CENTER_VERTICAL);
            auto* boss_diameter=new wxSpinCtrlDouble(&dialog,wxID_ANY,"0",wxDefaultPosition,FromDIP(wxSize(100,-1)),wxSP_ARROW_KEYS,0.,30.,0.,.1);boss_diameter->SetDigits(2);boss_diameter->SetName("entropy-sla-boss-diameter");grid->Add(boss_diameter,1,wxEXPAND);
            layout->Add(grid,0,wxEXPAND|wxALL,FromDIP(8));
            auto* preview=new wxStaticText(&dialog,wxID_ANY,wxEmptyString);preview->SetName("entropy-sla-base-preview");layout->Add(preview,0,wxEXPAND|wxALL,FromDIP(8));
            auto* row=new wxBoxSizer(wxHORIZONTAL);
            auto* apply=new wxButton(&dialog,wxID_ANY,_L("Apply selected base size"));apply->SetName("entropy-sla-base-apply");
            auto* restore=new wxButton(&dialog,wxID_ANY,_L("Restore selected base"));restore->SetName("entropy-sla-base-restore");
            auto* restore_all=new wxButton(&dialog,wxID_ANY,_L("Restore all base sizes"));restore_all->SetName("entropy-sla-base-restore-all");
            row->Add(apply,0,wxALL,FromDIP(3));row->Add(restore,0,wxALL,FromDIP(3));row->Add(restore_all,0,wxALL,FromDIP(3));
            row->AddStretchSpacer();row->Add(new wxButton(&dialog,wxID_CANCEL,_L("Cancel")),0,wxALL,FromDIP(3));layout->Add(row,0,wxEXPAND|wxALL,FromDIP(5));
            const auto selected=[&]()->const sla::PedestalSizeInspection*{
                const int i=select->GetSelection();return i>=0&&size_t(i)<report.bases.size()?&report.bases[size_t(i)]:nullptr;
            };
            auto* visual=new resin_ui::ToolDiagram(&dialog,"base-size",[&]{
                const auto* b=selected();if(!b)return std::vector<double>{};
                return std::vector<double>{b->nominal_diameter*diameter->GetValue()/100.,b->nominal_height*height->GetValue()/100.,b->top_diameter,b->pillar_diameter,double(shape->GetSelection()),boss_height->GetValue(),boss_diameter->GetValue()};
            });
            layout->Insert(layout->GetItemCount()-1,visual,0,wxALIGN_CENTER_HORIZONTAL|wxALL,FromDIP(5));
            auto current_request=[&](const sla::CrossbraceAxisKey& axis)->const sla::CrossbraceWidthOverride*{
                for(const auto& r:entries)if(r.axis==axis&&((r.base_diameter_percent&&r.base_height_percent)||r.boss_height_cmm))return &r;return nullptr;
            };
            auto update=[&](){
                visual->refresh();const auto* b=selected();diameter->Enable(b!=nullptr);height->Enable(b!=nullptr);shape->Enable(b!=nullptr);boss_height->Enable(b!=nullptr);boss_diameter->Enable(b&&boss_height->GetValue()>0.);
                const bool any=std::any_of(entries.begin(),entries.end(),[](const auto& r){return r.base_diameter_percent||r.base_height_percent||r.boss_height_cmm;});
                restore_all->Enable(any);restore->Enable(b&&current_request(b->axis));
                if(!b){apply->Disable();preview->SetLabel(_L("No verified independent pedestal selected."));return;}
                const double d=b->nominal_diameter*diameter->GetValue()/100.,h=b->nominal_height*height->GetValue()/100.;
                const auto* saved=current_request(b->axis);const int prev_d=saved&&saved->base_diameter_percent?saved->base_diameter_percent:100,prev_h=saved&&saved->base_height_percent?saved->base_height_percent:100;const int old_shape=saved?saved->base_shape:0;
                const int bh=int(std::llround(boss_height->GetValue()*100.)),bd=bh?int(std::llround(boss_diameter->GetValue()*100.)):0;
                const bool valid=d>=std::max(b->top_diameter,b->pillar_diameter)&&h>=.1&&(bh==0||(bh>=10&&bh<=1000&&(bd==0||(bd>=10&&bd<=3000))));
                apply->Enable(valid&&(diameter->GetValue()!=prev_d||height->GetValue()!=prev_h||shape->GetSelection()!=old_shape||bh!=(saved?saved->boss_height_cmm:0)||bd!=(saved?saved->boss_diameter_cmm:0)));
                preview->SetLabel(valid?_L("Requested base size (preview only)")+(shape->GetSelection()==1?wxString(" | ")+_L("Square side")+wxString::Format(": %.3f × %.3f mm",d,h):wxString::Format(": Ø %.3f × %.3f mm",d,h)):_L("Requested base is narrower than the actual pillar or too short."));
                if(valid&&bh)preview->SetLabel(preview->GetLabel()+wxString(" | ")+_L("Requested boss")+wxString::Format(": Ø %.3f × %.3f mm",bd?bd/100.:d,bh/100.));
            };
            auto load=[&](){
                const auto* b=selected();if(!b){dimensions->SetLabel(wxEmptyString);update();return;}
                dimensions->SetLabel(_L("Generated nominal")+wxString::Format(": Ø %.3f × %.3f mm",b->nominal_diameter,b->nominal_height)+
                    " | "+_L("Actual generated")+(b->actual_square?wxString(" | ")+_L("Square side")+wxString::Format(": %.3f × %.3f mm",b->actual_diameter,b->actual_height):wxString::Format(": Ø %.3f × %.3f mm",b->actual_diameter,b->actual_height))+
                    "\n"+_L("Pillar diameter")+wxString::Format(": %.3f mm",b->pillar_diameter)+" | "+_L("Actual generated boss")+wxString::Format(": Ø %.3f × %.3f mm",b->boss_diameter,b->boss_height));
                const auto* r=current_request(b->axis);diameter->SetValue(r&&r->base_diameter_percent?r->base_diameter_percent:100);height->SetValue(r&&r->base_height_percent?r->base_height_percent:100);shape->SetSelection(r?r->base_shape:0);boss_height->SetValue(r?r->boss_height_cmm/100.:0.);boss_diameter->SetValue(r?r->boss_diameter_cmm/100.:0.);update();
            };
            select->Bind(wxEVT_CHOICE,[&](wxCommandEvent&){load();});shape->Bind(wxEVT_CHOICE,[&](wxCommandEvent&){update();});diameter->Bind(wxEVT_SPINCTRL,[&](wxSpinEvent&){update();});height->Bind(wxEVT_SPINCTRL,[&](wxSpinEvent&){update();});
            diameter->Bind(wxEVT_TEXT,[&](wxCommandEvent&){update();});height->Bind(wxEVT_TEXT,[&](wxCommandEvent&){update();});
            boss_height->Bind(wxEVT_SPINCTRLDOUBLE,[&](wxSpinDoubleEvent&){update();});boss_diameter->Bind(wxEVT_SPINCTRLDOUBLE,[&](wxSpinDoubleEvent&){update();});
            boss_height->Bind(wxEVT_TEXT,[&](wxCommandEvent&){update();});boss_diameter->Bind(wxEVT_TEXT,[&](wxCommandEvent&){update();});
            std::optional<std::string> pending;
            auto finish=[&](std::vector<sla::CrossbraceWidthOverride> proposed){
                const auto encoded=sla::serialize_crossbrace_width_overrides(proposed);if((!proposed.empty()&&encoded.empty())||encoded==original)return;
                pending=encoded;dialog.EndModal(wxID_OK);
            };
            apply->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){
                const auto* b=selected();if(!b)return;
                const int d=diameter->GetValue(),h=height->GetValue(),selected_shape=shape->GetSelection();
                if(d<50||d>150||h<50||h>150||b->nominal_diameter*d/100.<std::max(b->top_diameter,b->pillar_diameter)||b->nominal_height*h/100.<.1){update();return;}
                auto proposed=entries;
                const bool reset=d==100&&h==100&&selected_shape==0;
                const int bh=int(std::llround(boss_height->GetValue()*100.)),bd=bh?int(std::llround(boss_diameter->GetValue()*100.)):0;
                if(sla::edit_pedestal_size_override(proposed,b->axis,reset?0:d,reset?0:h,selected_shape)&&sla::edit_pedestal_boss_override(proposed,b->axis,bh,bd))finish(std::move(proposed));
            });
            restore->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){
                const auto* b=selected();if(!b)return;auto proposed=entries;
                if(sla::edit_pedestal_size_override(proposed,b->axis,0,0)&&sla::edit_pedestal_boss_override(proposed,b->axis,0,0))finish(std::move(proposed));
            });
            restore_all->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){
                auto proposed=entries;for(const auto& r:entries)if(r.base_diameter_percent||r.base_height_percent||r.boss_height_cmm)
                    if(!sla::edit_pedestal_size_override(proposed,r.axis,0,0)||!sla::edit_pedestal_boss_override(proposed,r.axis,0,0))return;
                finish(std::move(proposed));
            });
            if(select->GetCount())select->SetSelection(0);load();
            dialog.SetSizerAndFit(layout);dialog.CentreOnParent();
            if(resin_ui::show_dialog(dialog)!=wxID_OK||!pending||!points_ready()||!m_plater->get_selection().is_single_full_instance()||
                m_plater->get_selection().get_object_idx()!=oi||m_plater->get_selection().get_instance_idx()!=ii||size_t(oi)>=objects.size()||
                !(objects[size_t(oi)]->id()==id)||objects[size_t(oi)]->instances.size()!=1||objects[size_t(oi)]->instances.front()->id().id!=instance)return;
            const auto* now=m_plater->sla_print().get_print_object_by_model_object_id(id);
            if(!now||!now->is_step_done(slaposSupportTree)||now->step_state_with_timestamp(slaposSupportTree).timestamp!=stamp||
                now->config().support_crossbrace_width_overrides.value!=original)return;
            m_plater->take_snapshot("Edit SLA individual support base sizes");
            object=objects[size_t(oi)];object->config.set_key_value("support_crossbrace_width_overrides",new ConfigOptionString(*pending));
            m_plater->reslice_SLA_supports(*object);
        });
        auto* head_widths=new wxButton(groups[SupportParameters],wxID_ANY,_L("Individual native contact head widths"));
        head_widths->SetName("entropy-sla-head-widths");
        add_tool(head_widths,SupportParameters,"head");
        head_widths->Bind(wxEVT_UPDATE_UI,[this,head_widths,workspace,points_ready](wxUpdateUIEvent& e){
            const bool visible=m_plater&&m_plater->printer_technology()==ptSLA;
            if(head_widths->IsShown()!=visible){head_widths->Show(visible);workspace->Layout();workspace->FitInside();}
            e.Enable(points_ready()&&m_plater->get_selection().is_single_full_instance());
        });
        head_widths->Bind(wxEVT_BUTTON,[this,points_ready](wxCommandEvent&){
            if(!points_ready()||!m_plater->get_selection().is_single_full_instance())return;
            const int oi=m_plater->get_selection().get_object_idx(),ii=m_plater->get_selection().get_instance_idx();
            auto& objects=m_plater->model().objects;
            if(oi<0||ii!=0||size_t(oi)>=objects.size()||objects[size_t(oi)]->instances.size()!=1){
                wxMessageBox(_L("Select one independent physical model for individual contact head widths."),_L("Individual native contact head widths"),wxOK|wxICON_INFORMATION,this);return;
            }
            auto* object=objects[size_t(oi)];const auto id=object->id();const size_t instance=object->instances.front()->id().id;
            const auto* printed=m_plater->sla_print().get_print_object_by_model_object_id(id);
            const bool ready=printed&&printed->config().supports_enable.getBool()&&printed->is_step_done(slaposSupportTree);
            const size_t stamp=ready?printed->step_state_with_timestamp(slaposSupportTree).timestamp:0;
            const auto* saved=object->config.get().option<ConfigOptionString>("support_manual_head_widths");
            const std::string original=saved?saved->value:std::string{};
            std::vector<sla::HeadWidthRequest> requests;const bool metadata_valid=sla::parse_head_width_requests(original,requests);
            const auto report=ready?printed->head_width_report():sla::HeadWidthReport{};
            struct Choice {sla::HeadWidthInspection head;Vec3d local;};std::vector<Choice> contacts;
            const bool manual=object->sla_points_status==sla::PointsStatus::UserModified;
            if(ready&&manual&&object->sla_support_points.size()<=2000){
                const auto transform=printed->trafo().cast<float>();
                for(const auto& h:report.heads){
                    const sla::SupportPoint* match=nullptr;size_t matches=0;
                    for(const auto& p:object->sla_support_points)if(((transform*p.pos).cast<double>()-h.contact).norm()<.005){match=&p;++matches;}
                    if(matches==1)contacts.push_back({h,match->pos.cast<double>()});
                }
            }
            const bool conflict=ready&&(!printed->config().support_crossbrace_width_overrides.value.empty()||
                !printed->config().support_crossbrace_suppressions.value.empty()||!printed->config().support_manual_crossbrace_links.value.empty()||
                !printed->config().support_manual_mini_links.value.empty());
            wxDialog dialog(this,wxID_ANY,_L("Individual native contact head widths"),wxDefaultPosition,wxDefaultSize,wxDEFAULT_DIALOG_STYLE|wxRESIZE_BORDER);
            dialog.SetName("entropy-sla-head-widths-dialog");auto* layout=new wxBoxSizer(wxVERTICAL);
            auto* note=new wxStaticText(&dialog,wxID_ANY,_L("Edit the connecting width (0–5 mm), terminal shape, and independent lower/upper connecting diameters of a real manually saved native contact head. Zero is automatic. Enlargement up to 150% of nominal is allowed only after verifying real model and other support components are clear. The original seam, centerline and penetration plane are retained. Unverified changes retain the original tree. Verify printing strength separately."));
            note->Wrap(FromDIP(610));layout->Add(note,0,wxEXPAND|wxALL,FromDIP(8));
            auto* status=new wxStaticText(&dialog,wxID_ANY,_L("Verified generated heads")+wxString::Format(": %llu | %llu/%llu",static_cast<unsigned long long>(contacts.size()),static_cast<unsigned long long>(report.applied),static_cast<unsigned long long>(report.requested))+
                (report.limited?wxString(" | ")+_L("Review limited"):wxString{})+(report.blocked?wxString(" | ")+_L("Unverified requests retain the complete original tree."):wxString{}));
            status->SetName("entropy-sla-head-status");layout->Add(status,0,wxEXPAND|wxALL,FromDIP(8));
            const int original_default_shape=ready?std::clamp(printed->config().support_native_head_shape.getInt(),0,4):0;
            auto* default_status=new wxStaticText(&dialog,wxID_ANY,_L("Default head requests / applied / individual exceptions")+
                wxString::Format(": %llu / %llu / %llu",static_cast<unsigned long long>(report.default_shape_requested),static_cast<unsigned long long>(report.default_shape_applied),static_cast<unsigned long long>(report.default_shape_excluded))+
                (report.default_shape_blocked?wxString(" | ")+_L("Unverified default shape retains original tree."):wxString{}));
            layout->Add(default_status,0,wxEXPAND|wxLEFT|wxRIGHT,FromDIP(8));
            auto* default_row=new wxBoxSizer(wxHORIZONTAL);
            default_row->Add(new wxStaticText(&dialog,wxID_ANY,_L("Default native contact head shape")),0,wxALIGN_CENTER_VERTICAL|wxRIGHT,FromDIP(8));
            auto* default_shape=new wxChoice(&dialog,wxID_ANY);default_shape->SetName("entropy-sla-default-head-shape");
            default_shape->Append(_L("Native round tip"));default_shape->Append(_L("Native needle tip"));default_shape->Append(_L("Native cone tip"));default_shape->Append(_L("Native cylinder tip"));default_shape->Append(_L("Native square tip"));default_shape->SetSelection(original_default_shape);
            default_shape->Enable(ready&&metadata_valid&&(!conflict||original_default_shape!=0));default_row->Add(default_shape,1,wxEXPAND|wxRIGHT,FromDIP(6));
            auto* default_apply=new wxButton(&dialog,wxID_ANY,_L("Apply default contact shape"));default_apply->SetName("entropy-sla-default-head-shape-apply");default_apply->Disable();default_row->Add(default_apply,0);
            layout->Add(default_row,0,wxEXPAND|wxALL,FromDIP(8));
            auto* default_hint=new wxStaticText(&dialog,wxID_ANY,_L("Applies on regeneration to actual generated heads, including automatic supports; individually saved settings take precedence. Existing structural edits or unverified contact retain the original tree."));
            default_hint->Wrap(FromDIP(610));layout->Add(default_hint,0,wxEXPAND|wxLEFT|wxRIGHT,FromDIP(8));
            default_shape->Bind(wxEVT_CHOICE,[&](wxCommandEvent&){const int wanted=default_shape->GetSelection();default_apply->Enable(ready&&metadata_valid&&(!conflict||wanted==0)&&wanted>=0&&wanted<=4&&wanted!=original_default_shape);});
            if(conflict||!manual||!metadata_valid){
                auto* warning=new wxStaticText(&dialog,wxID_ANY,!metadata_valid?_L("Invalid saved native head width metadata. Clear or repair the individual settings."):
                    conflict?_L("Other stored structural edits share this tree. Individual head rerouting is disabled to protect their geometry."):
                    _L("Only uniquely matched manually saved support contacts can be edited here."));
                warning->Wrap(FromDIP(610));layout->Add(warning,0,wxEXPAND|wxALL,FromDIP(8));
            }
            auto* choice=new wxChoice(&dialog,wxID_ANY);choice->SetName("entropy-sla-head-choice");
            for(size_t i=0;i<contacts.size();++i){
                const auto& h=contacts[i].head;choice->Append(wxString::Format("#%llu | X %.3f  Y %.3f  Z %.3f | %.3f mm",
                    static_cast<unsigned long long>(h.id+1),h.contact.x(),h.contact.y(),h.contact.z(),h.width));
            }
            layout->Add(choice,0,wxEXPAND|wxALL,FromDIP(8));
            auto* actual=new wxStaticText(&dialog,wxID_ANY,wxEmptyString);actual->SetName("entropy-sla-head-actual");
            layout->Add(actual,0,wxEXPAND|wxALL,FromDIP(8));
            auto* fields=new wxBoxSizer(wxHORIZONTAL);
            fields->Add(new wxStaticText(&dialog,wxID_ANY,_L("Head connecting width")+" (mm)"),0,wxALIGN_CENTER_VERTICAL|wxRIGHT,FromDIP(8));
            auto* width=new wxTextCtrl(&dialog,wxID_ANY,wxEmptyString,wxDefaultPosition,FromDIP(wxSize(100,-1)));width->SetName("entropy-sla-head-width");fields->Add(width,0);
            fields->Add(new wxStaticText(&dialog,wxID_ANY,_L("Native contact tip shape")),0,wxALIGN_CENTER_VERTICAL|wxLEFT|wxRIGHT,FromDIP(8));
            auto* tip_shape=new wxChoice(&dialog,wxID_ANY);tip_shape->SetName("entropy-sla-head-tip-shape");
            tip_shape->Append(_L("Native round tip"));tip_shape->Append(_L("Native needle tip"));tip_shape->Append(_L("Native cone tip"));tip_shape->Append(_L("Native cylinder tip"));tip_shape->Append(_L("Native square tip"));tip_shape->SetSelection(0);fields->Add(tip_shape,1,wxEXPAND);
            layout->Add(fields,0,wxEXPAND|wxALL,FromDIP(8));
            auto* profile=new wxFlexGridSizer(2,2,FromDIP(6),FromDIP(8));profile->AddGrowableCol(1);
            profile->Add(new wxStaticText(&dialog,wxID_ANY,_L("Lower connecting diameter (mm, 0 automatic)")),0,wxALIGN_CENTER_VERTICAL);
            auto* connector_lower=new wxSpinCtrlDouble(&dialog,wxID_ANY,"0",wxDefaultPosition,FromDIP(wxSize(100,-1)),wxSP_ARROW_KEYS,0.,10.,0.,.05);connector_lower->SetDigits(3);connector_lower->SetName("entropy-sla-head-connector-lower");profile->Add(connector_lower,1,wxEXPAND);
            profile->Add(new wxStaticText(&dialog,wxID_ANY,_L("Upper connecting diameter (mm, 0 automatic)")),0,wxALIGN_CENTER_VERTICAL);
            auto* connector_upper=new wxSpinCtrlDouble(&dialog,wxID_ANY,"0",wxDefaultPosition,FromDIP(wxSize(100,-1)),wxSP_ARROW_KEYS,0.,10.,0.,.05);connector_upper->SetDigits(3);connector_upper->SetName("entropy-sla-head-connector-upper");profile->Add(connector_upper,1,wxEXPAND);
            layout->Add(profile,0,wxEXPAND|wxALL,FromDIP(8));
            auto* preview=new wxStaticText(&dialog,wxID_ANY,wxEmptyString);preview->SetName("entropy-sla-head-width-preview");layout->Add(preview,0,wxEXPAND|wxALL,FromDIP(8));
            auto* row=new wxBoxSizer(wxHORIZONTAL);
            auto* apply=new wxButton(&dialog,wxID_ANY,_L("Apply selected head width"));apply->SetName("entropy-sla-head-width-apply");
            auto* restore=new wxButton(&dialog,wxID_ANY,_L("Restore selected head width"));restore->SetName("entropy-sla-head-width-restore");
            auto* restore_all=new wxButton(&dialog,wxID_ANY,_L("Restore all head widths"));restore_all->SetName("entropy-sla-head-width-restore-all");
            row->Add(apply,0,wxALL,FromDIP(3));row->Add(restore,0,wxALL,FromDIP(3));row->Add(restore_all,0,wxALL,FromDIP(3));
            row->AddStretchSpacer();row->Add(new wxButton(&dialog,wxID_CANCEL,_L("Cancel")),0,wxALL,FromDIP(3));layout->Add(row,0,wxEXPAND|wxALL,FromDIP(5));
            const auto selected=[&]()->const Choice*{const int i=choice->GetSelection();return i>=0&&size_t(i)<contacts.size()?&contacts[size_t(i)]:nullptr;};
            auto* visual=new resin_ui::ToolDiagram(&dialog,"head-width",[&]{
                if(!selected())return std::vector<double>{};
                return std::vector<double>{resin_ui::read_numeric(width),connector_lower->GetValue(),connector_upper->GetValue(),double(tip_shape->GetSelection())};
            });
            layout->Insert(layout->GetItemCount()-1,visual,0,wxALIGN_CENTER_HORIZONTAL|wxALL,FromDIP(5));
            const auto stored_width=[&](const Vec3d& local)->const sla::HeadWidthRequest*{
                for(const auto& r:requests)if((r.contact-local).norm()<.005)return &r;return nullptr;
            };
            auto update=[&](){
                visual->refresh();const auto* c=selected();const bool editable=c&&ready&&manual&&metadata_valid&&!conflict;
                width->Enable(editable);tip_shape->Enable(editable);connector_lower->Enable(editable);connector_upper->Enable(editable);restore_all->Enable(!original.empty());
                restore->Enable(c&&metadata_valid&&stored_width(c->local));
                double w=0.;const bool valid=width->GetValue().ToDouble(&w)&&std::isfinite(w)&&w>=0.&&w<=5.;
                const auto* saved=c?stored_width(c->local):nullptr;
                const double lower=connector_lower->GetValue(),upper=connector_upper->GetValue();
                const bool profile_valid=c&&(lower==0.||(lower>=.1&&lower<=1.5*c->head.connector_lower_max+1.e-6))&&(upper==0.||(upper>=.1&&upper<=1.5*c->head.connector_upper_max+1.e-6));
                apply->Enable(editable&&valid&&profile_valid&&(std::abs(w-(saved&&saved->width>=0.?saved->width:c->head.width))>1e-6||tip_shape->GetSelection()!=(saved?saved->tip_shape:c->head.tip_shape)||
                    std::abs(lower-(saved?saved->connector_lower:0.))>1.e-7||std::abs(upper-(saved?saved->connector_upper:0.))>1.e-7));
                if(c&&valid&&profile_valid)preview->SetLabel(_L("Requested exposed length (preview only)")+wxString::Format(": %.3f mm | ",c->head.front_diameter+c->head.back_diameter+w-c->head.penetration)+
                    _L("Requested connecting diameters")+wxString::Format(": %.3f / %.3f mm",lower>0.?lower:c->head.connector_lower_max,upper>0.?upper:c->head.connector_upper_max));
                else if(c&&valid)preview->SetLabel(_L("Connecting diameter exceeds 150% of nominal."));
                else preview->SetLabel(_L("No valid head width preview."));
            };
            auto load=[&](){
                const auto* c=selected();if(!c){actual->SetLabel(wxEmptyString);width->ChangeValue(wxEmptyString);update();return;}
                const auto& h=c->head;
                actual->SetLabel(_L("Actual generated")+wxString::Format(": Ø %.3f / %.3f mm | ",h.front_diameter,h.back_diameter)+
                    _L("Head connecting width")+wxString::Format(": %.3f mm | ",h.width)+_L("Head penetration")+wxString::Format(": %.3f mm\n",h.penetration)+
                    _L("Actual exposed head length")+wxString::Format(": %.3f mm | ",h.exposed_length)+(h.tip_shape>=0&&h.tip_shape<int(tip_shape->GetCount())?tip_shape->GetString(h.tip_shape):_L("Native round tip"))+"\n"+
                    _L("Actual connecting diameters (nominal)") + wxString::Format(": %.3f / %.3f (%.3f / %.3f) mm",h.connector_lower,h.connector_upper,h.connector_lower_max,h.connector_upper_max));
                const auto* saved=stored_width(c->local);width->ChangeValue(wxString::Format("%.17g",saved&&saved->width>=0.?saved->width:h.width));tip_shape->SetSelection(saved?saved->tip_shape:h.tip_shape);
                connector_lower->SetValue(saved?saved->connector_lower:0.);connector_upper->SetValue(saved?saved->connector_upper:0.);update();
            };
            choice->Bind(wxEVT_CHOICE,[&](wxCommandEvent&){load();});tip_shape->Bind(wxEVT_CHOICE,[&](wxCommandEvent&){update();});width->Bind(wxEVT_TEXT,[&](wxCommandEvent&){update();});
            connector_lower->Bind(wxEVT_SPINCTRLDOUBLE,[&](wxSpinDoubleEvent&){update();});connector_upper->Bind(wxEVT_SPINCTRLDOUBLE,[&](wxSpinDoubleEvent&){update();});
            connector_lower->Bind(wxEVT_TEXT,[&](wxCommandEvent&){update();});connector_upper->Bind(wxEVT_TEXT,[&](wxCommandEvent&){update();});
            std::optional<std::string> pending;std::optional<int> pending_default;
            default_apply->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){const int wanted=default_shape->GetSelection();if(!ready||!metadata_valid||(conflict&&wanted!=0)||wanted<0||wanted>4||wanted==original_default_shape)return;
                pending_default=wanted;dialog.EndModal(wxID_OK);});
            auto finish=[&](std::vector<sla::HeadWidthRequest> next){
                const auto encoded=sla::serialize_head_width_requests(next);
                if((!next.empty()&&encoded.empty())||encoded==original)return;
                pending=encoded;dialog.EndModal(wxID_OK);
            };
            apply->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){
                const auto* c=selected();double w=0.;
                if(!c||!ready||!manual||!metadata_valid||conflict||!width->GetValue().ToDouble(&w)||!std::isfinite(w)||w<0.||w>5.)return;
                auto next=requests;const auto* previous=stored_width(c->local);
                const bool explicit_round=original_default_shape!=0&&tip_shape->GetSelection()==0;
                const std::optional<double> requested_width=(previous&&previous->width>=0.)||std::abs(w-c->head.width)>1e-6||explicit_round?std::optional<double>{w}:std::nullopt;
                const double lower=connector_lower->GetValue(),upper=connector_upper->GetValue();
                if((lower>0.&&lower>1.5*c->head.connector_lower_max+1.e-6)||(upper>0.&&upper>1.5*c->head.connector_upper_max+1.e-6))return;
                if(sla::edit_head_width_request(next,c->local,requested_width)&&sla::edit_head_shape_request(next,c->local,tip_shape->GetSelection())&&sla::edit_head_connector_request(next,c->local,lower,upper))finish(std::move(next));
            });
            restore->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){const auto* c=selected();if(!c||!metadata_valid)return;auto next=requests;
                if(sla::edit_head_width_request(next,c->local,std::nullopt)&&sla::edit_head_shape_request(next,c->local,0)&&sla::edit_head_connector_request(next,c->local,0.,0.))finish(std::move(next));
            });
            restore_all->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){if(!original.empty())finish({});});
            if(choice->GetCount())choice->SetSelection(0);load();
            dialog.SetSizerAndFit(layout);dialog.CentreOnParent();
            if(resin_ui::show_dialog(dialog)!=wxID_OK||(!pending&&!pending_default)||!points_ready()||!m_plater->get_selection().is_single_full_instance()||
                m_plater->get_selection().get_object_idx()!=oi||m_plater->get_selection().get_instance_idx()!=ii||size_t(oi)>=objects.size()||
                !(objects[size_t(oi)]->id()==id)||objects[size_t(oi)]->instances.size()!=1||objects[size_t(oi)]->instances.front()->id().id!=instance)return;
            object=objects[size_t(oi)];const auto* current=object->config.get().option<ConfigOptionString>("support_manual_head_widths");
            if((current?current->value:std::string{})!=original)return;
            if(ready){
                const auto* now=m_plater->sla_print().get_print_object_by_model_object_id(id);
                if(!now||!now->is_step_done(slaposSupportTree)||now->step_state_with_timestamp(slaposSupportTree).timestamp!=stamp||
                   now->config().support_native_head_shape.getInt()!=original_default_shape)return;
            }else if(pending_default||!pending||!pending->empty())return;
            if(pending_default){
                m_plater->take_snapshot("Edit SLA default native contact head shape");
                object->config.set_key_value("support_native_head_shape",new ConfigOptionInt(*pending_default));m_plater->reslice_SLA_supports(*object);return;
            }
            if(!pending)return;
            m_plater->take_snapshot("Edit SLA individual native head widths");
            object->config.set_key_value("support_manual_head_widths",new ConfigOptionString(*pending));m_plater->reslice_SLA_supports(*object);
        });
        auto* contact_classes=new wxButton(groups[SupportParameters],wxID_ANY,_L("Support contact categories"));
        contact_classes->SetName("entropy-sla-contact-classes");
        add_tool(contact_classes,SupportParameters,"contacts");
        contact_classes->Bind(wxEVT_UPDATE_UI,[this,contact_classes,workspace,points_ready](wxUpdateUIEvent& e){
            const bool visible=m_plater&&m_plater->printer_technology()==ptSLA;
            if(contact_classes->IsShown()!=visible){contact_classes->Show(visible);workspace->Layout();workspace->FitInside();}
            e.Enable(points_ready()&&m_plater->get_selection().is_from_single_instance());
        });
        contact_classes->Bind(wxEVT_BUTTON,[this,points_ready](wxCommandEvent&){
            if(!points_ready()||!m_plater->get_selection().is_from_single_instance())return;
            auto* canvas=m_plater->get_view3D_canvas3D();if(!canvas)return;
            auto& selection=m_plater->get_selection();
            const int oi=selection.get_object_idx(),ii=selection.get_instance_idx();
            auto& objects=m_plater->model().objects;
            if(oi<0||ii<0||size_t(oi)>=objects.size()||size_t(ii)>=objects[size_t(oi)]->instances.size())return;
            const auto* object=objects[size_t(oi)];const auto id=object->id();
            const size_t instance_id=object->instances[size_t(ii)]->id().id;
            const auto* printed=m_plater->sla_print().get_print_object_by_model_object_id(id);
            if(!printed||!printed->is_step_done(slaposSupportPoints)||!printed->config().supports_enable.getBool()){
                wxMessageBox(_L("Generate supports before editing support points."),_L("Support contact categories"),wxOK|wxICON_INFORMATION,this);return;
            }
            const auto& actual=printed->get_support_points();
            if(actual.empty()||actual.size()>5000){
                wxMessageBox(actual.empty()?_L("No support contacts to display."):_L("Contact class display is limited to 5,000 actual contacts."),_L("Support contact categories"),wxOK|wxICON_INFORMATION,this);return;
            }
            const size_t stamp=printed->step_state_with_timestamp(slaposSupportPoints).timestamp;
            const auto counts=sla::contact_class_counts(actual);
            std::array<Pointf3s,2> positions;
            for(const auto& p:actual)positions[size_t(sla::contact_class(p))].emplace_back(p.pos.cast<double>());
            const unsigned mask=canvas->sla_contact_class_mask(id.id,instance_id);
            wxDialog dialog(this,wxID_ANY,_L("Support contact categories"));dialog.SetName("entropy-sla-contact-classes-dialog");
            auto* layout=new wxBoxSizer(wxVERTICAL);
            auto* island=new wxCheckBox(&dialog,wxID_ANY,_L("Orange: native island flag")+wxString::Format(" (%llu)",static_cast<unsigned long long>(counts[0])));
            island->SetName("entropy-sla-category-island-eye");island->SetValue(!mask||(mask&1));layout->Add(island,0,wxEXPAND|wxALL,FromDIP(8));
            auto* other=new wxCheckBox(&dialog,wxID_ANY,_L("Blue: other / unclassified")+wxString::Format(" (%llu)",static_cast<unsigned long long>(counts[1])));
            other->SetName("entropy-sla-category-other-eye");other->SetValue(!mask||(mask&2));layout->Add(other,0,wxEXPAND|wxALL,FromDIP(8));
            auto* note=new wxStaticText(&dialog,wxID_ANY,_L("Shows actual contact markers through the model, not support solids. Native data has an island flag only; other contacts are not classified as overhang, stabilization or reinforcement. Hiding markers never deletes supports."));
            note->Wrap(FromDIP(460));layout->Add(note,0,wxEXPAND|wxALL,FromDIP(8));
            layout->Add(dialog.CreateSeparatedButtonSizer(wxOK|wxCANCEL),0,wxEXPAND|wxALL,FromDIP(8));dialog.SetSizerAndFit(layout);dialog.CentreOnParent();
            if(resin_ui::show_dialog(dialog)!=wxID_OK||!points_ready())return;
            if(!selection.is_from_single_instance()||selection.get_object_idx()!=oi||selection.get_instance_idx()!=ii||
                size_t(oi)>=objects.size()||!(objects[size_t(oi)]->id()==id)||size_t(ii)>=objects[size_t(oi)]->instances.size()||
                objects[size_t(oi)]->instances[size_t(ii)]->id().id!=instance_id)return;
            const auto* now=m_plater->sla_print().get_print_object_by_model_object_id(id);
            if(!now||!now->is_step_done(slaposSupportPoints)||now->step_state_with_timestamp(slaposSupportPoints).timestamp!=stamp)return;
            const unsigned requested=(island->GetValue()?1u:0u)|(other->GetValue()?2u:0u);
            if(requested)canvas->set_sla_contact_class_markers(id.id,instance_id,stamp,std::move(positions),requested);
            else canvas->clear_sla_contact_class_markers();
        });
        auto* solid_classes=new wxButton(groups[SupportParameters],wxID_ANY,_L("Support solid categories"));
        solid_classes->SetName("entropy-sla-solid-classes");add_tool(solid_classes,SupportParameters,"solid");
        solid_classes->Bind(wxEVT_UPDATE_UI,[this,solid_classes,workspace,points_ready](wxUpdateUIEvent& e){
            const bool visible=m_plater&&m_plater->printer_technology()==ptSLA;
            if(solid_classes->IsShown()!=visible){solid_classes->Show(visible);workspace->Layout();workspace->FitInside();}
            e.Enable(points_ready()&&m_plater->get_selection().is_from_single_instance()&&m_plater->get_view3D_canvas3D()->get_gizmos_manager().get_current()==nullptr);
        });
        solid_classes->Bind(wxEVT_BUTTON,[this,points_ready](wxCommandEvent&){
            if(!points_ready()||!m_plater->get_selection().is_from_single_instance())return;
            auto* canvas=m_plater->get_view3D_canvas3D();if(!canvas||canvas->get_gizmos_manager().get_current()!=nullptr)return;
            const int oi=m_plater->get_selection().get_object_idx(),ii=m_plater->get_selection().get_instance_idx();
            const auto& objects=m_plater->model().objects;
            if(oi<0||ii<0||size_t(oi)>=objects.size()||size_t(ii)>=objects[size_t(oi)]->instances.size())return;
            const auto id=objects[size_t(oi)]->id();const size_t instance_id=objects[size_t(oi)]->instances[size_t(ii)]->id().id;
            const auto* printed=m_plater->sla_print().get_print_object_by_model_object_id(id);
            if(!printed||!printed->is_step_done(slaposSupportTree)||printed->support_mesh().empty()){
                wxMessageBox(_L("Generate supports before editing support points."),_L("Support solid categories"),wxOK|wxICON_INFORMATION,this);return;
            }
            const size_t stamp=printed->step_state_with_timestamp(slaposSupportTree).timestamp;
            sla::SupportSolidDisplay display;{wxBusyCursor busy;display=printed->support_solid_display();}
            if(!display.complete_match){
                wxMessageBox(display.limited?_L("Support solid category display exceeded the bounded mesh limit."):_L("Support solid triangle partition could not be verified; original support display is retained."),_L("Support solid categories"),wxOK|wxICON_WARNING,this);return;
            }
            const auto current_mask=canvas->sla_solid_display_mask(id.id,instance_id);
            wxDialog dialog(this,wxID_ANY,_L("Support solid categories"));dialog.SetName("entropy-sla-solid-classes-dialog");
            auto* layout=new wxBoxSizer(wxVERTICAL);
            auto* note=new wxStaticText(&dialog,wxID_ANY,_L("Displays the actual completed native support triangles by structural type on the selected instance only. Not inferred old contact provenance. Hiding parts changes only display, not support geometry, pad or slicing. Restore the original view to edit supports."));
            note->Wrap(FromDIP(480));layout->Add(note,0,wxEXPAND|wxALL,FromDIP(8));
            const std::array<wxString,9> names={_L("Contact heads"),_L("Vertical pillars"),_L("Straight bridges"),_L("Automatic crossbraces"),_L("Manual crossbraces"),_L("Tapered members"),_L("Junctions"),_L("Pillar bases"),_L("Model anchors")};
            const std::array<wxColour,9> colors={wxColour(255,166,46),wxColour(38,179,255),wxColour(77,217,128),wxColour(230,89,51),wxColour(219,84,242),wxColour(64,217,230),wxColour(230,204,38),wxColour(140,166,217),wxColour(242,112,166)};
            std::array<wxCheckBox*,9> choices{};
            for(size_t bin=0;bin<choices.size();++bin){
                auto* row=new wxBoxSizer(wxHORIZONTAL);auto* swatch=new wxPanel(&dialog,wxID_ANY,wxDefaultPosition,FromDIP(wxSize(15,15)));
                swatch->SetMinSize(FromDIP(wxSize(15,15)));swatch->SetBackgroundColour(colors[bin]);row->Add(swatch,0,wxALIGN_CENTER_VERTICAL|wxRIGHT,FromDIP(7));
                choices[bin]=new wxCheckBox(&dialog,wxID_ANY,names[bin]+wxString::Format(" (%llu)",static_cast<unsigned long long>(display.components[bin])));
                choices[bin]->SetName(wxString::Format("entropy-sla-solid-class-%d",int(bin)));
                choices[bin]->SetValue((current_mask.value_or(511u)&(1u<<bin))!=0);choices[bin]->Enable(display.components[bin]>0);
                row->Add(choices[bin],1,wxALIGN_CENTER_VERTICAL);
                row->Add(new wxStaticText(&dialog,wxID_ANY,wxString::Format("%llu ",static_cast<unsigned long long>(display.meshes[bin].indices.size()))+_L("Triangles")),0,wxALIGN_CENTER_VERTICAL);
                layout->Add(row,0,wxEXPAND|wxLEFT|wxRIGHT|wxBOTTOM,FromDIP(5));
            }
            layout->Add(new wxStaticText(&dialog,wxID_ANY,_L("Actual support triangles")+wxString::Format(": %llu / %llu",static_cast<unsigned long long>(display.group_faces),static_cast<unsigned long long>(display.source_faces))),0,wxEXPAND|wxALL,FromDIP(8));
            auto* row=new wxBoxSizer(wxHORIZONTAL);auto* restore=new wxButton(&dialog,wxID_RESET,_L("Restore original support display"));restore->SetName("entropy-sla-solid-restore");
            restore->Enable(current_mask.has_value());restore->Bind(wxEVT_BUTTON,[&dialog](wxCommandEvent&){dialog.EndModal(wxID_RESET);});
            row->Add(restore,0,wxALL,FromDIP(4));row->AddStretchSpacer();row->Add(new wxButton(&dialog,wxID_OK,_L("Apply display")),0,wxALL,FromDIP(4));row->Add(new wxButton(&dialog,wxID_CANCEL,_L("Cancel")),0,wxALL,FromDIP(4));
            layout->Add(row,0,wxEXPAND|wxALL,FromDIP(4));dialog.SetSizerAndFit(layout);dialog.CentreOnParent();
            const int result=resin_ui::show_dialog(dialog);if(result==wxID_RESET){canvas->clear_sla_solid_display();return;}
            if(result!=wxID_OK||!points_ready()||!m_plater->get_selection().is_from_single_instance()||
                m_plater->get_selection().get_object_idx()!=oi||m_plater->get_selection().get_instance_idx()!=ii||size_t(oi)>=objects.size()||
                !(objects[size_t(oi)]->id()==id)||size_t(ii)>=objects[size_t(oi)]->instances.size()||objects[size_t(oi)]->instances[size_t(ii)]->id().id!=instance_id)return;
            const auto* now=m_plater->sla_print().get_print_object_by_model_object_id(id);
            if(!now||!now->is_step_done(slaposSupportTree)||now->step_state_with_timestamp(slaposSupportTree).timestamp!=stamp)return;
            unsigned mask=0;for(size_t bin=0;bin<choices.size();++bin)if(choices[bin]->GetValue())mask|=1u<<bin;
            if(!canvas->set_sla_solid_display(id.id,instance_id,stamp,std::move(display.meshes),mask))
                wxMessageBox(_L("Show the original support and leave editing tools before using solid category display."),_L("Support solid categories"),wxOK|wxICON_WARNING,this);
        });
        auto* brush = new wxButton(groups[SupportTools], wxID_ANY, _L("Support brush"));
        brush->SetName("entropy-sla-support-brush");
        brush->SetToolTip(_L("Configure the paint or erase brush, then hold Ctrl+Alt and drag on a selected resin model. Release to apply one undoable stroke; Esc cancels."));
        add_tool(brush,SupportTools,"brush");
        brush->Bind(wxEVT_UPDATE_UI, [this, brush, workspace, points_ready](wxUpdateUIEvent& evt) {
            const bool visible = m_plater && m_plater->printer_technology() == ptSLA;
            if (brush->IsShown() != visible) { brush->Show(visible); workspace->Layout();workspace->FitInside(); }
            evt.Enable(points_ready());
            if (visible) {
                const auto* canvas = m_plater->get_view3D_canvas3D();
                const int mode = canvas ? canvas->sla_support_brush_mode() : 0;
                const wxString label = mode == 1 ? _L("Support brush: paint") :
                    mode == 2 ? _L("Support brush: erase") : mode == 3 ? _L("Support brush: outline") :
                    mode == 4 ? _L("Support brush: region") : mode == 5 ? _L("Support brush: plane") :
                    mode == 6 ? _L("Support brush: mesh plane") :
                    mode == 7 ? _L("Support brush: curved patch") :
                    mode == 8 ? _L("Support brush: smooth wrap") : _L("Support brush");
                if (brush->GetLabel() != label) { brush->SetLabel(label); workspace->Layout();workspace->FitInside(); }
            }
        });
        brush->Bind(wxEVT_BUTTON, [this, points_ready](wxCommandEvent&) {
            if (!points_ready()) return;
            auto* canvas = m_plater->get_view3D_canvas3D();
            if (!canvas) return;
            wxArrayString modes;
            modes.Add(_L("Disable support brush"));
            modes.Add(_L("Paint support points"));
            modes.Add(_L("Erase visible support points"));
            modes.Add(_L("Place supports along lasso outline"));
            modes.Add(_L("Fill lasso region with supports"));
            modes.Add(_L("Fill connected visible coplanar surface"));
            modes.Add(_L("Fill entire connected mesh plane (including hidden parts)"));
            modes.Add(_L("Fill connected smooth curved patch"));
            modes.Add(_L("Fill full connected smooth surface (360-degree wrap)"));
            wxDialog brush_dialog(this,wxID_ANY,_L("Support brush"),wxDefaultPosition,FromDIP(wxSize(660,430)),wxDEFAULT_DIALOG_STYLE|wxRESIZE_BORDER);
            brush_dialog.SetName("entropy-sla-brush-settings");
            auto* layout=new wxBoxSizer(wxVERTICAL);
            auto* mode_field=new wxChoice(&brush_dialog,wxID_ANY,wxDefaultPosition,wxDefaultSize,modes);
            mode_field->SetName("entropy-sla-brush-settings-mode");mode_field->SetSelection(canvas->sla_support_brush_mode());
            layout->Add(mode_field,0,wxEXPAND|wxALL,FromDIP(8));
            auto* controls=new wxFlexGridSizer(2,FromDIP(8),FromDIP(8));controls->AddGrowableCol(1);
            auto* distance_label=new wxStaticText(&brush_dialog,wxID_ANY,_L("Minimum point spacing (0.2 - 30 mm)"));
            controls->Add(distance_label,0,wxALIGN_CENTER_VERTICAL);
            auto* distance_field=new wxTextCtrl(&brush_dialog,wxID_ANY,wxString::Format("%.2f",canvas->sla_support_brush_distance()));
            distance_field->SetName("entropy-sla-brush-settings-distance");controls->Add(distance_field,1,wxEXPAND);
            controls->Add(new wxStaticText(&brush_dialog,wxID_ANY,_L("Support tip diameter in mm (0.05 - 5.0)")),0,wxALIGN_CENTER_VERTICAL);
            auto* diameter_field=new wxTextCtrl(&brush_dialog,wxID_ANY,wxString::Format("%.3f",canvas->sla_support_brush_tip_diameter()));
            diameter_field->SetName("entropy-sla-brush-settings-diameter");controls->Add(diameter_field,1,wxEXPAND);
            layout->Add(controls,0,wxEXPAND|wxALL,FromDIP(8));
            auto read=[](wxTextCtrl* field){double n=0.;return field->GetValue().ToDouble(&n)?n:std::numeric_limits<double>::quiet_NaN();};
            auto* diagram=new resin_ui::ToolDiagram(&brush_dialog,"brush",[&]{
                return std::vector<double>{double(mode_field->GetSelection()),read(distance_field),read(diameter_field)};
            });
            layout->Add(diagram,0,wxALIGN_CENTER_HORIZONTAL|wxALL,FromDIP(6));
            auto* info=new wxStaticText(&brush_dialog,wxID_ANY,_L("Hold Ctrl+Alt and drag or draw a closed lasso. For plane modes, click a visible facet. Mesh plane mode fills its original edge-connected planar triangles, including parts hidden from the camera. Curved patch mode follows manifold edges with up to 30 degrees between adjacent faces and 60 degrees from the clicked normal, including hidden parts. Review the added contacts.")+"\n"+
                _L("Smooth wrap can reach every connected face through smooth manifold edges without a seed normal limit. It may add contacts on hidden sides, including upper-facing surfaces. Review the generated supports before printing."));
            info->Wrap(FromDIP(610));layout->Add(info,0,wxEXPAND|wxALL,FromDIP(8));
            layout->Add(brush_dialog.CreateSeparatedButtonSizer(wxOK|wxCANCEL),0,wxEXPAND|wxALL,FromDIP(8));
            auto update=[&]{
                const int mode=mode_field->GetSelection();
                distance_label->SetLabel(mode==2?_L("Erase brush radius (0.2 - 30 mm)"):_L("Minimum point spacing (0.2 - 30 mm)"));
                distance_field->Enable(mode>0);diameter_field->Enable(mode>0&&mode!=2);
                const double d=read(distance_field),tip=read(diameter_field);
                const bool valid=mode==0||(mode>=1&&mode<=8&&std::isfinite(d)&&d>=.2&&d<=30.&&
                    (mode==2||(std::isfinite(tip)&&tip>=.05&&tip<=5.)));
                if(auto* ok=brush_dialog.FindWindow(wxID_OK))ok->Enable(valid);
                diagram->refresh();brush_dialog.Layout();
            };
            mode_field->Bind(wxEVT_CHOICE,[&](wxCommandEvent&){update();});
            distance_field->Bind(wxEVT_TEXT,[&](wxCommandEvent&){update();});
            diameter_field->Bind(wxEVT_TEXT,[&](wxCommandEvent&){update();});
            brush_dialog.SetSizerAndFit(layout);brush_dialog.CentreOnParent();update();
            if (resin_ui::show_dialog(brush_dialog)!=wxID_OK || !points_ready() || canvas!=m_plater->get_view3D_canvas3D()) return;
            const int mode=mode_field->GetSelection();
            if(mode==0){canvas->configure_sla_support_brush(0,canvas->sla_support_brush_distance(),canvas->sla_support_brush_tip_diameter());return;}
            const double distance=read(distance_field),diameter=mode==2?canvas->sla_support_brush_tip_diameter():read(diameter_field);
            if(mode<1||mode>8||!std::isfinite(distance)||distance<.2||distance>30.||!std::isfinite(diameter)||diameter<.05||diameter>5.)return;
            canvas->configure_sla_support_brush(mode,distance,diameter);
        });

        // Native resin drain-hole editor. The model stores all holes in local
        // coordinates; the Ctrl+Shift gesture provides real surface picking.
        auto* drains = new wxButton(groups[HollowTools], wxID_ANY, _L("Drain holes"));
        drains->SetName("entropy-sla-drain-holes");
        drains->SetToolTip(_L("Set drain hole size, then Ctrl+Shift+click the model surface. Edit or delete existing holes here."));
        add_tool(drains,HollowTools,"drain");
        drains->Bind(wxEVT_UPDATE_UI, [this, drains, workspace, points_ready](wxUpdateUIEvent& evt) {
            const bool visible = m_plater && m_plater->printer_technology() == ptSLA;
            if (drains->IsShown() != visible) { drains->Show(visible); workspace->Layout();workspace->FitInside(); }
            evt.Enable(points_ready());
        });
        drains->Bind(wxEVT_BUTTON, [this, points_ready](wxCommandEvent&) {
            if (!points_ready()) return;
            const int index = m_plater->get_selection().get_object_idx();
            auto& objects = m_plater->model().objects;
            if (!m_plater->get_selection().is_from_single_object() || index < 0 || size_t(index) >= objects.size()) {
                wxMessageBox(_L("Select one model before editing drain holes."), _L("Drain holes"), wxOK | wxICON_INFORMATION, this);
                return;
            }
            const auto id = objects[size_t(index)]->id();
            const auto original = objects[size_t(index)]->sla_drain_holes;
            auto still_ready = [&]() {
                return points_ready() && m_plater->get_selection().is_from_single_object() &&
                    m_plater->get_selection().get_object_idx() == index && size_t(index) < objects.size() &&
                    objects[size_t(index)]->id() == id && objects[size_t(index)]->sla_drain_holes == original;
            };
            auto* canvas=m_plater->get_view3D_canvas3D();
            if (!canvas) return;
            const int instance=m_plater->get_selection().get_instance_idx();
            int op=0;
            size_t first=0;
            double reorient_angle=canvas->sla_drain_tilt(),reorient_bearing=canvas->sla_drain_azimuth();
            double profile_entry=0.,profile_inner=0.,profile_depth=0.;
            std::vector<bool> selected(original.size(),false);
            if (!original.empty()) {
                // Keep action, hole selection and orientation in one native
                // modal. This avoids nested platform-native choice dialogs
                // and gives the user an immediate editable batch selection.
                wxDialog action(this,wxID_ANY,_L("Drain holes"),wxDefaultPosition,
                    FromDIP(wxSize(600,550)),wxDEFAULT_DIALOG_STYLE|wxRESIZE_BORDER);
                action.SetName("entropy-sla-drain-action");
                auto* layout=new wxBoxSizer(wxVERTICAL);
                wxArrayString actions;
                actions.Add(_L("Configure new drain holes"));
                actions.Add(_L("Resize selected drain holes"));
                actions.Add(_L("Delete selected drain holes"));
                actions.Add(_L("Reorient selected drain holes"));
                actions.Add(_L("Replace selected hole profiles"));
                layout->Add(new wxStaticText(&action,wxID_ANY,_L("Choose the drain hole operation")),0,wxALL,FromDIP(8));
                auto* operation=new wxChoice(&action,wxID_ANY,wxDefaultPosition,wxDefaultSize,actions);
                operation->SetName("entropy-sla-drain-operation");
                operation->SetSelection(0);
                layout->Add(operation,0,wxEXPAND|wxLEFT|wxRIGHT|wxBOTTOM,FromDIP(8));
                layout->Add(new wxStaticText(&action,wxID_ANY,_L("Select drain holes in model coordinates.")),0,wxLEFT|wxRIGHT|wxBOTTOM,FromDIP(8));
                wxArrayString labels;
                for (size_t i=0;i<original.size();++i) {
                    const auto& h=original[i];
                    wxString label=wxString::Format("%u: X %.2f  Y %.2f  Z %.2f  D %.2f > %.2f  H %.2f mm",
                        unsigned(i+1),double(h.pos.x()),double(h.pos.y()),double(h.pos.z()),
                        double(h.radius*2),double(h.inner_radius()*2),double(h.height));
                    if(h.polygon_sides)label+=" | "+_L("Polygon sides")+wxString::Format(": %u",h.polygon_sides)+" | "+_L("Saved local vertex rotation")+wxString::Format(": %.2f",double(h.polygon_rotation_deg));
                    labels.Add(label);
                }
                auto* holes=new wxCheckListBox(&action,wxID_ANY,wxDefaultPosition,FromDIP(wxSize(490,130)),labels);
                holes->SetName("entropy-sla-drain-select");
                layout->Add(holes,1,wxEXPAND|wxLEFT|wxRIGHT|wxBOTTOM,FromDIP(8));
                auto* fields=new wxFlexGridSizer(2,FromDIP(6),FromDIP(8));
                fields->AddGrowableCol(1,1);
                auto field=[&](const wxString& label,const wxString& name,double value) {
                    fields->Add(new wxStaticText(&action,wxID_ANY,label),0,wxALIGN_CENTER_VERTICAL);
                    auto* input=new wxTextCtrl(&action,wxID_ANY,wxString::Format("%.2f",value));
                    input->SetName(name);
                    fields->Add(input,1,wxEXPAND);
                    return input;
                };
                auto* tilt=field(_L("Tilt from inward normal (0 - 60 degrees)"),"entropy-sla-reorient-tilt",reorient_angle);
                auto* az=field(_L("Azimuth (0 - 360 degrees)"),"entropy-sla-reorient-azimuth",reorient_bearing);
                auto* profile_dia=field(_L("Drain hole diameter in mm (0.5 - 30)"),"entropy-sla-profile-entry",original.front().radius*2.);
                auto* profile_end=field(_L("Inner diameter (0 = cylindrical)"),"entropy-sla-profile-inner",original.front().end_radius*2.);
                auto* profile_dep=field(_L("Drain hole depth in mm (0.5 - 100)"),"entropy-sla-profile-depth",original.front().height);
                layout->Add(fields,0,wxEXPAND|wxALL,FromDIP(8));
                auto* hint=new wxStaticText(&action,wxID_ANY,_L("Each selected hole uses its original surface normal; azimuth follows projected scene X. Positions and dimensions stay unchanged. Object-level changes affect all copies."));
                hint->Wrap(FromDIP(510));
                layout->Add(hint,0,wxEXPAND|wxLEFT|wxRIGHT|wxBOTTOM,FromDIP(8));
                auto* profile_hint=new wxStaticText(&action,wxID_ANY,_L("Profile replacement sets the same manual entry, inner diameter and depth for all checked holes, preserving anchors and axes. Tapers require verified outer cap clearance. Zero inner diameter restores a cylinder. Recheck through holes after changing their depth."));
                profile_hint->Wrap(FromDIP(550));
                layout->Add(profile_hint,0,wxEXPAND|wxLEFT|wxRIGHT|wxBOTTOM,FromDIP(8));
                layout->Add(action.CreateButtonSizer(wxOK|wxCANCEL),0,wxEXPAND|wxALL,FromDIP(8));
                action.SetSizer(layout);
                auto refresh=[operation,holes,tilt,az,profile_dia,profile_end,profile_dep,hint,profile_hint,&action] {
                    const int mode=operation->GetSelection();
                    holes->Enable(mode>0);
                    tilt->Enable(mode==3);
                    az->Enable(mode==3);
                    profile_dia->Enable(mode==4);
                    profile_end->Enable(mode==4);
                    profile_dep->Enable(mode==4);
                    hint->Show(mode!=4);
                    profile_hint->Show(mode==4);
                    action.Layout();
                    bool any=false;
                    for (unsigned i=0;i<holes->GetCount();++i) any|=holes->IsChecked(i);
                    if (auto* ok=action.FindWindow(wxID_OK)) ok->Enable(mode==0 || (mode>0 && any));
                };
                operation->Bind(wxEVT_CHOICE,[refresh](wxCommandEvent&){refresh();});
                holes->Bind(wxEVT_CHECKLISTBOX,[refresh](wxCommandEvent&){refresh();});
                refresh();
                action.CentreOnParent();
                BOOST_LOG_TRIVIAL(info) << "SLA drain edit: opened combined operation dialog, holes=" << original.size();
                if (resin_ui::show_dialog(action)!=wxID_OK || !still_ready()) return;
                op=operation->GetSelection();
                if (op<0 || op>4) return;
                if (op>0) {
                    bool any=false;
                    for (size_t i=0;i<original.size();++i) if (holes->IsChecked(unsigned(i))) {
                        if (!any) first=i;
                        any=true; selected[i]=true;
                    }
                    if (!any) return;
                }
                if (op==3 && (!tilt->GetValue().ToDouble(&reorient_angle) || !az->GetValue().ToDouble(&reorient_bearing) ||
                    !std::isfinite(reorient_angle) || reorient_angle<0. || reorient_angle>60. ||
                    !std::isfinite(reorient_bearing) || reorient_bearing<0. || reorient_bearing>360.)) {
                    wxMessageBox(_L("Drain hole dimensions or surface direction are invalid."),_L("Drain holes"),wxOK|wxICON_WARNING,this);
                    return;
                }
                if(op==4 && (!profile_dia->GetValue().ToDouble(&profile_entry) ||
                    !profile_end->GetValue().ToDouble(&profile_inner) ||
                    !profile_dep->GetValue().ToDouble(&profile_depth))) {
                    wxMessageBox(_L("Drain hole dimensions or surface direction are invalid."),_L("Drain holes"),wxOK|wxICON_WARNING,this);
                    return;
                }
                BOOST_LOG_TRIVIAL(info) << "SLA drain edit: accepted combined operation=" << op;
            }
            if (!still_ready() || canvas!=m_plater->get_view3D_canvas3D()) return;
            if (op==0) {
                wxDialog config(this,wxID_ANY,_L("Configure new drain holes"),wxDefaultPosition,
                    FromDIP(wxSize(570,650)),wxDEFAULT_DIALOG_STYLE|wxRESIZE_BORDER);
                config.SetName("entropy-sla-drain-config");
                auto* outer=new wxBoxSizer(wxVERTICAL);
                auto* body=new wxScrolledWindow(&config,wxID_ANY,wxDefaultPosition,wxDefaultSize,wxVSCROLL|wxTAB_TRAVERSAL|wxBORDER_NONE);
                body->SetScrollRate(0,FromDIP(10));
                auto* layout=new wxBoxSizer(wxVERTICAL);
                auto* fields=new wxFlexGridSizer(2,FromDIP(6),FromDIP(8));
                fields->AddGrowableCol(1,1);
                auto field=[&](const wxString& label,const wxString& name,double value) {
                    fields->Add(new wxStaticText(body,wxID_ANY,label),0,wxALIGN_CENTER_VERTICAL);
                    auto* input=new wxTextCtrl(body,wxID_ANY,wxString::Format("%.2f",value));
                    input->SetName(name);
                    fields->Add(input,1,wxEXPAND);
                    return input;
                };
                auto* dia=field(_L("Drain hole diameter in mm (0.5 - 30)"),"entropy-sla-drain-diameter",canvas->sla_drain_diameter());
                auto* dep=field(_L("Drain hole depth in mm (0.5 - 100)"),"entropy-sla-drain-depth",canvas->sla_drain_depth());
                auto* end_dia=field(_L("Inner diameter (0 = cylindrical)"),"entropy-sla-drain-end-diameter",canvas->sla_drain_end_diameter());
                auto* tilt=field(_L("Tilt from inward normal (0 - 60 degrees)"),"entropy-sla-drain-tilt",canvas->sla_drain_tilt());
                auto* az=field(_L("Azimuth (0 - 360 degrees)"),"entropy-sla-drain-azimuth",canvas->sla_drain_azimuth());
                fields->Add(new wxStaticText(body,wxID_ANY,_L("Drain direction mode")),0,wxALIGN_CENTER_VERTICAL);
                wxArrayString axis_modes;axis_modes.Add(_L("Relative inward tilt and azimuth"));axis_modes.Add(_L("Inward normal with world X/Y tilt"));
                axis_modes.Add(_L("World -Z with X/Y tilt"));axis_modes.Add(_L("World +Z with X/Y tilt"));
                auto* axis_mode=new wxChoice(body,wxID_ANY,wxDefaultPosition,wxDefaultSize,axis_modes);
                axis_mode->SetName("entropy-sla-drain-axis-mode");axis_mode->SetSelection(canvas->sla_drain_direction_mode());fields->Add(axis_mode,1,wxEXPAND);
                auto* world_x=field(_L("World X tilt (-80 to 80 degrees)"),"entropy-sla-drain-world-x",canvas->sla_drain_world_x());
                auto* world_y=field(_L("World Y tilt (-80 to 80 degrees)"),"entropy-sla-drain-world-y",canvas->sla_drain_world_y());
                auto update_directions=[axis_mode,tilt,az,world_x,world_y]{const bool relative=axis_mode->GetSelection()==0;tilt->Enable(relative);az->Enable(relative);world_x->Enable(!relative);world_y->Enable(!relative);};
                axis_mode->Bind(wxEVT_CHOICE,[update_directions](wxCommandEvent&){update_directions();});update_directions();
                auto* sides=field(_L("Polygon sides (0 = legacy round, 6 - 96)"),"entropy-sla-drain-polygon-sides",canvas->sla_drain_polygon_sides());
                auto* rotation=field(_L("Polygon rotation (-360 to 360 degrees)"),"entropy-sla-drain-polygon-rotation",canvas->sla_drain_polygon_rotation());
                layout->Add(fields,0,wxEXPAND|wxALL,FromDIP(10));
                auto* world_hint=new wxStaticText(body,wxID_ANY,_L("World X/Y rotations follow the original software's XYZ Euler order. The actual selected surface must allow the requested axis within 60 degrees of its inward normal; invalid surface directions are rejected, not silently redirected."));
                world_hint->Wrap(FromDIP(450));layout->Add(world_hint,0,wxEXPAND|wxLEFT|wxRIGHT|wxBOTTOM,FromDIP(10));
                auto* polygon_hint=new wxStaticText(body,wxID_ANY,_L("A custom polygon uses its circumcircle diameter and an axis-relative vertex rotation. The actual cutter geometry and saved hole use this shape. Legacy round holes remain unchanged."));
                polygon_hint->Wrap(FromDIP(450));layout->Add(polygon_hint,0,wxEXPAND|wxLEFT|wxRIGHT|wxBOTTOM,FromDIP(10));
                auto* compat_hint=new wxStaticText(body,wxID_ANY,_L("Projects containing a custom polygon hole use newer drain metadata. Save as a new project and keep the original. Do not reopen and resave that project with a build older than Build 213; ordinary holes in the same metadata group may also be lost."));
                compat_hint->Wrap(FromDIP(450));layout->Add(compat_hint,0,wxEXPAND|wxLEFT|wxRIGHT|wxBOTTOM,FromDIP(10));
                auto* through=new wxCheckBox(body,wxID_ANY,_L("Automatically drill through selected model (up to 100 mm)"));
                through->SetName("entropy-sla-drain-through");
                through->SetValue(canvas->sla_drain_through());
                dep->Enable(!through->GetValue());
                // Automatic mode computes the physical depth at the clicked
                // surface. The requested inner diameter remains independent.
                end_dia->Enable(true);
                through->Bind(wxEVT_CHECKBOX,[dep,through](wxCommandEvent&){
                    dep->Enable(!through->GetValue());
                });
                layout->Add(through,0,wxEXPAND|wxLEFT|wxRIGHT|wxBOTTOM,FromDIP(10));
                auto* drain_diagram=new resin_ui::ToolDiagram(body,"drain",[&]{
                    double entry=0.,inner=0.,depth=0.,angle=0.;
                    const bool relative=axis_mode->GetSelection()==0,automatic=through->GetValue();
                    if(!dia->GetValue().ToDouble(&entry)||!end_dia->GetValue().ToDouble(&inner)||
                       (!automatic&&!dep->GetValue().ToDouble(&depth))||(relative&&!tilt->GetValue().ToDouble(&angle)))return std::vector<double>{};
                    if(inner==0.)inner=entry;
                    return std::vector<double>{entry,inner,depth,angle,automatic?1.:0.,relative?1.:0.};
                });
                layout->Add(drain_diagram,0,wxALIGN_CENTER_HORIZONTAL|wxALL,FromDIP(5));
                for(auto* field:{dia,end_dia,dep,tilt})field->Bind(wxEVT_TEXT,[&](wxCommandEvent&){drain_diagram->refresh();});
                through->Bind(wxEVT_CHECKBOX,[&](wxCommandEvent& e){drain_diagram->refresh();e.Skip();});
                axis_mode->Bind(wxEVT_CHOICE,[&](wxCommandEvent& e){drain_diagram->refresh();e.Skip();});
                auto* through_hint=new wxStaticText(body,wxID_ANY,_L("Automatic depth is calculated at the clicked original surface using the conservative entry-diameter envelope. A taper may pass through multiple shells; its inner diameter is at the calculated far cap. All copies share the saved depth; check the resulting slice."));
                through_hint->Wrap(FromDIP(420));
                layout->Add(through_hint,0,wxEXPAND|wxLEFT|wxRIGHT|wxBOTTOM,FromDIP(10));
                auto* taper_hint=new wxStaticText(body,wxID_ANY,_L("Tapered holes narrow inward (inner diameter at least 0.5 mm, slope at most 45 degrees). Manual and automatic depth support safe tilt. Automatic mode verifies the tapered outer cap using calculated depth. Older versions cannot preserve tapered hole metadata."));
                taper_hint->Wrap(FromDIP(450));layout->Add(taper_hint,0,wxEXPAND|wxLEFT|wxRIGHT|wxBOTTOM,FromDIP(10));
                auto* hint=new wxStaticText(body,wxID_ANY,_L("Azimuth zero follows projected scene X (scene Y when parallel to the surface normal). Hold Ctrl+Shift and click to place the configured hole."));
                hint->Wrap(FromDIP(410));
                layout->Add(hint,0,wxEXPAND|wxLEFT|wxRIGHT|wxBOTTOM,FromDIP(10));
                body->SetSizer(layout);body->FitInside();
                outer->Add(body,1,wxEXPAND|wxALL,FromDIP(4));
                outer->Add(config.CreateButtonSizer(wxOK|wxCANCEL),0,wxEXPAND|wxALL,FromDIP(10));
                config.SetSizer(outer);config.SetMinSize(FromDIP(wxSize(470,420)));
                config.Layout();config.CentreOnParent();
                if (resin_ui::show_dialog(config)!=wxID_OK || !still_ready()) return;
                const int direction_mode=axis_mode->GetSelection();
                double wx_angle=canvas->sla_drain_world_x(),wy_angle=canvas->sla_drain_world_y();
                double diameter=0.,depth=canvas->sla_drain_depth(),angle=0.,bearing=0.,inner=0.,polygon_sides=0.,polygon_rotation=0.;
                if (!dia->GetValue().ToDouble(&diameter) || (!through->GetValue() && !dep->GetValue().ToDouble(&depth)) ||
                    !tilt->GetValue().ToDouble(&angle) || !az->GetValue().ToDouble(&bearing) ||
                    !end_dia->GetValue().ToDouble(&inner) ||
                    !std::isfinite(diameter) || diameter<0.5 || diameter>30. ||
                    !std::isfinite(depth) || depth<0.5 || depth>100. ||
                    !std::isfinite(angle) || angle<0. || angle>60. ||
                    !std::isfinite(bearing) || bearing<0. || bearing>360.) {
                    wxMessageBox(_L("Drain hole dimensions or surface direction are invalid."),_L("Drain holes"),wxOK|wxICON_WARNING,this);
                    return;
                }
                if (!std::isfinite(inner) || inner<0. || (inner>0. &&
                    (inner<.5 || inner>diameter || (!through->GetValue() &&
                     ((diameter-inner)*.5>depth || (inner<diameter &&
                      direction_mode==0&&!sla::tapered_drain_cap_extension(diameter*.5,inner*.5,depth,std::cos(angle*0.017453292519943295)))))))) {
                    wxMessageBox(_L("Invalid tapered hole or outer cap clearance. Reduce the tilt or taper and use a valid inner diameter."),_L("Drain holes"),wxOK|wxICON_WARNING,this);
                    return;
                }
                if(direction_mode<0||direction_mode>3||(direction_mode!=0&&
                    (!world_x->GetValue().ToDouble(&wx_angle)||!world_y->GetValue().ToDouble(&wy_angle)||
                    !std::isfinite(wx_angle)||!std::isfinite(wy_angle)||std::abs(wx_angle)>80.||std::abs(wy_angle)>80.))){
                    wxMessageBox(_L("Invalid world X/Y drain tilt."),_L("Drain holes"),wxOK|wxICON_WARNING,this);return;
                }
                if(!sides->GetValue().ToDouble(&polygon_sides)||!rotation->GetValue().ToDouble(&polygon_rotation)||
                    !std::isfinite(polygon_sides)||std::floor(polygon_sides)!=polygon_sides||
                    (polygon_sides!=0.&&(polygon_sides<6.||polygon_sides>96.))||
                    !std::isfinite(polygon_rotation)||std::abs(polygon_rotation)>360.||(polygon_sides==0.&&polygon_rotation!=0.)){
                    wxMessageBox(_L("Invalid drain polygon sides or rotation. No hole was added."),_L("Drain holes"),wxOK|wxICON_WARNING,this);return;
                }
                canvas->set_sla_drain_dimensions(diameter,depth);
                canvas->set_sla_drain_end_diameter(inner);
                canvas->set_sla_drain_polygon(unsigned(polygon_sides),polygon_rotation);
                canvas->set_sla_drain_world_direction(direction_mode,wx_angle,wy_angle);
                canvas->set_sla_drain_orientation(angle,bearing);
                canvas->set_sla_drain_through(through->GetValue());
                return;
            }
            if (op==3 || op==4) {
                const auto* object=objects[size_t(index)];
                if (instance<0 || size_t(instance)>=object->instances.size() ||
                    m_plater->get_selection().get_instance_idx()!=instance) {
                    BOOST_LOG_TRIVIAL(info) << "SLA drain edit: selected physical instance unavailable";
                    wxMessageBox(_L("Select a single model instance to define physical hole directions."),
                        _L("Drain holes"),wxOK|wxICON_WARNING,this);
                    return;
                }
                auto* current=objects[size_t(index)];
                if (size_t(instance)>=current->instances.size()) return;
                std::optional<sla::DrainHoles> updated;
                {
                    wxBusyCursor busy;
                    const auto mesh=current->raw_mesh();
                    if(op==4)
                        updated=sla::edit_drain_hole_profiles(mesh,current->instances[size_t(instance)]->get_matrix(),
                            original,selected,profile_entry,profile_inner,profile_depth);
                    else
                        updated=sla::reorient_drain_holes(mesh,current->instances[size_t(instance)]->get_matrix(),
                            original,selected,reorient_angle,reorient_bearing);
                }
                if (!updated) {
                    BOOST_LOG_TRIVIAL(info) << "SLA drain edit: original surface reorientation rejected";
                    wxMessageBox(op==4?_L("Invalid hole profile, anchor, axis or outer cap clearance. No holes were changed. Inner diameter must be at least 0.5 mm and slope at most 45 degrees."):
                        _L("Selected hole anchors, source mesh or tapered outer cap clearance could not be verified. No holes were changed."),
                        _L("Drain holes"),wxOK|wxICON_WARNING,this);
                    return;
                }
                if (*updated==original) return;
                m_plater->take_snapshot(op==4?"Replace SLA drain hole profiles":"Reorient SLA drain holes");
                current->sla_drain_holes=std::move(*updated);
                m_plater->reslice_SLA_hollowing(*current);
                return;
            }
            double diameter = op == 1 ? original[first].radius*2 : canvas->sla_drain_diameter();
            double depth = op == 1 ? original[first].height : canvas->sla_drain_depth();
            if (op != 2) {
                wxTextEntryDialog diameter_input(this, _L("Drain hole diameter in mm (0.5 - 30)"),
                    _L("Drain holes"), wxString::Format("%.2f", diameter));
                if (diameter_input.ShowModal() != wxID_OK) return;
                wxTextEntryDialog depth_input(this, _L("Drain hole depth in mm (0.5 - 100)"),
                    _L("Drain holes"), wxString::Format("%.2f", depth));
                if (depth_input.ShowModal() != wxID_OK) return;
                if (!diameter_input.GetValue().ToDouble(&diameter) || !std::isfinite(diameter) ||
                    diameter < 0.5 || diameter > 30. || !depth_input.GetValue().ToDouble(&depth) ||
                    !std::isfinite(depth) || depth < 0.5 || depth > 100.) {
                    wxMessageBox(_L("Drain hole dimensions or surface direction are invalid."),
                        _L("Drain holes"), wxOK | wxICON_WARNING, this);
                    return;
                }
            }
            if (!still_ready()) return;
            sla::DrainHoles updated;
            updated.reserve(original.size());
            for (size_t i=0; i<original.size(); ++i) {
                if (op == 2 && selected[i]) continue;
                auto h = original[i];
                if (op == 1 && selected[i]) {
                    if(h.end_radius>0.f)h.end_radius*=float(diameter*.5)/h.radius;
                    h.radius=float(diameter*.5);h.height=float(depth);h.failed=false;
                    if(!h.valid_taper()) {
                        wxMessageBox(_L("Resizing would make a tapered hole invalid. No holes were changed."),_L("Drain holes"),wxOK|wxICON_WARNING,this);
                        return;
                    }
                }
                updated.push_back(h);
            }
            if (updated == original) return;
            auto* object = objects[size_t(index)];
            if(op==1) {
                std::vector<bool> tapers(updated.size(),false);
                for(size_t i=0;i<updated.size();++i)tapers[i]=selected[i] && updated[i].tapered();
                if(std::any_of(tapers.begin(),tapers.end(),[](bool v){return v;})) {
                    if(instance<0 || size_t(instance)>=object->instances.size() ||
                       m_plater->get_selection().get_instance_idx()!=instance) {
                        wxMessageBox(_L("Select a single model instance to define physical hole directions."),
                            _L("Drain holes"),wxOK|wxICON_WARNING,this);return;
                    }
                    const auto transform=object->instances[size_t(instance)]->get_matrix();
                    const auto normals=sla::reorient_drain_holes(object->raw_mesh(),transform,updated,tapers,0.,0.);
                    bool safe=normals.has_value();
                    if(safe) {
                        const auto normal_matrix=transform.linear().inverse().transpose().eval();
                        for(size_t i=0;i<updated.size();++i)if(tapers[i]) {
                            const Vec3d a=normal_matrix*updated[i].normal.cast<double>();
                            const Vec3d n=normal_matrix*(*normals)[i].normal.cast<double>();
                            if(!a.allFinite() || !n.allFinite() || a.squaredNorm()<1.e-12 || n.squaredNorm()<1.e-12 ||
                               !sla::tapered_drain_cap_extension(updated[i].radius,updated[i].end_radius,updated[i].height,
                                  a.normalized().dot(n.normalized()),-.2)) {safe=false;break;}
                        }
                    }
                    if(!safe) {
                        wxMessageBox(_L("Resizing would make a tapered hole invalid. No holes were changed."),_L("Drain holes"),wxOK|wxICON_WARNING,this);return;
                    }
                }
            }
            m_plater->take_snapshot(op == 2 ? "Delete SLA drain holes" : "Resize SLA drain holes");
            object->sla_drain_holes = std::move(updated);
            m_plater->reslice_SLA_hollowing(*object);
        });

        auto* plugs=new wxButton(groups[HollowTools],wxID_ANY,_L("Drain plug plate"));
        plugs->SetName("entropy-sla-drain-plugs");
        add_tool(plugs,HollowTools,"plug");
        auto plugs_ready=[this,points_ready]() {
            if (!points_ready() || !m_plater || !m_plater->can_add_plate()) return false;
            const auto& selection=m_plater->get_selection();
            const auto& objects=m_plater->model().objects;
            const int index=selection.get_object_idx();
            return selection.is_from_single_object() && index>=0 && size_t(index)<objects.size() &&
                !objects[size_t(index)]->sla_drain_holes.empty();
        };
        plugs->Bind(wxEVT_UPDATE_UI,[this,plugs,workspace,plugs_ready](wxUpdateUIEvent& evt) {
            const bool visible=m_plater && m_plater->printer_technology()==ptSLA;
            if (plugs->IsShown()!=visible) {plugs->Show(visible); workspace->Layout();workspace->FitInside();}
            evt.Enable(plugs_ready());
        });
        plugs->Bind(wxEVT_BUTTON,[this,plugs_ready](wxCommandEvent&) {
            if (!plugs_ready()) return;
            const int index=m_plater->get_selection().get_object_idx();
            const auto& source=m_plater->model().objects[size_t(index)];
            const auto id=source->id();
            const auto holes=source->sla_drain_holes;
            wxDialog dialog(this,wxID_ANY,_L("Generate drain plugs on a new plate"),wxDefaultPosition,
                FromDIP(wxSize(540,620)),wxDEFAULT_DIALOG_STYLE|wxRESIZE_BORDER);
            dialog.SetName("entropy-sla-drain-plugs-dialog");
            auto* layout=new wxBoxSizer(wxVERTICAL);
            auto* help=new wxStaticText(&dialog,wxID_ANY,_L("Select saved holes. Trial plugs are generated at physical size on a new plate. Use matching tapers or conservative cylinders. Radial clearance also accounts for polygonal facets; verify fit and cure shrinkage before use."));
            help->Wrap(FromDIP(480)); layout->Add(help,0,wxEXPAND|wxALL,FromDIP(8));
            wxArrayString labels;
            for (size_t i=0;i<holes.size();++i)
                labels.Add(wxString::Format("%llu | Ø %.2f > %.2f mm | L %.2f mm",static_cast<unsigned long long>(i+1),2.*holes[i].radius,2.*holes[i].inner_radius(),holes[i].height));
            auto* list=new wxCheckListBox(&dialog,wxID_ANY,wxDefaultPosition,wxDefaultSize,labels);
            list->SetName("entropy-sla-drain-plug-selection");
            for (size_t i=0;i<holes.size();++i) list->Check(unsigned(i),!holes[i].failed);
            layout->Add(list,1,wxEXPAND|wxALL,FromDIP(8));
            auto* grid=new wxFlexGridSizer(2,FromDIP(8),FromDIP(8));
            grid->Add(new wxStaticText(&dialog,wxID_ANY,_L("Radial plug clearance (0 - 1 mm)")),0,wxALIGN_CENTER_VERTICAL);
            auto* clear=new wxTextCtrl(&dialog,wxID_ANY,"0.15");
            clear->SetName("entropy-sla-drain-plug-clearance"); grid->Add(clear,1,wxEXPAND);
            grid->Add(new wxStaticText(&dialog,wxID_ANY,_L("Maximum plug length (0.2 - 20 mm)")),0,wxALIGN_CENTER_VERTICAL);
            auto* length=new wxTextCtrl(&dialog,wxID_ANY,"3.0");
            length->SetName("entropy-sla-drain-plug-length"); grid->Add(length,1,wxEXPAND);
            grid->AddGrowableCol(1,1);
            layout->Add(grid,0,wxEXPAND|wxALL,FromDIP(8));
            auto* taper=new wxCheckBox(&dialog,wxID_ANY,_L("Match tapered hole profile (wide base, narrow tip)"));
            taper->SetName("entropy-sla-drain-plug-match-taper");
            taper->Enable(std::any_of(holes.begin(),holes.end(),[](const auto& h){return h.tapered();}));
            layout->Add(taper,0,wxEXPAND|wxALL,FromDIP(8));
            auto* visual=new resin_ui::ToolDiagram(&dialog,"plug",[&]{
                for(size_t i=0;i<holes.size();++i)if(list->IsChecked(unsigned(i))){
                    const auto& h=holes[i];return std::vector<double>{2.*h.radius,2.*h.inner_radius(),resin_ui::read_numeric(clear),resin_ui::read_numeric(length),taper->GetValue()?1.:0.};
                }
                return std::vector<double>{};
            });
            layout->Add(visual,0,wxALIGN_CENTER_HORIZONTAL|wxALL,FromDIP(5));
            clear->Bind(wxEVT_TEXT,[&](wxCommandEvent&){visual->refresh();});
            length->Bind(wxEVT_TEXT,[&](wxCommandEvent&){visual->refresh();});
            taper->Bind(wxEVT_CHECKBOX,[&](wxCommandEvent&){visual->refresh();});
            list->Bind(wxEVT_CHECKLISTBOX,[&](wxCommandEvent&){visual->refresh();});
            auto* taper_hint=new wxStaticText(&dialog,wxID_ANY,_L("The tip uses the radius at the selected insertion length. Unchecked: smallest-bore cylindrical trial plugs. Ordinary holes remain cylindrical."));
            taper_hint->Wrap(FromDIP(480));layout->Add(taper_hint,0,wxEXPAND|wxLEFT|wxRIGHT|wxBOTTOM,FromDIP(8));
            layout->Add(dialog.CreateButtonSizer(wxOK|wxCANCEL),0,wxEXPAND|wxALL,FromDIP(8));
            dialog.SetSizer(layout); dialog.CentreOnParent();
            if (resin_ui::show_dialog(dialog)!=wxID_OK || !plugs_ready()) return;
            double clearance=0.,max_length=0.;
            const auto& objects=m_plater->model().objects;
            if (m_plater->get_selection().get_object_idx()!=index || size_t(index)>=objects.size() ||
                objects[size_t(index)]->id()!=id || objects[size_t(index)]->sla_drain_holes!=holes) return;
            std::vector<bool> selected(holes.size(),false);
            for (size_t i=0;i<holes.size();++i) selected[i]=list->IsChecked(unsigned(i));
            if (!clear->GetValue().ToDouble(&clearance) || !length->GetValue().ToDouble(&max_length) ||
                m_plater->create_sla_drain_plug_plate(holes,selected,clearance,max_length,taper->GetValue())<0)
                wxMessageBox(_L("No plug plate created. Check selected hole sizes, clearance, length, printable area and plate limit."),
                    _L("Drain plug plate"),wxOK|wxICON_WARNING,this);
        });

        auto* pad = new wxButton(groups[HollowTools], wxID_ANY, _L("Toggle resin pad"));
        add_tool(pad,HollowTools,"pad");
        pad->Bind(wxEVT_UPDATE_UI, [this, pad, workspace, points_ready](wxUpdateUIEvent& evt) {
            const bool visible = m_plater && m_plater->printer_technology() == ptSLA;
            if (pad->IsShown() != visible) { pad->Show(visible); workspace->Layout();workspace->FitInside(); }
            evt.Enable(points_ready());
        });
        pad->Bind(wxEVT_BUTTON, [this, points_ready](wxCommandEvent&) {
            if (!points_ready()) return;
            const int index = m_plater->get_selection().get_object_idx();
            const auto& objects = m_plater->model().objects;
            if (!m_plater->get_selection().is_from_single_object() || index < 0 || size_t(index) >= objects.size()) {
                wxMessageBox(_L("Select one model in the 3D view first."), _L("Toggle resin pad"), wxOK | wxICON_INFORMATION, this);
                return;
            }
            auto* object = objects[size_t(index)];
            const auto* local = object->config.get().option<ConfigOptionBool>("pad_enable");
            const auto* bundle = wxGetApp().preset_bundle;
            const auto* global = bundle ? bundle->sla_prints.get_edited_preset().config.option<ConfigOptionBool>("pad_enable") : nullptr;
            const bool enabled = local ? local->value : (global && global->value);
            m_plater->take_snapshot("Toggle SLA pad");
            object->config.set_key_value("pad_enable", new ConfigOptionBool(!enabled));
            m_plater->reslice_SLA_supports(*object);
        });

        auto* quality = new wxButton(groups[InspectTools], wxID_ANY, _L("Support quality check"));
        quality->SetName("entropy-sla-support-quality");
        quality->SetToolTip(_L("Check support contacts and model/support triangle surface intersections."));
        add_tool(quality,InspectTools,"quality");
        quality->Bind(wxEVT_UPDATE_UI, [this, quality, workspace, points_ready](wxUpdateUIEvent& evt) {
            const bool visible = m_plater && m_plater->printer_technology() == ptSLA;
            if (quality->IsShown() != visible) { quality->Show(visible); workspace->Layout();workspace->FitInside(); }
            evt.Enable(points_ready());
        });
        quality->Bind(wxEVT_BUTTON, [this, points_ready](wxCommandEvent&) {
            if (!points_ready()) return;
            const int index = m_plater->get_selection().get_object_idx();
            const auto& objects = m_plater->model().objects;
            if (!m_plater->get_selection().is_from_single_object() || index < 0 || size_t(index) >= objects.size()) {
                wxMessageBox(_L("Select one model in the 3D view first."), _L("Support quality check"), wxOK | wxICON_INFORMATION, this);
                return;
            }
            const auto* object = objects[size_t(index)];
            const auto* printed = m_plater->sla_print().get_print_object_by_model_object_id(object->id());
            if (!printed || !printed->is_step_done(slaposSupportPoints) || !printed->config().supports_enable.getBool()) {
                wxMessageBox(_L("Generate supports before running the quality check."), _L("Support quality check"), wxOK | wxICON_INFORMATION, this);
                return;
            }
            sla::SupportQualityReport report;
            {
                wxBusyCursor busy;
                report = printed->support_quality();
            }
            const auto object_id=object->id();
            const int instance=m_plater->get_selection().get_instance_idx();
            const bool can_overlay=m_plater->get_selection().is_from_single_instance() && instance>=0 &&
                size_t(instance)<object->instances.size() && printed->is_step_done(slaposSupportTree);
            const size_t instance_id=can_overlay?object->instances[size_t(instance)]->id().id:0;
            const size_t stamp=can_overlay?printed->step_state_with_timestamp(slaposSupportTree).timestamp:0;
            std::array<Pointf3s,4> markers;
            auto copy_markers=[](Pointf3s& dst,const std::vector<Vec3d>& src) {
                dst.insert(dst.end(),src.begin(),src.end());
            };
            copy_markers(markers[0],report.unflagged_contact_markers);
            copy_markers(markers[1],report.flagged_contact_markers);
            copy_markers(markers[2],report.mesh_intersections.outside_tip_face_markers);
            copy_markers(markers[3],report.containment.support_in_model.outside_tip_vertex_markers);
            copy_markers(markers[3],report.containment.model_in_support.outside_tip_vertex_markers);
            size_t marker_count=0;
            for(const auto& bin:markers)marker_count+=bin.size();
            wxString message;
            auto row = [&](const wxString& label, size_t count) {
                message += label + wxString::Format(": %llu\n", static_cast<unsigned long long>(count));
            };
            row(_L("Support contacts"), report.contacts);
            row(_L("Invalid contacts"), report.invalid_contacts);
            row(_L("Suspected detached contacts"), report.detached_contacts);
            row(_L("Suspected deep contacts"), report.deep_contacts);
            row(_L("Overlapping contact pairs"), report.overlapping_pairs);
            row(_L("Support mesh samples"), report.sampled_vertices);
            row(_L("Suspected deep support mesh samples"), report.suspected_penetrating_vertices);
            const auto& intersections = report.mesh_intersections;
            if (intersections.evaluated) {
                message += "\n" + _L("Model/support surface intersection scan") + "\n";
                row(_L("Support triangles"), intersections.support_faces);
                row(_L("Support triangles reviewed"), intersections.reviewed_faces);
                row(_L("Triangle candidate pairs checked"), intersections.candidate_pairs);
                row(_L("Intersecting triangle pairs"), intersections.intersection_pairs);
                row(_L("Pairs wholly within a tip contact envelope"), intersections.near_tip_pairs);
                row(_L("Pairs outside the tip contact envelope"), intersections.outside_tip_pairs);
                row(_L("Invalid triangle encounters"), intersections.invalid_faces);
                if (intersections.limited)
                    message += _L("Triangle scan reached its work limit; counts are incomplete.") + "\n";
                message += _L("Surface-pair counts are not collision volumes; review pairs outside contact envelopes.") + "\n";
            }
            const auto& containment = report.containment;
            auto containment_rows = [&](const wxString& heading, const sla::SupportContainmentDirection& d,
                const wxString& count_label) {
                if (!d.evaluated) return;
                message += "\n" + heading + "\n";
                row(_L("Vertices in source mesh"), d.vertices);
                row(count_label, d.reviewed);
                row(_L("Containment geometry queries"), d.geometric_queries);
                row(_L("Inside vertices within local tip envelope"), d.near_tip);
                row(_L("Suspected inside vertices outside local tip envelope"), d.outside_tip);
                row(_L("Conflicting ray-sign results"), d.ambiguous);
                row(_L("Invalid vertices or distance queries"), d.invalid);
                message += _L("Maximum suspected containment depth") +
                    wxString::Format(": %.3f mm\n", d.max_suspect_depth_mm);
                if (d.limited) message += _L("Containment query limit reached; scan incomplete.") + "\n";
            };
            containment_rows(_L("Support vertices inside model"),containment.support_in_model,
                _L("Support vertices reviewed"));
            containment_rows(_L("Model vertices inside support mesh"),containment.model_in_support,
                _L("Model vertices reviewed"));
            if (containment.reverse_unavailable)
                message += "\n" + _L("Reverse containment index unavailable or too large; model-in-support check incomplete.") + "\n";
            const auto& members = report.member_clearance;
            if (members.evaluated) {
                message += "\n" + _L("Support member clearance screening") + "\n";
                row(_L("Generated straight support members"),members.members);
                row(_L("Valid straight support members"),members.valid_members);
                row(_L("Invalid straight support members"),members.invalid_members);
                row(_L("Pillars"),members.pillars);
                row(_L("Bridges"),members.bridges);
                row(_L("Crossbridges"),members.crossbridges);
                row(_L("Tapered bridges"),members.tapered_bridges);
                row(_L("Manual crossbridges"),members.manual_crossbridges);
                row(_L("Manual links requested"),members.manual_links_requested);
                row(_L("Manual links generated"),members.manual_links_applied);
                row(_L("Individual pillar diameter requests"),members.pillar_width_overrides_requested);
                row(_L("Individual pillar diameter applied"),members.pillar_width_overrides_applied);
                row(_L("Individual square pillar requests"),members.pillar_shape_overrides_requested);
                row(_L("Individual square pillars applied"),members.pillar_shape_overrides_applied);
                row(_L("Individual lower shaft diameter requests"),members.pillar_bottom_overrides_requested);
                row(_L("Individual lower shaft diameters applied"),members.pillar_bottom_overrides_applied);
                row(_L("Native pillar style requests"),members.pillar_styles_requested);
                row(_L("Native pillar styles applied"),members.pillar_styles_applied);
                row(_L("Default style eligible pillars"),members.default_styles_requested);
                row(_L("Default style applied pillars"),members.default_styles_applied);
                row(_L("Default style excluded pillars"),members.default_styles_excluded);
                if(members.default_styles_limited)message+=_L("Default style review reached its safety budget; unverified pillars remain nominal.")+"\n";
                if(members.pillar_styles_requested!=members.pillar_styles_applied)message+=_L("Unverified pillar styles retain the original shaft.")+"\n";
                if(members.pillar_bottom_overrides_requested!=members.pillar_bottom_overrides_applied)message+=_L("Blocked lower shaft dimensions retained the generated width.")+"\n";
                if(members.pillar_shape_overrides_requested!=members.pillar_shape_overrides_applied)message+=_L("Blocked square pillars retained their actual round shaft.")+"\n";
                if(members.pillar_width_overrides_requested!=members.pillar_width_overrides_applied)
                    message+=_L("Unmatched or clearance-blocked pillar requests retained nominal diameter.")+"\n";
                row(_L("Redundant crossbrace removal requests"),members.crossbrace_suppressions_requested);
                row(_L("Redundant crossbraces removed"),members.crossbrace_suppressions_applied);
                if (members.crossbrace_suppressions_applied!=members.crossbrace_suppressions_requested)
                    message+=_L("Unmatched, ambiguous or last-connection removal requests were not applied.")+"\n";
                if (members.crossbrace_suppressions_applied)
                    message+=_L("At least one original automatic connection remains per edited pillar pair. Recheck physical stability after removing a crossbrace.")+"\n";
                row(_L("Member sweep pairs checked"),members.candidate_pairs);
                row(_L("Suspected body proximity pairs"),members.body_proximity_pairs);
                row(_L("End-region or tapered envelope pairs"),members.end_region_pairs);
                if (members.limited)
                    message += _L("Member clearance work limit reached; scan incomplete.") + "\n";
                message += _L("Axis/radius screening excludes tips, junction spheres and bases; end contacts may be intentional. Not a solid collision or strength test.") + "\n";
                const auto& mesh=members.mesh_review;
                if(mesh.evaluated) {
                    message += "\n" + _L("Native straight-member mesh overlap review") + "\n";
                    row(_L("Actual polygonal members reviewed"),mesh.valid_members);
                    row(_L("Invalid member mesh descriptors"),mesh.invalid_members);
                    row(_L("Actual member mesh pairs checked"),mesh.reviewed_pairs);
                    row(_L("Actual member surface contact pairs"),mesh.surface_pairs);
                    row(_L("Member containment pairs"),mesh.contained_pairs);
                    row(_L("Uncertain member mesh pairs"),mesh.uncertain_pairs);
                    row(_L("Member triangle candidates"),mesh.triangle_candidates);
                    if(mesh.limited)message+=_L("Member mesh work limit reached; review incomplete.")+"\n";
                    message+=_L("Member pairs include intended joints and touching surfaces. No overlap volume, tip, junction or base collision guarantee.")+"\n";
                    if(!mesh.findings.empty())message+=_L("Review generated member numbers (first 100 pairs)")+"\n";
                    for(const auto& pair:mesh.findings)
                        message+=wxString::Format("#%llu / #%llu : ",static_cast<unsigned long long>(pair.first+1),
                            static_cast<unsigned long long>(pair.second+1))+
                            (pair.contained?_L("Containment"):_L("Surface contact"))+"\n";
                }
                const auto& aux=members.auxiliary_mesh_review;
                const auto& ap=aux.pairs;
                if(ap.evaluated) {
                    message+="\n"+_L("Native auxiliary support component overlap review")+"\n";
                    row(_L("Generated support tip heads"),aux.heads);
                    row(_L("Generated junction spheres"),aux.junctions);
                    row(_L("Generated individual bases"),aux.pedestals);
                    row(_L("Generated model anchors"),aux.anchors);
                    row(_L("Actual auxiliary mesh pairs checked"),ap.reviewed_pairs);
                    row(_L("Auxiliary surface contact pairs"),ap.surface_pairs);
                    row(_L("Auxiliary containment pairs"),ap.contained_pairs);
                    row(_L("Uncertain auxiliary pairs"),ap.uncertain_pairs);
                    row(_L("Invalid auxiliary review components"),ap.invalid_members);
                    row(_L("Auxiliary broad-phase valid descriptors"),ap.valid_members);
                    row(_L("Auxiliary components actually meshed"),aux.meshed_components);
                    row(_L("Invalid generated component meshes"),aux.invalid_mesh_components);
                    row(_L("Auxiliary review swept pairs"),ap.sweep_pairs);
                    row(_L("Auxiliary review mesh triangles"),aux.mesh_triangles);
                    message+=_L("Distant components are rejected by conservative physical bounds without constructing their meshes. Triangle work counts generated candidate meshes, including repeated generation after cache eviction.")+"\n";
                    if(ap.limited)message+=_L("Auxiliary component work limit reached; review incomplete.")+"\n";
                    if(ap.members==aux.straight)
                        message+=_L("No auxiliary components were generated.")+"\n";
                    else
                        message+=_L("Includes real tips, junctions, individual bases and anchors against each other and straight members. Normal tree joints are included, not classified as structural defects. The common pad and Boolean collision volume are not tested here.")+"\n";
                    auto component_label=[&](size_t i)->wxString {
                        auto label=[](const wxString& kind,size_t index) {
                            return kind+wxString::Format(" #%llu",static_cast<unsigned long long>(index+1));
                        };
                        if(i<aux.straight)return label(_L("Straight member"),i);
                        i-=aux.straight;
                        if(i<aux.heads)return label(_L("Tip head"),i);
                        i-=aux.heads;
                        if(i<aux.junctions)return label(_L("Junction sphere"),i);
                        i-=aux.junctions;
                        if(i<aux.pedestals)return label(_L("Individual base"),i);
                        return label(_L("Model anchor"),i-aux.pedestals);
                    };
                    if(!ap.findings.empty())message+=_L("Review actual component pairs (first 100)")+"\n";
                    for(const auto& pair:ap.findings)
                        message+=component_label(pair.first)+" / "+component_label(pair.second)+": "+
                            (pair.contained?_L("Containment"):_L("Surface contact"))+"\n";
                }
            } else if (printed->is_step_done(slaposSupportTree) && !printed->support_mesh().empty())
                message += "\n" + _L("Generated support member metadata unavailable.") + "\n";
            message += _L("Maximum tip-to-surface distance") + wxString::Format(": %.3f mm\n", report.worst_surface_distance_mm);
            if (!report.suspect_contact_indices.empty()) {
                message += "\n" + _L("Review support contact numbers") + ": ";
                for (size_t i : report.suspect_contact_indices)
                    message += wxString::Format("%llu ", static_cast<unsigned long long>(i+1));
                message += "\n";
            }
            if (report.overlap_scan_limited)
                message += "\n" + _L("Dense overlap scan reached its limit; reported pairs are a lower bound.") + "\n";
            if (!printed->is_step_done(slaposSupportTree) || printed->support_mesh().empty())
                message += "\n" + _L("No completed support tree is available for mesh sampling.") + "\n";
            if (report.contacts == 0)
                message += "\n" + _L("No support contacts are present. Review unsupported regions.") + "\n";
            message += "\n" + _L("Ray-sign checks require consistently oriented closed meshes; ambiguous results and print strength need review.")+"\n";
            row(_L("3D support quality markers"),marker_count);
            row(_L("Unflagged contact markers (cyan)"),markers[0].size());
            row(_L("Flagged contact markers (orange)"),markers[1].size());
            row(_L("Intersecting support face centers (magenta)"),markers[2].size());
            row(_L("Suspected inside source vertices (red)"),markers[3].size());
            message += _L("Markers are limited to the first 1000 per category and per containment direction. Face markers indicate actual triangle centers, not exact intersection points. Cyan does not mean print-safe.")+"\n";
            const auto containment_warning = [](const sla::SupportContainmentDirection& d) {
                return d.outside_tip || d.ambiguous || d.invalid || d.limited;
            };
            const bool warning = report.contacts == 0 || report.invalid_contacts || report.detached_contacts ||
                report.deep_contacts || report.overlapping_pairs || report.suspected_penetrating_vertices ||
                intersections.outside_tip_pairs || intersections.limited || intersections.invalid_faces ||
                containment.reverse_unavailable || containment_warning(containment.support_in_model) ||
                containment_warning(containment.model_in_support) ||
                members.body_proximity_pairs || members.invalid_members || members.limited ||
                members.crossbrace_suppressions_requested ||
                members.mesh_review.surface_pairs || members.mesh_review.contained_pairs || members.mesh_review.uncertain_pairs ||
                members.mesh_review.invalid_members || members.mesh_review.limited ||
                members.auxiliary_mesh_review.pairs.surface_pairs || members.auxiliary_mesh_review.pairs.contained_pairs ||
                members.auxiliary_mesh_review.pairs.uncertain_pairs || members.auxiliary_mesh_review.pairs.invalid_members ||
                members.auxiliary_mesh_review.invalid_mesh_components ||
                members.auxiliary_mesh_review.pairs.limited ||
                (!members.evaluated && printed->is_step_done(slaposSupportTree) && !printed->support_mesh().empty()) ||
                report.overlap_scan_limited || !printed->is_step_done(slaposSupportTree) || printed->support_mesh().empty();
            wxDialog dialog(this, wxID_ANY, _L("Support quality check"), wxDefaultPosition,
                FromDIP(wxSize(700,760)), wxDEFAULT_DIALOG_STYLE | wxRESIZE_BORDER);
            dialog.SetName("entropy-sla-support-quality-dialog");
            auto* layout = new wxBoxSizer(wxVERTICAL);
            layout->Add(new wxStaticText(&dialog, wxID_ANY, warning ? _L("Review support geometry") :
                _L("No flagged support geometry in this scan")), 0, wxALL, FromDIP(8));
            auto* details = new wxTextCtrl(&dialog, wxID_ANY, message, wxDefaultPosition, wxDefaultSize,
                wxTE_MULTILINE | wxTE_READONLY | wxTE_DONTWRAP);
            details->SetName("entropy-sla-support-quality-report");
            layout->Add(details, 1, wxEXPAND | wxLEFT | wxRIGHT, FromDIP(8));
            auto* overlay=new wxCheckBox(&dialog,wxID_ANY,_L("Show support quality sample markers in 3D"));
            overlay->SetName("entropy-sla-support-quality-markers");
            auto* view=m_plater->get_view3D_canvas3D();
            overlay->Enable(can_overlay && view && marker_count>0);
            overlay->SetValue(overlay->IsEnabled() && view->has_sla_support_quality_markers(object_id.id,instance_id));
            layout->Add(overlay,0,wxEXPAND|wxALL,FromDIP(8));
            auto* member_label=new wxStaticText(&dialog,wxID_ANY,_L("Inspect a generated support member (read-only)"));
            layout->Add(member_label,0,wxLEFT|wxRIGHT|wxTOP,FromDIP(8));
            auto* member_choice=new wxChoice(&dialog,wxID_ANY);
            member_choice->SetName("entropy-sla-support-member-choice");
            member_choice->Append(_L("No member highlighted"));
            auto kind_name=[](sla::SupportMemberKind kind)->wxString {
                switch(kind) {
                case sla::SupportMemberKind::Pillar:return _L("Support pillar");
                case sla::SupportMemberKind::Bridge:return _L("Support bridge");
                case sla::SupportMemberKind::Crossbridge:return _L("Support crossbridge");
                case sla::SupportMemberKind::TaperedBridge:return _L("Tapered support bridge");
                case sla::SupportMemberKind::ManualCrossbridge:return _L("Manual pillar connection");
                }
                return _L("Unknown");
            };
            for(const auto& row:members.inspections)member_choice->Append(
                wxString::Format("#%llu  ",static_cast<unsigned long long>(row.index+1))+kind_name(row.member.kind)+
                wxString::Format("  %.3f mm",(row.member.end-row.member.start).norm()));
            member_choice->SetSelection(0);
            member_choice->Enable(can_overlay && view && !members.inspections.empty());
            layout->Add(member_choice,0,wxEXPAND|wxLEFT|wxRIGHT|wxBOTTOM,FromDIP(8));
            auto* member_detail=new wxTextCtrl(&dialog,wxID_ANY,wxEmptyString,wxDefaultPosition,
                FromDIP(wxSize(-1,100)),wxTE_MULTILINE|wxTE_READONLY|wxTE_DONTWRAP);
            member_detail->SetName("entropy-sla-support-member-detail");
            auto show_member=[&]() {
                wxString value=_L("First 500 valid straight members; IDs change when the tree is rebuilt. Yellow wireframe is a physical-axis inspection, not a collision or strength proof.");
                if(members.limited)value+="\n"+_L("Member clearance work limit reached; scan incomplete.");
                const int n=member_choice->GetSelection();
                if(n>0 && size_t(n-1)<members.inspections.size()) {
                    const auto& row=members.inspections[size_t(n-1)];
                    const auto& member=row.member;
                    value=" #"+wxString::Format("%llu",static_cast<unsigned long long>(row.index+1))+" "+kind_name(member.kind)+"\n"+
                        _L("Member axis length (mm)")+wxString::Format(": %.3f\n",(member.end-member.start).norm())+
                        (member.square?_L("Square shaft side lengths (mm)"):_L("Endpoint diameters (mm)"))+wxString::Format(": %.3f / %.3f\n",2.*member.start_radius,2.*member.end_radius)+
                        _L("Print-frame start / end (mm)")+wxString::Format(": (%.3f, %.3f, %.3f) / (%.3f, %.3f, %.3f)\n",
                            member.start.x(),member.start.y(),member.start.z(),member.end.x(),member.end.y(),member.end.z())+
                        _L("Suspected body proximity pairs")+wxString::Format(": %llu; ",static_cast<unsigned long long>(row.body_pairs))+
                        _L("End-region or tapered envelope pairs")+wxString::Format(": %llu\n",static_cast<unsigned long long>(row.end_pairs))+value;
                }
                member_detail->ChangeValue(value);
            };
            show_member();
            layout->Add(member_detail,0,wxEXPAND|wxLEFT|wxRIGHT|wxBOTTOM,FromDIP(8));
            auto* exact_member_row=new wxBoxSizer(wxHORIZONTAL);
            auto* exact_member_second=new wxChoice(&dialog,wxID_ANY);exact_member_second->SetName("entropy-sla-member-exact-second");
            exact_member_second->Append(_L("Choose second support member"));
            for(const auto& row:members.inspections)exact_member_second->Append(
                wxString::Format("#%llu  ",static_cast<unsigned long long>(row.index+1))+kind_name(row.member.kind));
            exact_member_second->SetSelection(members.inspections.size()>=2?2:0);
            auto* exact_member_btn=new wxButton(&dialog,wxID_ANY,_L("Exact support member overlap"));
            exact_member_btn->SetName("entropy-sla-member-exact");
            const bool exact_ready=can_overlay&&view&&members.inspections.size()>=2&&members.mesh_steps>=3;
            exact_member_second->Enable(exact_ready);exact_member_btn->Enable(exact_ready);
            exact_member_row->Add(exact_member_second,1,wxEXPAND|wxRIGHT,FromDIP(4));exact_member_row->Add(exact_member_btn,0);
            layout->Add(exact_member_row,0,wxEXPAND|wxLEFT|wxRIGHT|wxBOTTOM,FromDIP(8));
            exact_member_btn->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){
                const auto* latest=m_plater->sla_print().get_print_object_by_model_object_id(object_id);
                if(!latest||!latest->is_step_done(slaposSupportTree)||latest->step_state_with_timestamp(slaposSupportTree).timestamp!=stamp){
                    member_detail->SetValue(_L("Support tree changed. Reopen the support quality report."));return;
                }
                const int a=member_choice->GetSelection(),b=exact_member_second->GetSelection();
                if(a<=0||b<=0||a==b||size_t(a-1)>=members.inspections.size()||size_t(b-1)>=members.inspections.size()){
                    member_detail->SetValue(_L("Choose two different actual components."));return;
                }
                try{
                    wxBusyCursor busy;
                    const auto& first=members.inspections[size_t(a-1)];const auto& second=members.inspections[size_t(b-1)];
                    const auto overlap=sla::exact_support_member_overlap(first.member,second.member,members.mesh_steps);
                    wxString value=_L("Exact intersection of selected native straight members")+"\n"+
                        wxString::Format("#%llu / #%llu | %llu ",static_cast<unsigned long long>(first.index+1),static_cast<unsigned long long>(second.index+1),
                            static_cast<unsigned long long>(members.mesh_steps))+_L("Actual mesh facet resolution")+"\n";
                    if(overlap.limited)value+=_L("Selected meshes exceed the exact overlap work limit.")+"\n";
                    else if(!overlap.valid)value+=_L("Exact overlap not verified. One or both meshes are invalid, open, self-intersecting, or the Boolean result was not verified.")+"\n";
                    else{
                        value+=_L("First closed solid volume")+wxString::Format(": %.4f mm³\n",overlap.first_volume_mm3);
                        value+=_L("Second closed solid volume")+wxString::Format(": %.4f mm³\n",overlap.second_volume_mm3);
                        value+=_L("Validated solid intersection volume")+wxString::Format(": %.4f mm³\n",overlap.overlap_volume_mm3);
                    }
                    value+=_L("Native mesh resolution is preserved. Intended support joints may overlap; this does not verify structural strength.");
                    member_detail->SetValue(value);
                }catch(const std::exception& e){member_detail->SetValue(from_u8(e.what()));}
            });
            const auto& auxiliary=members.auxiliary_mesh_review;
            const size_t aux_count=auxiliary.heads+auxiliary.junctions+auxiliary.pedestals+auxiliary.anchors;
            const size_t component_count=auxiliary.straight+aux_count;
            auto* component_scope=new wxStaticText(&dialog,wxID_ANY,
                _L("Exact native component IDs (one-based)")+" | "+_L("Straight members")+wxString::Format(": %llu",static_cast<unsigned long long>(auxiliary.straight))+
                " | "+_L("Generated support tip heads")+wxString::Format(": %llu",static_cast<unsigned long long>(auxiliary.heads))+
                " | "+_L("Connection spheres")+wxString::Format(": %llu",static_cast<unsigned long long>(auxiliary.junctions))+
                " | "+_L("Generated individual bases")+wxString::Format(": %llu",static_cast<unsigned long long>(auxiliary.pedestals))+
                " | "+_L("Model anchors")+wxString::Format(": %llu",static_cast<unsigned long long>(auxiliary.anchors)));
            component_scope->Wrap(FromDIP(630));layout->Add(component_scope,0,wxLEFT|wxRIGHT|wxTOP,FromDIP(8));
            auto* exact_component_row=new wxBoxSizer(wxHORIZONTAL);
            const int maximum=int(std::max<size_t>(1,std::min<size_t>(10000,component_count)));
            auto* component_first=new wxSpinCtrl(&dialog,wxID_ANY,"1",wxDefaultPosition,FromDIP(wxSize(105,-1)),wxSP_ARROW_KEYS,1,maximum,1);
            component_first->SetName("entropy-sla-component-exact-first");
            auto* component_second=new wxSpinCtrl(&dialog,wxID_ANY,"2",wxDefaultPosition,FromDIP(wxSize(105,-1)),wxSP_ARROW_KEYS,1,maximum,std::min(maximum,int(auxiliary.straight+1)));
            component_second->SetName("entropy-sla-component-exact-second");
            auto* component_exact=new wxButton(&dialog,wxID_ANY,_L("Exact native component overlap"));
            component_exact->SetName("entropy-sla-component-exact");
            const bool component_ready=can_overlay&&view&&component_count>1&&component_count<=10000&&aux_count>0&&members.mesh_steps>=3&&members.mesh_steps<=90;
            component_first->Enable(component_ready);component_second->Enable(component_ready);component_exact->Enable(component_ready);
            exact_component_row->Add(component_first,0,wxRIGHT,FromDIP(4));exact_component_row->Add(component_second,0,wxRIGHT,FromDIP(4));exact_component_row->Add(component_exact,0);
            layout->Add(exact_component_row,0,wxEXPAND|wxLEFT|wxRIGHT|wxBOTTOM,FromDIP(8));
            component_exact->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){
                const auto* latest=m_plater->sla_print().get_print_object_by_model_object_id(object_id);
                if(!latest||!latest->is_step_done(slaposSupportTree)||latest->step_state_with_timestamp(slaposSupportTree).timestamp!=stamp){
                    member_detail->SetValue(_L("Support tree changed. Reopen the support quality report."));return;
                }
                const size_t a=size_t(component_first->GetValue()-1),b=size_t(component_second->GetValue()-1);
                if(a==b||a>=component_count||b>=component_count){member_detail->SetValue(_L("Choose two different actual components."));return;}
                try{
                    wxBusyCursor busy;
                    const auto exact=latest->exact_support_component_overlap(a,b);
                    wxString value=_L("Exact intersection of selected native support components")+"\n"+
                        wxString::Format("#%llu / #%llu | %llu ",static_cast<unsigned long long>(a+1),static_cast<unsigned long long>(b+1),static_cast<unsigned long long>(members.mesh_steps))+_L("Actual mesh facet resolution")+"\n";
                    if(exact.limited)value+=_L("Selected meshes exceed the exact overlap work limit.")+"\n";
                    else if(!exact.valid)value+=_L("Exact overlap not verified. One or both meshes are invalid, open, self-intersecting, or the Boolean result was not verified.")+"\n";
                    else{
                        value+=_L("First closed solid volume")+wxString::Format(": %.4f mm³\n",exact.first_volume_mm3);
                        value+=_L("Second closed solid volume")+wxString::Format(": %.4f mm³\n",exact.second_volume_mm3);
                        value+=_L("Validated solid intersection volume")+wxString::Format(": %.4f mm³\n",exact.overlap_volume_mm3);
                    }
                    value+=_L("Native mesh resolution is preserved. Intended support joints may overlap; this does not verify structural strength.");
                    member_detail->SetValue(value);
                }catch(const std::exception& e){member_detail->SetValue(from_u8(e.what()));}
            });
            // This is an explicit object-level request to regenerate the
            // whole tree. Inspecting a member never changes its geometry.
            auto* apply_braces=new wxCheckBox(&dialog,wxID_ANY,_L("Apply crossbrace width and regenerate selected object's supports"));
            apply_braces->SetName("entropy-sla-brace-apply");
            apply_braces->Enable(can_overlay && view);
            layout->Add(apply_braces,0,wxLEFT|wxRIGHT|wxTOP,FromDIP(8));
            const int original_brace_percent=printed->config().support_crossbrace_diameter_percent.getInt();
            auto* brace_row=new wxBoxSizer(wxHORIZONTAL);
            brace_row->Add(new wxStaticText(&dialog,wxID_ANY,_L("Crossbrace diameter (%)")),0,wxALIGN_CENTER_VERTICAL|wxRIGHT,FromDIP(8));
            auto* brace_percent=new wxTextCtrl(&dialog,wxID_ANY,wxString::Format("%d",original_brace_percent),
                wxDefaultPosition,FromDIP(wxSize(80,-1)));
            brace_percent->SetName("entropy-sla-brace-percent");
            brace_percent->Enable(false);
            brace_row->Add(brace_percent,0,wxRIGHT,FromDIP(8));
            brace_row->Add(new wxStaticText(&dialog,wxID_ANY,"100 – 150"),0,wxALIGN_CENTER_VERTICAL);
            layout->Add(brace_row,0,wxLEFT|wxRIGHT|wxTOP,FromDIP(8));
            auto* brace_hint=new wxStaticText(&dialog,wxID_ANY,_L("Enlarge generated crossbraces only where the model clearance allows it; blocked braces keep the nominal diameter. Inspect actual sizes after regeneration. Copies of the same object share this setting."));
            brace_hint->Wrap(FromDIP(610));
            layout->Add(brace_hint,0,wxEXPAND|wxLEFT|wxRIGHT|wxBOTTOM,FromDIP(8));
            apply_braces->Bind(wxEVT_CHECKBOX,[=](wxCommandEvent&){brace_percent->Enable(apply_braces->GetValue());});
            const std::string original_overrides=printed->config().support_crossbrace_width_overrides.value;
            std::vector<sla::CrossbraceWidthOverride> overrides;
            const bool overrides_valid=sla::parse_crossbrace_width_overrides(original_overrides,overrides);
            auto* one_apply=new wxCheckBox(&dialog,wxID_ANY,_L("Apply selected member dimensions or pillar shape"));
            one_apply->SetName("entropy-sla-one-brace-apply");
            auto* one_row=new wxBoxSizer(wxHORIZONTAL);
            one_row->Add(one_apply,0,wxALIGN_CENTER_VERTICAL|wxRIGHT,FromDIP(8));
            auto* one_percent=new wxTextCtrl(&dialog,wxID_ANY,"0",wxDefaultPosition,FromDIP(wxSize(75,-1)));
            one_percent->SetName("entropy-sla-one-brace-percent");one_row->Add(one_percent,0,wxRIGHT,FromDIP(4));
            one_row->Add(new wxStaticText(&dialog,wxID_ANY,_L("0 / pillar 50–150%, crossbrace 100–150%")),0,wxALIGN_CENTER_VERTICAL);
            layout->Add(one_row,0,wxEXPAND|wxLEFT|wxRIGHT|wxTOP,FromDIP(8));
            auto* shape_row=new wxBoxSizer(wxHORIZONTAL);
            shape_row->Add(new wxStaticText(&dialog,wxID_ANY,_L("Native pillar cross-section")),0,wxALIGN_CENTER_VERTICAL|wxRIGHT,FromDIP(8));
            auto* one_shape=new wxChoice(&dialog,wxID_ANY);one_shape->SetName("entropy-sla-one-pillar-shape");
            one_shape->Append(_L("Round shaft"));one_shape->Append(_L("Square shaft"));one_shape->SetSelection(0);one_shape->Disable();
            shape_row->Add(one_shape,1,wxEXPAND);layout->Add(shape_row,0,wxEXPAND|wxLEFT|wxRIGHT|wxTOP,FromDIP(8));
            auto* lower_row=new wxBoxSizer(wxHORIZONTAL);
            lower_row->Add(new wxStaticText(&dialog,wxID_ANY,_L("Lower pillar diameter / side (% of top)")),0,wxALIGN_CENTER_VERTICAL|wxRIGHT,FromDIP(8));
            auto* one_bottom=new wxTextCtrl(&dialog,wxID_ANY,"0",wxDefaultPosition,FromDIP(wxSize(80,-1)));
            one_bottom->SetName("entropy-sla-one-pillar-bottom");one_bottom->Disable();lower_row->Add(one_bottom,0,wxRIGHT,FromDIP(6));
            lower_row->Add(new wxStaticText(&dialog,wxID_ANY,_L("0 = same as top; 50–150%")),0,wxALIGN_CENTER_VERTICAL);
            layout->Add(lower_row,0,wxEXPAND|wxLEFT|wxRIGHT|wxTOP,FromDIP(8));
            auto* style_row=new wxBoxSizer(wxHORIZONTAL);
            style_row->Add(new wxStaticText(&dialog,wxID_ANY,_L("Native pillar style")),0,wxALIGN_CENTER_VERTICAL|wxRIGHT,FromDIP(8));
            auto* pillar_style=new wxChoice(&dialog,wxID_ANY);pillar_style->SetName("entropy-sla-one-pillar-style");
            pillar_style->Append(_L("Custom dimensions"));pillar_style->Append(_L("Standard shaft"));pillar_style->Append(_L("Tapered shaft style"));pillar_style->Append(_L("Fine needle shaft style"));pillar_style->SetSelection(0);pillar_style->Disable();
            style_row->Add(pillar_style,1,wxEXPAND);layout->Add(style_row,0,wxEXPAND|wxLEFT|wxRIGHT|wxTOP,FromDIP(8));
            auto* style_hint=new wxStaticText(&dialog,wxID_ANY,_L("Tapered and fine needle styles require one real direct contact head and preserve all original connections. Use miniature supports for two-ended model-to-model contacts."));
            style_hint->Wrap(FromDIP(620));layout->Add(style_hint,0,wxEXPAND|wxLEFT|wxRIGHT,FromDIP(8));
            auto* one_hint=new wxStaticText(&dialog,wxID_ANY,_L("Select a vertical pillar or automatic crossbrace above. Zero removes its override. Pillars allow 50–150%; reduction must preserve real existing component connections. Crossbraces allow 100–150%. Unmatched or blocked requests retain nominal width. Up to 64 per object; inspect actual regenerated geometry."));
            one_hint->Wrap(FromDIP(630));layout->Add(one_hint,0,wxEXPAND|wxLEFT|wxRIGHT|wxBOTTOM,FromDIP(8));
            auto selected_axis=[&]()->std::optional<sla::CrossbraceAxisKey> {
                const int n=member_choice->GetSelection();
                if(n<=0 || size_t(n-1)>=members.inspections.size())return {};
                const auto& member=members.inspections[size_t(n-1)].member;
                if(member.kind!=sla::SupportMemberKind::Crossbridge && member.kind!=sla::SupportMemberKind::Pillar)return {};
                const auto key=sla::crossbrace_axis_key(member.start,member.end);
                if(!key)return {};
                // Do not offer editing for visibly duplicate axes.
                size_t matches=0;
                for(const auto& row:members.inspections)if(row.member.kind==member.kind &&
                    sla::crossbrace_axis_key(row.member.start,row.member.end)==key)++matches;
                return matches==1?key:std::optional<sla::CrossbraceAxisKey>{};
            };
            auto selected_pillar=[&](){
                const int n=member_choice->GetSelection();
                return n>0&&size_t(n-1)<members.inspections.size()&&members.inspections[size_t(n-1)].member.kind==sla::SupportMemberKind::Pillar;
            };
            auto show_override=[&]() {
                const auto key=selected_axis();
                one_apply->SetValue(false);
                one_apply->Enable(overrides_valid && can_overlay && view && key.has_value());
                one_percent->Enable(false);one_shape->Disable();one_bottom->Disable();pillar_style->Disable();
                int value=0,shape=0,bottom_value=0,style=0;
                if(key)for(const auto& item:overrides)if(item.axis==*key){value=item.percent;shape=item.pillar_shape;bottom_value=item.pillar_bottom_percent;style=item.pillar_style;break;}
                one_percent->ChangeValue(wxString::Format("%d",value));one_shape->SetSelection(selected_pillar()?shape:0);one_bottom->ChangeValue(wxString::Format("%d",selected_pillar()?bottom_value:0));pillar_style->SetSelection(selected_pillar()?style:0);
            };
            const std::string original_suppressions=printed->config().support_crossbrace_suppressions.value;
            std::vector<sla::CrossbraceAxisKey> suppressions;
            const bool suppressions_valid=sla::parse_crossbrace_suppressions(original_suppressions,suppressions);
            std::vector<sla::SupportMember> inspected_members;
            for(const auto& item:members.inspections) inspected_members.push_back(item.member);
            auto* batch_style_apply=new wxCheckBox(&dialog,wxID_ANY,_L("Apply style to all verified direct-head pillars in this model"));batch_style_apply->SetName("entropy-sla-batch-pillar-style-apply");
            auto* batch_style=new wxChoice(&dialog,wxID_ANY);batch_style->SetName("entropy-sla-batch-pillar-style");
            batch_style->Append(_L("Restore custom / nominal profile"));batch_style->Append(_L("Standard shaft"));batch_style->Append(_L("Tapered shaft style"));batch_style->Append(_L("Fine needle shaft style"));batch_style->SetSelection(2);
            const bool batch_complete=!members.limited&&members.members==inspected_members.size();
            batch_style->Enable(can_overlay&&overrides_valid&&batch_complete);
            auto* batch_row=new wxBoxSizer(wxHORIZONTAL);batch_row->Add(batch_style_apply,0,wxALIGN_CENTER_VERTICAL|wxRIGHT,FromDIP(6));batch_row->Add(batch_style,1,wxEXPAND);
            layout->Add(batch_row,0,wxEXPAND|wxLEFT|wxRIGHT|wxTOP,FromDIP(8));
            auto* batch_preview=new wxStaticText(&dialog,wxID_ANY,wxEmptyString);batch_preview->SetName("entropy-sla-batch-pillar-style-preview");layout->Add(batch_preview,0,wxEXPAND|wxLEFT|wxRIGHT|wxBOTTOM,FromDIP(8));
            auto update_batch=[&](){
                const auto plan=sla::plan_pillar_style_batch(inspected_members,overrides,batch_style->GetSelection());
                batch_preview->SetLabel(_L("Eligible / changed requests / preserved custom / indirect / ambiguous")+
                    wxString::Format(": %llu / %llu / %llu / %llu / %llu",static_cast<unsigned long long>(plan.eligible),static_cast<unsigned long long>(plan.changed),
                    static_cast<unsigned long long>(plan.preserved_custom),static_cast<unsigned long long>(plan.indirect),static_cast<unsigned long long>(plan.ambiguous))+
                    (plan.limited?wxString(" | ")+_L("Stored request limit reached; nothing changed."):wxString{}));
                if(!batch_complete)batch_preview->SetLabel(_L("Complete component list unavailable; nothing changed."));
                batch_style_apply->Enable(can_overlay&&overrides_valid&&batch_complete&&plan.valid&&plan.changed>0);
                if(!batch_style_apply->IsEnabled())batch_style_apply->SetValue(false);
            };
            batch_style->Bind(wxEVT_CHOICE,[&](wxCommandEvent&){update_batch();});update_batch();
            const int original_default_style=std::clamp(printed->config().support_native_pillar_style.getInt(),0,3);
            auto* default_style_apply=new wxCheckBox(&dialog,wxID_ANY,_L("Apply default native pillar style on regeneration"));default_style_apply->SetName("entropy-sla-default-pillar-style-apply");default_style_apply->Enable(false);
            auto* default_style=new wxChoice(&dialog,wxID_ANY);default_style->SetName("entropy-sla-default-pillar-style");
            default_style->Append(_L("Original automatic geometry"));default_style->Append(_L("Standard shaft"));default_style->Append(_L("Tapered shaft style"));default_style->Append(_L("Fine needle shaft style"));default_style->SetSelection(original_default_style);default_style->Enable(can_overlay);
            auto* default_row=new wxBoxSizer(wxHORIZONTAL);default_row->Add(default_style_apply,0,wxALIGN_CENTER_VERTICAL|wxRIGHT,FromDIP(6));default_row->Add(default_style,1,wxEXPAND);
            layout->Add(default_row,0,wxEXPAND|wxLEFT|wxRIGHT|wxTOP,FromDIP(8));
            auto* default_hint=new wxStaticText(&dialog,wxID_ANY,_L("This model setting is reapplied to genuine direct-head pillars on every regeneration; individual dimensions and styles take precedence. Other or unverified members remain nominal."));
            default_hint->Wrap(FromDIP(620));layout->Add(default_hint,0,wxEXPAND|wxLEFT|wxRIGHT|wxBOTTOM,FromDIP(8));
            default_style->Bind(wxEVT_CHOICE,[&](wxCommandEvent&){default_style_apply->Enable(can_overlay&&default_style->GetSelection()!=original_default_style);if(!default_style_apply->IsEnabled())default_style_apply->SetValue(false);});
            auto* remove_brace=new wxCheckBox(&dialog,wxID_ANY,_L("Remove selected redundant crossbrace"));
            remove_brace->SetName("entropy-sla-brace-remove");
            remove_brace->SetToolTip(_L("Only uniquely matched automatic crossbraces with another original connection between the same pillars can be removed. Verify strength after rebuilding."));
            auto* restore_braces=new wxCheckBox(&dialog,wxID_ANY,_L("Restore all removed crossbraces"));
            restore_braces->SetName("entropy-sla-brace-restore");
            restore_braces->Enable(suppressions_valid && can_overlay && view && !suppressions.empty());
            auto* suppress_row=new wxBoxSizer(wxHORIZONTAL);
            suppress_row->Add(remove_brace,0,wxALIGN_CENTER_VERTICAL|wxRIGHT,FromDIP(12));
            suppress_row->Add(restore_braces,0,wxALIGN_CENTER_VERTICAL);
            layout->Add(suppress_row,0,wxEXPAND|wxLEFT|wxRIGHT|wxBOTTOM,FromDIP(8));
            auto show_suppression=[&]() {
                const auto key=selected_axis();
                remove_brace->SetValue(false);
                remove_brace->Enable(suppressions_valid && can_overlay && view && key.has_value() &&
                    suppressions.size()<64 && std::find(suppressions.begin(),suppressions.end(),*key)==suppressions.end() &&
                    !sla::plan_crossbrace_suppressions(inspected_members,{*key}).empty());
            };
            member_choice->Bind(wxEVT_CHOICE,[&](wxCommandEvent&){show_member();show_override();show_suppression();});
            auto update_style_fields=[&](){
                const bool editing=one_apply->GetValue(),pillar=selected_pillar(),custom=!pillar||pillar_style->GetSelection()==0;
                one_percent->Enable(editing&&custom);one_shape->Enable(editing&&pillar);one_bottom->Enable(editing&&pillar&&custom);pillar_style->Enable(editing&&pillar);
            };
            one_apply->Bind(wxEVT_CHECKBOX,[&](wxCommandEvent&){update_style_fields();});
            pillar_style->Bind(wxEVT_CHOICE,[&](wxCommandEvent&){if(pillar_style->GetSelection()!=0){one_percent->ChangeValue("0");one_bottom->ChangeValue("0");}update_style_fields();});
            show_override();show_suppression();
            // A separate editor explicitly adds/removes a persistent request
            // joining actual generated pillar axes. No preview-only rods.
            const std::string original_links=printed->config().support_manual_crossbrace_links.value;
            std::vector<sla::ManualCrossbraceLink> manual_links;
            const bool links_valid=sla::parse_manual_crossbrace_links(original_links,manual_links);
            std::optional<std::string> pending_links;
            std::optional<sla::CrossbraceModelRepairReport> model_repair_plan;
            auto* plan_repair=new wxButton(&dialog,wxID_ANY,_L("Find redundant crossbraces intersecting the model"));
            plan_repair->SetName("entropy-sla-model-brace-repair-plan");
            auto* apply_repair=new wxCheckBox(&dialog,wxID_ANY,_L("Apply recommended redundant brace removals"));
            apply_repair->SetName("entropy-sla-model-brace-repair-apply");apply_repair->Enable(false);
            plan_repair->Enable(can_overlay&&view&&links_valid&&suppressions_valid&&members.invalid_members==0&&
                members.valid_members==inspected_members.size()&&members.mesh_steps>=3);
            layout->Add(plan_repair,0,wxEXPAND|wxLEFT|wxRIGHT|wxBOTTOM,FromDIP(8));
            layout->Add(apply_repair,0,wxEXPAND|wxLEFT|wxRIGHT|wxBOTTOM,FromDIP(8));
            plan_repair->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){
                model_repair_plan.reset();apply_repair->SetValue(false);apply_repair->Enable(false);
                const auto* latest=m_plater->sla_print().get_print_object_by_model_object_id(object_id);
                if(!latest||!latest->is_step_done(slaposSupportTree)||latest->step_state_with_timestamp(slaposSupportTree).timestamp!=stamp||
                   (latest->config().hollowing_enable.value&&(&latest->get_mesh_to_print()==&latest->transformed_mesh()))){
                    details->SetValue(message+"\n"+_L("Support tree changed. Reopen the support quality report."));return;
                }
                try{
                    wxBusyCursor busy;
                    model_repair_plan=sla::propose_crossbrace_model_repairs(latest->get_mesh_to_print(),inspected_members,members.mesh_steps,manual_links,suppressions);
                    const auto& plan=*model_repair_plan;
                    wxString value="\n\n"+_L("Redundant crossbrace model collision repair plan")+"\n";
                    auto row=[&](const wxString& label,size_t n){value+=label+wxString::Format(": %llu\n",static_cast<unsigned long long>(n));};
                    row(_L("Redundant candidates checked"),plan.eligible);row(_L("Spatially separated pairs"),plan.separated);
                    row(_L("Exact Boolean attempts"),plan.exact_attempts);row(_L("Verified positive-volume pairs"),plan.positive);
                    row(_L("Verified zero-volume pairs"),plan.verified_zero);row(_L("Unverified component pairs"),plan.unverified);
                    row(_L("Stored manual branch anchors protected"),plan.protected_branches);
                    row(_L("Recommended redundant brace removals"),plan.recommended.size());
                    if(plan.limited||plan.unverified)value+=_L("Exact review incomplete. Unverified and unchecked pairs are not classified as clear.")+"\n";
                    for(const auto& r:plan.recommended)value+=wxString::Format("#%llu | %.4f mm³\n",static_cast<unsigned long long>(r.source_index+1),r.overlap_volume_mm3);
                    value+=_L("Only automatic braces with verified positive model overlap and a separate model-clear automatic connection on the same pillars are suggested. This is not a structural strength guarantee.");
                    details->SetValue(message+value);details->ShowPosition(details->GetLastPosition());
                    apply_repair->Enable(!plan.recommended.empty());
                }catch(const std::exception& e){details->SetValue(message+"\n"+from_u8(e.what()));}
            });
            struct PillarEntry { sla::CrossbraceAxisKey key;wxString label;sla::SupportMember member; };
            std::vector<PillarEntry> available_pillars;
            for(const auto& row:members.inspections)if(row.member.kind==sla::SupportMemberKind::Pillar) {
                const auto key=sla::crossbrace_axis_key(row.member.start,row.member.end);
                if(!key || (*key)[0]!=(*key)[3] || (*key)[1]!=(*key)[4])continue;
                size_t matches=0;
                for(const auto& item:members.inspections)if(item.member.kind==sla::SupportMemberKind::Pillar &&
                    sla::crossbrace_axis_key(item.member.start,item.member.end)==key)++matches;
                if(matches==1)available_pillars.push_back({*key,wxString::Format("#%llu  (%.2f, %.2f)  %.2f mm",
                    static_cast<unsigned long long>(row.index+1),row.member.start.x(),row.member.start.y(),
                    (row.member.end-row.member.start).norm()),row.member});
            }
            // Append real original automatic crossbraces after the pillars so
            // existing pillar-only choices and stored requests stay stable.
            for(const auto& row:members.inspections)if(row.member.kind==sla::SupportMemberKind::Crossbridge){
                const auto key=sla::crossbrace_axis_key(row.member.start,row.member.end);
                if(!key||((*key)[0]==(*key)[3]&&(*key)[1]==(*key)[4]))continue;
                size_t matches=0;
                for(const auto& item:members.inspections)if(sla::crossbrace_axis_key(item.member.start,item.member.end)==key)++matches;
                if(matches==1)available_pillars.push_back({*key,_L("Automatic crossbrace")+wxString::Format(" #%llu  A(%.2f, %.2f, %.2f) B(%.2f, %.2f, %.2f)",
                    static_cast<unsigned long long>(row.index+1),(*key)[0]/1000.,(*key)[1]/1000.,(*key)[2]/1000.,(*key)[3]/1000.,(*key)[4]/1000.,(*key)[5]/1000.),row.member});
            }
            // Only uniquely matched output rods of an actual stored manual
            // connection become explicit anchors. Root and dependent provenance
            // are different; unresolved or ambiguous rods are not offered.
            std::vector<std::optional<std::vector<sla::CrossbraceAxisKey>>> root_axes(manual_links.size()),connection_axes(manual_links.size());
            sla::ManualSupportDependencyGraph dependency_graph;
            if(const auto* latest=m_plater->sla_print().get_print_object_by_model_object_id(object_id)){
                if(latest->is_step_done(slaposSupportTree)&&latest->step_state_with_timestamp(slaposSupportTree).timestamp==stamp){
                    const auto cfg=make_support_cfg(latest->config());double ground=std::numeric_limits<double>::infinity();
                    for(const auto& entry:available_pillars)if(entry.member.kind==sla::SupportMemberKind::Pillar)
                        ground=std::min({ground,entry.member.start.z(),entry.member.end.z()});
                    dependency_graph=sla::analyze_manual_support_dependencies(manual_links,inspected_members,cfg.bridge_slope,cfg.max_bridge_length_mm,ground+cfg.base_height_mm);
                    for(size_t i=0;i<manual_links.size();++i){
                        connection_axes[i]=sla::actual_manual_connection_axes(manual_links[i],inspected_members,cfg.bridge_slope,cfg.max_bridge_length_mm,ground+cfg.base_height_mm);
                        if(!manual_links[i].first_manual&&!manual_links[i].second_manual)root_axes[i]=connection_axes[i];
                    }
                    for(const auto& row:members.inspections)if(row.member.kind==sla::SupportMemberKind::ManualCrossbridge){
                        const auto key=sla::crossbrace_axis_key(row.member.start,row.member.end);
                        if(!key)continue;
                        size_t owners=0,owner=0;
                        for(size_t i=0;i<connection_axes.size();++i)if(connection_axes[i]&&std::find(connection_axes[i]->begin(),connection_axes[i]->end(),*key)!=connection_axes[i]->end()){++owners;owner=i;}
                        if(owners==1)available_pillars.push_back({*key,(root_axes[owner]?_L("Root manual support rod"):_L("Dependent manual support rod"))+wxString::Format(" #%llu  A(%.2f, %.2f, %.2f) B(%.2f, %.2f, %.2f)",
                            static_cast<unsigned long long>(row.index+1),(*key)[0]/1000.,(*key)[1]/1000.,(*key)[2]/1000.,(*key)[3]/1000.,(*key)[4]/1000.,(*key)[5]/1000.),row.member});
                    }
                }
            }
            auto is_dependent_anchor=[&](const sla::CrossbraceAxisKey& key){
                for(size_t i=0;i<connection_axes.size();++i)
                    if(!root_axes[i]&&connection_axes[i]&&std::find(connection_axes[i]->begin(),connection_axes[i]->end(),key)!=connection_axes[i]->end())return true;
                return false;
            };
            auto protects_dependent=[&](size_t index){
                if(index>=manual_links.size())return false;
                for(size_t i=0;i<manual_links.size();++i){
                    if(i==index)continue;
                    const auto& link=manual_links[i];
                    if(link.first_manual||link.second_manual){
                        if(!connection_axes[index])return true;
                        const auto& key=link.first_manual?link.first:link.second;
                        if(std::find(connection_axes[index]->begin(),connection_axes[index]->end(),key)!=connection_axes[index]->end())return true;
                    }
                }
                return false;
            };
            auto* manual_edit=new wxButton(&dialog,wxID_ANY,_L("Manual pillar and branch connections..."));
            manual_edit->SetName("entropy-sla-manual-brace-editor");
            manual_edit->Enable(can_overlay && view && links_valid && (available_pillars.size()>=2 || !manual_links.empty()));
            layout->Add(manual_edit,0,wxEXPAND|wxLEFT|wxRIGHT|wxBOTTOM,FromDIP(8));
            manual_edit->Bind(wxEVT_BUTTON,[&](wxCommandEvent&) {
                if(apply_braces->GetValue() || one_apply->GetValue() || remove_brace->GetValue() || restore_braces->GetValue()) {
                    wxMessageBox(_L("Apply one support edit at a time."),_L("Manual pillar connections"),wxOK|wxICON_WARNING,&dialog);
                    return;
                }
                wxDialog edit(&dialog,wxID_ANY,_L("Manual pillar connections"),wxDefaultPosition,
                    FromDIP(wxSize(790,710)),wxDEFAULT_DIALOG_STYLE|wxRESIZE_BORDER);
                edit.SetName("entropy-sla-manual-brace-dialog");
                auto* box=new wxBoxSizer(wxVERTICAL);
                auto* operation=new wxChoice(&edit,wxID_ANY);
                operation->SetName("entropy-sla-manual-operation");
                operation->Append(_L("Add connection to one generated manual rod, pillar or automatic brace"));
                for(size_t i=0;i<manual_links.size();++i) {
                    const auto& row=manual_links[i];
                    operation->Append(_L("Remove stored link")+wxString::Format(" #%llu  (%.2f, %.2f) %d%% / (%.2f, %.2f) %d%%",
                        static_cast<unsigned long long>(i+1),row.first[0]/1000.,row.first[1]/1000.,row.first_height,
                        row.second[0]/1000.,row.second[1]/1000.,row.second_height));
                }
                for(size_t i=0;i<manual_links.size();++i) {
                    const auto& row=manual_links[i];
                    operation->Append(_L("Edit stored link")+wxString::Format(" #%llu  (%.2f, %.2f) %d%% / (%.2f, %.2f) %d%%, %d%%",
                        static_cast<unsigned long long>(i+1),row.first[0]/1000.,row.first[1]/1000.,row.first_height,
                        row.second[0]/1000.,row.second[1]/1000.,row.second_height,row.diameter_percent));
                }
                struct CascadeOption { size_t root=0,removed=0; };
                std::vector<CascadeOption> cascades;
                if(dependency_graph.complete)for(size_t i=0;i<manual_links.size();++i){
                    auto proposal=manual_links;size_t removed=0;
                    if(sla::remove_manual_subtree(proposal,i,dependency_graph,removed)){
                        cascades.push_back({i,removed});
                        operation->Append((dependency_graph.parent[i]?_L("Remove branch and descendants (one undo)"):_L("Remove root and dependent branches (one undo)"))+
                            wxString::Format(" #%llu | %llu",static_cast<unsigned long long>(i+1),static_cast<unsigned long long>(removed)));
                    }
                }

                for(const auto& option:cascades)
                    operation->Append(_L("Move connected subtree (preserve descendants)")+wxString::Format(" #%llu | %llu",
                        static_cast<unsigned long long>(option.root+1),static_cast<unsigned long long>(option.removed)));
                auto moving_index=[&](int op)->std::optional<size_t>{
                    const int first_move=2*int(manual_links.size())+1+int(cascades.size());
                    if(op<first_move||size_t(op-first_move)>=cascades.size())return {};
                    return cascades[size_t(op-first_move)].root;
                };
                operation->SetSelection(available_pillars.size()>=2?0:1);
                box->Add(operation,0,wxEXPAND|wxALL,FromDIP(8));
                auto* dependency_summary=new wxStaticText(&edit,wxID_ANY,_L("Verified support dependencies")+wxString::Format(": %llu | %llu / %llu",
                    static_cast<unsigned long long>(dependency_graph.verified_edges),static_cast<unsigned long long>(dependency_graph.verified_outputs),static_cast<unsigned long long>(manual_links.size()))+
                    (dependency_graph.complete?wxString{}:" | "+_L("Incomplete graph; subtree removal disabled")));
                dependency_summary->SetName("entropy-sla-manual-dependency-summary");box->Add(dependency_summary,0,wxLEFT|wxRIGHT,FromDIP(8));
                auto* dependency_view=new wxButton(&edit,wxID_ANY,_L("View actual support dependency tree"));
                dependency_view->SetName("entropy-sla-manual-dependency-tree-open");dependency_view->Enable(!manual_links.empty());
                box->Add(dependency_view,0,wxEXPAND|wxLEFT|wxRIGHT,FromDIP(8));
                auto* grid=new wxFlexGridSizer(2,FromDIP(6),FromDIP(6));grid->AddGrowableCol(1,1);
                auto* first=new wxChoice(&edit,wxID_ANY);first->SetName("entropy-sla-manual-first");
                auto* second=new wxChoice(&edit,wxID_ANY);second->SetName("entropy-sla-manual-second");
                for(const auto& row:available_pillars){first->Append(row.label);second->Append(row.label);}
                if(available_pillars.size()>=2){first->SetSelection(0);second->SetSelection(1);}
                grid->Add(new wxStaticText(&edit,wxID_ANY,_L("First generated support member")),0,wxALIGN_CENTER_VERTICAL);
                grid->Add(first,1,wxEXPAND);
                auto* first_height=new wxTextCtrl(&edit,wxID_ANY,"23");first_height->SetName("entropy-sla-manual-first-height");
                grid->Add(new wxStaticText(&edit,wxID_ANY,_L("First position along axis A–B (%)")),0,wxALIGN_CENTER_VERTICAL);
                grid->Add(first_height,1,wxEXPAND);
                grid->Add(new wxStaticText(&edit,wxID_ANY,_L("Second generated support member")),0,wxALIGN_CENTER_VERTICAL);
                grid->Add(second,1,wxEXPAND);
                auto* second_height=new wxTextCtrl(&edit,wxID_ANY,"79");second_height->SetName("entropy-sla-manual-second-height");
                grid->Add(new wxStaticText(&edit,wxID_ANY,_L("Second position along axis A–B (%)")),0,wxALIGN_CENTER_VERTICAL);
                grid->Add(second_height,1,wxEXPAND);
                auto* diameter=new wxTextCtrl(&edit,wxID_ANY,"80");diameter->SetName("entropy-sla-manual-diameter");
                grid->Add(new wxStaticText(&edit,wxID_ANY,_L("Diameter relative to smaller pillar (%)")),0,wxALIGN_CENTER_VERTICAL);
                grid->Add(diameter,1,wxEXPAND);
                auto* repeat=new wxTextCtrl(&edit,wxID_ANY,"1");repeat->SetName("entropy-sla-manual-repeat");
                grid->Add(new wxStaticText(&edit,wxID_ANY,_L("Number of repeated links (1–5)")),0,wxALIGN_CENTER_VERTICAL);
                grid->Add(repeat,1,wxEXPAND);
                auto* repeat_step=new wxTextCtrl(&edit,wxID_ANY,"15");repeat_step->SetName("entropy-sla-manual-repeat-step");
                grid->Add(new wxStaticText(&edit,wxID_ANY,_L("Height step per link (%)")),0,wxALIGN_CENTER_VERTICAL);
                grid->Add(repeat_step,1,wxEXPAND);
                auto* joint_percent=new wxTextCtrl(&edit,wxID_ANY,"0");joint_percent->SetName("entropy-sla-manual-joint-percent");
                grid->Add(new wxStaticText(&edit,wxID_ANY,_L("Split joint position (0 = straight, 20–80%)")),0,wxALIGN_CENTER_VERTICAL);
                grid->Add(joint_percent,1,wxEXPAND);
                grid->Add(new wxStaticText(&edit,wxID_ANY,_L("Joint X / Y / Z offset (mm, ±3)")),0,wxALIGN_CENTER_VERTICAL);
                auto* offsets=new wxBoxSizer(wxHORIZONTAL);
                auto* joint_x=new wxTextCtrl(&edit,wxID_ANY,"0");joint_x->SetName("entropy-sla-manual-joint-x");
                auto* joint_y=new wxTextCtrl(&edit,wxID_ANY,"0");joint_y->SetName("entropy-sla-manual-joint-y");
                auto* joint_z=new wxTextCtrl(&edit,wxID_ANY,"0");joint_z->SetName("entropy-sla-manual-joint-z");
                for(auto* field:{joint_x,joint_y,joint_z})offsets->Add(field,1,wxEXPAND|wxRIGHT,FromDIP(4));
                grid->Add(offsets,1,wxEXPAND);
                box->Add(grid,0,wxEXPAND|wxALL,FromDIP(8));
                auto* joint_hint=new wxStaticText(&edit,wxID_ANY,_L("A split uses two actual pillars, one intermediate native junction and two downward rods. Joint offsets are in print coordinates. Set position and offsets to zero to merge back to a straight connection. Every section must pass clearance; review the generated count."));
                joint_hint->Wrap(FromDIP(600));box->Add(joint_hint,0,wxEXPAND|wxALL,FromDIP(4));
                auto* series_hint=new wxStaticText(&edit,wxID_ANY,_L("New links can repeat up or down along both pillars. All planned links must fit, clear the model and stay separated before saving. Actual generation still verifies each link."));
                series_hint->Wrap(FromDIP(550));box->Add(series_hint,0,wxEXPAND|wxALL,FromDIP(8));
                auto* hint=new wxStaticText(&edit,wxID_ANY,_L("Height 10–90%, diameter 50–100%. The native tree matches actual pillar axes and checks slope, length, base clearance and model envelope. Unmatched or obstructed requests are not generated. Review generated counts after rebuilding; this is not a strength guarantee."));
                hint->Wrap(FromDIP(550));box->Add(hint,0,wxEXPAND|wxALL,FromDIP(8));
                auto* scale_subtree=new wxCheckBox(&edit,wxID_ANY,_L("Scale descendant diameters with selected subtree root"));
                scale_subtree->SetName("entropy-sla-manual-scale-descendants");scale_subtree->SetValue(false);
                box->Add(scale_subtree,0,wxALL|wxEXPAND,FromDIP(4));
                auto* reanchor=new wxCheckBox(&edit,wxID_ANY,_L("Re-anchor external end of selected dependent subtree"));
                reanchor->SetName("entropy-sla-manual-reanchor-external");reanchor->SetValue(false);
                reanchor->SetToolTip(_L("External re-anchoring may reposition descendant attachments along their same physical anchors to remain clear. Review the actual preview and maximum adjustment before applying."));
                box->Add(reanchor,0,wxALL|wxEXPAND,FromDIP(4));
                auto* reparent=new wxCheckBox(&edit,wxID_ANY,_L("Re-anchor manual parent of selected dependent subtree"));
                reparent->SetName("entropy-sla-manual-reanchor-parent");reparent->SetValue(false);
                reparent->SetToolTip(_L("Select a verified manual rod outside this subtree. Parent attachment provenance and all descendants are rechecked."));
                box->Add(reparent,0,wxALL|wxEXPAND,FromDIP(4));
                auto* preview_link=new wxButton(&edit,wxID_ANY,_L("Preview actual connection geometry"));
                preview_link->SetName("entropy-sla-manual-preview");box->Add(preview_link,0,wxEXPAND|wxLEFT|wxRIGHT,FromDIP(8));
                auto* preview_row=new wxBoxSizer(wxHORIZONTAL);
                auto* preview_details=new wxTextCtrl(&edit,wxID_ANY,"",wxDefaultPosition,FromDIP(wxSize(410,112)),wxTE_MULTILINE|wxTE_READONLY);
                preview_details->SetName("entropy-sla-manual-preview-detail");preview_row->Add(preview_details,1,wxEXPAND|wxALL,FromDIP(4));
                auto* preview_bitmap=new wxStaticBitmap(&edit,wxID_ANY,wxNullBitmap,wxDefaultPosition,FromDIP(wxSize(300,112)));
                preview_bitmap->SetName("entropy-sla-manual-preview-bitmap");preview_row->Add(preview_bitmap,0,wxALIGN_CENTER_VERTICAL|wxALL,FromDIP(4));
                box->Add(preview_row,0,wxEXPAND|wxALL,FromDIP(4));
                std::string verified_reanchor_payload;
                auto clear_preview=[&]{verified_reanchor_payload.clear();preview_details->ChangeValue("");preview_bitmap->SetBitmap(wxNullBitmap);};
                auto read_preview_spec=[&]()->std::optional<sla::ManualCrossbraceLink>{
                    const int a=first->GetSelection(),b=second->GetSelection();
                    long ha=0,hb=0,d=0,jp=0,n=0;double jx=0.,jy=0.,jz=0.;
                    if(a<0||b<0||a==b||size_t(a)>=available_pillars.size()||size_t(b)>=available_pillars.size()||
                       !first_height->GetValue().ToLong(&ha)||!second_height->GetValue().ToLong(&hb)||!diameter->GetValue().ToLong(&d)||
                       !joint_percent->GetValue().ToLong(&jp)||!repeat->GetValue().ToLong(&n)||n!=1||
                       ha<10||ha>90||hb<10||hb>90||d<50||d>100||(jp!=0&&(jp<20||jp>80))||
                       !joint_x->GetValue().ToDouble(&jx)||!joint_y->GetValue().ToDouble(&jy)||!joint_z->GetValue().ToDouble(&jz)||
                       !std::isfinite(jx)||!std::isfinite(jy)||!std::isfinite(jz)||std::abs(jx)>3.||std::abs(jy)>3.||std::abs(jz)>3.)return {};
                    sla::ManualCrossbraceLink spec{available_pillars[size_t(a)].key,available_pillars[size_t(b)].key,int(ha),int(hb),int(d)};
                    spec.joint_percent=int(jp);spec.joint_offset_um={int(std::llround(jx*1000.)),int(std::llround(jy*1000.)),int(std::llround(jz*1000.))};
                    spec.first_manual=available_pillars[size_t(a)].member.kind==sla::SupportMemberKind::ManualCrossbridge;
                    spec.second_manual=available_pillars[size_t(b)].member.kind==sla::SupportMemberKind::ManualCrossbridge;
                    spec.chain_anchor=(spec.first_manual&&is_dependent_anchor(spec.first))||(spec.second_manual&&is_dependent_anchor(spec.second));
                    return spec;
                };
                preview_link->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){
                    clear_preview();
                    const auto spec=read_preview_spec();
                    if(!spec){preview_details->ChangeValue(_L("Enter valid single-link parameters. Repeated links are validated when saved."));return;}
                    const auto* latest=m_plater?m_plater->sla_print().get_print_object_by_model_object_id(object_id):nullptr;
                    if(!latest||!latest->is_step_done(slaposSupportTree)||latest->step_state_with_timestamp(slaposSupportTree).timestamp!=stamp){
                        preview_details->ChangeValue(_L("Support tree changed. Reopen the support quality report."));return;
                    }
                    try{
                        const auto config=make_support_cfg(latest->config());double ground=std::numeric_limits<double>::infinity();
                        for(const auto& item:available_pillars)ground=std::min({ground,item.member.start.z(),item.member.end.z()});
                        const sla::IndexedMesh indexed(latest->get_mesh_to_print().its);
                        const int op=operation->GetSelection(),count=int(manual_links.size());
                        const bool relocating=op>count&&op<=2*count&&
                            (manual_links[size_t(op-count-1)].first_manual||manual_links[size_t(op-count-1)].second_manual);
                        const auto moving=moving_index(op);
                        sla::ManualSubtreeRelocationPlan subtree;
                        sla::ManualDependentRelocationPreview relocation;
                        auto report=sla::preview_manual_crossbrace(*spec,available_pillars[size_t(first->GetSelection())].member,
                            available_pillars[size_t(second->GetSelection())].member,indexed,config.bridge_slope,config.max_bridge_length_mm,
                            ground+config.base_height_mm,config.safety_distance_mm);
                        if(relocating){
                            relocation=sla::preview_manual_dependent_relocation(manual_links[size_t(op-count-1)],*spec,inspected_members,indexed,
                                config.bridge_slope,config.max_bridge_length_mm,ground+config.base_height_mm,config.safety_distance_mm);
                            if(!relocation.source_verified){preview_details->ChangeValue(_L("Existing dependent rod is missing or ambiguous; relocation is not applied."));return;}
                            report=relocation.proposed;
                        }
                        if(moving){
                            subtree=sla::plan_manual_subtree_relocation(manual_links,*moving,*spec,dependency_graph,inspected_members,indexed,
                                config.bridge_slope,config.max_bridge_length_mm,ground+config.base_height_mm,config.safety_distance_mm,scale_subtree->GetValue(),reanchor->GetValue(),reparent->GetValue());
                            if(!subtree.valid){preview_details->ChangeValue(_L("Connected subtree relocation is obstructed, unchanged or cannot preserve every verified descendant.")+"\n"+wxString::Format("#%llu ",static_cast<unsigned long long>(subtree.blocked_request))+from_u8(subtree.failure_reason));return;}
                        }
                        if(!report.geometry_valid){preview_details->ChangeValue(_L("Proposed link is outside the native slope, length, diameter or joint limits."));return;}
                        wxString detail=_L("Proposed physical sections")+wxString::Format(": %llu\n",static_cast<unsigned long long>(report.sections.size()))+
                            _L("Total proposed rod length")+wxString::Format(": %.3f mm\n",report.total_length_mm);
                        detail+=_L("Model envelope screening")+": "+(report.model_clear?_L("Envelope clear"):_L("Envelope obstructed"))+"\n";
                        if(moving){
                            detail+=_L("Verified remapped subtree requests and rods")+wxString::Format(": %llu | %llu\n",
                                static_cast<unsigned long long>(subtree.moved_requests),static_cast<unsigned long long>(subtree.proposed_rods));
                            detail+=_L("Automatically adjusted descendant anchors")+wxString::Format(": %llu | %d%%\n",
                                static_cast<unsigned long long>(subtree.adjusted_descendants),subtree.max_anchor_adjustment_percent);
                            if(scale_subtree->GetValue())detail+=_L("Scaled descendant diameters")+wxString::Format(": %llu | %.2f%%\n",static_cast<unsigned long long>(subtree.scaled_descendants),subtree.diameter_scale*100.);
                            if(reanchor->GetValue()&&!reparent->GetValue())detail+=_L("Verified external anchor replaced; manual parent retained.")+"\n";
                            if(reparent->GetValue())detail+=_L("Verified manual parent replaced; descendants remapped without cycles.")+"\n";
                            if(reanchor->GetValue()||reparent->GetValue())detail+=_L("External re-anchoring may reposition descendant attachments along their same physical anchors to remain clear. Review the actual preview and maximum adjustment before applying.")+"\n";
                            detail+=_L("Complete verified subtree rod preview")+wxString::Format(": %llu\n",static_cast<unsigned long long>(subtree.preview_rods.size()));
                            for(const auto& rod:subtree.preview_rods){detail+=wxString::Format("#%llu | %.3f → %.3f mm | Ø %.3f → %.3f mm\n",
                                static_cast<unsigned long long>(rod.request_index+1),(rod.before.end-rod.before.start).norm(),(rod.after.end-rod.after.start).norm(),2.*rod.before.start_radius,2.*rod.after.start_radius);}
                            detail+=_L("XY / XZ projections: gray original rods, cyan selected request, magenta descendants.")+"\n";


                        }

                        if(relocating)detail+=_L("Other member clearance for relocation")+": "+
                            (relocation.other_members_clear?_L("Other members clear"):_L("Other members obstructed"))+"\n";

                        for(size_t i=0;i<report.sections.size();++i){
                            const auto& leg=report.sections[i];const Vec3d delta=leg.end-leg.start;
                            detail+=wxString::Format("#%llu | %.3f mm | %.2f° | Ø %.3f mm | ",static_cast<unsigned long long>(i+1),
                                delta.norm(),std::atan2(std::abs(delta.z()),delta.head<2>().norm())*180./std::acos(-1.),2.*leg.start_radius)+
                                (report.model_clear_by_section[i]?_L("Envelope clear"):_L("Envelope obstructed"))+"\n";
                        }
                        if(report.sections.size()==2){
                            const auto& joint=report.sections.front().end;
                            detail+=_L("Proposed joint XYZ")+wxString::Format(": %.3f, %.3f, %.3f mm\n",joint.x(),joint.y(),joint.z());
                        }
                        detail+=_L("Profile projection and model-envelope check only; the final native rebuild still checks other members and bridge clearance.");
                        if(moving&&(reanchor->GetValue()||reparent->GetValue())&&subtree.valid)verified_reanchor_payload=sla::serialize_manual_crossbrace_links(subtree.links);
                        preview_details->ChangeValue(detail);
                        constexpr int w=300,h=112;
                        wxBitmap bmp(w,h,24);
                        if(bmp.IsOk()&&moving&&!subtree.preview_rods.empty()){
                            {wxMemoryDC dc(bmp);dc.SetBackground(wxBrush(wxColour(20,28,39)));dc.Clear();dc.SetTextForeground(wxColour(219,230,238));
                            auto draw_projection=[&](int left,int axis,const wxString& label){
                                constexpr int view_width=150,top=18,bottom=h-7;
                                auto project=[&](const Vec3d& pos){return Vec2d(pos.x(),pos[axis]);};
                                Vec2d lo=Vec2d::Constant(std::numeric_limits<double>::infinity()),hi=-lo;
                                for(const auto& rod:subtree.preview_rods)for(const auto& leg:{rod.before,rod.after})
                                    for(const auto& pos:{leg.start,leg.end}){const Vec2d q=project(pos);lo=lo.cwiseMin(q);hi=hi.cwiseMax(q);}
                                const double scale=std::min((view_width-16.)/std::max(1.e-6,hi.x()-lo.x()),double(bottom-top)/std::max(1.e-6,hi.y()-lo.y()));
                                auto screen=[&](const Vec3d& pos){const Vec2d q=project(pos);return wxPoint(left+int(std::lround(view_width*.5+(q.x()-(lo.x()+hi.x())*.5)*scale)),int(std::lround((top+bottom)*.5-(q.y()-(lo.y()+hi.y())*.5)*scale)));};
                                dc.DrawText(label,left+6,2);
                                // A wider old-geometry stroke and hollow endpoints remain
                                // visible when the real old and proposed projections coincide.
                                dc.SetPen(wxPen(wxColour(111,126,145),5));dc.SetBrush(*wxTRANSPARENT_BRUSH);
                                for(const auto& rod:subtree.preview_rods){dc.DrawLine(screen(rod.before.start),screen(rod.before.end));dc.DrawCircle(screen(rod.before.start),5);dc.DrawCircle(screen(rod.before.end),5);}
                                for(const auto& rod:subtree.preview_rods){
                                    const wxColour color=rod.request_index==*moving?wxColour(56,216,237):wxColour(220,76,189);
                                    dc.SetPen(wxPen(color,2));dc.SetBrush(wxBrush(color));
                                    dc.DrawLine(screen(rod.after.start),screen(rod.after.end));dc.DrawCircle(screen(rod.after.start),2);dc.DrawCircle(screen(rod.after.end),2);
                                }
                            };
                            draw_projection(0,1,"XY");draw_projection(150,2,"XZ");dc.SetPen(wxPen(wxColour(111,126,145),1));dc.DrawLine(149,0,149,h);
                            dc.SelectObject(wxNullBitmap);}
                            preview_bitmap->SetBitmap(bmp);edit.Layout();
                        }else if(bmp.IsOk()){
                            const Vec3d origin=report.sections.front().start;
                            Vec2d axis=(report.sections.back().end-origin).head<2>();axis.normalize();
                            auto project=[&](const Vec3d& point){return Vec2d((point-origin).head<2>().dot(axis),point.z());};
                            double xmin=std::numeric_limits<double>::infinity(),xmax=-xmin,zmin=xmin,zmax=-xmin;
                            for(const auto& leg:report.sections)for(const auto& pos:{leg.start,leg.end}){
                                const Vec2d q=project(pos);xmin=std::min(xmin,q.x());xmax=std::max(xmax,q.x());zmin=std::min(zmin,q.y());zmax=std::max(zmax,q.y());
                            }
                            const double scale=std::min((w-28.)/std::max(1.e-6,xmax-xmin),(h-24.)/std::max(1.e-6,zmax-zmin));
                            auto screen=[&](const Vec3d& pos){const Vec2d q=project(pos);return wxPoint(int(std::lround(w*.5+(q.x()-(xmin+xmax)*.5)*scale)),
                                int(std::lround(h*.5-(q.y()-(zmin+zmax)*.5)*scale)));};
                            {
                                wxMemoryDC dc(bmp);dc.SetBackground(wxBrush(wxColour(20,28,39)));dc.Clear();
                                for(size_t i=0;i<report.sections.size();++i){
                                    const auto& leg=report.sections[i];
                                    const wxColour color=report.model_clear_by_section[i]?wxColour(56,216,237):wxColour(255,75,70);
                                    dc.SetPen(wxPen(color,3));dc.SetBrush(wxBrush(color));
                                    const auto a=screen(leg.start),b=screen(leg.end);dc.DrawLine(a,b);dc.DrawCircle(a,3);dc.DrawCircle(b,3);
                                }
                                dc.SelectObject(wxNullBitmap);
                            }
                            preview_bitmap->SetBitmap(bmp);edit.Layout();
                        }
                    }catch(const std::exception& ex){preview_details->ChangeValue(from_u8(ex.what()));}
                });
                scale_subtree->Bind(wxEVT_CHECKBOX,[&](wxCommandEvent&){clear_preview();});
                for(auto* field:{first_height,second_height,diameter,repeat,repeat_step,joint_percent,joint_x,joint_y,joint_z})
                    field->Bind(wxEVT_TEXT,[&](wxCommandEvent& event){clear_preview();event.Skip();});
                for(auto* choice:{first,second})choice->Bind(wxEVT_CHOICE,[&](wxCommandEvent& event){clear_preview();event.Skip();});
                auto show_operation=[&]() {
                    const int op=operation->GetSelection();
                    const int count=int(manual_links.size());
                    const auto moving=moving_index(op);
                    const bool modifying=(op>count&&op<=2*count)||moving.has_value();
                    const bool editable=(op==0 || modifying) && available_pillars.size()>=2;
                    preview_link->Enable(editable);clear_preview();
                    scale_subtree->SetValue(false);scale_subtree->Enable(moving.has_value()&&editable);
                    reanchor->SetValue(false);reanchor->Enable(moving.has_value()&&editable&&manual_links[*moving].first_manual!=manual_links[*moving].second_manual);
                    reparent->SetValue(false);reparent->Enable(reanchor->IsEnabled());
                    if(modifying) {
                        const auto& link=manual_links[moving?*moving:size_t(op-count-1)];
                        auto find_pillar=[&](const sla::CrossbraceAxisKey& key,bool manual)->int {
                            for(size_t i=0;i<available_pillars.size();++i)
                                if(available_pillars[i].key==key&&(available_pillars[i].member.kind==sla::SupportMemberKind::ManualCrossbridge)==manual)return int(i);
                            return wxNOT_FOUND;
                        };
                        first->SetSelection(find_pillar(link.first,link.first_manual));second->SetSelection(find_pillar(link.second,link.second_manual));
                        first_height->ChangeValue(wxString::Format("%d",link.first_height));
                        second_height->ChangeValue(wxString::Format("%d",link.second_height));
                        diameter->ChangeValue(wxString::Format("%d",link.diameter_percent));
                        joint_percent->ChangeValue(wxString::Format("%d",link.joint_percent));
                        joint_x->ChangeValue(wxString::Format("%.3f",double(link.joint_offset_um[0])*.001));
                        joint_y->ChangeValue(wxString::Format("%.3f",double(link.joint_offset_um[1])*.001));
                        joint_z->ChangeValue(wxString::Format("%.3f",double(link.joint_offset_um[2])*.001));
                    } else if(op==0) {
                        first->SetSelection(available_pillars.size()>=2?0:wxNOT_FOUND);
                        second->SetSelection(available_pillars.size()>=2?1:wxNOT_FOUND);
                        first_height->ChangeValue("23");second_height->ChangeValue("79");diameter->ChangeValue("80");
                        joint_percent->ChangeValue("0");joint_x->ChangeValue("0");joint_y->ChangeValue("0");joint_z->ChangeValue("0");
                    }
                    first->Enable(editable&&!moving);second->Enable(editable&&!moving);first_height->Enable(editable);second_height->Enable(editable);diameter->Enable(editable);
                    joint_percent->Enable(editable);joint_x->Enable(editable);joint_y->Enable(editable);joint_z->Enable(editable);
                    repeat->Enable(op==0 && editable);repeat_step->Enable(op==0 && editable);
                    repeat->ChangeValue("1");repeat_step->ChangeValue("15");
                };
                auto update_reanchor_fields=[&](wxCommandEvent&){
                    const auto moving=moving_index(operation->GetSelection());if(!moving)return;
                    const auto& link=manual_links[*moving];
                    auto update=[&](wxChoice* choice,const sla::CrossbraceAxisKey& original,bool manual){
                        const bool enabled=manual?reparent->GetValue():reanchor->GetValue();
                        if(!enabled)for(size_t i=0;i<available_pillars.size();++i)
                            if(available_pillars[i].key==original&&(available_pillars[i].member.kind==sla::SupportMemberKind::ManualCrossbridge)==manual){choice->SetSelection(int(i));break;}
                        choice->Enable(enabled);
                    };
                    update(first,link.first,link.first_manual);update(second,link.second,link.second_manual);clear_preview();
                };
                reanchor->Bind(wxEVT_CHECKBOX,update_reanchor_fields);reparent->Bind(wxEVT_CHECKBOX,update_reanchor_fields);
                operation->Bind(wxEVT_CHOICE,[&](wxCommandEvent&){show_operation();});show_operation();
                dependency_view->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){
                    wxDialog hierarchy(&edit,wxID_ANY,_L("Actual support dependency tree"),wxDefaultPosition,FromDIP(wxSize(780,470)),
                        wxDEFAULT_DIALOG_STYLE|wxRESIZE_BORDER);
                    hierarchy.SetName("entropy-sla-manual-dependency-tree-dialog");
                    auto* pane=new wxBoxSizer(wxVERTICAL);
                    auto* body=new wxBoxSizer(wxHORIZONTAL);
                    auto* tree=new wxTreeCtrl(&hierarchy,wxID_ANY,wxDefaultPosition,FromDIP(wxSize(330,335)),wxTR_HAS_BUTTONS|wxTR_LINES_AT_ROOT|wxTR_SINGLE);
                    tree->SetName("entropy-sla-manual-dependency-tree");body->Add(tree,1,wxALL|wxEXPAND,FromDIP(6));
                    auto* actual_detail=new wxTextCtrl(&hierarchy,wxID_ANY,"",wxDefaultPosition,FromDIP(wxSize(400,335)),wxTE_MULTILINE|wxTE_READONLY);
                    actual_detail->SetName("entropy-sla-manual-dependency-tree-detail");body->Add(actual_detail,1,wxALL|wxEXPAND,FromDIP(6));
                    pane->Add(body,1,wxEXPAND);
                    const auto root=tree->AddRoot(_L("Generated manual support requests"));
                    std::vector<wxTreeItemId> nodes(manual_links.size());
                    auto node_label=[&](size_t i){
                        const auto& row=manual_links[i];
                        const auto kind=(!row.first_manual&&!row.second_manual)?_L("Root manual support rod"):
                            row.chain_anchor?_L("Chained dependent branch"):_L("Dependent manual support rod");
                        const auto count=i<dependency_graph.output_axes.size()&&dependency_graph.output_axes[i]?
                            dependency_graph.output_axes[i]->size():0;
                        return wxString::Format("#%llu ",static_cast<unsigned long long>(i+1))+kind+
                            wxString::Format(" | %llu",static_cast<unsigned long long>(count));
                    };
                    if(dependency_graph.complete){
                        std::function<void(size_t,const wxTreeItemId&)> append=[&](size_t i,const wxTreeItemId& parent){
                            nodes[i]=tree->AppendItem(parent,node_label(i));
                            for(size_t j=0;j<manual_links.size();++j)
                                if(dependency_graph.parent[j]&&*dependency_graph.parent[j]==i)append(j,nodes[i]);
                        };
                        for(size_t i=0;i<manual_links.size();++i)if(!dependency_graph.parent[i])append(i,root);
                    }else{
                        // Show the actual request list but do not infer any
                        // parent hierarchy from a partially resolved graph.
                        for(size_t i=0;i<manual_links.size();++i)nodes[i]=tree->AppendItem(root,node_label(i));
                    }
                    auto* buttons=new wxBoxSizer(wxHORIZONTAL);
                    auto* edit_node=new wxButton(&hierarchy,wxID_ANY,_L("Select edit action"));edit_node->SetName("entropy-sla-manual-dependency-edit");
                    auto* remove_node=new wxButton(&hierarchy,wxID_ANY,_L("Select removal action"));remove_node->SetName("entropy-sla-manual-dependency-remove");
                    edit_node->Enable(false);remove_node->Enable(false);buttons->Add(edit_node,0,wxALL,FromDIP(4));buttons->Add(remove_node,0,wxALL,FromDIP(4));
                    buttons->AddStretchSpacer();buttons->Add(new wxButton(&hierarchy,wxID_CANCEL,_L("Cancel")),0,wxALL,FromDIP(4));
                    pane->Add(buttons,0,wxEXPAND|wxALL,FromDIP(4));
                    std::optional<size_t> selected;
                    int removal_action=wxNOT_FOUND;
                    auto update_node=[&](wxTreeEvent& event){
                        selected.reset();removal_action=wxNOT_FOUND;edit_node->Enable(false);remove_node->Enable(false);
                        const auto item=event.GetItem();
                        for(size_t i=0;i<nodes.size();++i)if(nodes[i]==item){selected=i;break;}
                        if(!selected){
                            actual_detail->ChangeValue(dependency_graph.complete?_L("Select a generated request to view its exact axes."):_L("Incomplete graph; subtree removal disabled"));
                            return;
                        }
                        const size_t i=*selected;
                        wxString description=node_label(i)+"\n";
                        if(dependency_graph.complete&&dependency_graph.parent[i])
                            description+=_L("Actual parent request")+wxString::Format(": #%llu\n",static_cast<unsigned long long>(*dependency_graph.parent[i]+1));
                        if(i<dependency_graph.output_axes.size()&&dependency_graph.output_axes[i]){
                            const auto& axes=*dependency_graph.output_axes[i];
                            description+=_L("Verified output axes")+wxString::Format(": %llu\n",static_cast<unsigned long long>(axes.size()));
                            for(const auto& key:axes)description+=wxString::Format("A(%.3f, %.3f, %.3f) B(%.3f, %.3f, %.3f) mm\n",
                                key[0]*.001,key[1]*.001,key[2]*.001,key[3]*.001,key[4]*.001,key[5]*.001);
                        }else description+=_L("Actual output missing or ambiguous")+"\n";
                        if(dependency_graph.complete){
                            if(!protects_dependent(i))removal_action=int(i+1);
                            for(size_t j=0;j<cascades.size();++j)if(cascades[j].root==i){
                                removal_action=int(2*manual_links.size()+1+j);
                                description+=_L("Requests in removable subtree")+wxString::Format(": %llu\n",static_cast<unsigned long long>(cascades[j].removed));break;
                            }
                            edit_node->Enable(!protects_dependent(i));
                            remove_node->Enable(removal_action!=wxNOT_FOUND);
                        }else description+=_L("Incomplete graph; subtree removal disabled")+"\n";
                        actual_detail->ChangeValue(description);
                    };
                    tree->Bind(wxEVT_TREE_SEL_CHANGED,update_node);
                    auto apply_action=[&](int index){
                        if(index==wxNOT_FOUND)return;
                        operation->SetSelection(index);show_operation();hierarchy.EndModal(wxID_OK);
                    };
                    edit_node->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){if(selected&&edit_node->IsEnabled())apply_action(int(manual_links.size()+1+*selected));});
                    remove_node->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){if(remove_node->IsEnabled())apply_action(removal_action);});
                    hierarchy.SetSizer(pane);tree->ExpandAll();tree->SelectItem(root);hierarchy.CentreOnParent();resin_ui::show_dialog(hierarchy);
                });

                box->Add(edit.CreateButtonSizer(wxOK|wxCANCEL),0,wxEXPAND|wxALL,FromDIP(8));
                edit.SetSizer(box);edit.CentreOnParent();
                if(resin_ui::show_dialog(edit)!=wxID_OK)return;
                auto next=manual_links;
                const int op=operation->GetSelection();
                bool valid=false;
                const int count=int(next.size());
                if(op>0&&op<=2*count){
                    const size_t target=size_t(op<=count?op-1:op-count-1);
                    if(protects_dependent(target)){
                        wxMessageBox(_L("Remove dependent branches before editing or removing their parent manual rod."),_L("Manual pillar connections"),wxOK|wxICON_WARNING,&dialog);
                        return;
                    }
                }
                if(const auto moving=moving_index(op)){
                    const auto spec=read_preview_spec();
                    const auto* latest=m_plater->sla_print().get_print_object_by_model_object_id(object_id);
                    if(!latest||!latest->is_step_done(slaposSupportTree)||latest->step_state_with_timestamp(slaposSupportTree).timestamp!=stamp)return;
                    if(spec){
                        const auto config=make_support_cfg(latest->config());double ground=std::numeric_limits<double>::infinity();
                        for(const auto& item:available_pillars)ground=std::min({ground,item.member.start.z(),item.member.end.z()});
                        const sla::IndexedMesh indexed(latest->get_mesh_to_print().its);
                        auto plan=sla::plan_manual_subtree_relocation(manual_links,*moving,*spec,dependency_graph,inspected_members,indexed,
                            config.bridge_slope,config.max_bridge_length_mm,ground+config.base_height_mm,config.safety_distance_mm,scale_subtree->GetValue(),reanchor->GetValue(),reparent->GetValue());
                        if(plan.valid&&((!reanchor->GetValue()&&!reparent->GetValue())||(!verified_reanchor_payload.empty()&&verified_reanchor_payload==sla::serialize_manual_crossbrace_links(plan.links)))){next=std::move(plan.links);valid=true;}
                    }
                }
                else if(op>2*count&&size_t(op-2*count-1)<cascades.size()){
                    const auto& choice=cascades[size_t(op-2*count-1)];
                    size_t removed=0;
                    if(choice.root<manual_links.size()&&sla::remove_manual_subtree(next,choice.root,dependency_graph,removed)&&removed==choice.removed)
                        valid=true;
                }
                else if(op>0 && op<=count){next.erase(next.begin()+op-1);valid=true;}
                else if(op==0 || (op>count && op<=2*count)) {
                    const int a=first->GetSelection(),b=second->GetSelection();
                    long ha=0,hb=0,d=0,jp=0;double jx=0.,jy=0.,jz=0.;
                    if(a>=0 && b>=0 && a!=b && size_t(a)<available_pillars.size() && size_t(b)<available_pillars.size() &&
                        first_height->GetValue().ToLong(&ha) && second_height->GetValue().ToLong(&hb) &&
                        diameter->GetValue().ToLong(&d) && ha>=10 && ha<=90 && hb>=10 && hb<=90 && d>=50 && d<=100 &&
                        joint_percent->GetValue().ToLong(&jp)&&(jp==0||(jp>=20&&jp<=80))&&
                        joint_x->GetValue().ToDouble(&jx)&&joint_y->GetValue().ToDouble(&jy)&&joint_z->GetValue().ToDouble(&jz)&&
                        std::isfinite(jx)&&std::isfinite(jy)&&std::isfinite(jz)&&std::abs(jx)<=3.&&std::abs(jy)<=3.&&std::abs(jz)<=3.)
                    {
                        sla::ManualCrossbraceLink spec{available_pillars[size_t(a)].key,available_pillars[size_t(b)].key,int(ha),int(hb),int(d)};
                        spec.joint_percent=int(jp);spec.joint_offset_um={int(std::llround(jx*1000.)),int(std::llround(jy*1000.)),int(std::llround(jz*1000.))};
                    spec.first_manual=available_pillars[size_t(a)].member.kind==sla::SupportMemberKind::ManualCrossbridge;
                    spec.second_manual=available_pillars[size_t(b)].member.kind==sla::SupportMemberKind::ManualCrossbridge;
                    spec.chain_anchor=(spec.first_manual&&is_dependent_anchor(spec.first))||(spec.second_manual&&is_dependent_anchor(spec.second));
                        const auto& first_member=available_pillars[size_t(a)].member;const auto& second_member=available_pillars[size_t(b)].member;
                        const bool branch=first_member.kind!=sla::SupportMemberKind::Pillar||second_member.kind!=sla::SupportMemberKind::Pillar;
                        if(op!=0){
                            const auto* latest=m_plater->sla_print().get_print_object_by_model_object_id(object_id);
                            if(!latest||!latest->is_step_done(slaposSupportTree)||latest->step_state_with_timestamp(slaposSupportTree).timestamp!=stamp)return;
                            const auto config=make_support_cfg(latest->config());double ground=std::numeric_limits<double>::infinity();
                            for(const auto& item:available_pillars)ground=std::min({ground,item.member.start.z(),item.member.end.z()});
                            const sla::IndexedMesh indexed(latest->get_mesh_to_print().its);
                            const size_t edit_index=size_t(op-count-1);
                            const auto& current=next[edit_index];
                            if(current.first_manual||current.second_manual){
                                const auto relocation=sla::preview_manual_dependent_relocation(current,spec,inspected_members,indexed,config.bridge_slope,
                                    config.max_bridge_length_mm,ground+config.base_height_mm,config.safety_distance_mm);
                                if(relocation.source_verified&&relocation.proposed.geometry_valid&&relocation.proposed.model_clear&&relocation.other_members_clear)
                                    valid=sla::replace_manual_crossbrace_link(next,edit_index,spec);
                            }else{
                                const auto preview=sla::preview_manual_crossbrace(spec,first_member,second_member,indexed,config.bridge_slope,
                                    config.max_bridge_length_mm,ground+config.base_height_mm,config.safety_distance_mm);
                                if(preview.geometry_valid&&preview.model_clear)valid=sla::replace_manual_crossbrace_link(next,edit_index,spec);
                            }
                        }
                        else {
                            long n=0,step=0;
                            if(repeat->GetValue().ToLong(&n) && repeat_step->GetValue().ToLong(&step) &&
                               n>=1 && n<=5 && step>=-40 && step<=40) {
                                if(n==1){
                                    if(spec.joint_percent!=0&&!branch&&members.invalid_members==0&&members.valid_members==inspected_members.size()){
                                        const auto* latest=m_plater->sla_print().get_print_object_by_model_object_id(object_id);
                                        if(!latest||!latest->is_step_done(slaposSupportTree)||latest->step_state_with_timestamp(slaposSupportTree).timestamp!=stamp)return;
                                        const auto config=make_support_cfg(latest->config());double ground=std::numeric_limits<double>::infinity();
                                        for(const auto& item:available_pillars)ground=std::min({ground,item.member.start.z(),item.member.end.z()});
                                        const auto path=sla::make_split_manual_crossbrace(spec,first_member,second_member,config.bridge_slope,config.max_bridge_length_mm,ground+config.base_height_mm);
                                        const sla::IndexedMesh indexed(latest->get_mesh_to_print().its);
                                        bool clear=path.has_value();
                                        if(path)for(const auto& leg:*path)clear=clear&&sla::manual_branch_clear(leg,inspected_members,spec.first,spec.second)&&
                                            sla::crossbrace_envelope_clear(indexed,leg.start,leg.end,leg.start_radius,config.safety_distance_mm);
                                        if(clear)valid=sla::add_manual_crossbrace_link(next,spec);
                                    }else if(!branch&&spec.joint_percent==0)valid=sla::add_manual_crossbrace_link(next,spec);
                                    else if(spec.joint_percent==0&&members.invalid_members==0&&members.valid_members==inspected_members.size()){
                                        const auto* latest=m_plater->sla_print().get_print_object_by_model_object_id(object_id);
                                        if(!latest||!latest->is_step_done(slaposSupportTree)||latest->step_state_with_timestamp(slaposSupportTree).timestamp!=stamp)return;
                                        const auto config=make_support_cfg(latest->config());double ground=std::numeric_limits<double>::infinity();
                                        for(const auto& item:available_pillars)ground=std::min({ground,item.member.start.z(),item.member.end.z()});
                                        const auto candidate=sla::make_manual_crossbrace(spec,first_member,second_member,config.bridge_slope,config.max_bridge_length_mm,ground+config.base_height_mm);
                                        const sla::IndexedMesh indexed(latest->get_mesh_to_print().its);
                                        if(candidate&&sla::manual_branch_clear(*candidate,inspected_members,spec.first,spec.second)&&
                                           sla::crossbrace_envelope_clear(indexed,candidate->start,candidate->end,candidate->start_radius,config.safety_distance_mm))
                                            valid=sla::add_manual_crossbrace_link(next,spec);
                                    }
                                }
                                else if(!branch&&spec.joint_percent==0) {
                                    const auto* latest=m_plater->sla_print().get_print_object_by_model_object_id(object_id);
                                    if(!latest || !latest->is_step_done(slaposSupportTree) ||
                                        latest->step_state_with_timestamp(slaposSupportTree).timestamp!=stamp)return;
                                    const auto config=make_support_cfg(latest->config());
                                    double ground=std::numeric_limits<double>::infinity();
                                    for(const auto& item:available_pillars)ground=std::min({ground,item.member.start.z(),item.member.end.z()});
                                    const sla::IndexedMesh indexed(latest->get_mesh_to_print().its);
                                    valid=sla::add_manual_crossbrace_series(next,spec,available_pillars[size_t(a)].member,
                                        available_pillars[size_t(b)].member,indexed,int(n),int(step),config.bridge_slope,
                                        config.max_bridge_length_mm,ground+config.base_height_mm,config.safety_distance_mm);
                                }
                            }
                        }
                    }
                }
                if(!valid) {
                    wxMessageBox(_L("Choose two distinct generated pillars or automatic crossbraces, with valid axis positions and diameter. Branches require a clear path and a single link; obstructed or out-of-range requests are not saved."),
                        _L("Manual pillar connections"),wxOK|wxICON_WARNING,&dialog);return;
                }
                pending_links=sla::serialize_manual_crossbrace_links(next);dialog.EndModal(wxID_OK);
            });
            layout->Add(dialog.CreateButtonSizer(wxOK), 0, wxEXPAND | wxALL, FromDIP(8));
            dialog.SetSizer(layout);
            dialog.CentreOnParent();
            if(resin_ui::show_dialog(dialog)!=wxID_OK || !points_ready() || !view ||
                view!=m_plater->get_view3D_canvas3D())return;
            if(!overlay->GetValue())view->clear_sla_support_quality_markers();
            if(member_choice->GetSelection()<=0)view->clear_sla_member_inspection();
            if(!can_overlay || !m_plater->get_selection().is_from_single_instance() ||
                m_plater->get_selection().get_object_idx()!=index || m_plater->get_selection().get_instance_idx()!=instance ||
                size_t(index)>=objects.size() || objects[size_t(index)]->id()!=object_id ||
                size_t(instance)>=objects[size_t(index)]->instances.size() ||
                objects[size_t(index)]->instances[size_t(instance)]->id().id!=instance_id)return;
            const auto* current=m_plater->sla_print().get_print_object_by_model_object_id(object_id);
            if(!current || !current->is_step_done(slaposSupportTree) ||
                current->step_state_with_timestamp(slaposSupportTree).timestamp!=stamp)return;
            if(default_style_apply->GetValue()){
                if(batch_style_apply->GetValue()||apply_repair->GetValue()||pending_links||apply_braces->GetValue()||one_apply->GetValue()||remove_brace->GetValue()||restore_braces->GetValue()||
                   current->config().support_native_pillar_style.getInt()!=original_default_style){
                    wxMessageBox(_L("Apply one support edit at a time."),_L("Support quality check"),wxOK|wxICON_WARNING,this);return;
                }
                const int selected=default_style->GetSelection();
                if(selected<0||selected>3||selected==original_default_style)return;
                auto* target=objects[size_t(index)];m_plater->take_snapshot("SLA native default pillar style");
                target->config.set_key_value("support_native_pillar_style",new ConfigOptionInt(selected));
                view->clear_sla_support_quality_markers();view->clear_sla_member_inspection();m_plater->reslice_SLA_supports(*target);return;
            }
            if(batch_style_apply->GetValue()){
                if(apply_repair->GetValue()||pending_links||apply_braces->GetValue()||one_apply->GetValue()||remove_brace->GetValue()||restore_braces->GetValue()||
                   !overrides_valid||!batch_complete||current->config().support_crossbrace_width_overrides.value!=original_overrides){
                    wxMessageBox(_L("Apply one support edit at a time."),_L("Support quality check"),wxOK|wxICON_WARNING,this);return;
                }
                const auto plan=sla::plan_pillar_style_batch(inspected_members,overrides,batch_style->GetSelection());
                if(!plan.valid||!plan.changed)return;
                const auto encoded=sla::serialize_crossbrace_width_overrides(plan.requests);
                if((!plan.requests.empty()&&encoded.empty())||encoded==original_overrides)return;
                auto* target=objects[size_t(index)];m_plater->take_snapshot("SLA verified direct-head pillar style batch");
                target->config.set_key_value("support_crossbrace_width_overrides",new ConfigOptionString(encoded));
                view->clear_sla_support_quality_markers();view->clear_sla_member_inspection();m_plater->reslice_SLA_supports(*target);return;
            }
            if(apply_repair->GetValue()){
                if(!model_repair_plan||model_repair_plan->recommended.empty()||pending_links||apply_braces->GetValue()||one_apply->GetValue()||
                   remove_brace->GetValue()||restore_braces->GetValue()||!suppressions_valid){
                    wxMessageBox(_L("Apply one support edit at a time."),_L("Support quality check"),wxOK|wxICON_WARNING,this);return;
                }
                std::vector<sla::CrossbraceAxisKey> planned;auto next=suppressions;bool valid=true;
                for(const auto& r:model_repair_plan->recommended){planned.push_back(r.axis);valid=valid&&sla::add_crossbrace_suppression(next,r.axis);}
                if(!valid||sla::plan_crossbrace_suppressions(inspected_members,planned).size()!=planned.size()){
                    wxMessageBox(_L("Support tree changed. Reopen the support quality report."),_L("Support quality check"),wxOK|wxICON_WARNING,this);return;
                }
                auto* target=objects[size_t(index)];m_plater->take_snapshot("SLA verified redundant crossbrace collision repair");
                target->config.set_key_value("support_crossbrace_suppressions",new ConfigOptionString(sla::serialize_crossbrace_suppressions(next)));
                view->clear_sla_support_quality_markers();view->clear_sla_member_inspection();m_plater->reslice_SLA_supports(*target);return;
            }
            if (remove_brace->GetValue() || restore_braces->GetValue()) {
                const auto key=selected_axis();
                if (pending_links || apply_braces->GetValue() || one_apply->GetValue() || !suppressions_valid ||
                    (remove_brace->GetValue() && restore_braces->GetValue()) ||
                    (remove_brace->GetValue() && (!key ||
                        sla::plan_crossbrace_suppressions(inspected_members,{*key}).empty() ||
                        !sla::add_crossbrace_suppression(suppressions,*key)))) {
                    wxMessageBox(_L("Choose one redundant crossbrace to remove or restore all, without another support edit."),
                        _L("Support quality check"),wxOK|wxICON_WARNING,this);
                    return;
                }
                if(restore_braces->GetValue())suppressions.clear();
                const auto encoded=sla::serialize_crossbrace_suppressions(suppressions);
                if(encoded!=original_suppressions) {
                    auto* target=objects[size_t(index)];
                    m_plater->take_snapshot("SLA redundant crossbrace removal");
                    target->config.set_key_value("support_crossbrace_suppressions",new ConfigOptionString(encoded));
                    view->clear_sla_support_quality_markers();view->clear_sla_member_inspection();
                    m_plater->reslice_SLA_supports(*target);
                }
                return;
            }
            if(pending_links && *pending_links!=original_links) {
                auto* target=objects[size_t(index)];
                m_plater->take_snapshot("SLA manual pillar connection");
                target->config.set_key_value("support_manual_crossbrace_links",new ConfigOptionString(*pending_links));
                view->clear_sla_support_quality_markers();view->clear_sla_member_inspection();
                m_plater->reslice_SLA_supports(*target);return;
            }
            if(one_apply->GetValue()) {
                long percent=0,bottom_percent=0;
                const auto key=selected_axis();
                if(apply_braces->GetValue() || !overrides_valid || !key ||
                    !one_percent->GetValue().ToLong(&percent) ||
                    (percent!=0 && (percent<50 || percent>150)) ||
                    !sla::edit_crossbrace_width_override(overrides,*key,int(percent))||
                    (selected_pillar()&&(!one_bottom->GetValue().ToLong(&bottom_percent)||
                         !sla::edit_pillar_shape_override(overrides,*key,one_shape->GetSelection())||
                         !sla::edit_pillar_bottom_override(overrides,*key,int(bottom_percent))||
                         !sla::edit_pillar_style_override(overrides,*key,pillar_style->GetSelection())))) {
                    wxMessageBox(_L("Choose one valid individual width override (pillar 50–150%, crossbrace 100–150%, or 0 to restore) without applying the whole-tree setting at the same time."),
                        _L("Support quality check"),wxOK|wxICON_WARNING,this);
                    return;
                }
                const auto encoded=sla::serialize_crossbrace_width_overrides(overrides);
                if(encoded!=original_overrides) {
                    auto* target=objects[size_t(index)];
                    m_plater->take_snapshot("SLA individual support-member dimensions and shape");
                    target->config.set_key_value("support_crossbrace_width_overrides",new ConfigOptionString(encoded));
                    view->clear_sla_support_quality_markers();view->clear_sla_member_inspection();
                    m_plater->reslice_SLA_supports(*target);return;
                }
            }
            if(apply_braces->GetValue()) {
                long percent=0;
                if(!brace_percent->GetValue().ToLong(&percent) || percent<100 || percent>150) {
                    wxMessageBox(_L("Enter a crossbrace diameter from 100 to 150 percent."),
                        _L("Support quality check"),wxOK|wxICON_WARNING,this);
                    return;
                }
                if(percent!=original_brace_percent) {
                    auto* target=objects[size_t(index)];
                    m_plater->take_snapshot("SLA crossbrace diameter");
                    target->config.set_key_value("support_crossbrace_diameter_percent",new ConfigOptionInt(int(percent)));
                    view->clear_sla_support_quality_markers();
                    view->clear_sla_member_inspection();
                    m_plater->reslice_SLA_supports(*target);
                    return;
                }
            }
            if(overlay->GetValue())view->set_sla_support_quality_markers(object_id.id,instance_id,stamp,std::move(markers));
            const int chosen=member_choice->GetSelection();
            if(chosen>0 && size_t(chosen-1)<members.inspections.size()) {
                const auto lines=sla::support_member_outline(members.inspections[size_t(chosen-1)].member);
                Pointf3s native_lines(lines.begin(),lines.end());
                view->set_sla_member_inspection(object_id.id,instance_id,stamp,std::move(native_lines));
            }
        });


        // Native read-only archive validation is separate from reconstructing
        // a mesh from thresholded exposure images. No model or plate changes.
        auto* phz_check=new wxButton(groups[OutputTools],wxID_ANY,_L("Check PHZ v2"));
        phz_check->SetName("entropy-sla-phz-check");
        phz_check->SetToolTip(_L("Unencrypted PHZ v2 exposure preview and exact template export. Encrypted files and other versions are not supported."));
        add_tool(phz_check,OutputTools,"archive");
        phz_check->Bind(wxEVT_UPDATE_UI,[this,phz_check,workspace](wxUpdateUIEvent& evt) {
            const bool visible=m_plater && m_plater->printer_technology()==ptSLA&&!is_entropy_laser_sla_workspace();
            if(phz_check->IsShown()!=visible){phz_check->Show(visible);workspace->Layout();workspace->FitInside();}
            evt.Enable(visible);
        });
        phz_check->Bind(wxEVT_BUTTON,[this](wxCommandEvent&) {
            if(is_entropy_laser_sla_workspace() || !m_plater || m_plater->printer_technology()!=ptSLA)return;
            std::string path;bool smoke_mode=false;
            wxString smoke,requested,model_path;
            if(wxGetEnv("ENTROPY_WORKSPACE_GUI_SMOKE",&smoke) && smoke=="1" &&
               wxGetEnv("ENTROPY_WORKSPACE_SMOKE_PHZ_INSPECT",&requested) &&
               wxGetEnv("ENTROPY_WORKSPACE_SMOKE_MODEL",&model_path)) {
                wxUnsetEnv("ENTROPY_WORKSPACE_SMOKE_PHZ_INSPECT");
                const auto fixture=into_path(requested);
                if(fixture.parent_path()==into_path(model_path).parent_path() &&
                   fixture.filename()=="workspace-phz-smoke.phz"){path=into_u8(requested);smoke_mode=true;}
            }
            if(path.empty()) {
                wxFileDialog file(this,_L("Select unencrypted PHZ v2 archive"),"","","PHZ (*.phz)|*.phz",wxFD_OPEN|wxFD_FILE_MUST_EXIST);
                if(file.ShowModal()!=wxID_OK)return;
                path=into_u8(file.GetPath());
            }
            try {
                PhzInspection inspected;
                if(smoke_mode)inspected=inspect_phz_v2(path);
                else {
                    wxProgressDialog progress(_L("Check PHZ v2"),_L("Validating PHZ section offsets and exposure runs..."),
                        100,this,wxPD_APP_MODAL|wxPD_CAN_ABORT|wxPD_AUTO_HIDE);
                    inspected=inspect_phz_v2(path,[&](size_t done,size_t count){return progress.Update(int(100*done/count));});
                }
                if(inspected.canceled)return;
                wxDialog dialog(this,wxID_ANY,_L("PHZ v2 archive integrity"),wxDefaultPosition,FromDIP(wxSize(880,570)),
                    wxDEFAULT_DIALOG_STYLE|wxRESIZE_BORDER);
                dialog.SetName("entropy-sla-phz-dialog");
                auto* layout=new wxBoxSizer(wxVERTICAL);
                wxString report=_L("Unencrypted PHZ v2")+"\n"+_L("Printer name")+": "+(inspected.machine.empty()?_L("Unknown"):from_u8(inspected.machine))+
                    "\n"+_L("Verified exposure layers")+wxString::Format(": %llu / %u\n",static_cast<unsigned long long>(inspected.layers.size()),inspected.layer_count)+
                    _L("Exposure image dimensions")+wxString::Format(": %u x %u\n",inspected.width,inspected.height)+
                    _L("Platform dimensions")+wxString::Format(": %.3f x %.3f x %.3f mm\n",inspected.platform_x,inspected.platform_y,inspected.platform_z)+
                    _L("Layer height")+wxString::Format(": %.4f mm\n",inspected.layer_height)+
                    _L("Black / gray / white pixels")+wxString::Format(": %llu / %llu / %llu\n",static_cast<unsigned long long>(inspected.black),
                        static_cast<unsigned long long>(inspected.gray),static_cast<unsigned long long>(inspected.white))+
                    _L("Section bounds and full PHZ exposure runs verified. This is read-only format inspection, not printer compatibility or safety validation.");
                auto* detail=new wxTextCtrl(&dialog,wxID_ANY,report,wxDefaultPosition,FromDIP(wxSize(820,150)),wxTE_MULTILINE|wxTE_READONLY);
                detail->SetName("entropy-sla-phz-detail");layout->Add(detail,0,wxALL|wxEXPAND,FromDIP(8));
                auto* row=new wxBoxSizer(wxHORIZONTAL);
                auto* spin=new wxSpinCtrl(&dialog,wxID_ANY,"1",wxDefaultPosition,wxDefaultSize,wxSP_ARROW_KEYS,1,int(inspected.layers.size()),1);
                spin->SetName("entropy-sla-phz-layer");
                auto* show=new wxButton(&dialog,wxID_ANY,_L("View exposure layer"));show->SetName("entropy-sla-phz-layer-show");
                auto* layer_info=new wxStaticText(&dialog,wxID_ANY,"");
                row->Add(spin,0,wxALL,FromDIP(4));row->Add(show,0,wxALL,FromDIP(4));row->Add(layer_info,1,wxALIGN_CENTER_VERTICAL|wxALL,FromDIP(4));
                layout->Add(row,0,wxEXPAND|wxLEFT|wxRIGHT,FromDIP(8));
                auto* preview=new wxStaticBitmap(&dialog,wxID_ANY,wxNullBitmap);preview->SetName("entropy-sla-phz-preview");
                layout->Add(preview,1,wxALIGN_CENTER|wxALL,FromDIP(8));
                
                auto* original_exports=new wxBoxSizer(wxHORIZONTAL);
                auto* save_png=new wxButton(&dialog,wxID_ANY,_L("Save original exposure PNG"));
                save_png->SetName("entropy-sla-phz-original-png");original_exports->Add(save_png,0,wxALL,FromDIP(4));
                auto* save_zip=new wxButton(&dialog,wxID_ANY,_L("Export original exposure planes ZIP"));
                save_zip->SetName("entropy-sla-phz-original-zip");original_exports->Add(save_zip,0,wxALL,FromDIP(4));
                layout->Add(original_exports,0,wxEXPAND|wxALL,FromDIP(4));
                auto* convert=new wxButton(&dialog,wxID_ANY,_L("Convert SL1 using this PHZ v2 template"));
                convert->SetName("entropy-sla-phz-convert");convert->Enable(!inspected.machine.empty());
                layout->Add(convert,0,wxEXPAND|wxALL,FromDIP(4));
                auto* conversion_status=new wxStaticText(&dialog,wxID_ANY,
                    _L("Only exact 7-bit exposure values and matching template settings are supported; no gray rounding."));
                conversion_status->SetName("entropy-sla-phz-conversion-status");
                conversion_status->Wrap(FromDIP(800));layout->Add(conversion_status,0,wxEXPAND|wxALL,FromDIP(4));
                auto export_destination=[&](const char* env,const char* fixture_name,const wxString& title,const wxString& filename,const wxString& wildcard){
                    wxString requested;
                    if(smoke_mode&&wxGetEnv(env,&requested)){
                        wxUnsetEnv(env);
                        const auto dest=std::filesystem::u8path(into_u8(requested)),src=std::filesystem::u8path(path);
                        if(dest.parent_path()==src.parent_path()&&dest.filename()==fixture_name)return into_u8(requested);
                    }
                    wxFileDialog file(&dialog,title,"",filename,wildcard,wxFD_SAVE|wxFD_OVERWRITE_PROMPT);
                    return file.ShowModal()==wxID_OK?into_u8(file.GetPath()):std::string{};
                };
                save_png->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){
                    try{
                        const auto destination=export_destination("ENTROPY_WORKSPACE_SMOKE_PHZ_PNG","workspace-phz-original.png",
                            _L("Save original exposure PNG"),"exposure.png","PNG (*.png)|*.png");
                        if(destination.empty())return;
                        wxBusyCursor busy;
                        save_phz_v2_layer_png(path,inspected,size_t(spin->GetValue()-1),destination);
                        conversion_status->SetLabel(_L("Original exposure PNG saved and pixel-verified."));
                    }catch(const std::exception& e){conversion_status->SetLabel(from_u8(e.what()));}
                    conversion_status->Wrap(FromDIP(800));dialog.Layout();
                });
                save_zip->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){
                    try{
                        const auto destination=export_destination("ENTROPY_WORKSPACE_SMOKE_PHZ_ZIP","workspace-phz-original.zip",
                            _L("Export original exposure planes ZIP"),"exposure-planes.zip","ZIP (*.zip)|*.zip");
                        if(destination.empty())return;
                        bool saved=false;
                        if(smoke_mode)saved=export_phz_v2_exposure_zip(path,inspected,destination);
                        else{
                            wxProgressDialog progress(_L("Export original exposure planes ZIP"),_L("Saving and verifying original exposure pixels..."),100,&dialog,wxPD_APP_MODAL|wxPD_CAN_ABORT|wxPD_AUTO_HIDE);
                            saved=export_phz_v2_exposure_zip(path,inspected,destination,[&](int n){return progress.Update(n);});
                        }
                        conversion_status->SetLabel(saved?_L("Original exposure ZIP saved and all planes verified. Not a printer job."):_L("Original exposure export canceled. No output created."));
                    }catch(const std::exception& e){conversion_status->SetLabel(from_u8(e.what()));}
                    conversion_status->Wrap(FromDIP(800));dialog.Layout();
                });
                convert->Bind(wxEVT_BUTTON,[&](wxCommandEvent&) {
                    try {
                        std::string source_path,destination;bool conversion_smoke=false;
                        wxString source_fixture,target_fixture;
                        if(smoke_mode && wxGetEnv("ENTROPY_WORKSPACE_SMOKE_PHZ_SOURCE",&source_fixture) &&
                            wxGetEnv("ENTROPY_WORKSPACE_SMOKE_PHZ_OUTPUT",&target_fixture)) {
                            wxUnsetEnv("ENTROPY_WORKSPACE_SMOKE_PHZ_SOURCE");wxUnsetEnv("ENTROPY_WORKSPACE_SMOKE_PHZ_OUTPUT");
                            const auto file=std::filesystem::u8path(path);
                            const auto src=std::filesystem::u8path(into_u8(source_fixture)),dest=std::filesystem::u8path(into_u8(target_fixture));
                            if(src.parent_path()==file.parent_path() && dest.parent_path()==file.parent_path() &&
                               src.filename()=="workspace-phz-source.sl1" && dest.filename()=="workspace-phz-converted.phz") {
                                source_path=into_u8(source_fixture);destination=into_u8(target_fixture);conversion_smoke=true;
                            }
                        }
                        if(source_path.empty()) {
                            wxFileDialog source(&dialog,_L("Choose native SL1 exposure archive"),"","","SL1 (*.sl1)|*.sl1",wxFD_OPEN|wxFD_FILE_MUST_EXIST);
                            if(source.ShowModal()!=wxID_OK)return;
                            source_path=into_u8(source.GetPath());
                            wxFileDialog target(&dialog,_L("Save PHZ with template settings"),"","result.phz","PHZ (*.phz)|*.phz",wxFD_SAVE|wxFD_OVERWRITE_PROMPT);
                            if(target.ShowModal()!=wxID_OK)return;
                            destination=into_u8(target.GetPath());
                        }
                        bool saved=false;
                        if(conversion_smoke)saved=export_phz_v2_with_template(source_path,path,destination);
                        else {
                            wxProgressDialog progress(_L("Convert SL1 using this PHZ v2 template"),
                                _L("Validating template and verifying all converted exposure pixels..."),100,&dialog,wxPD_APP_MODAL|wxPD_CAN_ABORT|wxPD_AUTO_HIDE);
                            saved=export_phz_v2_with_template(source_path,path,destination,[&](int n){return progress.Update(n);});
                        }
                        conversion_status->SetLabel(saved?_L("PHZ saved and verified with template settings. Verify on the intended printer before use.") :
                            _L("PHZ conversion canceled. No output created."));
                    }catch(const std::exception& e){
                        if(std::string(e.what())=="The SL1 contains gray values not exactly representable in PHZ v2. No lossy conversion was performed.")
                            conversion_status->SetLabel(_L("The SL1 contains gray values not exactly representable in PHZ v2. No lossy conversion was performed."));
                        else conversion_status->SetLabel(from_u8(e.what()));
                    }
                    conversion_status->Wrap(FromDIP(800));dialog.Layout();
                });
                layout->Add(dialog.CreateButtonSizer(wxOK),0,wxEXPAND|wxALL,FromDIP(8));
                dialog.SetSizer(layout);
                auto render_layer=[&] {
                    try {
                        const size_t index=size_t(spin->GetValue()-1);
                        const auto image=read_phz_v2_layer(path,inspected,index);
                        const double scale=std::min(1.,420./std::max(image.width,image.height));
                        const int w=std::max(1,int(image.width*scale)),h=std::max(1,int(image.height*scale));
                        wxImage shown(w,h);auto* rgb=shown.GetData();
                        for(int y=0;y<h;++y)for(int x=0;x<w;++x) {
                            const size_t sy=std::min<size_t>(image.height-1,size_t((y+.5)*image.height/h));
                            const size_t sx=std::min<size_t>(image.width-1,size_t((x+.5)*image.width/w));
                            const auto v=image.pixels[sy*image.width+sx];
                            rgb[3*(y*w+x)]=rgb[3*(y*w+x)+1]=rgb[3*(y*w+x)+2]=v;
                        }
                        preview->SetBitmap(wxBitmap(shown));
                        const auto& line=inspected.layers[index];
                        layer_info->SetLabel(wxString::Format("Z %.4f mm | %.3f s | %llu / %llu / %llu",
                            line.z,line.exposure,static_cast<unsigned long long>(line.black),
                            static_cast<unsigned long long>(line.gray),static_cast<unsigned long long>(line.white)));
                        dialog.Layout();
                    }catch(const std::exception& e) {
                        preview->SetBitmap(wxNullBitmap);layer_info->SetLabel(from_u8(e.what()));dialog.Layout();
                    }
                };
                show->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){render_layer();});
                render_layer();resin_ui::show_dialog(dialog);
            }catch(const std::exception& e) {wxMessageBox(from_u8(e.what()),_L("PHZ archive validation failed"),wxOK|wxICON_ERROR,this);}
        });
        auto* ctb_check=new wxButton(groups[OutputTools],wxID_ANY,_L("Check CTB / CBDDLP / Photon / PWS / PW0"));
        ctb_check->SetName("entropy-sla-ctb-check");
        ctb_check->SetToolTip(_L("Inspect original CTB, CBDDLP, Photon, PWS and PW0 exposures. Device output requires a compatible verified template."));
        add_tool(ctb_check,OutputTools,"ctb");
        ctb_check->Bind(wxEVT_UPDATE_UI,[this,ctb_check,workspace](wxUpdateUIEvent& evt) {
            const bool visible=m_plater && m_plater->printer_technology()==ptSLA&&!is_entropy_laser_sla_workspace();
            if(ctb_check->IsShown()!=visible){ctb_check->Show(visible);workspace->Layout();workspace->FitInside();}
            evt.Enable(visible);
        });
        ctb_check->Bind(wxEVT_BUTTON,[this](wxCommandEvent&) {
            if(is_entropy_laser_sla_workspace() || !m_plater || m_plater->printer_technology()!=ptSLA)return;
            std::string path;bool smoke_mode=false;
            wxString smoke,requested,model_path;
            if(wxGetEnv("ENTROPY_WORKSPACE_GUI_SMOKE",&smoke) && smoke=="1" &&
               wxGetEnv("ENTROPY_WORKSPACE_SMOKE_CTB_INSPECT",&requested) &&
               wxGetEnv("ENTROPY_WORKSPACE_SMOKE_MODEL",&model_path)) {
                wxUnsetEnv("ENTROPY_WORKSPACE_SMOKE_CTB_INSPECT");
                const auto fixture=into_path(requested);
                if(fixture.parent_path()==into_path(model_path).parent_path() &&
                   (fixture.filename()=="workspace-ctb-smoke.ctb"||fixture.filename()=="workspace-cbddlp-smoke.cbddlp"||fixture.filename()=="workspace-cbddlp-aa-smoke.cbddlp"||fixture.filename()=="workspace-photon-v1-smoke.photon"||fixture.filename()=="workspace-photon-v1-template.photon"||fixture.filename()=="workspace-pws-v1-smoke.pws"||fixture.filename()=="workspace-pws-v1-aa-smoke.pws"||fixture.filename()=="workspace-pws-v1-template.pws"||fixture.filename()=="workspace-pw0-v1-smoke.pw0"||fixture.filename()=="workspace-pw0-v1-template.pw0")){path=into_u8(requested);smoke_mode=true;}
            }
            if(path.empty()) {
                wxFileDialog file(this,_L("Select CTB, CBDDLP, Photon, PWS or PW0 exposure archive"),"","","CTB/CBDDLP/Photon/PWS/PW0 (*.ctb;*.cbddlp;*.photon;*.pws;*.pw0)|*.ctb;*.cbddlp;*.photon;*.pws;*.pw0",wxFD_OPEN|wxFD_FILE_MUST_EXIST);
                if(file.ShowModal()!=wxID_OK)return;
                path=into_u8(file.GetPath());
            }
            try {
                CtbInspection inspected;PwsInspection pws_inspected;
                auto extension=std::filesystem::u8path(path).extension().string();std::transform(extension.begin(),extension.end(),extension.begin(),[](unsigned char c){return char(std::tolower(c));});const bool is_pws=extension==".pws",is_pw0=extension==".pw0",is_anycubic=is_pws||is_pw0;
                if(smoke_mode){if(is_anycubic){pws_inspected=is_pw0?inspect_pw0_v1(path):inspect_pws_v1(path);inspected=pws_inspected.raster;}else inspected=inspect_ctb_family(path);}
                else {
                    wxProgressDialog progress(_L("Check CTB / CBDDLP / Photon / PWS / PW0"),_L("Validating original section offsets and exposure runs..."),
                        100,this,wxPD_APP_MODAL|wxPD_CAN_ABORT|wxPD_AUTO_HIDE);
                    if(is_anycubic){auto update=[&](size_t done,size_t count){return progress.Update(int(100*done/count));};pws_inspected=is_pw0?inspect_pw0_v1(path,update):inspect_pws_v1(path,update);inspected=pws_inspected.raster;}
                    else inspected=inspect_ctb_family(path,[&](size_t done,size_t count){return progress.Update(int(100*done/count));});
                }
                if(inspected.canceled)return;
                wxDialog dialog(this,wxID_ANY,_L("CTB / CBDDLP / Photon / PWS / PW0 archive integrity"),wxDefaultPosition,FromDIP(wxSize(880,570)),
                    wxDEFAULT_DIALOG_STYLE|wxRESIZE_BORDER);
                dialog.SetName("entropy-sla-ctb-dialog");
                auto* layout=new wxBoxSizer(wxVERTICAL);
                wxString report=(inspected.version==1?_L("Legacy unencrypted Photon/CBDDLP v1"):inspected.cbddlp?(inspected.plane_count==1?_L("Unencrypted single-level CBDDLP v2"):_L("Unencrypted multi-plane CBDDLP v2")):_L("Unencrypted CTB v2"))+"\n"+_L("Printer name")+": "+(inspected.machine.empty()?_L("Unknown"):from_u8(inspected.machine))+
                    "\n"+_L("Verified exposure layers")+wxString::Format(": %llu / %u\n",static_cast<unsigned long long>(inspected.layers.size()/inspected.plane_count),inspected.layer_count)+
                    _L("Original exposure planes")+wxString::Format(": %u | %llu\n",inspected.plane_count,static_cast<unsigned long long>(inspected.layers.size()))+
                    _L("Exposure image dimensions")+wxString::Format(": %u x %u\n",inspected.width,inspected.height)+
                    _L("Platform dimensions")+wxString::Format(": %.3f x %.3f x %.3f mm\n",inspected.platform_x,inspected.platform_y,inspected.platform_z)+
                    _L("Layer height")+wxString::Format(": %.4f mm\n",inspected.layer_height)+
                    _L("Black / gray / white pixels")+wxString::Format(": %llu / %llu / %llu\n",static_cast<unsigned long long>(inspected.black),
                        static_cast<unsigned long long>(inspected.gray),static_cast<unsigned long long>(inspected.white))+
                    (inspected.cbddlp?_L("Each original bilevel plane is verified separately; no estimated combined grayscale or exposure is generated. This is not printer compatibility or safety validation."):_L("Section bounds and full 7-bit exposure runs verified. CTB v2 has no stored layer checksum; this is not printer compatibility or safety validation."));
                if(is_pws)report=(inspected.plane_count==1?_L("Photon Workshop PWS v1 single-plane (read-only)"):_L("Photon Workshop PWS v1 original multi-plane (read-only)"))+"\n"+_L("Verified exposure layers")+wxString::Format(": %llu / %u\n",static_cast<unsigned long long>(inspected.layers.size()/inspected.plane_count),inspected.layer_count)+
                    _L("Original exposure planes")+wxString::Format(": %u | %llu\n",inspected.plane_count,static_cast<unsigned long long>(inspected.layers.size()))+
                    _L("Exposure image dimensions")+wxString::Format(": %u x %u\n",inspected.width,inspected.height)+_L("Recorded pixel pitch")+wxString::Format(": %.3f um\n",pws_inspected.pixel_size_um)+
                    _L("Nominal raster size from pixel pitch")+wxString::Format(": %.3f x %.3f mm\n",inspected.platform_x,inspected.platform_y)+_L("Layer height")+wxString::Format(": %.4f mm\n",inspected.layer_height)+
                    _L("Black / gray / white pixels")+wxString::Format(": %llu / 0 / %llu\n",static_cast<unsigned long long>(inspected.black),static_cast<unsigned long long>(inspected.white))+_L("Absolute Z, printer identity and printer-job compatibility are not verified. Original record order and binary pixels are retained.");
                if(is_pws&&inspected.plane_count>1)report+="\n"+_L("Each original plane is displayed and exported separately. No combined grayscale is inferred.");
                if(is_pw0)report=_L("Photon Workshop PW0 v1 direct 4-bit exposure (read-only)")+"\n"+_L("Verified exposure layers")+wxString::Format(": %llu / %u\n",static_cast<unsigned long long>(inspected.layers.size()),inspected.layer_count)+
                    _L("Exposure image dimensions")+wxString::Format(": %u x %u\n",inspected.width,inspected.height)+_L("Recorded pixel pitch")+wxString::Format(": %.3f um\n",pws_inspected.pixel_size_um)+
                    _L("Nominal raster size from pixel pitch")+wxString::Format(": %.3f x %.3f mm\n",inspected.platform_x,inspected.platform_y)+_L("Recorded header AA setting")+wxString::Format(": %u\n",pws_inspected.reported_aa)+
                    _L("Black / gray / white pixels")+wxString::Format(": %llu / %llu / %llu\n",static_cast<unsigned long long>(inspected.black),static_cast<unsigned long long>(inspected.gray),static_cast<unsigned long long>(inspected.white))+
                    _L("Stored checksum verified layers")+wxString::Format(": %u / %u\n",pws_inspected.checksum_layers,inspected.layer_count)+(pws_inspected.checksum_layers?_L("All stored checksums match."):_L("This original file does not store layer checksums."))+"\n"+_L("Exact original 4-bit levels are expanded to 8-bit by multiplying by 17; no printer compatibility or absolute Z is inferred.");
                const bool legacy=!is_anycubic&&inspected.version==1;const bool legacy_schedule=legacy&&!inspected.repeated_z_records&&!inspected.decreasing_z_records&&inspected.bottom_layers>0;
                if(legacy){report+="\n"+_L("Original repeated Z records")+wxString::Format(": %llu\n",static_cast<unsigned long long>(inspected.repeated_z_records))+_L("Original decreasing Z records")+wxString::Format(": %llu\n",static_cast<unsigned long long>(inspected.decreasing_z_records))+(legacy_schedule?_L("Original record order is retained. Legacy v1 does not store a printer identity or motion profile."):_L("Original record order is retained. Legacy v1 cannot be used as a printer-file export template."));}
                auto* detail=new wxTextCtrl(&dialog,wxID_ANY,report,wxDefaultPosition,FromDIP(wxSize(820,150)),wxTE_MULTILINE|wxTE_READONLY);
                detail->SetName("entropy-sla-ctb-detail");layout->Add(detail,0,wxALL|wxEXPAND,FromDIP(8));
                auto* row=new wxBoxSizer(wxHORIZONTAL);
                auto* spin=new wxSpinCtrl(&dialog,wxID_ANY,"1",wxDefaultPosition,wxDefaultSize,wxSP_ARROW_KEYS,1,int(inspected.layer_count),1);
                spin->SetName("entropy-sla-ctb-layer");
                auto* plane=new wxSpinCtrl(&dialog,wxID_ANY,"1",wxDefaultPosition,wxDefaultSize,wxSP_ARROW_KEYS,1,int(inspected.plane_count),1);
                plane->SetName("entropy-sla-cbd-plane");plane->Enable(inspected.plane_count>1);
                auto* show=new wxButton(&dialog,wxID_ANY,_L("View exposure layer"));show->SetName("entropy-sla-ctb-layer-show");
                auto* layer_info=new wxStaticText(&dialog,wxID_ANY,"");
                row->Add(spin,0,wxALL,FromDIP(4));row->Add(new wxStaticText(&dialog,wxID_ANY,_L("Exposure plane")),0,wxALIGN_CENTER_VERTICAL|wxALL,FromDIP(4));row->Add(plane,0,wxALL,FromDIP(4));row->Add(show,0,wxALL,FromDIP(4));row->Add(layer_info,1,wxALIGN_CENTER_VERTICAL|wxALL,FromDIP(4));
                layout->Add(row,0,wxEXPAND|wxLEFT|wxRIGHT,FromDIP(8));
                auto* preview=new wxStaticBitmap(&dialog,wxID_ANY,wxNullBitmap);preview->SetName("entropy-sla-ctb-preview");
                layout->Add(preview,1,wxALIGN_CENTER|wxALL,FromDIP(8));
                
                auto* original_exports=new wxBoxSizer(wxHORIZONTAL);
                auto* save_png=new wxButton(&dialog,wxID_ANY,_L("Save original exposure PNG"));
                save_png->SetName("entropy-sla-ctb-original-png");original_exports->Add(save_png,0,wxALL,FromDIP(4));
                auto* save_zip=new wxButton(&dialog,wxID_ANY,_L("Export original exposure planes ZIP"));
                save_zip->SetName("entropy-sla-ctb-original-zip");original_exports->Add(save_zip,0,wxALL,FromDIP(4));
                layout->Add(original_exports,0,wxEXPAND|wxALL,FromDIP(4));
                auto* convert=new wxButton(&dialog,wxID_ANY,is_anycubic?_L("Original exposure inspection only"):legacy?_L("Convert SL1 using this legacy Photon template"):inspected.cbddlp?_L("Convert SL1 using this CBDDLP v2 template"):_L("Convert SL1 using this CTB v2 template"));
                convert->SetName("entropy-sla-ctb-convert");convert->Enable(!is_anycubic&&(legacy_schedule||(inspected.version==2&&!inspected.machine.empty()))&&inspected.plane_count==1);
                layout->Add(convert,0,wxEXPAND|wxALL,FromDIP(4));
                auto* conversion_status=new wxStaticText(&dialog,wxID_ANY,
                    is_pw0?_L("Original PW0 inspection is read-only. Separate template export requires verified target and exact 4-bit levels."):is_pws?(inspected.plane_count==1?_L("Original PWS inspection is read-only. Separate single-plane template export requires explicit target-printer verification."):_L("PWS v1 is read-only. Original exposure PNG/ZIP can be saved; no printer file is generated.")):legacy?(legacy_schedule?_L("Only an exact binary exposure and a matching, user-verified target printer template are supported. Machine identity and motion are not stored."):_L("Legacy Photon v1 is read-only. Original exposure PNG/ZIP can be saved; no printer file is generated.")):inspected.plane_count>1?_L("Multi-plane CBDDLP is inspection-only. Original individual planes are displayed without combining them."):(inspected.cbddlp?_L("Only exact binary exposure (0 or 255) and matching CBDDLP template settings are supported; no thresholding or gray rounding."):_L("Only exact 7-bit exposure values and matching template settings are supported; no gray rounding.")));
                conversion_status->SetName("entropy-sla-ctb-conversion-status");
                conversion_status->Wrap(FromDIP(800));layout->Add(conversion_status,0,wxEXPAND|wxALL,FromDIP(4));
                if(is_anycubic&&inspected.plane_count==1){
                    auto* pws_convert=new wxButton(&dialog,wxID_ANY,is_pw0?_L("Convert SL1 using verified PW0 template"):_L("Convert SL1 using verified PWS template"));
                    pws_convert->SetName(is_pw0?"entropy-sla-pw0-convert":"entropy-sla-pws-convert");layout->Add(pws_convert,0,wxEXPAND|wxALL,FromDIP(4));
                    pws_convert->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){
                        try{
                            std::string source_path,destination;bool conversion_smoke=false;wxString source_fixture,target_fixture;
                            const char* source_env=is_pw0?"ENTROPY_WORKSPACE_SMOKE_PW0_SOURCE":"ENTROPY_WORKSPACE_SMOKE_PWS_SOURCE";const char* output_env=is_pw0?"ENTROPY_WORKSPACE_SMOKE_PW0_OUTPUT":"ENTROPY_WORKSPACE_SMOKE_PWS_OUTPUT";
                            if(smoke_mode&&wxGetEnv(source_env,&source_fixture)&&wxGetEnv(output_env,&target_fixture)){
                                wxUnsetEnv(source_env);wxUnsetEnv(output_env);
                                const auto template_path=std::filesystem::u8path(path),src=std::filesystem::u8path(into_u8(source_fixture)),dst=std::filesystem::u8path(into_u8(target_fixture));
                                if(template_path.filename()==(is_pw0?"workspace-pw0-v1-template.pw0":"workspace-pws-v1-template.pws")&&src.parent_path()==template_path.parent_path()&&dst.parent_path()==template_path.parent_path()&&src.filename()==(is_pw0?"workspace-pw0-source.sl1":"workspace-pws-source.sl1")&&dst.filename()==(is_pw0?"workspace-pw0-converted.pw0":"workspace-pws-converted.pws")){
                                    source_path=into_u8(source_fixture);destination=into_u8(target_fixture);conversion_smoke=true;}
                            }
                            if(source_path.empty()){
                                if(wxMessageBox(is_pw0?_L("Use a verified PW0 target template with identical unmirrored raster orientation and exact 4-bit values. PW0 v1 has no printer identity or absolute Z. Verify the resulting file before printing."):_L("Use a PWS template already verified on the intended printer and an identical unmirrored raw raster orientation. PWS v1 does not encode printer identity or absolute Z. Verify the resulting file before printing."),is_pw0?_L("Confirm verified PW0 target template"):_L("Confirm verified PWS target template"),wxYES_NO|wxNO_DEFAULT|wxICON_WARNING,&dialog)!=wxYES)return;
                                wxFileDialog source_file(&dialog,_L("Choose native SL1 exposure archive"),"","","SL1 (*.sl1)|*.sl1",wxFD_OPEN|wxFD_FILE_MUST_EXIST);
                                if(source_file.ShowModal()!=wxID_OK)return;source_path=into_u8(source_file.GetPath());
                                wxFileDialog target_file(&dialog,is_pw0?_L("Save PW0 with template settings"):_L("Save PWS with template settings"),"",is_pw0?"result.pw0":"result.pws",is_pw0?"PW0 (*.pw0)|*.pw0":"PWS (*.pws)|*.pws",wxFD_SAVE|wxFD_OVERWRITE_PROMPT);
                                if(target_file.ShowModal()!=wxID_OK)return;destination=into_u8(target_file.GetPath());
                            }
                            bool saved=false;
                            if(conversion_smoke)saved=is_pw0?export_pw0_v1_with_template(source_path,path,destination):export_pws_v1_with_template(source_path,path,destination);
                            else{wxProgressDialog progress(is_pw0?_L("Convert SL1 using verified PW0 template"):_L("Convert SL1 using verified PWS template"),_L("Validating template and verifying all converted exposure pixels..."),100,&dialog,wxPD_APP_MODAL|wxPD_CAN_ABORT|wxPD_AUTO_HIDE);
                                saved=is_pw0?export_pw0_v1_with_template(source_path,path,destination,[&](int n){return progress.Update(n);}):export_pws_v1_with_template(source_path,path,destination,[&](int n){return progress.Update(n);});}
                            conversion_status->SetLabel(is_pw0?(saved?_L("PW0 saved with exact verified pixels and original checksum convention. Target printer and raster orientation still require verification."):_L("PW0 conversion canceled. No output created.")):(saved?_L("PWS saved with exact verified pixels and preserved template settings. Target printer and raster orientation still require verification."):_L("PWS conversion canceled. No output created.")));
                        }catch(const std::exception& e){conversion_status->SetLabel(from_u8(e.what()));}
                        conversion_status->Wrap(FromDIP(800));dialog.Layout();
                    });
                }
                auto export_destination=[&](const char* env,const char* fixture_name,const wxString& title,const wxString& filename,const wxString& wildcard){
                    wxString requested;
                    if(smoke_mode&&wxGetEnv(env,&requested)){
                        wxUnsetEnv(env);
                        const auto dest=std::filesystem::u8path(into_u8(requested)),src=std::filesystem::u8path(path);
                        if(dest.parent_path()==src.parent_path()&&dest.filename()==fixture_name)return into_u8(requested);
                    }
                    wxFileDialog file(&dialog,title,"",filename,wildcard,wxFD_SAVE|wxFD_OVERWRITE_PROMPT);
                    return file.ShowModal()==wxID_OK?into_u8(file.GetPath()):std::string{};
                };
                save_png->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){
                    try{
                        const auto destination=export_destination("ENTROPY_WORKSPACE_SMOKE_CBD_PNG",is_pw0?"workspace-pw0-original.png":is_pws?(inspected.plane_count>1?"workspace-pws-aa-original.png":"workspace-pws-original.png"):"workspace-cbddlp-original.png",
                            _L("Save original exposure PNG"),"exposure.png","PNG (*.png)|*.png");
                        if(destination.empty())return;
                        wxBusyCursor busy;
                        if(is_pw0)save_pw0_v1_layer_png(path,pws_inspected,size_t(spin->GetValue()-1),destination);
                        else if(is_pws)save_pws_v1_layer_png(path,pws_inspected,size_t(spin->GetValue()-1),destination,size_t(plane->GetValue()-1));
                        else save_ctb_family_layer_png(path,inspected,size_t(spin->GetValue()-1),size_t(plane->GetValue()-1),destination);
                        conversion_status->SetLabel(_L("Original exposure PNG saved and pixel-verified."));
                    }catch(const std::exception& e){conversion_status->SetLabel(from_u8(e.what()));}
                    conversion_status->Wrap(FromDIP(800));dialog.Layout();
                });
                save_zip->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){
                    try{
                        const auto destination=export_destination("ENTROPY_WORKSPACE_SMOKE_CBD_ZIP",is_pw0?"workspace-pw0-original.zip":is_pws?(inspected.plane_count>1?"workspace-pws-aa-original.zip":"workspace-pws-original.zip"):"workspace-cbddlp-original.zip",
                            _L("Export original exposure planes ZIP"),"exposure-planes.zip","ZIP (*.zip)|*.zip");
                        if(destination.empty())return;
                        bool saved=false;
                        if(smoke_mode)saved=is_pw0?export_pw0_v1_exposure_zip(path,pws_inspected,destination):is_pws?export_pws_v1_exposure_zip(path,pws_inspected,destination):export_ctb_family_exposure_zip(path,inspected,destination);
                        else{
                            wxProgressDialog progress(_L("Export original exposure planes ZIP"),_L("Saving and verifying original exposure pixels..."),100,&dialog,wxPD_APP_MODAL|wxPD_CAN_ABORT|wxPD_AUTO_HIDE);
                            saved=is_pw0?export_pw0_v1_exposure_zip(path,pws_inspected,destination,[&](int n){return progress.Update(n);}):is_pws?export_pws_v1_exposure_zip(path,pws_inspected,destination,[&](int n){return progress.Update(n);}):export_ctb_family_exposure_zip(path,inspected,destination,[&](int n){return progress.Update(n);});
                        }
                        conversion_status->SetLabel(saved?_L("Original exposure ZIP saved and all planes verified. Not a printer job."):_L("Original exposure export canceled. No output created."));
                    }catch(const std::exception& e){conversion_status->SetLabel(from_u8(e.what()));}
                    conversion_status->Wrap(FromDIP(800));dialog.Layout();
                });
                convert->Bind(wxEVT_BUTTON,[&](wxCommandEvent&) {
                    if(!convert->IsEnabled()||inspected.plane_count!=1)return;
                    try {
                        std::string source_path,destination;bool conversion_smoke=false;
                        wxString source_fixture,target_fixture;
                        if(smoke_mode && wxGetEnv("ENTROPY_WORKSPACE_SMOKE_CTB_SOURCE",&source_fixture) &&
                            wxGetEnv("ENTROPY_WORKSPACE_SMOKE_CTB_OUTPUT",&target_fixture)) {
                            wxUnsetEnv("ENTROPY_WORKSPACE_SMOKE_CTB_SOURCE");wxUnsetEnv("ENTROPY_WORKSPACE_SMOKE_CTB_OUTPUT");
                            const auto file=std::filesystem::u8path(path);
                            const auto src=std::filesystem::u8path(into_u8(source_fixture)),dest=std::filesystem::u8path(into_u8(target_fixture));
                            if(src.parent_path()==file.parent_path() && dest.parent_path()==file.parent_path() &&
                               src.filename()==(inspected.cbddlp?"workspace-cbddlp-source.sl1":"workspace-ctb-source.sl1") && dest.filename()==(legacy?"workspace-photon-v1-converted.photon":inspected.cbddlp?"workspace-cbddlp-converted.cbddlp":"workspace-ctb-converted.ctb")) {
                                source_path=into_u8(source_fixture);destination=into_u8(target_fixture);conversion_smoke=true;
                            }
                        }
                        if(source_path.empty()) {
                            if(legacy&&wxMessageBox(_L("Use only a template already verified on the intended printer. Legacy Photon v1 has no printer identity or motion settings. Verify the output before printing."),_L("Confirm legacy Photon target template"),wxYES_NO|wxNO_DEFAULT|wxICON_WARNING,&dialog)!=wxYES)return;
                            wxFileDialog source(&dialog,_L("Choose native SL1 exposure archive"),"","","SL1 (*.sl1)|*.sl1",wxFD_OPEN|wxFD_FILE_MUST_EXIST);
                            if(source.ShowModal()!=wxID_OK)return;
                            source_path=into_u8(source.GetPath());
                            wxFileDialog target(&dialog,legacy?_L("Save Photon with template settings"):inspected.cbddlp?_L("Save CBDDLP with template settings"):_L("Save CTB with template settings"),"",legacy?"result.photon":inspected.cbddlp?"result.cbddlp":"result.ctb",legacy?"Photon (*.photon)|*.photon":inspected.cbddlp?"CBDDLP (*.cbddlp)|*.cbddlp":"CTB (*.ctb)|*.ctb",wxFD_SAVE|wxFD_OVERWRITE_PROMPT);
                            if(target.ShowModal()!=wxID_OK)return;
                            destination=into_u8(target.GetPath());
                        }
                        bool saved=false;
                        if(conversion_smoke)saved=legacy?export_photon_v1_with_template(source_path,path,destination):inspected.cbddlp?export_cbddlp_v2_with_template(source_path,path,destination):export_ctb_v2_with_template(source_path,path,destination);
                        else {
                            wxProgressDialog progress(legacy?_L("Convert SL1 using this legacy Photon template"):inspected.cbddlp?_L("Convert SL1 using this CBDDLP v2 template"):_L("Convert SL1 using this CTB v2 template"),
                                _L("Validating template and verifying all converted exposure pixels..."),100,&dialog,wxPD_APP_MODAL|wxPD_CAN_ABORT|wxPD_AUTO_HIDE);
                            saved=legacy?export_photon_v1_with_template(source_path,path,destination,[&](int n){return progress.Update(n);}):inspected.cbddlp?export_cbddlp_v2_with_template(source_path,path,destination,[&](int n){return progress.Update(n);}):export_ctb_v2_with_template(source_path,path,destination,[&](int n){return progress.Update(n);});
                        }
                        conversion_status->SetLabel(saved?(legacy?_L("Photon saved with exact verified pixels. Printer identity and motion are not verified."):inspected.cbddlp?_L("CBDDLP saved and verified with template settings. Verify on the intended printer before use."):_L("CTB saved and verified with template settings. Verify on the intended printer before use.")) :
                            (legacy?_L("Photon conversion canceled. No output created."):inspected.cbddlp?_L("CBDDLP conversion canceled. No output created."):_L("CTB conversion canceled. No output created.")));
                    }catch(const std::exception& e){
                        if(std::string(e.what())=="The SL1 contains gray values not exactly representable in CTB v2 (7-bit). No lossy conversion was performed.")
                            conversion_status->SetLabel(_L("The SL1 contains gray values not exactly representable in CTB v2 (7-bit). No lossy conversion was performed."));
                        else if(std::string(e.what())=="The SL1 contains non-binary exposure values. CBDDLP single-level conversion would be lossy.")
                            conversion_status->SetLabel(_L("The SL1 contains non-binary exposure values. CBDDLP single-level conversion would be lossy."));
                        else conversion_status->SetLabel(from_u8(e.what()));
                    }
                    conversion_status->Wrap(FromDIP(800));dialog.Layout();
                });
                layout->Add(dialog.CreateButtonSizer(wxOK),0,wxEXPAND|wxALL,FromDIP(8));
                dialog.SetSizer(layout);
                auto render_layer=[&] {
                    try {
                        const size_t index=size_t(spin->GetValue()-1),plane_index=size_t(plane->GetValue()-1);
                        const auto image=is_pw0?read_pw0_v1_layer(path,pws_inspected,index):is_pws?read_pws_v1_layer(path,pws_inspected,index,plane_index):read_ctb_family_layer(path,inspected,index,plane_index);
                        const double scale=std::min(1.,420./std::max(image.width,image.height));
                        const int w=std::max(1,int(image.width*scale)),h=std::max(1,int(image.height*scale));
                        wxImage shown(w,h);auto* rgb=shown.GetData();
                        for(int y=0;y<h;++y)for(int x=0;x<w;++x) {
                            const size_t sy=std::min<size_t>(image.height-1,size_t((y+.5)*image.height/h));
                            const size_t sx=std::min<size_t>(image.width-1,size_t((x+.5)*image.width/w));
                            const auto v=image.pixels[sy*image.width+sx];
                            rgb[3*(y*w+x)]=rgb[3*(y*w+x)+1]=rgb[3*(y*w+x)+2]=v;
                        }
                        preview->SetBitmap(wxBitmap(shown));
                        const auto& line=inspected.layers[index+plane_index*size_t(inspected.layer_count)];
                        if(is_anycubic)layer_info->SetLabel(_L("Stored record exposure")+wxString::Format(": %.3f s | %llu / %llu / %llu",line.exposure,static_cast<unsigned long long>(line.black),static_cast<unsigned long long>(line.gray),static_cast<unsigned long long>(line.white)));
                        else layer_info->SetLabel(wxString::Format("Z %.4f mm | %.3f s | %llu / %llu / %llu",
                            line.z,line.exposure,static_cast<unsigned long long>(line.black),
                            static_cast<unsigned long long>(line.gray),static_cast<unsigned long long>(line.white)));
                        dialog.Layout();
                    }catch(const std::exception& e) {
                        preview->SetBitmap(wxNullBitmap);layer_info->SetLabel(from_u8(e.what()));dialog.Layout();
                    }
                };
                show->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){render_layer();});
                render_layer();resin_ui::show_dialog(dialog);
            }catch(const std::exception& e) {wxMessageBox(from_u8(e.what()),_L("CTB archive validation failed"),wxOK|wxICON_ERROR,this);}
        });
        auto* goo_check=new wxButton(groups[OutputTools],wxID_ANY,_L("Check GOO archive"));
        goo_check->SetName("entropy-sla-goo-check");
        goo_check->SetToolTip(_L("Read-only GOO V3.0 8-bit exposure integrity and original layer preview. Not a machine compatibility guarantee."));
        add_tool(goo_check,OutputTools,"goo");
        goo_check->Bind(wxEVT_UPDATE_UI,[this,goo_check,workspace](wxUpdateUIEvent& evt) {
            const bool visible=m_plater && m_plater->printer_technology()==ptSLA&&!is_entropy_laser_sla_workspace();
            if(goo_check->IsShown()!=visible){goo_check->Show(visible);workspace->Layout();workspace->FitInside();}
            evt.Enable(visible);
        });
        goo_check->Bind(wxEVT_BUTTON,[this](wxCommandEvent&) {
            if(is_entropy_laser_sla_workspace() || !m_plater || m_plater->printer_technology()!=ptSLA)return;
            std::string path;
            bool smoke_mode=false;
            wxString smoke,requested,model_path;
            if(wxGetEnv("ENTROPY_WORKSPACE_GUI_SMOKE",&smoke) && smoke=="1" &&
               wxGetEnv("ENTROPY_WORKSPACE_SMOKE_GOO_INSPECT",&requested) &&
               wxGetEnv("ENTROPY_WORKSPACE_SMOKE_MODEL",&model_path)) {
                wxUnsetEnv("ENTROPY_WORKSPACE_SMOKE_GOO_INSPECT");
                const auto fixture=into_path(requested);
                if(fixture.parent_path()==into_path(model_path).parent_path() &&
                   fixture.filename()=="workspace-goo-smoke.goo"){path=into_u8(requested);smoke_mode=true;}
            }
            if(path.empty()) {
                wxFileDialog file(this,_L("Select GOO exposure archive"),"","","GOO (*.goo)|*.goo",wxFD_OPEN|wxFD_FILE_MUST_EXIST);
                if(file.ShowModal()!=wxID_OK)return;
                path=into_u8(file.GetPath());
            }
            try {
                GooInspection inspected;
                if(smoke_mode)inspected=inspect_goo_file(path);
                else {
                    wxProgressDialog progress(_L("Check GOO archive"),_L("Validating GOO layer framing, checksums and pixel runs..."),100,this,
                        wxPD_APP_MODAL|wxPD_CAN_ABORT|wxPD_ELAPSED_TIME);
                    inspected=inspect_goo_file(path,[&](size_t done,size_t count) {
                        return progress.Update(int(count?100*done/count:0));
                    });
                }
                if(inspected.canceled)return;
                wxDialog dialog(this,wxID_ANY,_L("GOO archive integrity"),wxDefaultPosition,FromDIP(wxSize(880,570)),
                    wxDEFAULT_DIALOG_STYLE|wxRESIZE_BORDER);
                dialog.SetName("entropy-sla-goo-dialog");
                auto* layout=new wxBoxSizer(wxVERTICAL);
                wxString report=_L("Supported GOO format")+": "+from_u8(inspected.version)+"\n"+
                    _L("Printer name")+": "+from_u8(inspected.machine)+"\n"+
                    _L("Verified exposure layers")+wxString::Format(": %llu / %u\n",static_cast<unsigned long long>(inspected.layers.size()),inspected.declared_layers)+
                    _L("Exposure image dimensions")+wxString::Format(": %u x %u\n",inspected.width,inspected.height)+
                    _L("GOO platform dimensions")+wxString::Format(": %.3f x %.3f x %.3f mm\n",inspected.platform_x,inspected.platform_y,inspected.platform_z)+
                    _L("Layer height")+wxString::Format(": %.4f mm\n",inspected.layer_height)+
                    _L("Black / gray / white pixels")+wxString::Format(": %llu / %llu / %llu\n",static_cast<unsigned long long>(inspected.black),
                        static_cast<unsigned long long>(inspected.gray),static_cast<unsigned long long>(inspected.white))+
                    _L("File framing, RLE bounds, layer checksum and footer verified. This is read-only format inspection, not printer or safety validation.");
                auto* detail=new wxTextCtrl(&dialog,wxID_ANY,report,wxDefaultPosition,FromDIP(wxSize(820,150)),wxTE_MULTILINE|wxTE_READONLY);
                detail->SetName("entropy-sla-goo-detail");layout->Add(detail,0,wxALL|wxEXPAND,FromDIP(8));
                auto* row=new wxBoxSizer(wxHORIZONTAL);
                auto* spin=new wxSpinCtrl(&dialog,wxID_ANY,"1",wxDefaultPosition,wxDefaultSize,wxSP_ARROW_KEYS,1,int(inspected.layers.size()),1);
                spin->SetName("entropy-sla-goo-layer");
                auto* show=new wxButton(&dialog,wxID_ANY,_L("View exposure layer"));show->SetName("entropy-sla-goo-layer-show");
                auto* layer_info=new wxStaticText(&dialog,wxID_ANY,"");layer_info->SetName("entropy-sla-goo-layer-info");
                row->Add(spin,0,wxALL,FromDIP(4));row->Add(show,0,wxALL,FromDIP(4));row->Add(layer_info,1,wxALIGN_CENTER_VERTICAL|wxALL,FromDIP(4));
                layout->Add(row,0,wxEXPAND|wxLEFT|wxRIGHT,FromDIP(8));
                auto* preview=new wxStaticBitmap(&dialog,wxID_ANY,wxNullBitmap);preview->SetName("entropy-sla-goo-preview");
                layout->Add(preview,1,wxALIGN_CENTER|wxALL,FromDIP(8));
                auto* original_exports=new wxBoxSizer(wxHORIZONTAL);
                auto* save_png=new wxButton(&dialog,wxID_ANY,_L("Save original exposure PNG"));
                save_png->SetName("entropy-sla-goo-original-png");original_exports->Add(save_png,0,wxALL,FromDIP(4));
                auto* save_zip=new wxButton(&dialog,wxID_ANY,_L("Export original exposure planes ZIP"));
                save_zip->SetName("entropy-sla-goo-original-zip");original_exports->Add(save_zip,0,wxALL,FromDIP(4));
                layout->Add(original_exports,0,wxEXPAND|wxALL,FromDIP(4));
                auto* convert=new wxButton(&dialog,wxID_ANY,_L("Convert SL1 using this GOO template"));
                convert->SetName("entropy-sla-goo-convert");
                convert->SetToolTip(_L("Use a real GOO file from the intended printer. Requires matching landscape raster dimensions, physical size, mirrors, layer height, count, exposure and Z sequence. Machine and layer settings are preserved; exposure projection previews rebuilt."));
                auto* conversion_status=new wxStaticText(&dialog,wxID_ANY,"");
                conversion_status->SetName("entropy-sla-goo-conversion-status");
                layout->Add(convert,0,wxALL|wxEXPAND,FromDIP(4));
                layout->Add(conversion_status,0,wxLEFT|wxRIGHT|wxEXPAND,FromDIP(8));
                auto export_destination=[&](const char* env,const char* fixture_name,const wxString& title,const wxString& filename,const wxString& wildcard){
                    wxString requested;
                    if(smoke_mode&&wxGetEnv(env,&requested)){
                        wxUnsetEnv(env);
                        const auto dest=std::filesystem::u8path(into_u8(requested)),src=std::filesystem::u8path(path);
                        if(dest.parent_path()==src.parent_path()&&dest.filename()==fixture_name)return into_u8(requested);
                    }
                    wxFileDialog file(&dialog,title,"",filename,wildcard,wxFD_SAVE|wxFD_OVERWRITE_PROMPT);
                    return file.ShowModal()==wxID_OK?into_u8(file.GetPath()):std::string{};
                };
                save_png->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){
                    try{
                        const auto destination=export_destination("ENTROPY_WORKSPACE_SMOKE_GOO_PNG","workspace-goo-original.png",
                            _L("Save original exposure PNG"),"exposure.png","PNG (*.png)|*.png");
                        if(destination.empty())return;
                        wxBusyCursor busy;
                        save_goo_layer_png(path,inspected,size_t(spin->GetValue()-1),destination);
                        conversion_status->SetLabel(_L("Original exposure PNG saved and pixel-verified."));
                    }catch(const std::exception& e){conversion_status->SetLabel(from_u8(e.what()));}
                    conversion_status->Wrap(FromDIP(800));dialog.Layout();
                });
                save_zip->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){
                    try{
                        const auto destination=export_destination("ENTROPY_WORKSPACE_SMOKE_GOO_ZIP","workspace-goo-original.zip",
                            _L("Export original exposure planes ZIP"),"exposure-planes.zip","ZIP (*.zip)|*.zip");
                        if(destination.empty())return;
                        bool saved=false;
                        if(smoke_mode)saved=export_goo_exposure_zip(path,inspected,destination);
                        else{
                            wxProgressDialog progress(_L("Export original exposure planes ZIP"),_L("Saving and verifying original exposure pixels..."),100,&dialog,wxPD_APP_MODAL|wxPD_CAN_ABORT|wxPD_AUTO_HIDE);
                            saved=export_goo_exposure_zip(path,inspected,destination,[&](int n){return progress.Update(n);});
                        }
                        conversion_status->SetLabel(saved?_L("Original exposure ZIP saved and all planes verified. Not a printer job."):_L("Original exposure export canceled. No output created."));
                    }catch(const std::exception& e){conversion_status->SetLabel(from_u8(e.what()));}
                    conversion_status->Wrap(FromDIP(800));dialog.Layout();
                });
                convert->Bind(wxEVT_BUTTON,[&](wxCommandEvent&) {
                    try {
                        const auto file=std::filesystem::u8path(path);
                        if(std::filesystem::file_size(file)!=inspected.file_size ||
                           std::filesystem::last_write_time(file)!=inspected.modified)
                            throw std::runtime_error("GOO template changed after inspection.");
                        std::string source_path,destination;
                        wxString source_fixture,target_fixture;
                        bool conversion_smoke=false;
                        if(smoke_mode && wxGetEnv("ENTROPY_WORKSPACE_SMOKE_GOO_SOURCE",&source_fixture) &&
                           wxGetEnv("ENTROPY_WORKSPACE_SMOKE_GOO_OUTPUT",&target_fixture)) {
                            wxUnsetEnv("ENTROPY_WORKSPACE_SMOKE_GOO_SOURCE");wxUnsetEnv("ENTROPY_WORKSPACE_SMOKE_GOO_OUTPUT");
                            const auto src=std::filesystem::u8path(into_u8(source_fixture)),dest=std::filesystem::u8path(into_u8(target_fixture));
                            if(src.parent_path()==file.parent_path() && dest.parent_path()==file.parent_path() &&
                               src.filename()=="workspace-goo-source.sl1" && dest.filename()=="workspace-goo-converted.goo") {
                                source_path=into_u8(source_fixture);destination=into_u8(target_fixture);conversion_smoke=true;
                            }
                        }
                        if(source_path.empty()) {
                            wxFileDialog source(&dialog,_L("Choose native SL1 exposure archive"),"","","SL1 (*.sl1)|*.sl1",wxFD_OPEN|wxFD_FILE_MUST_EXIST);
                            if(source.ShowModal()!=wxID_OK)return;
                            source_path=into_u8(source.GetPath());
                            wxFileDialog target(&dialog,_L("Save GOO with template settings"),"","result.goo","GOO (*.goo)|*.goo",wxFD_SAVE|wxFD_OVERWRITE_PROMPT);
                            if(target.ShowModal()!=wxID_OK)return;
                            destination=into_u8(target.GetPath());
                        }
                        bool saved=false;
                        if(conversion_smoke)saved=export_goo_with_template(source_path,path,destination);
                        else {
                            wxProgressDialog progress(_L("Convert SL1 using this GOO template"),
                                _L("Validating template and verifying all converted exposure pixels..."),100,&dialog,wxPD_APP_MODAL|wxPD_CAN_ABORT|wxPD_AUTO_HIDE);
                            saved=export_goo_with_template(source_path,path,destination,[&](int n){return progress.Update(n);});
                        }
                        conversion_status->SetLabel(saved?_L("GOO saved and verified with template settings. Verify on the intended printer before use.") :
                            _L("GOO conversion canceled. No output created."));
                    }catch(const std::exception& e) {
                        conversion_status->SetLabel(from_u8(e.what()));
                    }
                    conversion_status->Wrap(FromDIP(800));dialog.Layout();
                });
                layout->Add(dialog.CreateButtonSizer(wxOK),0,wxEXPAND|wxALL,FromDIP(8));
                dialog.SetSizer(layout);
                auto render_layer=[&] {
                    try {
                        const size_t index=size_t(spin->GetValue()-1);
                        const auto image=read_goo_layer(path,inspected,index);
                        const double scale=std::min(1.,420./std::max(image.width,image.height));
                        const int w=std::max(1,int(image.width*scale)),h=std::max(1,int(image.height*scale));
                        wxImage shown(w,h);auto* rgb=shown.GetData();
                        for(int y=0;y<h;++y)for(int x=0;x<w;++x) {
                            const size_t sy=std::min<size_t>(image.height-1,size_t((y+.5)*image.height/h));
                            const size_t sx=std::min<size_t>(image.width-1,size_t((x+.5)*image.width/w));
                            const auto v=image.pixels[sy*image.width+sx];
                            rgb[3*(y*w+x)]=rgb[3*(y*w+x)+1]=rgb[3*(y*w+x)+2]=v;
                        }
                        preview->SetBitmap(wxBitmap(shown));
                        const auto& line=inspected.layers[index];
                        layer_info->SetLabel(wxString::Format("Z %.4f mm | %.3f s | %llu / %llu / %llu",
                            line.z,line.exposure,static_cast<unsigned long long>(line.black),
                            static_cast<unsigned long long>(line.gray),static_cast<unsigned long long>(line.white)));
                        dialog.Layout();
                    }catch(const std::exception& e) {
                        preview->SetBitmap(wxNullBitmap);layer_info->SetLabel(from_u8(e.what()));dialog.Layout();
                    }
                };
                show->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){render_layer();});
                render_layer();resin_ui::show_dialog(dialog);
            }catch(const std::exception& e) {
                wxMessageBox(from_u8(e.what()),_L("GOO archive validation failed"),wxOK|wxICON_ERROR,this);
            }
        });
        auto* sl1_check=new wxButton(groups[OutputTools],wxID_ANY,_L("Check SL1 archive"));
        sl1_check->SetName("entropy-sla-archive-check");
        add_tool(sl1_check,OutputTools,"sl1");
        sl1_check->Bind(wxEVT_UPDATE_UI,[this,sl1_check,workspace](wxUpdateUIEvent& evt) {
            const bool visible=m_plater && m_plater->printer_technology()==ptSLA&&!is_entropy_laser_sla_workspace();
            if(sl1_check->IsShown()!=visible){sl1_check->Show(visible);workspace->Layout();workspace->FitInside();}
            evt.Enable(visible && !m_plater->background_process().running() && !m_plater->is_export_gcode_scheduled());
        });
        sl1_check->Bind(wxEVT_BUTTON,[this](wxCommandEvent&) {
            if(is_entropy_laser_sla_workspace() || !m_plater || m_plater->printer_technology()!=ptSLA || m_plater->background_process().running())return;
            wxString path,smoke_flag,smoke_path,smoke_model;
            bool smoke=false;
            if(wxGetEnv("ENTROPY_WORKSPACE_GUI_SMOKE",&smoke_flag) && smoke_flag=="1" &&
                wxGetEnv("ENTROPY_WORKSPACE_SMOKE_SL1_INSPECT",&smoke_path) &&
                wxGetEnv("ENTROPY_WORKSPACE_SMOKE_MODEL",&smoke_model)) {
                wxUnsetEnv("ENTROPY_WORKSPACE_SMOKE_SL1_INSPECT");
                const auto requested=into_path(smoke_path);
                if(requested.parent_path()==into_path(smoke_model).parent_path() &&
                    requested.filename()=="workspace-native-smoke.sl1") {path=smoke_path;smoke=true;}
            }
            if(path.empty()) {
                wxFileDialog file(this,_L("Select native SL1 archive"),"","","SL1 (*.sl1)|*.sl1",wxFD_OPEN|wxFD_FILE_MUST_EXIST);
                if(file.ShowModal()!=wxID_OK)return;
                path=file.GetPath();
            }
            try {
                const std::string utf8_path=path.ToUTF8().data();
                SL1Inspection result;
                if(smoke)result=inspect_sl1_archive(utf8_path);
                else {
                    wxProgressDialog progress(_L("Check SL1 archive"),_L("Validating numbered exposure layers..."),100,this,
                        wxPD_APP_MODAL|wxPD_CAN_ABORT|wxPD_AUTO_HIDE);
                    result=inspect_sl1_archive(utf8_path,[&](size_t i,size_t total) {
                        return progress.Update(int(i*100/total),_L("Validating numbered exposure layers...")+
                            wxString::Format(" %llu / %llu",static_cast<unsigned long long>(i),static_cast<unsigned long long>(total)));
                    });
                }
                if(result.canceled)return;
                wxDialog dialog(this,wxID_ANY,_L("SL1 archive integrity"),wxDefaultPosition,FromDIP(wxSize(890,580)),
                    wxDEFAULT_DIALOG_STYLE|wxRESIZE_BORDER);
                dialog.SetName("entropy-sla-archive-check-dialog");
                auto* content=new wxBoxSizer(wxVERTICAL);
                wxString details=_L("All declared exposure layers passed validation.");
                details<<"\n"<<_L("Verified exposure layers")<<wxString::Format(": %llu / %llu",
                    static_cast<unsigned long long>(result.checked_layers),static_cast<unsigned long long>(result.expected_layers));
                details<<"\n"<<_L("Exposure image dimensions")<<wxString::Format(": %llu x %llu",
                    static_cast<unsigned long long>(result.width),static_cast<unsigned long long>(result.height));
                details<<"\n"<<_L("Layer height / normal / initial exposure")<<wxString::Format(": %.4f mm / %.3f s / %.3f s",
                    result.layer_height,result.exposure_seconds,result.initial_exposure_seconds);
                details<<"\n"<<_L("Display orientation")<<": "<<(result.portrait?_L("Portrait"):_L("Landscape"));
                details<<"\n"<<_L("Mirror X / Y")<<wxString::Format(": %d / %d",int(result.mirror_x),int(result.mirror_y));
                details<<"\n"<<_L("Black / gray / white pixels")<<wxString::Format(": %llu / %llu / %llu",
                    static_cast<unsigned long long>(result.black_pixels),static_cast<unsigned long long>(result.gray_pixels),
                    static_cast<unsigned long long>(result.white_pixels));
                details<<"\n\n"<<_L("Read-only inspection of strict numbered native SL1 files. No model is imported, no pixels are changed, and printer compatibility is not verified.");
                auto* detail=new wxTextCtrl(&dialog,wxID_ANY,details,wxDefaultPosition,wxDefaultSize,wxTE_MULTILINE|wxTE_READONLY);
                detail->SetName("entropy-sla-archive-check-detail");
                auto* row=new wxBoxSizer(wxHORIZONTAL);
                auto* image_box=new wxBoxSizer(wxVERTICAL);
                auto* preview=new wxStaticBitmap(&dialog,wxID_ANY,wxNullBitmap);
                preview->SetName("entropy-sla-archive-layer-image");
                image_box->Add(preview,0,wxALIGN_CENTER|wxALL,FromDIP(8));
                auto* layer_detail=new wxTextCtrl(&dialog,wxID_ANY,"",wxDefaultPosition,FromDIP(wxSize(440,90)),
                    wxTE_MULTILINE|wxTE_READONLY);
                layer_detail->SetName("entropy-sla-archive-layer-detail");
                image_box->Add(layer_detail,0,wxEXPAND|wxALL,FromDIP(4));
                auto* navigation=new wxBoxSizer(wxHORIZONTAL);
                auto* previous=new wxButton(&dialog,wxID_ANY,_L("Previous layer"));
                auto* next=new wxButton(&dialog,wxID_ANY,_L("Next layer"));
                next->SetName("entropy-sla-archive-next-layer");
                auto* spin=new wxSpinCtrl(&dialog,wxID_ANY,"1",wxDefaultPosition,FromDIP(wxSize(100,-1)),
                    wxSP_ARROW_KEYS|wxTE_PROCESS_ENTER,1,int(result.checked_layers),1);
                spin->SetName("entropy-sla-archive-layer-number");
                navigation->Add(previous,0,wxRIGHT,FromDIP(4));
                navigation->Add(spin,0,wxRIGHT,FromDIP(4));
                navigation->Add(next,0,wxRIGHT,FromDIP(4));
                image_box->Add(navigation,0,wxALIGN_CENTER|wxALL,FromDIP(4));
                auto* save=new wxButton(&dialog,wxID_ANY,_L("Save original exposure PNG"));
                save->SetName("entropy-sla-archive-layer-save");
                image_box->Add(save,0,wxEXPAND|wxALL,FromDIP(4));
                auto* save_archive=new wxButton(&dialog,wxID_ANY,_L("Save original SL1 archive without changes"));
                save_archive->SetName("entropy-sla-archive-original-save");
                image_box->Add(save_archive,0,wxEXPAND|wxALL,FromDIP(4));
                auto* status=new wxStaticText(&dialog,wxID_ANY,_L("Display is scaled only. Saved PNG uses the original encoded bytes."));
                status->Wrap(FromDIP(440));image_box->Add(status,0,wxEXPAND|wxALL,FromDIP(4));
                row->Add(image_box,0,wxEXPAND|wxALL,FromDIP(4));
                row->Add(detail,1,wxEXPAND|wxALL,FromDIP(8));
                content->Add(row,1,wxEXPAND);
                auto show_layer=[&] {
                    const int selected=spin->GetValue();
                    previous->Enable(selected>1);next->Enable(size_t(selected)<result.checked_layers);
                    try {
                        const auto image=read_sl1_original_layer(utf8_path,result,size_t(selected-1));
                        const double scale=std::min({1.,440./double(image.width),300./double(image.height)});
                        const int w=std::max(1,int(std::floor(image.width*scale)));
                        const int h=std::max(1,int(std::floor(image.height*scale)));
                        wxImage scaled_image(w,h,false);
                        if(!scaled_image.IsOk())throw std::runtime_error("SL1 preview allocation failed");
                        auto* rgb=scaled_image.GetData();
                        for(int y=0;y<h;++y)for(int x=0;x<w;++x) {
                            const size_t sx=(size_t(2*x+1)*image.width)/size_t(2*w);
                            const size_t sy=(size_t(2*y+1)*image.height)/size_t(2*h);
                            const uint8_t pixel=image.pixels[sy*image.width+sx];
                            const size_t at=(size_t(y)*size_t(w)+size_t(x))*3;
                            rgb[at]=rgb[at+1]=rgb[at+2]=pixel;
                        }
                        preview->SetBitmap(wxBitmap(scaled_image));
                        const auto& stats=result.layers[size_t(selected-1)];
                        layer_detail->SetValue(_L("Original exposure layer")+wxString::Format(": %d / %llu\n",selected,
                            static_cast<unsigned long long>(result.checked_layers))+
                            _L("Black / gray / white pixels")+wxString::Format(": %llu / %llu / %llu\n",
                                static_cast<unsigned long long>(stats.black_pixels),static_cast<unsigned long long>(stats.gray_pixels),
                                static_cast<unsigned long long>(stats.white_pixels))+
                            _L("Original encoded PNG bytes")+wxString::Format(": %llu",static_cast<unsigned long long>(stats.encoded_bytes)));
                        save->Enable(true);
                        status->SetLabel(_L("Display is scaled only. Saved PNG uses the original encoded bytes."));
                    } catch(const std::exception& e) {
                        preview->SetBitmap(wxNullBitmap);layer_detail->SetValue(from_u8(e.what()));save->Enable(false);
                        status->SetLabel(_L("Cannot read the original exposure layer."));
                    }
                    dialog.Layout();
                };
                previous->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){spin->SetValue(std::max(1,spin->GetValue()-1));show_layer();});
                next->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){spin->SetValue(std::min(int(result.checked_layers),spin->GetValue()+1));show_layer();});
                spin->Bind(wxEVT_SPINCTRL,[&](wxSpinEvent&){show_layer();});
                spin->Bind(wxEVT_TEXT_ENTER,[&](wxCommandEvent&){show_layer();});
                save->Bind(wxEVT_BUTTON,[&](wxCommandEvent&) {
                    wxString dest,smoke_save;
                    if(smoke && wxGetEnv("ENTROPY_WORKSPACE_SMOKE_SL1_LAYER_OUTPUT",&smoke_save)) {
                        wxUnsetEnv("ENTROPY_WORKSPACE_SMOKE_SL1_LAYER_OUTPUT");
                        const auto requested=into_path(smoke_save);
                        if(requested.parent_path()==into_path(path).parent_path() &&
                            requested.filename()=="workspace-original-layer-smoke.png")dest=smoke_save;
                    }
                    if(dest.empty()) {
                        wxFileDialog chooser(&dialog,_L("Save original exposure PNG"),"",
                            wxString::Format("exposure-%05d.png",spin->GetValue()),"PNG (*.png)|*.png",wxFD_SAVE);
                        if(chooser.ShowModal()!=wxID_OK)return;
                        dest=chooser.GetPath();
                    }
                    try {
                        save_sl1_original_layer(utf8_path,result,size_t(spin->GetValue()-1),std::string(dest.ToUTF8().data()));
                        status->SetLabel(_L("Original exposure PNG saved without changes."));
                    } catch(const std::exception& e) {
                        wxMessageBox(from_u8(e.what()),_L("Save original exposure PNG"),wxOK|wxICON_ERROR,&dialog);
                    }
                });
                save_archive->Bind(wxEVT_BUTTON,[&](wxCommandEvent&) {
                    wxString dest,smoke_save;
                    if(smoke && wxGetEnv("ENTROPY_WORKSPACE_SMOKE_SL1_ARCHIVE_OUTPUT",&smoke_save)) {
                        wxUnsetEnv("ENTROPY_WORKSPACE_SMOKE_SL1_ARCHIVE_OUTPUT");
                        const auto requested=into_path(smoke_save);
                        if(requested.parent_path()==into_path(path).parent_path() &&
                            requested.filename()=="workspace-original-archive-smoke.sl1")dest=smoke_save;
                    }
                    if(dest.empty()) {
                        wxFileDialog chooser(&dialog,_L("Save original SL1 archive without changes"),"",
                            from_u8(result.job_name)+"-original.sl1","SL1 (*.sl1)|*.sl1",wxFD_SAVE);
                        if(chooser.ShowModal()!=wxID_OK)return;
                        dest=chooser.GetPath();
                    }
                    try {
                        const std::string target=dest.ToUTF8().data();
                        bool saved=false;
                        if(smoke)saved=copy_original_sl1_archive(utf8_path,result,target);
                        else {
                            wxProgressDialog progress(_L("Save original SL1 archive without changes"),
                                _L("Copying and verifying original archive bytes..."),100,&dialog,
                                wxPD_APP_MODAL|wxPD_CAN_ABORT|wxPD_AUTO_HIDE);
                            saved=copy_original_sl1_archive(utf8_path,result,target,[&](int percent) {
                                return progress.Update(percent,_L("Copying and verifying original archive bytes..."));
                            });
                        }
                        status->SetLabel(saved?_L("Original SL1 archive saved byte-for-byte, without slicing."):_L("Original SL1 copy canceled. No output was created."));
                    } catch(const std::exception& e) {
                        wxMessageBox(from_u8(e.what()),_L("Save original SL1 archive without changes"),wxOK|wxICON_ERROR,&dialog);
                    }
                });
                content->Add(dialog.CreateButtonSizer(wxOK),0,wxEXPAND|wxALL,FromDIP(8));
                dialog.SetSizer(content);show_layer();dialog.CentreOnParent();resin_ui::show_dialog(dialog);
            } catch(const std::exception& e) {
                wxMessageBox(from_u8(e.what()),_L("SL1 archive validation failed"),wxOK|wxICON_ERROR,this);
            }
        });

        // Thickness screening uses the actual selected model's native
        // transformed/drilled 3D mesh and does not require supports enabled.
        auto* walls=new wxButton(groups[InspectTools],wxID_ANY,_L("SLA wall / cavity"));
        walls->SetName("entropy-sla-wall-thickness");
        add_tool(walls,InspectTools,"walls");
        walls->Bind(wxEVT_UPDATE_UI,[this,walls,workspace,points_ready](wxUpdateUIEvent& evt) {
            const bool visible=m_plater && m_plater->printer_technology()==ptSLA;
            if (walls->IsShown()!=visible) { walls->Show(visible); workspace->Layout();workspace->FitInside(); }
            evt.Enable(points_ready());
        });
        walls->Bind(wxEVT_BUTTON,[this,points_ready](wxCommandEvent&) {
            if (!points_ready()) return;
            const int index=m_plater->get_selection().get_object_idx();
            const auto& objects=m_plater->model().objects;
            if (!m_plater->get_selection().is_from_single_object() || index<0 || size_t(index)>=objects.size()) {
                wxMessageBox(_L("Select one model in the 3D view first."),_L("SLA wall thickness"),wxOK|wxICON_INFORMATION,this);
                return;
            }
            const auto object_id=objects[size_t(index)]->id();
            const int instance=m_plater->get_selection().get_instance_idx();
            const bool one_instance=instance>=0 && size_t(instance)<objects[size_t(index)]->instances.size();
            const size_t instance_id=one_instance?objects[size_t(index)]->instances[size_t(instance)]->id().id:0;
            auto* view=m_plater->get_view3D_canvas3D();
            wxDialog dialog(this,wxID_ANY,_L("SLA wall and cavity analysis"),wxDefaultPosition,
                FromDIP(wxSize(680,620)),wxDEFAULT_DIALOG_STYLE|wxRESIZE_BORDER);
            dialog.SetName("entropy-sla-wall-dialog");
            auto* layout=new wxBoxSizer(wxVERTICAL);
            auto* controls=new wxBoxSizer(wxHORIZONTAL);
            controls->Add(new wxStaticText(&dialog,wxID_ANY,_L("Thin wall threshold (mm)")),0,wxALIGN_CENTER_VERTICAL|wxALL,FromDIP(4));
            auto* threshold=new wxTextCtrl(&dialog,wxID_ANY,wxString::Format("%.2f",view?view->sla_wall_risk_threshold():1.),
                wxDefaultPosition,FromDIP(wxSize(80,-1)));
            threshold->SetName("entropy-sla-wall-threshold");
            controls->Add(threshold,0,wxALL,FromDIP(4));
            auto* scan=new wxButton(&dialog,wxID_ANY,_L("Check wall thickness"));
            scan->SetName("entropy-sla-wall-scan");
            controls->Add(scan,0,wxALL,FromDIP(4));
            auto* cavities=new wxButton(&dialog,wxID_ANY,_L("Cavity risk check"));
            cavities->SetName("entropy-sla-cavity-scan");
            controls->Add(cavities,0,wxALL,FromDIP(4));
            auto* drain_scan=new wxButton(&dialog,wxID_ANY,_L("Check drain bore cores"));
            drain_scan->SetName("entropy-sla-drain-core-scan");controls->Add(drain_scan,0,wxALL,FromDIP(4));
            layout->Add(controls,0,wxEXPAND|wxALL,FromDIP(4));
            auto* drain_row=new wxBoxSizer(wxHORIZONTAL);
            drain_row->Add(new wxStaticText(&dialog,wxID_ANY,_L("Drain hole (0 = all volumes)")),0,wxALIGN_CENTER_VERTICAL|wxALL,FromDIP(4));
            auto* drain_hole=new wxSpinCtrl(&dialog,wxID_ANY,"0",wxDefaultPosition,FromDIP(wxSize(85,-1)),wxSP_ARROW_KEYS,0,64,0);
            drain_hole->SetName("entropy-sla-drain-core-hole");drain_row->Add(drain_hole,0,wxALL,FromDIP(4));
            drain_row->Add(new wxStaticText(&dialog,wxID_ANY,_L("Native record (0 = curve)")),0,wxALIGN_CENTER_VERTICAL|wxALL,FromDIP(4));
            auto* drain_record=new wxSpinCtrl(&dialog,wxID_ANY,"0",wxDefaultPosition,FromDIP(wxSize(100,-1)),wxSP_ARROW_KEYS,0,1000000,0);
            drain_record->SetName("entropy-sla-drain-core-record");drain_row->Add(drain_record,0,wxALL,FromDIP(4));
            auto* drain_connect=new wxCheckBox(&dialog,wxID_ANY,_L("Check sampled bore connectivity"));
            drain_connect->SetName("entropy-sla-drain-core-connect");drain_row->Add(drain_connect,0,wxALIGN_CENTER_VERTICAL|wxALL,FromDIP(4));
            layout->Add(drain_row,0,wxEXPAND|wxALL,FromDIP(4));
            auto* vent_row=new wxBoxSizer(wxHORIZONTAL);
            vent_row->Add(new wxStaticText(&dialog,wxID_ANY,_L("Minimum inter-layer vent opening (mm², 0 = off)")),0,wxALIGN_CENTER_VERTICAL|wxALL,FromDIP(4));
            auto* vent_threshold=new wxTextCtrl(&dialog,wxID_ANY,"0",wxDefaultPosition,FromDIP(wxSize(85,-1)));
            vent_threshold->SetName("entropy-sla-vent-threshold");
            vent_row->Add(vent_threshold,0,wxALL,FromDIP(4));layout->Add(vent_row,0,wxEXPAND|wxALL,FromDIP(4));
            auto* show=new wxCheckBox(&dialog,wxID_ANY,_L("Show thin wall risk points in 3D (X-ray)"));
            show->SetName("entropy-sla-wall-markers");
            show->Enable(one_instance && view);
            show->SetValue(one_instance && view && view->has_sla_wall_risk_points(object_id.id,instance_id));
            layout->Add(show,0,wxLEFT|wxRIGHT|wxBOTTOM,FromDIP(8));
            auto* legend=new wxStaticText(&dialog,wxID_ANY,_L("Red: below half threshold. Amber: below threshold. Up to 2000 sampled points, not a continuous heat map. Select one instance to display; geometry changes clear old marks."));
            legend->Wrap(FromDIP(640));
            layout->Add(legend,0,wxEXPAND|wxLEFT|wxRIGHT|wxBOTTOM,FromDIP(8));
            auto* show_cavity=new wxCheckBox(&dialog,wxID_ANY,_L("Show enclosed cavity outlines in 3D (X-ray)"));
            show_cavity->SetName("entropy-sla-cavity-outlines");
            show_cavity->Enable(one_instance && view);
            show_cavity->SetValue(one_instance && view && view->has_sla_cavity_outlines(object_id.id,instance_id));
            layout->Add(show_cavity,0,wxLEFT|wxRIGHT|wxBOTTOM,FromDIP(8));
            auto* cavity_legend=new wxStaticText(&dialog,wxID_ANY,_L("Magenta: actual peak outlines of all enclosed cavities, or actual selected component section. Up to 100 components; geometry changes clear old outlines. Not a drainage proof."));
            cavity_legend->Wrap(FromDIP(640));
            layout->Add(cavity_legend,0,wxEXPAND|wxLEFT|wxRIGHT|wxBOTTOM,FromDIP(8));
            auto* show_volume=new wxCheckBox(&dialog,wxID_ANY,_L("Show complete enclosed cavity volumes (X-ray)"));
            show_volume->SetName("entropy-sla-cavity-volumes");
            show_volume->Enable(one_instance && view);
            show_volume->SetValue(one_instance && view && view->has_sla_cavity_volumes(object_id.id,instance_id));
            layout->Add(show_volume,0,wxLEFT|wxRIGHT|wxBOTTOM,FromDIP(8));
            auto* volume_legend=new wxStaticText(&dialog,wxID_ANY,_L("Translucent violet: actual complete enclosed slice-stack boundary, within the display budget. Missing components are not marked safe. Not a fluid simulation."));
            volume_legend->Wrap(FromDIP(640));
            layout->Add(volume_legend,0,wxEXPAND|wxLEFT|wxRIGHT|wxBOTTOM,FromDIP(8));
            auto* show_pocket=new wxCheckBox(&dialog,wxID_ANY,_L("Show temporary suction pockets in 3D (amber X-ray)"));
            show_pocket->SetName("entropy-sla-pocket-outlines");
            show_pocket->Enable(one_instance && view);
            show_pocket->SetValue(one_instance && view && view->has_sla_pocket_outlines(object_id.id,instance_id));
            layout->Add(show_pocket,0,wxLEFT|wxRIGHT|wxBOTTOM,FromDIP(8));
            auto* show_vent=new wxCheckBox(&dialog,wxID_ANY,_L("Show restricted vent sections in 3D (cyan X-ray)"));
            show_vent->SetName("entropy-sla-vent-outlines");show_vent->Enable(one_instance&&view);
            // A new dialog starts with a zero threshold. Never reuse an
            // older threshold's outlines without a new successful scan.
            if(view)view->clear_sla_restricted_vent_outlines();
            layout->Add(show_vent,0,wxLEFT|wxRIGHT|wxBOTTOM,FromDIP(8));

            auto* cavity_select=new wxBoxSizer(wxHORIZONTAL);
            cavity_select->Add(new wxStaticText(&dialog,wxID_ANY,_L("Enclosed component (0 = all peaks)")),0,wxALIGN_CENTER_VERTICAL|wxALL,FromDIP(4));
            auto* cavity_component=new wxSpinCtrl(&dialog,wxID_ANY,"0",wxDefaultPosition,FromDIP(wxSize(90,-1)),wxSP_ARROW_KEYS,0,100,0);
            cavity_component->SetName("entropy-sla-cavity-component");cavity_select->Add(cavity_component,0,wxALL,FromDIP(4));layout->Add(cavity_select,0,wxEXPAND|wxLEFT|wxRIGHT,FromDIP(4));
            auto* bore_row=new wxBoxSizer(wxHORIZONTAL);auto* bore_check=new wxCheckBox(&dialog,wxID_ANY,_L("Sample requested drain diameter"));bore_check->SetName("entropy-sla-cavity-bore-check");bore_check->SetValue(false);bore_row->Add(bore_check,0,wxALIGN_CENTER_VERTICAL|wxALL,FromDIP(4));
            bore_row->Add(new wxStaticText(&dialog,wxID_ANY,_L("Diameter (mm)")),0,wxALIGN_CENTER_VERTICAL|wxALL,FromDIP(4));auto* bore_diameter=new wxTextCtrl(&dialog,wxID_ANY,"2.0",wxDefaultPosition,FromDIP(wxSize(75,-1)));bore_diameter->SetName("entropy-sla-cavity-bore-diameter");bore_row->Add(bore_diameter,0,wxALL,FromDIP(4));layout->Add(bore_row,0,wxEXPAND|wxLEFT|wxRIGHT,FromDIP(4));
            auto pending_bore_plan=std::make_shared<std::optional<SLABorePlacementPlan>>();
            auto committed_bore=std::make_shared<bool>(false);
            auto* bore_place=new wxButton(&dialog,wxID_ANY,_L("Place verified candidate drain hole"));bore_place->SetName("entropy-sla-cavity-bore-place");bore_place->Enable(false);layout->Add(bore_place,0,wxLEFT|wxRIGHT|wxBOTTOM,FromDIP(8));
            auto* confirm_bore=new wxButton(&dialog,wxID_ANY,_L("Confirm placement"));confirm_bore->SetName("entropy-sla-candidate-drain-confirm");confirm_bore->Enable(false);layout->Add(confirm_bore,0,wxLEFT|wxRIGHT|wxBOTTOM,FromDIP(8));
            auto* cancel_bore=new wxButton(&dialog,wxID_ANY,_L("Cancel candidate placement"));cancel_bore->SetName("entropy-sla-candidate-drain-cancel");cancel_bore->Enable(false);layout->Add(cancel_bore,0,wxLEFT|wxRIGHT|wxBOTTOM,FromDIP(8));
            auto* bore_review=new wxButton(&dialog,wxID_ANY,_L("Compare last placed drain hole"));bore_review->SetName("entropy-sla-candidate-bore-review");bore_review->Enable(bool(m_last_sla_bore_placement));layout->Add(bore_review,0,wxLEFT|wxRIGHT|wxBOTTOM,FromDIP(8));
            auto* bore_preview=new wxCheckBox(&dialog,wxID_ANY,_L("Show candidate drain bore in 3D (X-ray)"));bore_preview->SetName("entropy-sla-cavity-bore-preview");bore_preview->SetValue(one_instance&&view);bore_preview->Enable(one_instance&&view);layout->Add(bore_preview,0,wxLEFT|wxRIGHT|wxBOTTOM,FromDIP(8));
            auto* shared_bore_check=new wxCheckBox(&dialog,wxID_ANY,_L("Review all shared model instances"));shared_bore_check->SetName("entropy-sla-cavity-shared-bore-check");shared_bore_check->SetValue(false);layout->Add(shared_bore_check,0,wxLEFT|wxRIGHT|wxBOTTOM,FromDIP(8));
            auto* browse=new wxBoxSizer(wxHORIZONTAL);
            browse->Add(new wxStaticText(&dialog,wxID_ANY,_L("Model layer (0 = peak)")),0,wxALIGN_CENTER_VERTICAL|wxALL,FromDIP(4));
            auto* pocket_layer=new wxSpinCtrl(&dialog,wxID_ANY,"0",wxDefaultPosition,FromDIP(wxSize(90,-1)),wxSP_ARROW_KEYS,0,20000,0);
            pocket_layer->SetName("entropy-sla-pocket-layer");
            browse->Add(pocket_layer,0,wxALL,FromDIP(4));
            auto* pocket_apply=new wxButton(&dialog,wxID_ANY,_L("View layer"));
            pocket_apply->SetName("entropy-sla-pocket-layer-apply");
            browse->Add(pocket_apply,0,wxALL,FromDIP(4));
            auto* pocket_prev=new wxButton(&dialog,wxID_ANY,_L("Previous risk layer"));
            pocket_prev->SetName("entropy-sla-pocket-layer-prev"); pocket_prev->Enable(false);
            browse->Add(pocket_prev,0,wxALL,FromDIP(4));
            auto* pocket_next=new wxButton(&dialog,wxID_ANY,_L("Next risk layer"));
            pocket_next->SetName("entropy-sla-pocket-layer-next"); pocket_next->Enable(false);
            browse->Add(pocket_next,0,wxALL,FromDIP(4));
            layout->Add(browse,0,wxEXPAND|wxLEFT|wxRIGHT,FromDIP(4));
            auto* vent_chart=new wxStaticBitmap(&dialog,wxID_ANY,wxNullBitmap);
            vent_chart->SetName("entropy-sla-vent-chart");
            auto* vent_chart_label=new wxStaticText(&dialog,wxID_ANY,_L("Restricted section area by model layer (mm²)"));
            layout->Add(vent_chart_label,0,wxLEFT|wxRIGHT,FromDIP(8));
            layout->Add(vent_chart,0,wxALIGN_CENTER|wxALL,FromDIP(4));
            vent_chart->Hide();vent_chart_label->Hide();
            auto* cavity_chart=new wxStaticBitmap(&dialog,wxID_ANY,wxNullBitmap);cavity_chart->SetName("entropy-sla-cavity-component-chart");
            auto* cavity_chart_label=new wxStaticText(&dialog,wxID_ANY,_L("Selected enclosed cavity area by model layer (mm²)"));
            layout->Add(cavity_chart_label,0,wxLEFT|wxRIGHT,FromDIP(8));layout->Add(cavity_chart,0,wxALIGN_CENTER|wxALL,FromDIP(4));cavity_chart->Hide();cavity_chart_label->Hide();
            auto clear_vent_chart=[vent_chart,vent_chart_label,cavity_chart,cavity_chart_label,&dialog]{
                vent_chart->SetBitmap(wxNullBitmap);vent_chart->Hide();vent_chart_label->Hide();cavity_chart->SetBitmap(wxNullBitmap);cavity_chart->Hide();cavity_chart_label->Hide();dialog.Layout();
            };
            auto affected=std::make_shared<std::vector<size_t>>();
            auto peak_layer=std::make_shared<size_t>(0);
            auto* detail=new wxTextCtrl(&dialog,wxID_ANY,"",wxDefaultPosition,wxDefaultSize,
                wxTE_MULTILINE|wxTE_READONLY|wxTE_DONTWRAP);
            detail->SetName("entropy-sla-wall-detail");
            layout->Add(detail,1,wxEXPAND|wxALL,FromDIP(8));
            layout->Add(dialog.CreateButtonSizer(wxOK),0,wxEXPAND|wxALL,FromDIP(4));
            drain_scan->Bind(wxEVT_BUTTON,[this,object_id,points_ready,detail,vent_chart,vent_chart_label,clear_vent_chart,drain_hole,drain_record,drain_connect,&dialog](wxCommandEvent&){
                clear_vent_chart();
                if(!points_ready()){detail->SetValue(_L("Wait for native SLA processing to finish and check again."));return;}
                const auto* po=m_plater->sla_print().get_print_object_by_model_object_id(object_id);
                if(!po){detail->SetValue(_L("Process the selected SLA model before checking walls."));return;}
                // A hollow/drain edit can stop native processing at ObjectSlice. Do not silently treat missing support slices as empty.
                if(!po->is_step_done(slaposObjectSlice)||!po->is_step_done(slaposSliceSupports)){
                    for(auto* object:m_plater->model().objects)if(object&&object->id()==object_id){
                        m_plater->reslice_SLA_until_step(slaposSliceSupports,*object);
                        detail->SetValue(_L("Native model and support slicing requested; check again when processing finishes."));return;}
                    detail->SetValue(_L("Process the selected SLA model before checking walls."));return;
                }
                try{
                    const size_t selected=size_t(drain_hole->GetValue()),record=size_t(drain_record->GetValue());
                    if(record&&!selected){detail->SetValue(_L("Select a drain hole before a native record."));return;}
                    SLADrainCoreReport report;{wxBusyCursor busy;report=po->drain_core_report(selected,record,drain_connect->GetValue());}
                    if(!report.evaluated){detail->SetValue(report.limited?_L("Drain core review exceeded its geometry budget; no partial result."):_L("Drain core review requires complete native model and support slices."));return;}
                    wxString value=_L("Actual drain bore cores checked")+wxString::Format(": %llu\n",static_cast<unsigned long long>(report.holes.size()))+
                        _L("Hole | sampled layers | original shell layers | model residual layers | support/raft residual layers")+"\n";
                    for(const auto& hole:report.holes)value+=wxString::Format("#%llu | %llu | %llu | %llu | %llu\n",static_cast<unsigned long long>(hole.hole_index),static_cast<unsigned long long>(hole.sampled_layers),
                        static_cast<unsigned long long>(hole.original_shell_layers),static_cast<unsigned long long>(hole.model_residual_layers),static_cast<unsigned long long>(hole.support_residual_layers));
                    value+="\n"+_L("Hole | original core overlap | model residual | support/raft residual (mm³)")+"\n";
                    for(const auto& hole:report.holes)value+=wxString::Format("#%llu | %.3f | %.3f | %.3f\n",static_cast<unsigned long long>(hole.hole_index),hole.original_core_mm3,hole.model_residual_mm3,hole.support_residual_mm3);
                    value+="\n"+_L("Cyan: original shell overlap. Amber: model residual. Magenta: support/raft residual. The sampled 60% bore core is not a drainage or strength proof; no original-shell overlap means no verified bore coverage.");
                    if(drain_connect->GetValue()){
                        value+="\n"+_L("Sampled bore free-region connectivity (positive area, increasing records)")+"\n";
                        for(const auto& hole:report.holes){const auto& c=hole.connectivity;value+=wxString::Format("#%llu: ",static_cast<unsigned long long>(hole.hole_index));
                            if(!c.evaluated)value+=_L("Not verified (missing or insufficient sampled records)")+wxString::Format("; %llu\n",static_cast<unsigned long long>(c.gaps));
                            else if(c.continuous)value+=_L("Continuous sampled passage")+wxString::Format(" | %llu–%llu | %.3f mm²\n",static_cast<unsigned long long>(c.first_record),static_cast<unsigned long long>(c.last_record),c.minimum_transition_mm2);
                            else value+=_L("No monotone sampled passage")+wxString::Format(" | %llu\n",static_cast<unsigned long long>(c.first_unreachable_record));}
                        value+=_L("Only sampled internal core connectivity, not exterior vent, liquid flow or print guarantee.")+"\n";
                    }
                    if(selected>report.holes.size()){detail->SetValue(_L("Selected drain hole is not present."));return;}
                    if(selected){
                        const auto& hole=report.holes[selected-1];
                        value+="\n"+_L("Actual selected bore sections")+wxString::Format(": #%llu / %llu\n",static_cast<unsigned long long>(selected),static_cast<unsigned long long>(hole.samples.size()));
                        const auto peak=[&](const wxString& label,const SLADrainCoreSample& sample,double area){
                            value+=label+": "+(sample.slice_record?wxString::Format(_L("Slice record %llu, Z %.3f mm, %.3f mm²"),static_cast<unsigned long long>(sample.slice_record),sample.z_mm,area):_L("No positive sampled residual"))+"\n";
                        };
                        peak(_L("Model residual peak"),hole.model_peak,hole.model_peak.model_area_mm2);
                        peak(_L("Support/raft residual peak"),hole.support_peak,hole.support_peak.support_area_mm2);
                        if(!hole.samples.empty())value+=_L("Sampled native records (first to last)")+wxString::Format(": %llu–%llu, Z %.3f–%.3f mm\n",static_cast<unsigned long long>(hole.samples.front().slice_record),static_cast<unsigned long long>(hole.samples.back().slice_record),hole.samples.front().z_mm,hole.samples.back().z_mm);
                        if(record){
                            const auto& section=report.section;
                            if(section.hole_index!=selected||section.sample.slice_record!=record||section.core.empty()){
                                detail->SetValue(_L("Native record has no sampled bore section for this hole."));return;}
                            const auto& sample=section.sample;
                            value+="\n"+_L("Actual selected section geometry")+wxString::Format(": #%llu / %llu, Z %.3f mm\n",static_cast<unsigned long long>(selected),static_cast<unsigned long long>(record),sample.z_mm);
                            value+=_L("Original, model, support/raft intersection areas (mm²)")+wxString::Format(": %.3f | %.3f | %.3f\n",sample.original_area_mm2,sample.model_area_mm2,sample.support_area_mm2);
                            value+=_L("Gray: actual bore core. Left cyan: original shell. Middle amber: model. Right magenta: support/raft. Identical physical scale; contours only.");detail->SetValue(value);
                            constexpr int w=630,h=100;wxBitmap bitmap(w,h,24);if(bitmap.IsOk()){
                                double minx=1.e100,miny=1.e100,maxx=-1.e100,maxy=-1.e100;
                                for(const auto& poly:section.core)for(const auto& point:poly.contour.points){minx=std::min(minx,double(point.x()));maxx=std::max(maxx,double(point.x()));miny=std::min(miny,double(point.y()));maxy=std::max(maxy,double(point.y()));}
                                const double scale=std::min((w/3.-20.)/std::max(1.,maxx-minx),(h-18.)/std::max(1.,maxy-miny));
                                const double cx=(minx+maxx)*.5,cy=(miny+maxy)*.5;
                                {wxMemoryDC dc(bitmap);dc.SetBackground(wxBrush(wxColour(20,28,39)));dc.Clear();
                                auto draw=[&](const ExPolygons& polys,int panel,const wxColour& color,int stroke){dc.SetPen(wxPen(color,stroke));
                                    auto ring=[&](const Polygon& contour){const auto& pts=contour.points;for(size_t i=0;i<pts.size();++i){const auto& a=pts[i];const auto& b=pts[(i+1)%pts.size()];
                                        const auto px=[&](const Point& pt){return int(std::lround((panel+.5)*(w/3.)+(double(pt.x())-cx)*scale));};
                                        const auto py=[&](const Point& pt){return int(std::lround(h*.5-(double(pt.y())-cy)*scale));};dc.DrawLine(px(a),py(a),px(b),py(b));}};
                                    for(const auto& poly:polys){ring(poly.contour);for(const auto& inner:poly.holes)ring(inner);}};
                                for(int panel=0;panel<3;++panel)draw(section.core,panel,wxColour(145,158,175),3);
                                draw(section.original_overlap,0,wxColour(56,216,237),1);draw(section.model_overlap,1,wxColour(244,123,61),1);draw(section.support_overlap,2,wxColour(220,76,189),1);dc.SelectObject(wxNullBitmap);}
                                vent_chart->SetBitmap(bitmap);vent_chart->Show();vent_chart_label->SetLabel(_L("Actual bore intersection outlines in native slice plane"));vent_chart_label->Show();dialog.Layout();
                            }return;
                        }
                        detail->SetValue(value);
                        if(hole.samples.empty())return;
                        constexpr int w=630,h=100;wxBitmap bitmap(w,h,24);if(bitmap.IsOk()){
                            const size_t width=w-16,n=hole.samples.size();std::vector<std::array<double,3>> bins(width);
                            double max_area=0.;for(size_t i=0;i<n;++i){const auto& sample=hole.samples[i];auto& bin=bins[std::min(width-1,i*width/n)];
                                const std::array<double,3> vals{sample.original_area_mm2,sample.model_area_mm2,sample.support_area_mm2};
                                for(size_t k=0;k<3;++k){bin[k]=std::max(bin[k],vals[k]);max_area=std::max(max_area,vals[k]);}}
                            {wxMemoryDC dc(bitmap);dc.SetBackground(wxBrush(wxColour(20,28,39)));dc.Clear();
                            const std::array<wxColour,3> colors{wxColour(56,216,237),wxColour(244,123,61),wxColour(220,76,189)};
                            for(size_t x=0;x<width;++x)for(size_t k=0;k<3;++k){const int height=int(std::lround((h-20.)*bins[x][k]/std::max(1.e-9,max_area)));if(height>0){dc.SetPen(wxPen(colors[k]));dc.DrawPoint(8+int(x),h-12-height);}}
                            dc.SelectObject(wxNullBitmap);}
                            vent_chart->SetBitmap(bitmap);vent_chart->Show();vent_chart_label->SetLabel(_L("Selected bore section area by sampled record (mm²)"));vent_chart_label->Show();dialog.Layout();
                        }return;
                    }
                    detail->SetValue(value);
                    if(!report.holes.empty()){
                        constexpr int w=630,h=100;wxBitmap bitmap(w,h,24);if(bitmap.IsOk()){
                            double max_value=0.;for(const auto& hole:report.holes)max_value=std::max({max_value,hole.original_core_mm3,hole.model_residual_mm3,hole.support_residual_mm3});
                            {wxMemoryDC dc(bitmap);dc.SetBackground(wxBrush(wxColour(20,28,39)));dc.Clear();dc.SetPen(*wxTRANSPARENT_PEN);
                            const size_t count=std::min(size_t(30),report.holes.size());const int column=(w-16)/int(count),bar=std::max(1,(column-3)/3),bottom=h-12;
                            for(size_t j=0;j<count;++j){const auto& hole=report.holes[j];const int x=8+int(j)*column;
                                const std::array<double,3> vals{hole.original_core_mm3,hole.model_residual_mm3,hole.support_residual_mm3};
                                const std::array<wxColour,3> colors{wxColour(56,216,237),wxColour(244,123,61),wxColour(220,76,189)};
                                for(size_t k=0;k<vals.size();++k){int height=int(std::lround((h-20.)*vals[k]/std::max(1.e-9,max_value)));if(height>0){dc.SetBrush(wxBrush(colors[k]));dc.DrawRectangle(x+int(k)*bar,bottom-height,bar,height);}}
                            }dc.SelectObject(wxNullBitmap);}
                            vent_chart->SetBitmap(bitmap);vent_chart->Show();vent_chart_label->SetLabel(_L("Actual drain core volumes (first 30 holes, mm³)"));vent_chart_label->Show();dialog.Layout();
                        }
                    }
                }catch(const std::exception& ex){detail->SetValue(from_u8(ex.what()));}
            });
            auto run=[this,object_id,instance_id,threshold,show,detail]() {
                auto* canvas=m_plater?m_plater->get_view3D_canvas3D():nullptr;
                if (canvas) canvas->clear_sla_wall_risk_points();
                double mm=0.;
                if (!threshold->GetValue().ToDouble(&mm) || !std::isfinite(mm) || mm<0.05 || mm>20.) {
                    detail->SetValue(_L("Enter a wall thickness threshold from 0.05 to 20 mm."));
                    return;
                }
                if (!m_plater || m_plater->printer_technology()!=ptSLA ||
                    m_plater->background_process().running() || m_plater->is_export_gcode_scheduled() ||
                    m_plater->is_background_process_update_scheduled() || !m_plater->get_ui_job_worker().is_idle()) {
                    detail->SetValue(_L("Wait for native SLA processing to finish and check again."));
                    return;
                }
                const auto* po=m_plater->sla_print().get_print_object_by_model_object_id(object_id);
                if (!po) { detail->SetValue(_L("Process the selected SLA model before checking walls.")); return; }
                sla::WallThicknessReport report;
                try {
                    wxBusyCursor busy;
                    report=po->wall_thickness_report(mm);
                } catch (const std::exception& e) {
                    detail->SetValue(from_u8(e.what())); return;
                }
                wxString message=_L("Thin wall threshold (mm)")+wxString::Format(": %.3f\n",mm);
                auto count=[&](const wxString& label,size_t n) {
                    message+=label+wxString::Format(": %llu\n",static_cast<unsigned long long>(n));
                };
                count(_L("Model triangle faces"),report.faces);
                count(_L("Wall faces sampled"),report.sampled_faces);
                count(_L("Wall samples attempted"),report.samples);
                count(_L("Wall samples measured"),report.measured);
                count(_L("Uncertain wall samples"),report.uncertain);
                count(_L("Thin wall risk samples"),report.thin);
                count(_L("Available 3D risk markers"),report.risk_markers.size());
                if (show->GetValue() && canvas && instance_id && report.evaluated && !report.geometry_unavailable) {
                    const auto& selection=m_plater->get_selection();
                    const auto& current=m_plater->model().objects;
                    const int oi=selection.get_object_idx(),ii=selection.get_instance_idx();
                    if (selection.is_from_single_instance() && oi>=0 && ii>=0 && size_t(oi)<current.size() &&
                        current[size_t(oi)]->id()==object_id && size_t(ii)<current[size_t(oi)]->instances.size() &&
                        current[size_t(oi)]->instances[size_t(ii)]->id().id==instance_id) {
                        Pointf3s severe,warning;
                        for (const auto& f:report.risk_markers)
                            (f.thickness_mm<mm*.5?severe:warning).push_back(f.point);
                        canvas->set_sla_wall_risk_points(object_id.id,instance_id,
                            po->step_state_with_timestamp(slaposDrillHoles).timestamp,mm,std::move(severe),std::move(warning));
                    }
                }
                if (report.measured)
                    message+=_L("Smallest measured normal chord")+wxString::Format(": %.4f mm\n",report.min_measured_mm);
                count(_L("Invalid mesh indices"),report.invalid_indices);
                count(_L("Invalid mesh vertices"),report.invalid_vertices);
                if (report.geometry_unavailable)
                    message+="\n"+_L("Wall mesh unavailable. Complete hollowing and drilling or repair the mesh; no solid fallback is assumed.")+"\n";
                if (report.limited)
                    message+="\n"+_L("Wall scan reached its size or sample limit; unsampled regions are not verified.")+"\n";
                if (!report.findings.empty()) {
                    message+="\n"+_L("Smallest risk samples (SLA object mesh coordinates, not plate positions)")+"\n";
                    message+=_L("Face | X Y Z (mm) | t (mm)")+"\n";
                    for (const auto& f:report.findings)
                        message+=wxString::Format("%llu | %.3f %.3f %.3f | %.4f\n",
                            static_cast<unsigned long long>(f.face+1),f.point.x(),f.point.y(),f.point.z(),f.thickness_mm);
                }
                message+="\n"+_L("Normal-direction reciprocal ray samples are a screening tool, not a global minimum thickness or strength proof. Open and inconsistent geometry may be uncertain.");
                detail->SetValue(message);
            };
            scan->Bind(wxEVT_BUTTON,[run,clear_vent_chart](wxCommandEvent&){clear_vent_chart();run();});
            vent_threshold->Bind(wxEVT_TEXT,[this,clear_vent_chart](wxCommandEvent& event){
                clear_vent_chart();if(m_plater)if(auto* canvas=m_plater->get_view3D_canvas3D())canvas->clear_sla_restricted_vent_outlines();event.Skip();
            });
            show->Bind(wxEVT_CHECKBOX,[this,run,show,clear_vent_chart](wxCommandEvent&) {
                if (show->GetValue()) {clear_vent_chart();run();}
                else if (m_plater) if (auto* canvas=m_plater->get_view3D_canvas3D()) canvas->clear_sla_wall_risk_points();
            });
            auto scan_cavities=[this,object_id,instance_id,show_cavity,show_volume,show_pocket,show_vent,pocket_layer,
                                pocket_prev,pocket_next,affected,peak_layer,detail,vent_threshold,vent_chart,vent_chart_label,cavity_component,cavity_chart,cavity_chart_label,bore_check,bore_diameter,bore_preview,bore_place,shared_bore_check,pending_bore_plan,confirm_bore,cancel_bore,clear_vent_chart,&dialog]() {
                clear_vent_chart();pending_bore_plan->reset();confirm_bore->Enable(false);cancel_bore->Enable(false);bore_place->Enable(false);
                affected->clear(); *peak_layer=0;
                pocket_prev->Enable(false); pocket_next->Enable(false);
                const size_t requested_layer=size_t(pocket_layer->GetValue()),requested_component=size_t(cavity_component->GetValue());
                double min_vent=0.,requested_diameter=0.;
                if(bore_check->GetValue()&&(!requested_component||!bore_diameter->GetValue().ToDouble(&requested_diameter)||!std::isfinite(requested_diameter)||requested_diameter<.5||requested_diameter>30.)){
                    detail->SetValue(_L("Select an enclosed component and enter a drain diameter from 0.5 to 30 mm."));if(m_plater)if(auto* v=m_plater->get_view3D_canvas3D())v->clear_sla_cavity_outlines();return;
                }
                if(!vent_threshold->GetValue().ToDouble(&min_vent)||!std::isfinite(min_vent)||min_vent<0.||min_vent>1000.){
                    detail->SetValue(_L("Enter a vent opening area from 0 to 1000 mm²."));return;
                }
                auto* canvas=m_plater?m_plater->get_view3D_canvas3D():nullptr;
                if (canvas) canvas->clear_sla_cavity_outlines();
                if (!m_plater || m_plater->printer_technology()!=ptSLA ||
                    m_plater->background_process().running() || m_plater->is_export_gcode_scheduled() ||
                    m_plater->is_background_process_update_scheduled() || !m_plater->get_ui_job_worker().is_idle()) {
                    detail->SetValue(_L("Wait for native SLA processing to finish and check again."));
                    return;
                }
                const auto* po=m_plater->sla_print().get_print_object_by_model_object_id(object_id);
                if (!po) { detail->SetValue(_L("Slice the selected SLA model before cavity analysis.")); return; }
                const ModelObject* source=nullptr;
                for(const auto* o:m_plater->model().objects)if(o&&o->id()==object_id){source=o;break;}
                SLACavityReport report;SLABorePlateReview bore_plate;SLASharedBoreReview shared_bore;
                try {
                    wxBusyCursor busy;
                    report=po->cavity_report(500000,show_volume->GetValue(),requested_layer,min_vent,requested_component,requested_layer,requested_diameter);
                    if(report.selected_cavity_bore.valid) bore_plate=m_plater->sla_print().review_bore_plate_obstacles(object_id,instance_id,report.selected_cavity_wall_ray,report.selected_cavity_bore);
                    if(source&&shared_bore_check->GetValue()&&report.selected_cavity_bore.valid)shared_bore=m_plater->sla_print().review_shared_cavity_bore(object_id,instance_id,requested_component,requested_layer,requested_diameter,source);
                } catch (const std::exception& e) {
                    detail->SetValue(from_u8(e.what())); return;
                }
                wxString message=_L("Model-only slice cavity connectivity")+"\n";
                auto count=[&](const wxString& label,size_t n) {
                    message+=label+wxString::Format(": %llu\n",static_cast<unsigned long long>(n));
                };
                count(_L("Model layers"),report.layers);
                count(_L("Cavity layers checked"),report.checked_layers);
                count(_L("Interior void sections"),report.inner_void_sections);
                count(_L("Adjacent section pair checks"),report.pair_checks);
                if (report.evaluated) {
                    *affected=report.temporary_pocket_affected_layers; *peak_layer=report.temporary_pocket_peak_layer;
                    if(requested_component){affected->clear();*peak_layer=report.selected_cavity_peak_layer;if(report.selected_cavity_valid)for(size_t i=0;i<report.selected_cavity_area_by_layer.size();++i)if(report.selected_cavity_area_by_layer[i]>0.)affected->push_back(i+1);}
                    const size_t displayed=requested_layer?requested_layer:*peak_layer;
                    pocket_prev->Enable(!affected->empty() && affected->front()<displayed);
                    pocket_next->Enable(!affected->empty() && affected->back()>displayed);
                    const auto& pocket_outlines=requested_layer?report.temporary_pocket_selected_outlines:report.temporary_pocket_peak_outlines;
                    const double pocket_z=requested_layer?report.temporary_pocket_selected_z_mm:report.temporary_pocket_peak_z_mm;
                    const auto& vent_outlines=requested_layer?report.restricted_vent_selected_outlines:report.restricted_vent_peak_outlines;
                    const double vent_z=requested_layer?report.restricted_vent_selected_z_mm:report.restricted_vent_peak_z_mm;
                    count(_L("Interior sections connected to exterior"),report.exterior_connected_inner_sections);
                    count(_L("Enclosed cavity components"),report.enclosed_components);
                    if(requested_component){
                        if(!report.selected_cavity_valid)message+=_L("Requested enclosed component is outside the displayed volume-ranked list.")+"\n";
                        else{
                            count(_L("Selected enclosed component"),report.selected_cavity);count(_L("Selected enclosed cavity layers"),report.selected_cavity_layers);
                            message+=_L("Selected cavity first / last model layer")+wxString::Format(": %llu / %llu\n",static_cast<unsigned long long>(report.selected_cavity_first_layer),static_cast<unsigned long long>(report.selected_cavity_last_layer));
                            message+=_L("Selected cavity peak layer and area")+wxString::Format(": %llu | %.3f mm²\n",static_cast<unsigned long long>(report.selected_cavity_peak_layer),report.selected_cavity_peak_area_mm2);
                            if(report.selected_cavity_layer)message+=_L("Selected cavity section layer, Z and area")+wxString::Format(": %llu | %.3f mm | %.3f mm²\n",static_cast<unsigned long long>(report.selected_cavity_layer),report.selected_cavity_z_mm,report.selected_cavity_area_mm2);
                            else message+=_L("Requested model layer is out of range; no outline shown.")+"\n";
                            count(_L("Selected cavity section outlines"),report.selected_cavity_outlines.size());if(report.selected_cavity_outline_limited)message+=_L("Selected cavity section omitted by the display budget; area remains exact.")+"\n";
                            const auto& path=report.selected_cavity_wall_path;
                            if(report.selected_cavity_area_mm2>0.&&!report.selected_cavity_outline_limited){
                                message+="\n"+_L("Candidate direct wall crossing in the selected model section")+"\n";
                                count(_L("Boundary segment pairs examined"),path.segment_pairs);count(_L("Wall path candidates checked"),path.verified_candidates);
                                if(path.valid){
                                    message+=_L("Verified planar material crossing length")+wxString::Format(": %.3f mm\n",path.material_length_mm);
                                    message+=_L("Cavity boundary XY")+wxString::Format(": %.3f, %.3f mm\n",path.cavity_boundary.x(),path.cavity_boundary.y());
                                    message+=_L("Exterior boundary XY")+wxString::Format(": %.3f, %.3f mm\n",path.exterior_boundary.x(),path.exterior_boundary.y());
                                }else message+=_L("No direct in-plane crossing verified in the examined candidates.")+"\n";
                                if(path.limited)message+=_L("Wall path search reached its geometry budget.")+"\n";
                                message+=_L("The actual centerline was clipped against model material in this layer. No hole is created.")+"\n";
                                if(path.valid){
                                    const auto& ray=report.selected_cavity_wall_ray;
                                    message+="\n"+_L("True 3D wall centerline verification")+"\n";
                                    count(_L("Original surface intersection groups"),ray.original_hits);count(_L("Current shell intersection groups"),ray.shell_hits);
                                    if(ray.valid){
                                        message+=_L("Actual 3D material crossing length")+wxString::Format(": %.3f mm\n",ray.wall_mm);
                                        message+=_L("Actual outer surface XYZ")+wxString::Format(": %.3f, %.3f, %.3f mm\n",ray.entry.x(),ray.entry.y(),ray.entry.z());
                                        message+=_L("Actual cavity surface XYZ")+wxString::Format(": %.3f, %.3f, %.3f mm\n",ray.exit.x(),ray.exit.y(),ray.exit.z());
                                        message+=_L("Axis angle to original inward normal")+wxString::Format(": %.3f°\n",ray.angle_deg);
                                        message+=(ray.axis_eligible?_L("Centerline axis is within the existing drain tilt range."):_L("Centerline axis is outside the existing drain tilt range."))+"\n";
                                    }else if(ray.geometry_unavailable)message+=_L("Current native shell geometry is unavailable; no solid fallback is assumed.")+"\n";
                                    else if(ray.limited)message+=_L("3D wall verification reached its mesh or ray limit.")+"\n";
                                    else message+=_L("The original surface and current shell did not verify an unambiguous entry and exit.")+"\n";
                                    message+=_L("Only the centerline is checked unless a diameter sample is requested. Nearby support clearance and drainage path still require verification.")+"\n";
                                    if(requested_diameter>0.){
                                        const auto& bore=report.selected_cavity_bore;message+="\n"+_L("Requested diameter ray bundle screening")+wxString::Format(": %.3f mm\n",bore.diameter_mm);
                                        count(_L("Expected finite bore rays"),bore.rays_expected);count(_L("Finite bore rays checked"),bore.rays_checked);count(_L("Finite bore rays passing"),bore.rays_valid);
                                        if(bore.valid){message+=_L("Sampled wall thickness min / max")+wxString::Format(": %.3f / %.3f mm\n",bore.minimum_wall_mm,bore.maximum_wall_mm);
                                            message+=_L("Sampled common inner depth")+wxString::Format(": %.3f mm\n",bore.required_depth_mm);message+=_L("Sampled needed outer extension")+wxString::Format(": %.3f mm\n",bore.outer_extension_mm);}
                                        else message+=_L("Requested diameter did not verify all sampled crossings and a shared free inner endpoint.")+"\n";
                                        if(bore.limited)message+=_L("Finite bore sampling exceeded a mesh or ray limit.")+"\n";
                                        if(bore.valid){
                                            const auto& solid=report.selected_cavity_bore_solid;
                                            message+=_L("Actual shell solid bore review")+"\n";
                                            if(solid.valid){
                                                message+=_L("Inscribed polygon material volume")+wxString::Format(": %.3f mm³\n",solid.inscribed_material_mm3);
                                                message+=_L("Circumscribed polygon material volume")+wxString::Format(": %.3f mm³\n",solid.circumscribed_material_mm3);
                                                message+=_L("Outer cap slab")+": "+(solid.outer_cap_clear?_L("Verified empty"):_L("Actual material overlap"))+wxString::Format(" (%.3f mm³)\n",solid.outer_cap_overlap_mm3);
                                                message+=_L("Inner cap slab")+": "+(solid.inner_cap_clear?_L("Verified empty"):_L("Actual material overlap"))+wxString::Format(" (%.3f mm³)\n",solid.inner_cap_overlap_mm3);
                                            }else message+=_L("Actual shell solid intersection unverified")+"\n";
                                            if(solid.limited)message+=_L("Solid bore review exceeded its mesh limit.")+"\n";
                                            message+=_L("Polygonal volumes and end slabs are actual solid intersections, not a fluid-flow or complete wall-breakthrough guarantee.")+"\n";
                                            const auto& obstacles=report.selected_cavity_bore_clearance;
                                            const auto describe=[&](const wxString& label,const SLABoreObstacleReview& member){
                                                wxString state;
                                                switch(member.status){
                                                case SLABoreObstacleStatus::Disabled:state=_L("Disabled");break;
                                                case SLABoreObstacleStatus::Unavailable:state=_L("Enabled, geometry not ready");break;
                                                case SLABoreObstacleStatus::Separated:state=_L("Conservative envelope separated");break;
                                                case SLABoreObstacleStatus::EnvelopeOverlap:state=_L("Conservative envelope overlap")+wxString::Format(" (%.3f mm³)",member.overlap_mm3);break;
                                                default:state=_L("Unverified solid intersection");break;
                                                }
                                                message+=label+": "+state+"\n";
                                                if(member.limited)message+=_L("Envelope review exceeded its mesh limit.")+"\n";
                                            };
                                            message+=_L("Same-object support and pad envelope review")+"\n";
                                            describe(_L("Support envelope status"),obstacles.support);describe(_L("Pad envelope status"),obstacles.pad);
                                            message+=_L("Bore envelope obstacle result")+": "+(obstacles.evaluated&&obstacles.clear?_L("No enabled obstacle within envelope"):_L("Not cleared"))+"\n";
                                            message+=_L("Same-plate other-instance bore obstacle review")+"\n";
                                            if(bore_plate.evaluated){
                                                count(_L("Other instances"),bore_plate.other_instances);count(_L("Other components checked"),bore_plate.checked_components);
                                                count(_L("Other components separated"),bore_plate.separated_components);count(_L("Other envelope obstructions"),bore_plate.obstructed_components);
                                                count(_L("Other components unverified"),bore_plate.unverified_components);count(_L("Other instances unavailable"),bore_plate.unavailable_instances);
                                                for(const auto& f:bore_plate.findings)describe(_L("Instance")+wxString::Format(" #%llu / ",static_cast<unsigned long long>(f.instance_id))+(f.kind==0?_L("Model"):f.kind==1?_L("Supports"):_L("Pad")),f.review);
                                                message+=_L("Other-instance envelope result")+": "+(bore_plate.clear?_L("No other-instance obstruction in checked plate"):_L("Not cleared"))+"\n";
                                            }else message+=_L("Other-instance plate geometry or selected frame unavailable")+"\n";
                                            if(bore_plate.limited)message+=_L("Plate obstacle review exceeded its instance or mesh limit.")+"\n";
                                        }
                                        if(shared_bore_check->GetValue()){
                                            message+=_L("Shared model instance joint bore review")+"\n";
                                            if(shared_bore.evaluated){count(_L("Total source model instances"),shared_bore.source_instances);count(_L("Included current-plate instances"),shared_bore.included_instances);
                                                count(_L("Excluded or other-plate instances"),shared_bore.excluded_instances);count(_L("Incompatible physical transformations"),shared_bore.incompatible_instances);
                                                count(_L("Joint instances checked"),shared_bore.checked_instances);count(_L("Joint instances cleared"),shared_bore.clear_instances);
                                                message+=_L("Actual native cutter outer extension")+wxString::Format(": %.3f mm\n",shared_bore.actual_outer_extension_mm);
                                                for(const auto& f:shared_bore.findings)message+=wxString::Format("#%llu: ",static_cast<unsigned long long>(f.instance_id))+
                                                    (!f.included?_L("Not on current plate") : !f.compatible?_L("Incompatible scale or orientation") : !f.checked?_L("Not verified") : f.clear?_L("No obstacle detected"):_L("Potential or unverified obstacle"))+"\n";
                                                message+=_L("Joint instance review result")+": "+(shared_bore.all_clear?_L("All source instances checked and cleared"):_L("Not cleared"))+"\n";
                                            }else message+=_L("Shared model instance review unavailable")+"\n";
                                            if(shared_bore.limited)message+=_L("Joint instance review exceeded its limits.")+"\n";
                                            message+=_L("A shared drain changes all copies. Joint review does not create holes; explicit confirmation of all affected copies is required, and drainage is not certified.")+"\n";
                                        }
                                        message+=_L("A 32-sided conservative envelope with a 0.05 mm margin reviews current plate components. The shell review uses polygonal volume and end slabs; fluid drainage is not proven. No hole is created.")+"\n";
                                    }
                                }
                            }

                            constexpr int w=600,h=90,margin=8,baseline=h-12,columns=w-2*margin;wxBitmap bitmap(w,h,24);
                            const auto& areas=report.selected_cavity_area_by_layer;if(bitmap.IsOk()&&!areas.empty()){
                                std::vector<double> bars(columns,0.);for(size_t i=0;i<areas.size();++i){const size_t col=std::min(size_t(columns-1),i*size_t(columns)/areas.size());bars[col]=std::max(bars[col],areas[i]);}
                                {wxMemoryDC dc(bitmap);dc.SetBackground(wxBrush(wxColour(20,28,39)));dc.Clear();dc.SetPen(wxPen(wxColour(95,111,128),1));dc.DrawLine(margin,baseline,w-margin,baseline);dc.SetPen(wxPen(wxColour(217,88,213),1));
                                    if(report.selected_cavity_peak_area_mm2>0.)for(size_t i=0;i<bars.size();++i)if(bars[i]>0.){const int height=std::max(1,int(std::lround((baseline-6)*bars[i]/report.selected_cavity_peak_area_mm2)));dc.DrawLine(margin+int(i),baseline-1,margin+int(i),baseline-1-height);}dc.SelectObject(wxNullBitmap);}
                                cavity_chart->SetBitmap(bitmap);cavity_chart->Show();cavity_chart_label->Show();dialog.Layout();
                            }
                        }
                    }
                    if(report.vent_area_threshold_mm2>0.){
                        message+="\n"+_L("Restricted inter-layer vent opening analysis")+"\n";
                        message+=_L("Minimum connected opening area")+wxString::Format(": %.3f mm²\n",report.vent_area_threshold_mm2);
                        count(_L("Restricted but geometrically open sections"),report.restricted_vent_sections);
                        count(_L("Restricted passage groups"),report.restricted_vent_components);
                        message+=_L("Restricted interior volume")+wxString::Format(": %.3f mm³\n",report.restricted_vent_volume_mm3);
                        count(_L("Affected restricted vent layers"),report.restricted_vent_layers);
                        count(_L("Available restricted vent section outlines"),vent_outlines.size());
                        if(requested_layer&&report.restricted_vent_selected_layer)
                            message+=_L("Selected restricted vent layer, Z and area")+wxString::Format(": %llu | %.3f mm | %.3f mm²\n",
                                static_cast<unsigned long long>(report.restricted_vent_selected_layer),report.restricted_vent_selected_z_mm,report.restricted_vent_selected_area_mm2);
                        if(requested_layer?report.restricted_vent_selected_limited:report.restricted_vent_peak_limited)
                            message+=_L("The entire restricted vent outline was omitted by the display budget; counts and area are unchanged.")+"\n";

                        if(report.restricted_vent_peak_layer)
                            message+=_L("Peak restricted vent layer, Z and area")+wxString::Format(": %llu | %.3f mm | %.3f mm²\n",
                                static_cast<unsigned long long>(report.restricted_vent_peak_layer),report.restricted_vent_peak_z_mm,report.restricted_vent_peak_area_mm2);
                        if(!report.restricted_vent_area_by_layer.empty()){
                            constexpr int w=600,h=90,margin=8,baseline=h-12,columns=w-2*margin;
                            wxBitmap bitmap(w,h,24);
                            if(bitmap.IsOk()){
                                std::vector<double> bars(columns,0.);
                                const auto& areas=report.restricted_vent_area_by_layer;
                                // Preserve the maximum true section in each pixel
                                // column so isolated thin layers cannot disappear.
                                for(size_t i=0;i<areas.size();++i){
                                    const size_t col=std::min(size_t(columns-1),i*size_t(columns)/areas.size());
                                    bars[col]=std::max(bars[col],areas[i]);
                                }
                                {
                                    wxMemoryDC dc(bitmap);dc.SetBackground(wxBrush(wxColour(20,28,39)));dc.Clear();
                                    dc.SetPen(wxPen(wxColour(95,111,128),1));dc.DrawLine(margin,baseline,w-margin,baseline);
                                    dc.SetPen(wxPen(wxColour(244,123,61),1));
                                    if(report.restricted_vent_peak_area_mm2>0.)
                                        for(size_t i=0;i<bars.size();++i)if(bars[i]>0.){
                                            const int height=std::max(1,int(std::lround((baseline-6)*bars[i]/report.restricted_vent_peak_area_mm2)));
                                            dc.DrawLine(margin+int(i),baseline-1,margin+int(i),baseline-1-height);
                                        }
                                    dc.SelectObject(wxNullBitmap);
                                }
                                vent_chart->SetBitmap(bitmap);vent_chart->Show();vent_chart_label->SetLabel(_L("Restricted section area by model layer (mm²)"));vent_chart_label->Show();dialog.Layout();
                            }
                        }

                        message+=_L("Counts geometrically open interior sections without a path through individual inter-layer openings meeting the threshold. Planar side-opening width, resin flow, pad and support obstruction are not assessed.")+"\n";
                    }
                    message+="\n"+_L("Layer-order suction pocket screening")+"\n";
                    count(_L("Temporarily unvented interior sections"),report.temporary_pocket_sections);
                    count(_L("Layers with temporarily unvented pockets"),report.temporary_pocket_layers);
                    count(_L("Available peak suction pocket outlines"),report.temporary_pocket_peak_outlines.size());
                    if (report.temporary_pocket_outlines_limited)
                        message+=_L("The entire peak outline was omitted by the display budget; the risk counts and area are unchanged.")+"\n";
                    if (report.temporary_pocket_peak_layer) {
                        message+=_L("Peak unvented cross-sectional area")+wxString::Format(": %.3f mm²\n",report.temporary_pocket_peak_area_mm2);
                        message+=_L("Peak model layer and Z")+wxString::Format(": %llu | %.3f mm\n",
                            static_cast<unsigned long long>(report.temporary_pocket_peak_layer),report.temporary_pocket_peak_z_mm);
                    }
                    if (requested_layer) {
                        if (!report.temporary_pocket_selected_layer)
                            message+=_L("Requested model layer is out of range; no outline shown.")+"\n";
                        else {
                            message+=_L("Selected model layer and Z")+wxString::Format(": %llu | %.3f mm\n",
                                static_cast<unsigned long long>(report.temporary_pocket_selected_layer),report.temporary_pocket_selected_z_mm);
                            message+=_L("Selected unvented cross-sectional area")+wxString::Format(": %.3f mm²\n",report.temporary_pocket_selected_area_mm2);
                            count(_L("Selected suction pocket outlines"),pocket_outlines.size());
                            if(report.temporary_pocket_selected_limited)
                                message+=_L("The selected outline was omitted by the display budget; the risk counts and area are unchanged.")+"\n";
                        }
                    }
                    message+=_L("These sections eventually connect to exterior but had no positive-area vent in the model layers already built. The lower model boundary is treated as open; platform, pad and support obstruction is not modeled. Fully enclosed cavities are counted separately. This is a geometric screen, not a suction force or flow calculation.")+"\n\n";
                    count(_L("Available cavity peak outlines"),report.outline_sections);
                    if (report.outlines_limited) message+=_L("Some cavity outlines were omitted by the display limit; the cavity count is unchanged.")+"\n";
                    if (show_volume->GetValue()) {
                        count(_L("Available complete cavity volume meshes"),report.volume_components);
                        count(_L("Cavity volume display triangles"),report.volume_triangle_count);
                        if(report.volumes_limited)message+=_L("Some entire cavity volumes were omitted by the geometry budget; the cavity count is unchanged.")+"\n";
                    }
                    Pointf3s bore_lines;
                    const bool bore_checks_clear=report.selected_cavity_bore_solid.valid&&report.selected_cavity_bore_solid.inner_cap_clear&&report.selected_cavity_bore_solid.outer_cap_clear&&report.selected_cavity_bore_clearance.evaluated&&report.selected_cavity_bore_clearance.clear&&bore_plate.evaluated&&bore_plate.clear;
                    bore_place->Enable(instance_id&&bore_checks_clear&&requested_diameter>0.&&requested_component>0&&source&&(source->instances.size()==1||(shared_bore_check->GetValue()&&shared_bore.evaluated&&shared_bore.all_clear)));
                    if(bore_preview->GetValue()&&requested_diameter>0.&&report.selected_cavity_bore.valid){
                        bore_lines=sla_bore_candidate_wireframe(report.selected_cavity_wall_ray,report.selected_cavity_bore);
                        if(!bore_lines.empty())message+=_L("Candidate wireframe")+": "+(bore_checks_clear?_L("Green: sampled and solid obstacle checks cleared"):_L("Amber: incomplete or obstructed geometry checks"))+"\n";
                    }
                    const size_t shown_sections=requested_component?report.selected_cavity_outlines.size():report.outline_sections;
                    const size_t shown_volumes=requested_component?(report.selected_cavity_valid&&!report.findings[requested_component-1].volume_triangles.empty()?1u:0u):report.volume_components;
                    if (canvas && instance_id && ((show_cavity->GetValue() && shown_sections) ||
                        (show_volume->GetValue() && shown_volumes) ||
                        (show_pocket->GetValue() && !pocket_outlines.empty()) ||
                        (show_vent->GetValue() && !vent_outlines.empty()) || !bore_lines.empty())) {
                        const auto& selection=m_plater->get_selection();
                        const auto& current=m_plater->model().objects;
                        const int oi=selection.get_object_idx(),ii=selection.get_instance_idx();
                        if (selection.is_from_single_instance() && oi>=0 && ii>=0 && size_t(oi)<current.size() &&
                            current[size_t(oi)]->id()==object_id && size_t(ii)<current[size_t(oi)]->instances.size() &&
                            current[size_t(oi)]->instances[size_t(ii)]->id().id==instance_id) {
                            Pointf3s lines,volume_triangles,pocket_lines,vent_lines;
                            auto append=[](Pointf3s& target,const Polygon& ring,double z) {
                                for (size_t j=0;j<ring.points.size();++j) {
                                    const auto& a=ring.points[j];
                                    const auto& b=ring.points[(j+1)%ring.points.size()];
                                    target.emplace_back(unscaled<double>(a.x()),unscaled<double>(a.y()),z);
                                    target.emplace_back(unscaled<double>(b.x()),unscaled<double>(b.y()),z);
                                }
                            };
                            if(requested_component&&show_cavity->GetValue())for(const auto& poly:report.selected_cavity_outlines){append(lines,poly.contour,report.selected_cavity_z_mm);for(const auto& ring:poly.holes)append(lines,ring,report.selected_cavity_z_mm);}
                            for (size_t i=0;i<report.findings.size();++i) {const auto& finding=report.findings[i];
                                if(show_cavity->GetValue()&&!requested_component) {
                                    append(lines,finding.peak_section.contour,finding.peak_z_mm);
                                    for (const auto& ring:finding.peak_section.holes) append(lines,ring,finding.peak_z_mm);
                                }
                                if(show_volume->GetValue()&&(!requested_component||i+1==requested_component))volume_triangles.insert(volume_triangles.end(),
                                    finding.volume_triangles.begin(),finding.volume_triangles.end());
                            }
                            if (show_pocket->GetValue())
                                for (const auto& poly:pocket_outlines) {
                                    append(pocket_lines,poly.contour,pocket_z);
                                    for (const auto& ring:poly.holes) append(pocket_lines,ring,pocket_z);
                                }
                            if(show_vent->GetValue())
                                for(const auto& poly:vent_outlines){
                                    append(vent_lines,poly.contour,vent_z);
                                    for(const auto& ring:poly.holes)append(vent_lines,ring,vent_z);
                                }
                            canvas->set_sla_cavity_outlines(object_id.id,instance_id,
                                po->step_state_with_timestamp(slaposObjectSlice).timestamp,
                                show_cavity->GetValue()?shown_sections:0,std::move(lines),
                                show_volume->GetValue()?shown_volumes:0,std::move(volume_triangles),
                                show_pocket->GetValue()?pocket_outlines.size():0,std::move(pocket_lines),
                                show_vent->GetValue()?vent_outlines.size():0,std::move(vent_lines),std::move(bore_lines),bore_checks_clear);
                        }
                    }
                    message+=_L("Estimated enclosed void volume")+wxString::Format(": %.4f mL\n",report.enclosed_volume_mm3/1000.);
                    if (!report.findings.empty()) {
                        message+="\n"+_L("Largest enclosed components (SLA object coordinates)")+"\n";
                        message+=_L("ID | Volume (mL) | Z bottom - top (mm) | peak area (mm²) | peak XY box center (mm)")+"\n";
                        for (size_t i=0;i<report.findings.size();++i){const auto& f=report.findings[i];
                            message+=wxString::Format("#%llu | %.4f | %.3f - %.3f | %.3f | %.3f %.3f\n",static_cast<unsigned long long>(i+1),
                                f.volume_mm3/1000.,f.bottom_z_mm,f.top_z_mm,f.peak_area_mm2,f.peak_x_mm,f.peak_y_mm);}
                    }
                } else {
                    message+="\n"+_L("Cavity classification incomplete; no enclosed count is asserted.")+"\n";
                    if (report.limited) message+=_L("Cavity analysis reached its geometry or pair limit.")+"\n";
                    if (report.invalid_layers) message+=_L("Model slices are unavailable, invalid or separated by a height gap.")+"\n";
                }
                message+="\n"+_L("Positive-area connections in sampled model slices do not prove drainage, suction safety or actual print success. Supports and pad are excluded.");
                detail->SetValue(message);
            };
            auto current_bore_object=[this,object_id,instance_id]()->ModelObject*{
                if(!m_plater||m_plater->printer_technology()!=ptSLA||m_plater->background_process().running()||m_plater->is_export_gcode_scheduled()||m_plater->is_background_process_update_scheduled()||!m_plater->get_ui_job_worker().is_idle())return nullptr;
                const auto& selection=m_plater->get_selection();const auto& objects=m_plater->model().objects;
                const int oi=selection.get_object_idx(),ii=selection.get_instance_idx();
                if(!selection.is_from_single_instance()||oi<0||ii<0||size_t(oi)>=objects.size()||objects[size_t(oi)]->id()!=object_id||size_t(ii)>=objects[size_t(oi)]->instances.size()||objects[size_t(oi)]->instances[size_t(ii)]->id().id!=instance_id)return nullptr;
                return objects[size_t(oi)];
            };
            auto candidate_plan=[this,object_id,instance_id,bore_check,bore_diameter,cavity_component,pocket_layer,current_bore_object,detail,shared_bore_check]()->SLABorePlacementPlan{
                double diameter=0.;
                const auto* source_model=current_bore_object();if(!source_model||!bore_check->GetValue()||!bore_diameter->GetValue().ToDouble(&diameter)||(source_model->instances.size()!=1&&!shared_bore_check->GetValue()))return {};
                try{wxBusyCursor busy;return m_plater->sla_print().prepare_cavity_bore_placement(object_id,instance_id,size_t(cavity_component->GetValue()),size_t(pocket_layer->GetValue()),diameter,source_model);}
                catch(const std::exception& e){detail->SetValue(from_u8(e.what()));return {};}
            };
            bore_place->Bind(wxEVT_BUTTON,[candidate_plan,pending_bore_plan,bore_place,confirm_bore,cancel_bore,detail](wxCommandEvent&){
                auto plan=candidate_plan();
                if(!plan.valid){pending_bore_plan->reset();bore_place->Enable(false);confirm_bore->Enable(false);cancel_bore->Enable(false);detail->SetValue(_L("Actual native cutter extension or obstacle clearance could not be verified. No drain hole was added."));return;}
                detail->SetValue(_L("Place one cylindrical drain hole using the verified physical geometry?")+wxString::Format("\n%.3f mm | %.3f mm | %.3f mm\n",plan.diameter_mm,plan.inner_depth_mm,plan.actual_outer_extension_mm)+_L("Diameter | inward depth | actual native outer extension (mm)")+"\n"+_L("Affected shared model copies")+wxString::Format(": %llu\n",static_cast<unsigned long long>(plan.source_instances.size()))+(plan.source_instances.size()>1?_L("This single object-level hole will be placed on every listed model copy.")+"\n":wxString{})+_L("Existing holes and hollowing settings are preserved. The model will be resliced; verify drainage afterwards. No printer job is started."));
                *pending_bore_plan=std::move(plan);bore_place->Enable(false);confirm_bore->Enable(true);cancel_bore->Enable(true);
            });
            cancel_bore->Bind(wxEVT_BUTTON,[pending_bore_plan,confirm_bore,cancel_bore,scan_cavities](wxCommandEvent&){
                pending_bore_plan->reset();confirm_bore->Enable(false);cancel_bore->Enable(false);scan_cavities();
            });
            confirm_bore->Bind(wxEVT_BUTTON,[this,candidate_plan,current_bore_object,pending_bore_plan,bore_place,confirm_bore,cancel_bore,detail,committed_bore,&dialog](wxCommandEvent&){
                if(!pending_bore_plan->has_value())return;
                auto fresh=candidate_plan();auto* object=current_bore_object();const auto& plan=pending_bore_plan->value();
                const bool same_copies=fresh.source_instances.size()==plan.source_instances.size()&&std::equal(fresh.source_instances.begin(),fresh.source_instances.end(),plan.source_instances.begin(),[](const auto& a,const auto& b){return a.instance_id==b.instance_id&&a.shift==b.shift&&a.rotation==b.rotation&&a.source_matrix.matrix().isApprox(b.source_matrix.matrix(),1.e-9);});
                if(!object||!fresh.valid||!same_copies||fresh.hole!=plan.hole||std::abs(fresh.actual_outer_extension_mm-plan.actual_outer_extension_mm)>.001){pending_bore_plan->reset();bore_place->Enable(false);confirm_bore->Enable(false);cancel_bore->Enable(false);detail->SetValue(_L("The verified candidate changed before confirmation. No drain hole was added."));return;}
                m_plater->take_snapshot("Place verified SLA candidate drain hole");
                object->sla_drain_holes.push_back(fresh.hole);
                m_last_sla_bore_placement=std::make_shared<SLABorePlacementPlan>(std::move(fresh));
                pending_bore_plan->reset();
                if(auto* v=m_plater->get_view3D_canvas3D())v->clear_sla_cavity_outlines();
                *committed_bore=true;
                dialog.EndModal(wxID_OK);
            });
            bore_review->Bind(wxEVT_BUTTON,[this,object_id,instance_id,detail](wxCommandEvent&){
                if(!bool(m_last_sla_bore_placement)||!m_plater||m_plater->printer_technology()!=ptSLA||m_plater->background_process().running()||m_plater->is_background_process_update_scheduled()||!m_plater->get_ui_job_worker().is_idle()){
                    detail->SetValue(_L("Wait for native SLA processing or place a verified candidate first."));return;}
                SLABorePlacementReview report;
                const ModelObject* source_model=nullptr;for(const auto* object:m_plater->model().objects)if(object&&object->id()==object_id){source_model=object;break;}
                if(!source_model){detail->SetValue(_L("Last candidate baseline no longer matches this model, placement, holes or settings. No before/after comparison."));return;}
                try{wxBusyCursor busy;report=m_plater->sla_print().review_cavity_bore_placement(object_id,instance_id,*m_last_sla_bore_placement,source_model);}
                catch(const std::exception& e){detail->SetValue(from_u8(e.what()));return;}
                if(report.stale){detail->SetValue(_L("Last candidate baseline no longer matches this model, placement, holes or settings. No before/after comparison."));return;}
                if(report.waiting){
                    for(auto* object:m_plater->model().objects)if(object&&object->id()==object_id){m_plater->reslice_SLA_until_step(slaposSliceSupports,*object);break;}
                    detail->SetValue(_L("Native model and support slicing requested; check again when processing finishes."));return;
                }
                if(!report.evaluated){detail->SetValue(report.limited?_L("Candidate comparison reached its work limit."):_L("Native candidate comparison is unverified."));return;}
                wxString value=_L("Actual placed candidate review")+wxString::Format(": #%llu\n",static_cast<unsigned long long>(report.hole_index));
                value+=_L("Enclosed components before / after")+wxString::Format(": %llu / %llu\n",static_cast<unsigned long long>(report.before_components),static_cast<unsigned long long>(report.after_components));
                value+=_L("Enclosed void volume before / after")+wxString::Format(": %.3f / %.3f mm³\n",report.before_enclosed_volume_mm3,report.after_enclosed_volume_mm3);
                value+=_L("Affected shared model copies")+wxString::Format(": %llu\n",static_cast<unsigned long long>(report.affected_instances));
                value+=_L("Source model bottom Z change")+wxString::Format(": %.3f mm\n",report.source_bottom_z_delta_mm);
                if(std::abs(report.source_bottom_z_delta_mm)>.002)value+=_L("Source shape is compared relative to its measured bottom Z; absolute height changed. The observed cavity comparison is not a hole-only causation proof.")+"\n";
                value+=_L("Source triangle winding changes")+wxString::Format(": %llu\n",static_cast<unsigned long long>(report.source_winding_changes));
                if(report.source_winding_changes)value+=_L("Source surface positions and signed-volume magnitude match despite winding normalization. The before/after slice counts are observed, not proof of hole-only causation.")+"\n";
                value+=_L("Original sampled bore core volume")+wxString::Format(": %.3f mm³\n",report.original_core_mm3);
                value+=_L("Model sampled bore residual")+wxString::Format(": %.3f mm³\n",report.model_residual_mm3);
                value+=_L("Support and pad sampled bore residual")+wxString::Format(": %.3f mm³\n",report.support_residual_mm3);
                value+=_L("Sampled bore connectivity")+": "+(report.connectivity.evaluated?(report.connectivity.continuous?_L("Continuous sampled passage"):_L("No monotone sampled passage")):_L("Not verified (missing or insufficient sampled records)"))+"\n";
                value+=_L("Comparison uses actual native slices and the saved source baseline. Cavity counts are whole-model; core sampling and connectivity do not prove physical drain flow.");
                detail->SetValue(value);
            });
            cavities->Bind(wxEVT_BUTTON,[scan_cavities](wxCommandEvent&){scan_cavities();});
            show_cavity->Bind(wxEVT_CHECKBOX,[scan_cavities](wxCommandEvent&){scan_cavities();});
            bore_check->Bind(wxEVT_CHECKBOX,[scan_cavities](wxCommandEvent&){scan_cavities();});
            bore_preview->Bind(wxEVT_CHECKBOX,[scan_cavities](wxCommandEvent&){scan_cavities();});
            shared_bore_check->Bind(wxEVT_CHECKBOX,[scan_cavities](wxCommandEvent&){scan_cavities();});
            auto clear_bore=[this,bore_place,pending_bore_plan,confirm_bore,cancel_bore](wxCommandEvent& e){pending_bore_plan->reset();confirm_bore->Enable(false);cancel_bore->Enable(false);bore_place->Enable(false);if(m_plater)if(auto* v=m_plater->get_view3D_canvas3D())v->clear_sla_bore_preview();e.Skip();};
            bore_diameter->Bind(wxEVT_TEXT,clear_bore);cavity_component->Bind(wxEVT_TEXT,clear_bore);pocket_layer->Bind(wxEVT_TEXT,clear_bore);
            show_volume->Bind(wxEVT_CHECKBOX,[scan_cavities](wxCommandEvent&){scan_cavities();});
            show_pocket->Bind(wxEVT_CHECKBOX,[scan_cavities](wxCommandEvent&){scan_cavities();});
            show_vent->Bind(wxEVT_CHECKBOX,[scan_cavities](wxCommandEvent&){scan_cavities();});
            pocket_apply->Bind(wxEVT_BUTTON,[scan_cavities](wxCommandEvent&){scan_cavities();});
            pocket_prev->Bind(wxEVT_BUTTON,[scan_cavities,pocket_layer,affected,peak_layer](wxCommandEvent&) {
                const size_t current=pocket_layer->GetValue()?size_t(pocket_layer->GetValue()):*peak_layer;
                const auto it=std::lower_bound(affected->begin(),affected->end(),current);
                if (it==affected->begin()) return;
                pocket_layer->SetValue(int(*std::prev(it))); scan_cavities();
            });
            pocket_next->Bind(wxEVT_BUTTON,[scan_cavities,pocket_layer,affected,peak_layer](wxCommandEvent&) {
                const size_t current=pocket_layer->GetValue()?size_t(pocket_layer->GetValue()):*peak_layer;
                const auto it=std::upper_bound(affected->begin(),affected->end(),current);
                if (it==affected->end()) return;
                pocket_layer->SetValue(int(*it)); scan_cavities();
            });
            dialog.SetSizer(layout);
            run();
            dialog.CentreOnParent();
            resin_ui::show_dialog(dialog);
            if(m_plater)if(auto* v=m_plater->get_view3D_canvas3D())v->clear_sla_bore_preview();
            if(*committed_bore&&m_plater)for(auto* current:m_plater->model().objects)if(current&&current->id()==object_id){m_plater->changed_object(*current);m_plater->reslice_SLA_hollowing(*current);break;}
        });

        // Export the exact native LCD raster stack. A temporary sibling ZIP
        // ensures a write failure never replaces a previously exported file.
        auto* exposure = new wxButton(groups[OutputTools], wxID_ANY, _L("Export exposure PNGs"));
        exposure->SetName("entropy-sla-exposure-export");
        add_tool(exposure,OutputTools,"exposure");
        auto exposure_ready = [this]() {
            return m_plater && m_plater->printer_technology() == ptSLA &&
                !m_plater->background_process().running() && !m_plater->is_export_gcode_scheduled() &&
                !m_plater->is_background_process_update_scheduled() &&
                m_plater->get_ui_job_worker().is_idle() && m_plater->sla_print().exposure_stack_ready();
        };
        exposure->Bind(wxEVT_UPDATE_UI, [this, exposure, workspace, exposure_ready](wxUpdateUIEvent& evt) {
            const bool visible = m_plater && m_plater->printer_technology() == ptSLA&&!is_entropy_laser_sla_workspace();
            if (exposure->IsShown() != visible) { exposure->Show(visible); workspace->Layout();workspace->FitInside(); }
            evt.Enable(visible&&exposure_ready());
        });
        exposure->Bind(wxEVT_BUTTON, [this, exposure_ready](wxCommandEvent&) {
            if (is_entropy_laser_sla_workspace() || !exposure_ready()) return;
            const int plate = m_plater->get_partplate_list().get_curr_plate_index();
            wxFileDialog dialog(this, _L("Export exposure PNGs"), "", "lcd-exposure.zip",
                                _L("ZIP archive (*.zip)") + "|*.zip", wxFD_SAVE | wxFD_OVERWRITE_PROMPT);
            if (resin_ui::show_dialog(dialog) != wxID_OK || !exposure_ready() ||
                plate != m_plater->get_partplate_list().get_curr_plate_index()) return;
            const auto dest = into_path(dialog.GetPath());
            const auto temp = dest.parent_path() / boost::filesystem::unique_path("lcd-exposure-%%%%-%%%%-%%%%.tmp");
            try {
                wxBusyCursor busy;
                {
                    Zipper zip(temp.string(), Zipper::NO_COMPRESSION);
                    m_plater->sla_print().export_exposure_stack(zip);
                    zip.finalize();
                }
                const auto error = Slic3r::rename_file(temp.string(), dest.string());
                if (error) throw std::runtime_error(error.message());
            } catch (const std::exception &e) {
                boost::system::error_code ignored;
                boost::filesystem::remove(temp, ignored);
                wxMessageBox(from_u8(e.what()), _L("Export exposure PNGs"), wxOK | wxICON_ERROR, this);
                return;
            }
            wxMessageBox(_L("Exposure ZIP exported. It contains the exact raster PNGs and layer height manifest, not a standalone printer file."),
                _L("Export exposure PNGs"), wxOK | wxICON_INFORMATION, this);
        });

        // Native plate report. Save the immutable snapshot shown, not a
        // potentially changed plate after a file dialog.
        struct RepairReviewSnapshot {
            const SLAPrint* print=nullptr;int plate=-1;size_t stamp=0,contacts=0,before_islands=0;
            SLAMergedChainReport before_merged;std::vector<ObjectID> objects;std::vector<SLAIslandSupportEdit> expected_edits;
        };
        auto last_repair_review=std::make_shared<std::optional<RepairReviewSnapshot>>();
        auto requested_origin_repair=std::make_shared<std::vector<size_t>>();
        auto run_origin_repair=std::make_shared<std::function<void()>>();
        auto* print_report = new wxButton(groups[OutputTools], wxID_ANY, _L("SLA print report"));
        print_report->SetName("entropy-sla-print-report");
        add_tool(print_report,OutputTools,"report");
        print_report->Bind(wxEVT_UPDATE_UI,[this,print_report,workspace,exposure_ready](wxUpdateUIEvent& evt) {
            const bool visible = m_plater && m_plater->printer_technology()==ptSLA&&!is_entropy_laser_sla_workspace();
            if (print_report->IsShown()!=visible) { print_report->Show(visible); workspace->Layout();workspace->FitInside(); }
            evt.Enable(visible&&exposure_ready());
        });
        print_report->Bind(wxEVT_BUTTON,[this,exposure_ready,requested_origin_repair,run_origin_repair,last_repair_review](wxCommandEvent&) {
            if (is_entropy_laser_sla_workspace() || !exposure_ready()) return;
            SLAPrintReport report;
            try {
                wxBusyCursor busy;
                report=m_plater->sla_print().print_report();
            } catch (const std::exception& e) {
                wxMessageBox(from_u8(e.what()),_L("SLA print report"),wxOK|wxICON_ERROR,this);
                return;
            }
            wxString message;
            auto count=[&](const wxString& label,size_t value) {
                message+=label+wxString::Format(": %llu\n",static_cast<unsigned long long>(value));
            };
            count(_L("Printable objects"),report.objects);
            count(_L("Printable instances"),report.instances);
            count(_L("Report exposure layers"),report.layers.size());
            count(_L("Fast layers"),report.fast_layers);
            count(_L("Slow layers"),report.slow_layers);
            message+=_L("Estimated print time")+wxString::Format(": %.2f h\n",report.estimated_seconds/3600.);
            message+=_L("Model resin volume")+wxString::Format(": %.3f mL\n",report.model_volume_mm3/1000.);
            message+=_L("Support and pad resin volume")+wxString::Format(": %.3f mL\n",report.support_pad_volume_mm3/1000.);
            message+=_L("Total estimated resin volume")+wxString::Format(": %.3f mL\n",(report.model_volume_mm3+report.support_pad_volume_mm3)/1000.);
            message+=_L("Peak merged layer area")+wxString::Format(": %.3f mm²\n",report.peak_area_mm2);
            message+=_L("Island area threshold")+wxString::Format(": %.3f mm²\n",report.min_island_area_mm2);
            count(_L("Layers with islands"),report.affected_layers);
            count(_L("Disconnected regions"),report.disconnected_regions);
            message+=_L("Total disconnected area")+wxString::Format(": %.3f mm²\n",report.disconnected_area_mm2);
            message+="\n"+_L("Estimates use completed slice geometry. Resin waste and actual printer timings are not included. This report is not a printer file.");
            wxDialog dialog(this,wxID_ANY,_L("SLA print report"),wxDefaultPosition,
                FromDIP(wxSize(580,480)),wxDEFAULT_DIALOG_STYLE|wxRESIZE_BORDER);
            dialog.SetName("entropy-sla-print-report-dialog");
            auto* layout=new wxBoxSizer(wxVERTICAL);
            auto* detail=new wxTextCtrl(&dialog,wxID_ANY,message,wxDefaultPosition,wxDefaultSize,
                wxTE_MULTILINE|wxTE_READONLY);
            detail->SetName("entropy-sla-print-report-detail");
            layout->Add(detail,1,wxEXPAND|wxALL,FromDIP(8));
            auto* actions=new wxBoxSizer(wxHORIZONTAL);
            auto* save=new wxButton(&dialog,wxID_ANY,_L("Export print report ZIP"));
            actions->Add(save,0,wxALL,FromDIP(4));
            auto* collisions=new wxButton(&dialog,wxID_ANY,_L("Check plate component collisions"));
            collisions->SetName("entropy-sla-plate-collision");
            actions->Add(collisions,0,wxALL,FromDIP(4));
            auto* overlap=new wxButton(&dialog,wxID_ANY,_L("Check layer overlap"));
            overlap->SetName("entropy-sla-layer-overlap");
            actions->Add(overlap,0,wxALL,FromDIP(4));
            actions->AddStretchSpacer();
            actions->Add(new wxButton(&dialog,wxID_OK,_L("OK")),0,wxALL,FromDIP(4));
            layout->Add(actions,0,wxEXPAND|wxALL,FromDIP(4));
            auto* peak=new wxButton(&dialog,wxID_ANY,_L("Go to peak overlap layer"));
            peak->SetName("entropy-sla-overlap-peak");
            peak->Enable(false);layout->Add(peak,0,wxALL,FromDIP(4));
            auto* contact_row=new wxBoxSizer(wxHORIZONTAL);
            contact_row->Add(new wxStaticText(&dialog,wxID_ANY,_L("Minimum layer contact (%)")),0,wxALIGN_CENTER_VERTICAL|wxALL,FromDIP(4));
            auto* contact_ratio=new wxTextCtrl(&dialog,wxID_ANY,"20",wxDefaultPosition,wxSize(FromDIP(60),-1));
            contact_ratio->SetName("entropy-sla-contact-ratio");contact_row->Add(contact_ratio,0,wxALL,FromDIP(4));
            auto* contact_check=new wxButton(&dialog,wxID_ANY,_L("Check weak layer contacts"));
            contact_check->SetName("entropy-sla-layer-contact-check");contact_row->Add(contact_check,0,wxALL,FromDIP(4));
            auto* contact_worst=new wxButton(&dialog,wxID_ANY,_L("Go to weakest contact layer"));
            contact_worst->SetName("entropy-sla-contact-worst");contact_worst->Enable(false);contact_row->Add(contact_worst,0,wxALL,FromDIP(4));
            layout->Add(contact_row,0,wxEXPAND|wxALL,FromDIP(4));
            auto* inner_row=new wxBoxSizer(wxHORIZONTAL);
            auto* inner_overlap=new wxButton(&dialog,wxID_ANY,_L("Review model/support overlap"));
            inner_overlap->SetName("entropy-sla-inner-overlap");
            auto* inner_peak=new wxButton(&dialog,wxID_ANY,_L("Go to peak model/support overlap"));
            inner_peak->SetName("entropy-sla-inner-overlap-peak");inner_peak->Enable(false);
            inner_row->Add(inner_overlap,0,wxALL,FromDIP(4));inner_row->Add(inner_peak,0,wxALL,FromDIP(4));
            layout->Add(inner_row,0,wxEXPAND|wxALL,FromDIP(4));
            auto* chain_row=new wxBoxSizer(wxHORIZONTAL);
            auto* chain_check=new wxButton(&dialog,wxID_ANY,_L("Review support-only layer connectivity"));chain_check->SetName("entropy-sla-support-chain");
            auto* chain_peak=new wxButton(&dialog,wxID_ANY,_L("Go to peak unlinked support layer"));chain_peak->SetName("entropy-sla-support-chain-peak");chain_peak->Enable(false);
            auto* chain_reachable=new wxButton(&dialog,wxID_ANY,_L("Show reachable support layers"));chain_reachable->SetName("entropy-sla-support-chain-reachable");chain_reachable->Enable(false);
            chain_row->Add(chain_check,0,wxALL,FromDIP(4));chain_row->Add(chain_peak,0,wxALL,FromDIP(4));chain_row->Add(chain_reachable,0,wxALL,FromDIP(4));layout->Add(chain_row,0,wxEXPAND|wxALL,FromDIP(4));
            auto* merged_chain_row=new wxBoxSizer(wxHORIZONTAL);
            auto* merged_chain=new wxButton(&dialog,wxID_ANY,_L("Review whole-print layer reachability"));merged_chain->SetName("entropy-sla-merged-chain");
            auto* merged_peak=new wxButton(&dialog,wxID_ANY,_L("Go to peak unlinked print layer"));merged_peak->SetName("entropy-sla-merged-chain-peak");merged_peak->Enable(false);
            auto* inherited_show=new wxButton(&dialog,wxID_ANY,_L("Show inherited unlinked layers"));inherited_show->SetName("entropy-sla-merged-chain-inherited");inherited_show->Enable(false);
            merged_chain_row->Add(merged_chain,0,wxALL,FromDIP(4));merged_chain_row->Add(merged_peak,0,wxALL,FromDIP(4));merged_chain_row->Add(inherited_show,0,wxALL,FromDIP(4));layout->Add(merged_chain_row,0,wxEXPAND|wxALL,FromDIP(4));
            auto* origin_row=new wxBoxSizer(wxHORIZONTAL);origin_row->Add(new wxStaticText(&dialog,wxID_ANY,_L("Inherited layer (0 = first)")),0,wxALIGN_CENTER_VERTICAL|wxALL,FromDIP(4));
            auto* origin_layer=new wxSpinCtrl(&dialog,wxID_ANY,"0",wxDefaultPosition,FromDIP(wxSize(85,-1)),wxSP_ARROW_KEYS,0,int(std::min<size_t>(report.layers.size(),20000)),0);origin_layer->SetName("entropy-sla-origin-layer");origin_row->Add(origin_layer,0,wxALL,FromDIP(4));
            auto* origin_check=new wxButton(&dialog,wxID_ANY,_L("Trace inherited risk origins"));origin_check->SetName("entropy-sla-origin-check");origin_row->Add(origin_check,0,wxALL,FromDIP(4));
            auto* origin_jump=new wxButton(&dialog,wxID_ANY,_L("Go to earliest origin layer"));origin_jump->SetName("entropy-sla-origin-jump");origin_jump->Enable(false);origin_row->Add(origin_jump,0,wxALL,FromDIP(4));
            auto* origin_repair=new wxButton(&dialog,wxID_ANY,_L("Plan supports at earliest origin"));origin_repair->SetName("entropy-sla-origin-repair");origin_repair->Enable(false);origin_row->Add(origin_repair,0,wxALL,FromDIP(4));
            auto* origin_all=new wxButton(&dialog,wxID_ANY,_L("Plan supports at all listed origins"));origin_all->SetName("entropy-sla-origin-all");origin_all->Enable(false);origin_row->Add(origin_all,0,wxALL,FromDIP(4));layout->Add(origin_row,0,wxEXPAND|wxALL,FromDIP(4));
            auto* repair_review=new wxButton(&dialog,wxID_ANY,_L("Compare last support repair"));repair_review->SetName("entropy-sla-repair-review");repair_review->Enable(last_repair_review->has_value());layout->Add(repair_review,0,wxEXPAND|wxALL,FromDIP(4));
            std::vector<SLAExactComponentChoice> exact_choices;
            auto* exact_row=new wxBoxSizer(wxHORIZONTAL);
            auto* exact_first=new wxChoice(&dialog,wxID_ANY);exact_first->SetName("entropy-sla-exact-first");
            auto* exact_second=new wxChoice(&dialog,wxID_ANY);exact_second->SetName("entropy-sla-exact-second");
            auto* exact_check=new wxButton(&dialog,wxID_ANY,_L("Exact solid overlap"));
            exact_check->SetName("entropy-sla-exact-overlap");
            try{
                exact_choices=m_plater->sla_print().plate_exact_components();
                for(const auto& c:exact_choices){
                    const wxString kind=c.kind==0?_L("Model components"):c.kind==1?_L("Support components"):_L("Pad components");
                    const wxString label=from_u8(c.object_name)+" "+wxString::Format("#%llu",static_cast<unsigned long long>(c.instance_id))+" / "+kind;
                    exact_first->Append(label);exact_second->Append(label);
                }
            }catch(const std::exception& e){exact_check->SetToolTip(from_u8(e.what()));}
            if(exact_choices.size()>=2){exact_first->SetSelection(0);exact_second->SetSelection(1);}
            exact_first->Enable(exact_choices.size()>=2);exact_second->Enable(exact_choices.size()>=2);exact_check->Enable(exact_choices.size()>=2);
            exact_row->Add(exact_first,1,wxEXPAND|wxALL,FromDIP(4));exact_row->Add(exact_second,1,wxEXPAND|wxALL,FromDIP(4));exact_row->Add(exact_check,0,wxALL,FromDIP(4));
            layout->Add(exact_row,0,wxEXPAND|wxALL,FromDIP(4));
            auto* exact_union=new wxCheckBox(&dialog,wxID_ANY,_L("If needed, union separate verified closed shells for analysis only"));
            exact_union->SetName("entropy-sla-exact-union");exact_union->Enable(exact_choices.size()>=2);layout->Add(exact_union,0,wxALL,FromDIP(4));
            auto* exact_all=new wxButton(&dialog,wxID_ANY,_L("Review all cross-instance exact overlaps"));
            exact_all->SetName("entropy-sla-exact-all");exact_all->Enable(!exact_choices.empty());layout->Add(exact_all,0,wxEXPAND|wxALL,FromDIP(4));
            std::optional<size_t> focus_layer,peak_layer,worst_layer,inner_peak_layer,chain_peak_layer,merged_peak_layer;
            std::vector<size_t> weak_layers,chain_unlinked_layers,chain_reachable_layers,merged_unlinked_layers,merged_inherited_layers,source_layers;double weak_ratio=0.;bool focus_weak=false,focus_origin=false,repair_origin=false,repair_all_origins=false;int focus_support=0;
            const int report_plate=m_plater->get_partplate_list().get_curr_plate_index();
            const size_t report_stamp=m_plater->sla_print().step_state_with_timestamp(slapsRasterize).timestamp;
            repair_review->Bind(wxEVT_BUTTON,[this,exposure_ready,report_plate,report_stamp,detail,&message,last_repair_review](wxCommandEvent&){
                if(!last_repair_review->has_value()){detail->SetValue(message+"\n"+_L("No complete support repair baseline is available."));return;}
                const auto& prior=last_repair_review->value();const auto& current=m_plater->sla_print();
                if(!exposure_ready()||report_plate!=m_plater->get_partplate_list().get_curr_plate_index()||current.step_state_with_timestamp(slapsRasterize).timestamp!=report_stamp||prior.print!=&current||prior.plate!=report_plate||prior.stamp==report_stamp){
                    detail->SetValue(message+"\n"+_L("Repair comparison requires a new completed slice of the same plate."));return;}
                const auto& objects=m_plater->model().objects;std::vector<ObjectID> identifiers;for(const auto* object:objects)if(object)identifiers.push_back(object->id());
                bool matched=identifiers==prior.objects;
                for(const auto& e:prior.expected_edits){const auto it=std::find_if(objects.begin(),objects.end(),[&](const ModelObject* o){return o&&o->id()==e.object_id;});
                    const auto* po=current.get_print_object_by_model_object_id(e.object_id);
                    if(it==objects.end()||(*it)->sla_support_points!=e.points||!po||!po->model_object()||po->model_object()->sla_support_points!=e.points||!po->config().supports_enable.getBool()){matched=false;break;}}
                if(!matched){detail->SetValue(message+"\n"+_L("Repair contacts or project identity changed; comparison not verified."));return;}
                try{wxBusyCursor busy;const auto after_islands=current.island_report();const auto after=current.merged_chain_report();
                    if(after.invalid||after.limited){detail->SetValue(message+"\n"+_L("After-repair reachability incomplete; no partial comparison."));return;}
                    wxString text="\n\n"+_L("Actual before/after support repair slice comparison")+"\n";
                    text+=_L("Applied contacts verified in completed slice")+wxString::Format(": %llu\n",static_cast<unsigned long long>(prior.contacts));
                    auto row=[&](const wxString& label,size_t a,size_t b){text+=label+wxString::Format(": %llu → %llu\n",static_cast<unsigned long long>(a),static_cast<unsigned long long>(b));};
                    row(_L("Disconnected regions before → after"),prior.before_islands,after_islands.disconnected_regions);
                    row(_L("Inherited unlinked regions before → after"),prior.before_merged.inherited_unlinked_regions,after.inherited_unlinked_regions);
                    row(_L("All unlinked regions before → after"),prior.before_merged.unlinked_regions,after.unlinked_regions);
                    text+=_L("Unlinked merged slice volume before → after")+wxString::Format(": %.3f → %.3f mm³\n",prior.before_merged.unlinked_volume_mm3,after.unlinked_volume_mm3);
                    text+=_L("Comparison uses verified saved contact lists and completed native slices. Other changes after repair can affect results; not a causal or physical print guarantee.");detail->SetValue(message+text);detail->ShowPosition(detail->GetLastPosition());
                }catch(const std::exception& e){detail->SetValue(message+"\n"+from_u8(e.what()));}
            });
            exact_check->Bind(wxEVT_BUTTON,[this,exposure_ready,report_plate,report_stamp,detail,exact_first,exact_second,exact_union,&message](wxCommandEvent&){
                if(!exposure_ready()||m_plater->get_partplate_list().get_curr_plate_index()!=report_plate||
                    m_plater->sla_print().step_state_with_timestamp(slapsRasterize).timestamp!=report_stamp){
                    detail->SetValue(message+"\n"+_L("Plate geometry changed. Reopen the print report."));return;
                }
                const int first=exact_first->GetSelection(),second=exact_second->GetSelection();
                if(first<0||second<0||first==second){
                    detail->SetValue(message+"\n"+_L("Choose two different actual components."));return;
                }
                try{
                    wxBusyCursor busy;
                    const auto result=m_plater->sla_print().plate_exact_overlap(size_t(first),size_t(second),exact_union->GetValue());
                    wxString text="\n\n"+_L("Exact Boolean intersection of selected closed meshes")+"\n"+
                        exact_first->GetStringSelection()+"\n"+exact_second->GetStringSelection()+"\n";
                    if(result.shell_union_attempted){
                        text+=_L("Separate shell normalization attempted")+wxString::Format(": %llu / %llu\n",static_cast<unsigned long long>(result.first_shells),static_cast<unsigned long long>(result.second_shells));
                        text+=(result.shell_union_applied?_L("Verified shell union used for the intersection"):_L("Shell union did not produce a verified intersection"))+"\n";
                    }
                    if(result.limited)text+=_L("Selected meshes exceed the exact overlap work limit.")+"\n";
                    else if(!result.valid)text+=_L("Exact overlap not verified. One or both meshes are invalid, open, self-intersecting, or the Boolean result was not verified.")+"\n";
                    else{
                        text+=_L("First closed solid volume")+wxString::Format(": %.4f mm³\n",result.first_volume_mm3);
                        text+=_L("Second closed solid volume")+wxString::Format(": %.4f mm³\n",result.second_volume_mm3);
                        text+=_L("Validated solid intersection volume")+wxString::Format(": %.4f mm³\n",result.overlap_volume_mm3);
                    }
                    text+=_L("Uses actual native printed meshes in their shared plate coordinates, without changing the project. Intended support penetration may overlap, and an unverified result is not zero.");
                    detail->SetValue(message+text);detail->ShowPosition(detail->GetLastPosition());
                }catch(const std::exception& e){detail->SetValue(message+"\n"+from_u8(e.what()));}
            });
            exact_all->Bind(wxEVT_BUTTON,[this,exposure_ready,report_plate,report_stamp,detail,exact_union,&message](wxCommandEvent&){
                if(!exposure_ready()||m_plater->get_partplate_list().get_curr_plate_index()!=report_plate||
                   m_plater->sla_print().step_state_with_timestamp(slapsRasterize).timestamp!=report_stamp){
                    detail->SetValue(message+"\n"+_L("Plate geometry changed. Reopen the print report."));return;
                }
                try{
                    wxBusyCursor busy;
                    const auto result=m_plater->sla_print().plate_exact_collision_report(exact_union->GetValue());
                    wxString text="\n\n"+_L("Cross-instance exact solid overlap review")+"\n";
                    auto row=[&](const wxString& label,size_t count){text+=label+wxString::Format(": %llu\n",static_cast<unsigned long long>(count));};
                    row(_L("Cross-instance component pairs"),result.cross_instance_pairs);
                    row(_L("Spatially separated pairs"),result.separated_pairs);
                    row(_L("Exact Boolean attempts"),result.exact_attempts);
                    row(_L("Verified positive-volume pairs"),result.positive_pairs);
                    row(_L("Verified zero-volume pairs"),result.zero_pairs);
                    row(_L("Unverified component pairs"),result.unverified_pairs);
                    row(_L("Unchecked component pairs (work limit)"),result.unchecked_pairs);
                    row(_L("Unavailable printable instances"),result.unavailable_instances);
                    row(_L("Invalid geometry components"),result.invalid_components);
                    if(result.limited||result.unavailable_instances||result.unverified_pairs)
                        text+=_L("Exact review incomplete. Unverified and unchecked pairs are not classified as clear.")+"\n";
                    auto label=[&](size_t index){
                        const auto& c=result.choices.at(index);
                        return from_u8(c.object_name)+" "+wxString::Format("#%llu",static_cast<unsigned long long>(c.instance_id))+" / "+
                            (c.kind==0?_L("Model components"):c.kind==1?_L("Support components"):_L("Pad components"));
                    };
                    for(const auto& f:result.findings){
                        text+=label(f.first)+"  ↔  "+label(f.second)+" | ";
                        if(f.verified)text+=wxString::Format("%.4f mm³",f.overlap_volume_mm3);
                        else text+=(f.limited?_L("Selected meshes exceed the exact overlap work limit."):_L("Unverified component pairs"));
                        text+="\n";
                    }
                    text+=_L("Same-instance connections are excluded. Spatial separation is not closed-solid validation. Pairwise intersection volumes are not summed because triple overlaps may be counted more than once.");
                    detail->SetValue(message+text);detail->ShowPosition(detail->GetLastPosition());
                }catch(const std::exception& e){detail->SetValue(message+"\n"+from_u8(e.what()));}
            });
            inner_overlap->Bind(wxEVT_BUTTON,[this,exposure_ready,report_plate,report_stamp,detail,inner_peak,&message,&inner_peak_layer](wxCommandEvent&){
                inner_peak_layer.reset();inner_peak->Enable(false);
                if(!exposure_ready()||m_plater->get_partplate_list().get_curr_plate_index()!=report_plate||
                   m_plater->sla_print().step_state_with_timestamp(slapsRasterize).timestamp!=report_stamp){
                    detail->SetValue(message+"\n"+_L("Plate geometry changed. Reopen the print report."));return;
                }
                try{
                    wxBusyCursor busy;
                    const auto result=m_plater->sla_print().support_overlap_report();
                    wxString text="\n\n"+_L("Model and support/pad overlap within each instance")+"\n";
                    auto row=[&](const wxString& label,size_t count){text+=label+wxString::Format(": %llu\n",static_cast<unsigned long long>(count));};
                    row(_L("Same-instance overlap layers checked"),result.checked_layers);
                    row(_L("Instance-layer comparisons"),result.instance_layer_pairs);
                    row(_L("Positive model/support pairs"),result.positive_pairs);
                    row(_L("Model/support overlap layers"),result.affected_layers);
                    text+=_L("Model/support layer-integrated overlap")+wxString::Format(": %.3f mm³\n",result.overlap_volume_mm3);
                    text+=_L("Peak model/support overlap area")+wxString::Format(": %.3f mm²\n",result.peak_area_mm2);
                    if(result.peak_layer){
                        row(_L("Peak model/support overlap layer"),result.peak_layer);
                        inner_peak_layer=result.peak_layer-1;inner_peak->Enable(true);
                    }
                    if(result.limited||result.invalid)text+=_L("Overlap analysis incomplete. Unchecked layers are not classified.")+"\n";
                    for(size_t i=0;i<std::min<size_t>(200,result.findings.size());++i){
                        const auto& f=result.findings[i];
                        text+=wxString::Format("%llu | Z %.3f mm | %.3f mm² | %llu\n",static_cast<unsigned long long>(f.layer+1),f.z_mm,f.area_mm2,
                            static_cast<unsigned long long>(f.pairs));
                    }
                    if(result.findings.size()>200)text+=_L("Showing the first 200 affected layers.")+"\n";
                    text+=_L("This sums actual positive intersection area per physical instance, integrated over layer thickness. Intentional support-tip penetration and pad contact may be included. It is not a collision verdict or exact CAD Boolean volume.");
                    detail->SetValue(message+text);detail->ShowPosition(detail->GetLastPosition());
                }catch(const std::exception& e){detail->SetValue(message+"\n"+from_u8(e.what()));}
            });
            inner_peak->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){if(inner_peak_layer){focus_layer=inner_peak_layer;focus_weak=false;dialog.EndModal(wxID_OK);}});
            chain_check->Bind(wxEVT_BUTTON,[this,exposure_ready,report_plate,report_stamp,detail,chain_peak,chain_reachable,&message,&chain_peak_layer,&chain_unlinked_layers,&chain_reachable_layers](wxCommandEvent&){
                chain_peak_layer.reset();chain_peak->Enable(false);chain_reachable->Enable(false);chain_unlinked_layers.clear();chain_reachable_layers.clear();
                if(!exposure_ready()||m_plater->get_partplate_list().get_curr_plate_index()!=report_plate||m_plater->sla_print().step_state_with_timestamp(slapsRasterize).timestamp!=report_stamp){detail->SetValue(message+"\n"+_L("Plate geometry changed. Reopen the print report."));return;}
                try{wxBusyCursor busy;const auto c=m_plater->sla_print().support_chain_report();
                    if(c.invalid||c.limited){detail->SetValue(message+"\n"+_L("Support-only connectivity incomplete; no partial classification."));return;}
                    wxString text="\n\n"+_L("Native support/raft reachability from first plate layer")+"\n";
                    auto row=[&](const wxString& label,size_t n){text+=label+wxString::Format(": %llu\n",static_cast<unsigned long long>(n));};
                    row(_L("Support-only reviewed plate layers"),c.checked_layers);row(_L("Support-only instance-layer comparisons"),c.instance_layer_pairs);row(_L("Actual support/raft regions"),c.regions);row(_L("Regions not reached through support alone"),c.unlinked_regions);row(_L("Layers with unlinked support-only regions"),c.affected_layers);
                    text+=_L("Total support/raft slice volume")+wxString::Format(": %.3f mm³\n",c.volume_mm3)+_L("Unlinked support-only slice volume")+wxString::Format(": %.3f mm³\n",c.unlinked_volume_mm3)+_L("Peak unlinked support-only area")+wxString::Format(": %.3f mm²\n",c.peak_area_mm2);
                    chain_unlinked_layers=c.unlinked_layers;chain_reachable_layers=c.reachable_layers;chain_reachable->Enable(!chain_reachable_layers.empty());
                    if(c.peak_layer){row(_L("Peak unlinked support-only layer"),c.peak_layer);chain_peak_layer=c.peak_layer-1;chain_peak->Enable(true);}
                    text+=_L("Tracks positive-area reachability through consecutive support/raft sections separately for each physical instance. Model anchors may intentionally connect via model geometry; this is not a defect or strength verdict.");detail->SetValue(message+text);detail->ShowPosition(detail->GetLastPosition());
                }catch(const std::exception& e){detail->SetValue(message+"\n"+from_u8(e.what()));}
            });
            chain_peak->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){if(chain_peak_layer){focus_layer=chain_peak_layer;focus_weak=false;focus_support=1;dialog.EndModal(wxID_OK);}});
            chain_reachable->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){if(!chain_reachable_layers.empty()){focus_layer=chain_reachable_layers.front();focus_weak=false;focus_support=2;dialog.EndModal(wxID_OK);}});
            merged_chain->Bind(wxEVT_BUTTON,[this,exposure_ready,report_plate,report_stamp,detail,merged_peak,inherited_show,&message,&merged_peak_layer,&merged_unlinked_layers,&merged_inherited_layers](wxCommandEvent&){
                merged_peak_layer.reset();merged_peak->Enable(false);inherited_show->Enable(false);merged_unlinked_layers.clear();merged_inherited_layers.clear();
                if(!exposure_ready()||m_plater->get_partplate_list().get_curr_plate_index()!=report_plate||m_plater->sla_print().step_state_with_timestamp(slapsRasterize).timestamp!=report_stamp){detail->SetValue(message+"\n"+_L("Plate geometry changed. Reopen the print report."));return;}
                try{wxBusyCursor busy;const auto c=m_plater->sla_print().merged_chain_report();if(c.invalid||c.limited){detail->SetValue(message+"\n"+_L("Whole-print layer reachability incomplete; no partial classification."));return;}
                    wxString text="\n\n"+_L("Whole-print native reachability from the build plate")+"\n";
                    auto row=[&](const wxString& label,size_t n){text+=label+wxString::Format(": %llu\n",static_cast<unsigned long long>(n));};
                    row(_L("Whole-print layers reviewed"),c.checked_layers);row(_L("Actual merged regions reviewed"),c.regions);row(_L("Unlinked merged regions"),c.unlinked_regions);
                    row(_L("Locally isolated regions"),c.locally_isolated_regions);row(_L("Inherited unlinked regions"),c.inherited_unlinked_regions);row(_L("Unlinked merged layers"),c.affected_layers);
                    text+=_L("Total merged slice volume")+wxString::Format(": %.3f mm³\n",c.volume_mm3)+_L("Unlinked merged slice volume")+wxString::Format(": %.3f mm³\n",c.unlinked_volume_mm3)+_L("Peak unlinked merged area")+wxString::Format(": %.3f mm²\n",c.peak_area_mm2);
                    merged_unlinked_layers=c.affected_layer_indices;merged_inherited_layers=c.inherited_layer_indices;inherited_show->Enable(!merged_inherited_layers.empty());
                    if(c.peak_layer){row(_L("Peak unlinked merged layer"),c.peak_layer);merged_peak_layer=c.peak_layer-1;merged_peak->Enable(true);}
                    text+=_L("Uses actual merged model, support and raft regions. A region can touch the previous layer but inherit an earlier unlinked region. Later geometric reconnection does not prove earlier print success; not a strength verdict.");detail->SetValue(message+text);detail->ShowPosition(detail->GetLastPosition());
                }catch(const std::exception& e){detail->SetValue(message+"\n"+from_u8(e.what()));}
            });
            merged_peak->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){if(merged_peak_layer){focus_layer=merged_peak_layer;focus_weak=false;focus_support=4;dialog.EndModal(wxID_OK);}});
            inherited_show->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){if(!merged_inherited_layers.empty()){focus_layer=merged_inherited_layers.front();focus_weak=false;focus_support=3;dialog.EndModal(wxID_OK);}});
            origin_check->Bind(wxEVT_BUTTON,[this,exposure_ready,report_plate,report_stamp,detail,origin_layer,origin_jump,origin_repair,origin_all,&message,&source_layers](wxCommandEvent&){
                source_layers.clear();origin_jump->Enable(false);origin_repair->Enable(false);origin_all->Enable(false);
                if(!exposure_ready()||m_plater->get_partplate_list().get_curr_plate_index()!=report_plate||m_plater->sla_print().step_state_with_timestamp(slapsRasterize).timestamp!=report_stamp){detail->SetValue(message+"\n"+_L("Plate geometry changed. Reopen the print report."));return;}
                try{wxBusyCursor busy;const auto& print=m_plater->sla_print();size_t layer=size_t(origin_layer->GetValue());
                    if(!layer){const auto base=print.merged_chain_report();if(base.limited||base.invalid){detail->SetValue(message+"\n"+_L("Origin trace incomplete; no verified ancestor result."));return;}
                        if(base.inherited_layer_indices.empty()){detail->SetValue(message+"\n"+_L("No inherited unlinked layer is present."));return;}layer=base.inherited_layer_indices.front()+1;}
                    const auto trace=print.merged_chain_report(10000000,500000,layer-1,true);
                    if(trace.invalid||trace.limited){detail->SetValue(message+"\n"+_L("Origin trace incomplete; no verified ancestor result."));return;}
                    if(trace.origins.empty()){detail->SetValue(message+"\n"+_L("Selected layer has no inherited unlinked region."));return;}
                    wxString text="\n\n"+_L("Verified earliest ancestor of selected inherited layer")+wxString::Format(": %llu\n",static_cast<unsigned long long>(layer));
                    text+=_L("Inherited regions traced")+wxString::Format(": %llu\n",static_cast<unsigned long long>(trace.origins.size()));
                    for(size_t i=0;i<trace.origins.size();++i){const auto& origin=trace.origins[i];source_layers.push_back(origin.source_layer-1);
                        if(i<200)text+=wxString::Format("#%llu | %llu / #%llu | Z %.3f mm | %.3f / %.3f mm²\n",static_cast<unsigned long long>(i+1),static_cast<unsigned long long>(origin.source_layer),static_cast<unsigned long long>(origin.source_region),origin.source_z_mm,origin.source_area_mm2,origin.current_area_mm2);}
                    std::sort(source_layers.begin(),source_layers.end());source_layers.erase(std::unique(source_layers.begin(),source_layers.end()),source_layers.end());
                    text+=_L("Earliest source exposure layer")+wxString::Format(": %llu\n",static_cast<unsigned long long>(source_layers.front()+1));
                    text+=_L("Columns: current region, source layer and region, source Z, source/current area. Earliest positive-area ancestor only; later reconnection and physical success are not guaranteed.");origin_jump->Enable(true);origin_repair->Enable(true);origin_all->Enable(source_layers.size()>1&&source_layers.size()<=200);detail->SetValue(message+text);detail->ShowPosition(detail->GetLastPosition());
                }catch(const std::exception& e){detail->SetValue(message+"\n"+from_u8(e.what()));}
            });
            origin_jump->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){if(!source_layers.empty()){focus_layer=source_layers.front();focus_weak=false;focus_origin=true;dialog.EndModal(wxID_OK);}});
            origin_repair->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){if(!source_layers.empty()){focus_layer=source_layers.front();focus_origin=true;repair_origin=true;dialog.EndModal(wxID_OK);}});
            origin_all->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){if(source_layers.size()>1&&source_layers.size()<=200){focus_layer=source_layers.front();focus_origin=true;repair_origin=true;repair_all_origins=true;dialog.EndModal(wxID_OK);}});
            contact_check->Bind(wxEVT_BUTTON,[this,exposure_ready,report_plate,report_stamp,detail,contact_ratio,contact_worst,&message,&worst_layer,&weak_layers,&weak_ratio](wxCommandEvent&){
                worst_layer.reset();weak_layers.clear();weak_ratio=0.;contact_worst->Enable(false);
                if(!exposure_ready()||m_plater->get_partplate_list().get_curr_plate_index()!=report_plate||
                   m_plater->sla_print().step_state_with_timestamp(slapsRasterize).timestamp!=report_stamp){
                    detail->SetValue(message+"\n"+_L("Plate geometry changed. Reopen the print report."));return;
                }
                double percent=0.;
                if(!contact_ratio->GetValue().ToDouble(&percent)||!std::isfinite(percent)||percent<=0.||percent>100.){
                    detail->SetValue(message+"\n"+_L("Enter a layer contact percentage above 0 and up to 100."));return;
                }
                try{
                    wxBusyCursor busy;
                    const auto result=m_plater->sla_print().layer_contact_report(percent/100.);
                    wxString text="\n\n"+_L("Native layer contact area analysis")+"\n";
                    auto row=[&](const wxString& label,size_t value){text+=label+wxString::Format(": %llu\n",static_cast<unsigned long long>(value));};
                    row(_L("Contact analysis layers"),result.checked_layers);
                    row(_L("Contact analysis regions"),result.checked_regions);
                    row(_L("Fully disconnected regions"),result.disconnected_regions);
                    row(_L("Weakly connected regions"),result.weak_regions);
                    row(_L("Weak contact layers"),result.affected_layers);
                    text+=_L("Weak region uncovered area")+wxString::Format(": %.3f mm²\n",result.weak_uncovered_area_mm2);
                    if(result.worst_layer){
                        text+=_L("Lowest positive contact ratio")+wxString::Format(": %.2f%%\n",100.*result.minimum_positive_ratio);
                        row(_L("Weakest contact layer"),result.worst_layer);
                        worst_layer=result.worst_layer-1;weak_layers=result.affected_layer_indices;weak_ratio=percent/100.;contact_worst->Enable(true);
                    }
                    for(const auto& f:result.findings){
                        text+=wxString::Format("%llu | Z %.3f mm | X %.2f Y %.2f | %.3f / %.3f mm² | %.2f%%\n",
                            static_cast<unsigned long long>(f.layer+1),f.z_mm,f.region.center_x_mm,f.region.center_y_mm,
                            f.region.covered_mm2,f.region.area_mm2,100.*f.region.covered_mm2/f.region.area_mm2);
                    }
                    if(result.weak_regions>result.findings.size())text+=_L("Showing the first 200 weak regions; totals include all reviewed regions.")+"\n";
                    text+=_L("Contact coverage is the positive polygon intersection with the immediately preceding layer. Weak connections are not disconnected islands. Geometry alone does not guarantee support strength or print success.");
                    detail->SetValue(message+text);detail->ShowPosition(detail->GetLastPosition());
                }catch(const std::exception& e){detail->SetValue(message+"\n"+from_u8(e.what()));}
            });
            contact_worst->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){if(worst_layer){focus_weak=true;focus_layer=worst_layer;dialog.EndModal(wxID_OK);}});
            overlap->Bind(wxEVT_BUTTON,[this,exposure_ready,report_plate,report_stamp,detail,peak,&message,&dialog,&peak_layer](wxCommandEvent&) {
                peak_layer.reset();peak->Enable(false);
                if(!exposure_ready()||m_plater->get_partplate_list().get_curr_plate_index()!=report_plate||
                    m_plater->sla_print().step_state_with_timestamp(slapsRasterize).timestamp!=report_stamp) {
                    wxMessageBox(_L("Plate geometry changed. Reopen the print report."),_L("Check layer overlap"),wxOK|wxICON_WARNING,&dialog);return;
                }
                try {
                    wxBusyCursor busy;
                    const auto result=m_plater->sla_print().plate_overlap_report();
                    wxString text="\n\n"+_L("Native layer overlap between distinct instances")+"\n";
                    text+=_L("Checked overlap layers")+wxString::Format(": %llu / %llu\n",
                        static_cast<unsigned long long>(result.checked_layers),static_cast<unsigned long long>(result.total_layers));
                    text+=_L("Layers with positive overlap")+wxString::Format(": %llu\n",static_cast<unsigned long long>(result.affected_layers));
                    text+=_L("Peak overlap area")+wxString::Format(": %.3f mm²\n",result.peak_area_mm2);
                    text+=_L("Layer-integrated overlap volume")+wxString::Format(": %.3f mm³\n",result.overlap_volume_mm3);
                    if(result.peak_layer) {
                        text+=_L("Peak overlap layer")+wxString::Format(": %llu\n",static_cast<unsigned long long>(result.peak_layer));
                        peak_layer=result.peak_layer-1;peak->Enable(true);
                    }
                    if(result.limited||result.invalid)text+=_L("Overlap analysis incomplete. Unchecked layers are not classified.")+"\n";
                    for(size_t i=0;i<std::min(size_t(200),result.findings.size());++i) {
                        const auto& f=result.findings[i];
                        text+=wxString::Format("%llu | Z %.3f mm | %.3f mm² | %llu\n",
                            static_cast<unsigned long long>(f.layer+1),f.z_mm,f.area_mm2,static_cast<unsigned long long>(f.pairs));
                    }
                    if(result.findings.size()>200)text+=_L("Showing the first 200 affected layers.")+"\n";
                    text+=_L("Zero-area touch is excluded, and multiply overlapping regions are counted once per layer. Volume is integrated from native slice sections, not an exact CAD Boolean volume.");
                    detail->SetValue(message+text);detail->ShowPosition(detail->GetLastPosition());
                }catch(const std::exception& e) {
                    wxMessageBox(from_u8(e.what()),_L("Check layer overlap"),wxOK|wxICON_ERROR,&dialog);
                }
            });
            peak->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){if(peak_layer){focus_layer=peak_layer;dialog.EndModal(wxID_OK);}});
            collisions->Bind(wxEVT_BUTTON,[this,exposure_ready,report_plate,report_stamp,detail,&message,&dialog](wxCommandEvent&) {
                if(!exposure_ready() || m_plater->get_partplate_list().get_curr_plate_index()!=report_plate ||
                   m_plater->sla_print().step_state_with_timestamp(slapsRasterize).timestamp!=report_stamp) {
                    wxMessageBox(_L("Plate geometry changed. Reopen the print report."),_L("Check plate component collisions"),wxOK|wxICON_WARNING,&dialog);
                    return;
                }
                try {
                    wxBusyCursor busy;
                    const auto result=m_plater->sla_print().plate_collision_report();
                    wxString text="\n\n"+_L("Cross-instance model, support and pad geometry screening")+"\n";
                    auto row=[&](const wxString& label,size_t value){text+=label+wxString::Format(": %llu\n",static_cast<unsigned long long>(value));};
                    row(_L("Reviewed printable instances"),result.instances);
                    row(_L("Model components"),result.model_components);
                    row(_L("Support components"),result.support_components);
                    row(_L("Pad components"),result.pad_components);
                    row(_L("Component pairs considered"),result.component_pairs);
                    row(_L("Separated by bounding boxes"),result.broadphase_rejected);
                    row(_L("Geometry pairs checked"),result.checked_pairs);
                    row(_L("Triangle surface contact or intersection pairs"),result.surface_pairs);
                    row(_L("Suspected enclosed vertices"),result.inside_vertices);
                    row(_L("Ambiguous containment samples"),result.ambiguous_vertices);
                    row(_L("Flagged component pairs"),result.suspect_component_pairs);
                    row(_L("Invalid mesh components or comparisons"),result.invalid_components);
                    row(_L("Unavailable instance geometry"),result.unavailable_geometry);
                    if(result.limited||result.invalid_components||result.unavailable_geometry||result.ambiguous_vertices)
                        text+=_L("Incomplete or uncertain geometry screening. Do not treat unreviewed areas as clear.")+"\n";
                    else if(!result.suspect_component_pairs)
                        text+=_L("No cross-instance contacts or suspected enclosed vertices were detected by this screening.")+"\n";
                    const std::array<wxString,3> parts={_L("Model"),_L("Supports"),_L("Pad")};
                    for(const auto& f:result.findings) {
                        if(f.first_instance>=result.labels.size()||f.second_instance>=result.labels.size())continue;
                        text+=from_u8(result.labels[f.first_instance])+" / "+parts[size_t(f.first_component)]+" - "+
                            from_u8(result.labels[f.second_instance])+" / "+parts[size_t(f.second_component)]+
                            wxString::Format(" (%llu / %llu / %llu)\n",static_cast<unsigned long long>(f.surface_pairs),
                                static_cast<unsigned long long>(f.inside_vertices),static_cast<unsigned long long>(f.ambiguous_vertices));
                    }
                    text+=_L("Same-instance support and pad contacts are excluded. Surface contacts do not prove solid overlap volume; this screening is not a print safety certification.");
                    detail->SetValue(message+text);detail->ShowPosition(detail->GetLastPosition());
                } catch(const std::exception& e) {
                    wxMessageBox(from_u8(e.what()),_L("Check plate component collisions"),wxOK|wxICON_ERROR,&dialog);
                }
            });
            save->Bind(wxEVT_BUTTON,[&dialog,&report](wxCommandEvent&) {
                wxFileDialog file(&dialog,_L("Export print report ZIP"),"","sla-print-report.zip",
                    _L("ZIP archive (*.zip)")+"|*.zip",wxFD_SAVE|wxFD_OVERWRITE_PROMPT);
                if (file.ShowModal()!=wxID_OK) return;
                const auto dest=into_path(file.GetPath());
                const auto temp=dest.parent_path()/boost::filesystem::unique_path("sla-report-%%%%-%%%%-%%%%.tmp");
                try {
                    wxBusyCursor busy;
                    {
                        Zipper zip(temp.string(),Zipper::NO_COMPRESSION);
                        report.export_zip(zip);
                        zip.finalize();
                    }
                    const auto error=Slic3r::rename_file(temp.string(),dest.string());
                    if (error) throw std::runtime_error(error.message());
                } catch (const std::exception& e) {
                    boost::system::error_code ignored;
                    boost::filesystem::remove(temp,ignored);
                    wxMessageBox(from_u8(e.what()),_L("Export print report ZIP"),wxOK|wxICON_ERROR,&dialog);
                    return;
                }
                wxMessageBox(_L("Print report ZIP exported."),_L("SLA print report"),wxOK|wxICON_INFORMATION,&dialog);
            });
            dialog.SetSizer(layout);
            dialog.CentreOnParent();
            resin_ui::show_dialog(dialog);
            if(focus_layer && exposure_ready() && m_plater->get_partplate_list().get_curr_plate_index()==report_plate &&
               m_plater->sla_print().step_state_with_timestamp(slapsRasterize).timestamp==report_stamp){
                if(focus_origin){m_plater->show_sla_island_layers(source_layers,0.,*focus_layer);
                    if(repair_origin&&*run_origin_repair){*requested_origin_repair=repair_all_origins?source_layers:std::vector<size_t>{*focus_layer};(*run_origin_repair)();}}
                else if(focus_support)m_plater->show_sla_island_layers(focus_support==1?chain_unlinked_layers:focus_support==2?chain_reachable_layers:focus_support==3?merged_inherited_layers:merged_unlinked_layers,0.,*focus_layer,0.,focus_support);
                else if(focus_weak)m_plater->show_sla_island_layers(weak_layers,.01,*focus_layer,weak_ratio);
                else m_plater->focus_sla_preview_layer(*focus_layer);
            }
        });

        // Actual legacy laser-job framing inspection, deliberately separate
        // from native neutral laser geometry and from device operation.
        auto* arc_check=new wxButton(workspace,wxID_ANY,_L("Inspect legacy laser SLA job"));
        arc_check->SetName("entropy-sla-arc-inspect");
        arc_check->SetToolTip(_L("Read layer markers, explicit XY extents and first-layer path repeats without executing or generating device commands."));
        // Retain the existing action handler; the dedicated laser workspace is its visible entry.
        arc_check->Hide();
        arc_check->Bind(wxEVT_UPDATE_UI,[this](wxUpdateUIEvent& evt){
            evt.Enable(is_entropy_laser_sla_workspace()&&m_plater&&m_plater->printer_technology()==ptSLA);
        });
        arc_check->Bind(wxEVT_BUTTON,[this](wxCommandEvent&){
            if(!is_entropy_laser_sla_workspace() || !m_plater||m_plater->printer_technology()!=ptSLA)return;
            std::string path;bool smoke_mode=false;
            wxString smoke,requested,model_path;
            if(wxGetEnv("ENTROPY_WORKSPACE_GUI_SMOKE",&smoke)&&smoke=="1"&&
               wxGetEnv("ENTROPY_WORKSPACE_SMOKE_ARC_INSPECT",&requested)&&wxGetEnv("ENTROPY_WORKSPACE_SMOKE_MODEL",&model_path)){
                wxUnsetEnv("ENTROPY_WORKSPACE_SMOKE_ARC_INSPECT");
                const auto source=into_path(requested);
                if(source.parent_path()==into_path(model_path).parent_path()&&source.filename()=="workspace-arc-smoke.gcode"){
                    path=into_u8(requested);smoke_mode=true;
                }
            }
            if(path.empty()){
                wxFileDialog file(this,_L("Select legacy laser SLA job"),"","","G-code (*.gcode)|*.gcode",wxFD_OPEN|wxFD_FILE_MUST_EXIST);
                if(file.ShowModal()!=wxID_OK)return;path=into_u8(file.GetPath());
            }
            try{
                ArcSlaJobInspection result;
                if(smoke_mode)result=inspect_arc_sla_job(path);
                else{
                    wxProgressDialog progress(_L("Inspect legacy laser SLA job"),_L("Reviewing original layer framing and XY records..."),100,this,wxPD_AUTO_HIDE|wxPD_CAN_ABORT|wxPD_APP_MODAL);
                    result=inspect_arc_sla_job(path,[&](uint64_t done,uint64_t total){return progress.Update(total?int((done*100)/total):0);});
                }
                if(result.canceled)return;
                wxString detail;
                detail+=_L("Declared / observed legacy layers")+wxString::Format(": %u / %llu\n",result.declared_layers,static_cast<unsigned long long>(result.layers.size()));
                detail+=_L("Original file bytes / lines / command records")+wxString::Format(": %llu / %llu / %llu\n",static_cast<unsigned long long>(result.file_size),static_cast<unsigned long long>(result.lines),static_cast<unsigned long long>(result.commands));
                detail+=_L("Observed reference ending")+": "+(result.observed_terminal_at_end?_L("Unique final G100 record with line ending observed"):_L("Reference ending not verified; layer count alone does not establish job completeness"))+"\n";
                detail+=_L("Observed G100 tags")+wxString::Format(": %llu\n",static_cast<unsigned long long>(result.observed_terminal_tags));
                detail+=_L("Physical XY range not checked; coordinate scale and origin are unverified.")+"\n";
                detail+=_L("Explicit XY records")+wxString::Format(": %llu\n",static_cast<unsigned long long>(result.layer_xy_records));
                detail+=_L("Partial XY records (not reconstructed)")+wxString::Format(": %llu\n",static_cast<unsigned long long>(result.partial_xy_records));
                detail+=_L("XY coordinate extent")+wxString::Format(": X %.3f .. %.3f | Y %.3f .. %.3f\n",result.min_x,result.max_x,result.min_y,result.max_y);
                detail+=_L("Connected XY trace segments")+wxString::Format(": %llu\n",static_cast<unsigned long long>(result.total_connected_segments));
                detail+=_L("Total raw coordinate trace length")+wxString::Format(": %.3f\n",result.total_raw_trace_length);
                detail+=_L("Longest raw trace layer")+wxString::Format(": %llu\n",static_cast<unsigned long long>(result.longest_trace_layer));
                detail+=_L("First-layer type groups")+wxString::Format(": %llu\n",static_cast<unsigned long long>(result.first_groups.size()));
                for(size_t i=0;i<result.first_groups.size();++i){
                    const auto& group=result.first_groups[i];
                    detail+=wxString::Format("%llu. ",static_cast<unsigned long long>(i+1))+from_u8(group.type)+wxString::Format(" | %llu XY\n",static_cast<unsigned long long>(group.xy_records));
                    if(group.previous_group)
                        detail+=wxString::Format("   #%llu: ",static_cast<unsigned long long>(group.previous_group))+
                            (group.same_ordered_xy?_L("Same ordered XY and record type"):_L("Different ordered XY or record type"))+"\n";
                }
                detail+="\n"+_L("Observed path labels")+"\n";
                for(const auto& item:result.type_counts)detail+=from_u8(item.first)+wxString::Format(": %llu\n",static_cast<unsigned long long>(item.second));
                detail+="\n"+_L("Whole-job path label statistics: groups / layers / explicit XY / within-group trace / incoming crossings")+"\n";
                auto append_label=[&](const wxString& name,const ArcSlaLabelTrace& row){
                    detail+=name+wxString::Format(": %llu | %llu | %llu | %.3f | %llu\n",
                        static_cast<unsigned long long>(row.groups),static_cast<unsigned long long>(row.layers_with_xy),
                        static_cast<unsigned long long>(row.trace.xy_records),row.trace.raw_trace_length,static_cast<unsigned long long>(row.incoming_boundary_segments));};
                if(result.unlabeled_trace.trace.xy_records)append_label(_L("Unlabeled layer records"),result.unlabeled_trace);
                for(const auto& [name,row]:result.label_traces)append_label(from_u8(name),row);
                detail+=_L("Raw trace units only. Incoming crossings counted separately, never inferred as support or exposure.")+"\n";

                detail+="\n"+_L("Observed command tags (no execution semantics)")+"\n";
                for(const auto& item:result.command_counts)detail+=from_u8(item.first)+wxString::Format(": %llu\n",static_cast<unsigned long long>(item.second));
                detail+="\n"+_L("Read-only structural comparison. XY coordinates are recorded values, not verified machine motion or laser state. Source job and current project are unchanged.");
                wxDialog dialog(this,wxID_ANY,_L("Legacy laser SLA job inspection"),wxDefaultPosition,FromDIP(wxSize(1040,650)),wxDEFAULT_DIALOG_STYLE|wxRESIZE_BORDER);
                dialog.SetName("entropy-sla-arc-dialog");
                auto* layout=new wxBoxSizer(wxVERTICAL);
                auto* columns=new wxBoxSizer(wxHORIZONTAL);
                auto* box=new wxTextCtrl(&dialog,wxID_ANY,detail,wxDefaultPosition,FromDIP(wxSize(345,-1)),wxTE_MULTILINE|wxTE_READONLY);
                box->SetName("entropy-sla-arc-detail");
                auto* left=new wxBoxSizer(wxVERTICAL);
                auto* chart_label=new wxStaticText(&dialog,wxID_ANY,_L("Original layer trace length (raw XY units)"));
                left->Add(chart_label,0,wxLEFT|wxRIGHT|wxTOP,FromDIP(8));
                wxBitmap chart(345,105,24);
                if(chart.IsOk()){
                    wxMemoryDC dc(chart);dc.SetBackground(wxBrush(wxColour(20,28,39)));dc.Clear();
                    dc.SetPen(wxPen(wxColour(75,91,110),1));dc.DrawLine(10,97,335,97);dc.DrawLine(10,7,10,97);
                    double peak_value=0.;for(const auto& l:result.layers)peak_value=std::max(peak_value,l.raw_trace_length);
                    dc.SetPen(wxPen(wxColour(56,216,237),2));
                    for(size_t b=0;b<325&&peak_value>0.;++b){
                        size_t start=b*result.layers.size()/325,end=std::max(start+1,(b+1)*result.layers.size()/325);
                        start=std::min(start,result.layers.size()-1);end=std::min(end,result.layers.size());
                        double length=0.;for(size_t i=start;i<end;++i)length=std::max(length,result.layers[i].raw_trace_length);
                        const int height=int(std::lround(85.*length/peak_value));
                        dc.DrawLine(11+int(b),96,11+int(b),96-height);
                    }
                    dc.SelectObject(wxNullBitmap);
                }
                auto* chart_mode=new wxChoice(&dialog,wxID_ANY);chart_mode->SetName("entropy-sla-arc-summary-mode");
                chart_mode->Append(_L("Original layer trace length (raw XY units)"));chart_mode->Append(_L("Raw trace length by observed label"));chart_mode->SetSelection(0);
                left->Add(chart_mode,0,wxEXPAND|wxLEFT|wxRIGHT,FromDIP(8));
                auto* summary_chart=new wxStaticBitmap(&dialog,wxID_ANY,chart);summary_chart->SetName("entropy-sla-arc-statistics-chart");
                left->Add(summary_chart,0,wxALIGN_CENTER|wxALL,FromDIP(5));
                chart_mode->Bind(wxEVT_CHOICE,[&](wxCommandEvent&){
                    if(chart_mode->GetSelection()!=1){summary_chart->SetBitmap(chart);chart_label->SetLabel(_L("Original layer trace length (raw XY units)"));dialog.Layout();return;}
                    std::vector<std::pair<wxString,double>> values;
                    if(result.unlabeled_trace.trace.xy_records)values.emplace_back(_L("Unlabeled layer records"),result.unlabeled_trace.trace.raw_trace_length);
                    for(const auto& [label,row]:result.label_traces)values.emplace_back(from_u8(label),row.trace.raw_trace_length);
                    std::stable_sort(values.begin(),values.end(),[](const auto& a,const auto& b){return a.second>b.second;});
                    wxBitmap label_chart(345,105,24);if(!label_chart.IsOk())return;
                    {wxMemoryDC dc(label_chart);dc.SetBackground(wxBrush(wxColour(20,28,39)));dc.Clear();dc.SetPen(*wxTRANSPARENT_PEN);
                    dc.SetTextForeground(wxColour(219,230,238));const double max_value=values.empty()?0.:values.front().second;
                    const size_t count=std::min(size_t(5),values.size());
                    for(size_t i=0;i<count;++i){const int y=4+int(i)*20;const auto& row=values[i];
                        wxString label=row.first;if(label.length()>19)label=label.Left(18)+"…";dc.DrawText(label,4,y);
                        const int bar=int(std::lround(132.*row.second/std::max(1.e-9,max_value)));dc.SetBrush(wxBrush(wxColour(172,125,255)));if(bar>0)dc.DrawRectangle(125,y+3,bar,13);
                        dc.DrawText(wxString::Format("%.1f",row.second),262,y);}
                    dc.SelectObject(wxNullBitmap);}
                    summary_chart->SetBitmap(label_chart);chart_label->SetLabel(_L("Raw trace length by observed label (top five)"));dialog.Layout();
                });

                left->Add(box,1,wxEXPAND|wxALL,FromDIP(8));columns->Add(left,1,wxEXPAND);
                auto* right=new wxBoxSizer(wxVERTICAL);
                auto* controls=new wxBoxSizer(wxHORIZONTAL);
                auto* prev=new wxButton(&dialog,wxID_ANY,_L("Previous layer"));prev->SetName("entropy-sla-arc-prev");
                auto* layer=new wxSpinCtrl(&dialog,wxID_ANY,"1",wxDefaultPosition,FromDIP(wxSize(80,-1)),wxSP_ARROW_KEYS,1,int(result.layers.size()),1);
                layer->SetName("entropy-sla-arc-layer");
                auto* next=new wxButton(&dialog,wxID_ANY,_L("Next layer"));next->SetName("entropy-sla-arc-next");
                auto* load_layer=new wxButton(&dialog,wxID_ANY,_L("Load original layer"));load_layer->SetName("entropy-sla-arc-load");
                for(auto* control:std::array<wxWindow*,4>{prev,layer,next,load_layer})controls->Add(control,0,wxALL,FromDIP(3));
                right->Add(controls,0,wxEXPAND|wxALL,FromDIP(4));
                auto* stats_actions=new wxBoxSizer(wxHORIZONTAL);
                auto* longest=new wxButton(&dialog,wxID_ANY,_L("View longest raw trace layer"));longest->SetName("entropy-sla-arc-longest");
                longest->Enable(result.longest_trace_layer>0);
                auto* save_stats=new wxButton(&dialog,wxID_ANY,_L("Export original layer statistics CSV"));save_stats->SetName("entropy-sla-arc-statistics-save");
                stats_actions->Add(longest,0,wxALL,FromDIP(3));stats_actions->Add(save_stats,0,wxALL,FromDIP(3));
                auto* compare_job=new wxButton(&dialog,wxID_ANY,_L("Compare original ARC job"));compare_job->SetName("entropy-sla-arc-compare");
                stats_actions->Add(compare_job,0,wxALL,FromDIP(3));
                compare_job->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){
                    std::string variant;wxString requested_compare;
                    if(smoke_mode&&wxGetEnv("ENTROPY_WORKSPACE_SMOKE_ARC_COMPARE",&requested_compare)){
                        wxUnsetEnv("ENTROPY_WORKSPACE_SMOKE_ARC_COMPARE");
                        const auto p=into_path(requested_compare);
                        if(p.parent_path()==into_path(from_u8(path)).parent_path()&&p.filename()=="workspace-arc-compare.gcode")variant=into_u8(requested_compare);
                    }
                    if(variant.empty()){
                        wxFileDialog file(&dialog,_L("Select another original ARC job"),"","","G-code (*.gcode)|*.gcode",wxFD_OPEN|wxFD_FILE_MUST_EXIST);
                        if(file.ShowModal()!=wxID_OK)return;variant=into_u8(file.GetPath());
                    }
                    try{
                        ArcSlaJobComparison comparison;
                        if(smoke_mode)comparison=compare_arc_sla_jobs(path,variant);
                        else{
                            wxProgressDialog progress(_L("Compare original ARC job"),_L("Comparing explicit original records..."),100,&dialog,wxPD_AUTO_HIDE|wxPD_CAN_ABORT|wxPD_APP_MODAL);
                            comparison=compare_arc_sla_jobs(path,variant,[&](uint64_t done,uint64_t total){return progress.Update(total?int(done*100/total):0);});
                        }
                        if(comparison.canceled)return;
                        wxString review="\n\n"+_L("Original ARC sample comparison (read-only)")+"\n";
                        const auto& ref=comparison.reference;const auto& other=comparison.variant;
                        review+=_L("Reference / comparison layers")+wxString::Format(": %u / %u\n",ref.declared_layers,other.declared_layers);
                        review+=_L("Reference / comparison explicit XY records")+wxString::Format(": %llu / %llu\n",static_cast<unsigned long long>(ref.layer_xy_records),static_cast<unsigned long long>(other.layer_xy_records));
                        if(comparison.comparable_layers){
                            review+=_L("Same-index layers: equal / different / incomplete XY")+wxString::Format(": %llu / %llu / %llu\n",static_cast<unsigned long long>(comparison.equal_xy_layers),static_cast<unsigned long long>(comparison.different_xy_layers),static_cast<unsigned long long>(comparison.incomplete_xy_layers));
                            if(comparison.first_different_layer)review+=_L("First differing XY layer")+wxString::Format(": %llu\n",static_cast<unsigned long long>(comparison.first_different_layer));
                        }else review+=_L("Different layer counts; no same-index geometry equivalence inferred.")+"\n";
                        auto append=[&](const wxString& title,const ArcSlaJobInspection& job){
                            review+="\n"+title+"\n";
                            for(const auto& [tag,values]:job.raw_reference_counts){
                                review+=from_u8(tag)+":\n";
                                for(const auto& [token,count]:values)review+="  "+from_u8(token)+wxString::Format(" | %llu\n",static_cast<unsigned long long>(count));
                            }
                            if(job.raw_reference_counts_limited)review+=_L("Raw reference value count limited; evidence is incomplete.")+"\n";
                        };
                        append(_L("Reference sample raw fields"),ref);append(_L("Comparison sample raw fields"),other);
                        review+=_L("Raw values only; physical units, machine calibration and device protocol are not verified.");
                        box->ChangeValue(detail+review);box->SetInsertionPointEnd();
                    }catch(const std::exception& e){wxMessageBox(from_u8(e.what()),_L("Compare original ARC job"),wxOK|wxICON_ERROR,&dialog);}
                });
                right->Add(stats_actions,0,wxEXPAND|wxLEFT|wxRIGHT,FromDIP(4));
                auto* group=new wxChoice(&dialog,wxID_ANY);group->SetName("entropy-sla-arc-group");
                right->Add(group,0,wxEXPAND|wxALL,FromDIP(5));
                auto* leg=new wxStaticText(&dialog,wxID_ANY,_L("Orange: G0 XY records; cyan: G1 XY records. Missing coordinates and intervening commands break the trace. Colors do not indicate laser state."));
                leg->Wrap(FromDIP(575));right->Add(leg,0,wxEXPAND|wxALL,FromDIP(6));
                auto* preview=new wxStaticBitmap(&dialog,wxID_ANY,wxNullBitmap);
                preview->SetName("entropy-sla-arc-preview");right->Add(preview,0,wxALIGN_CENTER|wxALL,FromDIP(6));
                auto* status=new wxTextCtrl(&dialog,wxID_ANY,"",wxDefaultPosition,FromDIP(wxSize(590,100)),wxTE_MULTILINE|wxTE_READONLY);
                status->SetName("entropy-sla-arc-layer-detail");right->Add(status,1,wxEXPAND|wxALL,FromDIP(5));
                columns->Add(right,0,wxEXPAND|wxALL,FromDIP(4));layout->Add(columns,1,wxEXPAND);
                layout->Add(dialog.CreateSeparatedButtonSizer(wxOK),0,wxEXPAND|wxALL,FromDIP(8));
                dialog.SetSizer(layout);
                std::optional<ArcSlaLayerPath> current;
                auto render=[&]{
                    try{
                        if(!current)return;
                        const int selected=group->GetSelection();
                        constexpr int w=590,h=350;
                        wxBitmap bitmap(w,h,24);if(!bitmap.IsOk())throw std::runtime_error("Cannot allocate legacy layer preview.");
                        const double width=std::max(.001,result.max_x-result.min_x),height=std::max(.001,result.max_y-result.min_y);
                        const double scale=std::min((w-32.)/width,(h-32.)/height);
                        auto screen=[&](const ArcSlaXYRecord& p){
                            return wxPoint(int(std::lround(w*.5+(p.x-(result.min_x+result.max_x)*.5)*scale)),
                                int(std::lround(h*.5-(p.y-(result.min_y+result.max_y)*.5)*scale)));
                        };
                        size_t visible=0,segments=0;
                        {
                            wxMemoryDC dc(bitmap);dc.SetBackground(wxBrush(wxColour(20,28,39)));dc.Clear();
                            for(size_t i=0;i<current->records.size();++i){
                                const auto& record=current->records[i];
                                if(selected>0&&record.group!=size_t(selected))continue;
                                ++visible;const wxColour color=record.g1?wxColour(56,216,237):wxColour(255,165,65);
                                dc.SetPen(wxPen(color,1));dc.SetBrush(wxBrush(color));
                                const auto point=screen(record);
                                if(i&&record.connected_to_previous&&(selected<=0||current->records[i-1].group==size_t(selected))){const auto before=screen(current->records[i-1]);dc.DrawLine(before,point);++segments;}
                                else dc.DrawCircle(point,2);
                            }
                            dc.SelectObject(wxNullBitmap);
                        }
                        const auto filtered=summarize_arc_sla_layer_group(*current,selected>0?size_t(selected):0);
                        if(filtered.visible.xy_records!=visible||filtered.visible.connected_segments!=segments)throw std::runtime_error("Original ARC filtered trace preview disagrees with statistics.");
                        preview->SetBitmap(bitmap);
                        status->SetValue(_L("Original layer")+wxString::Format(": %u\n",current->layer)+
                            _L("Visible explicit XY records")+wxString::Format(": %llu / %llu\n",static_cast<unsigned long long>(visible),static_cast<unsigned long long>(current->records.size()))+
                            _L("Connected XY trace segments")+wxString::Format(": %llu\n",static_cast<unsigned long long>(segments))+
                            _L("Partial XY records (not reconstructed)")+wxString::Format(": %llu\n",static_cast<unsigned long long>(current->partial_xy_records))+
                            _L("Whole layer raw trace length / longest step")+wxString::Format(": %.3f / %.3f\n",result.layers[current->layer-1].raw_trace_length,result.layers[current->layer-1].max_raw_step)+
                            _L("Visible raw trace length / longest step")+wxString::Format(": %.3f / %.3f\n",filtered.visible.raw_trace_length,filtered.visible.max_raw_step)+
                            _L("Filtered incoming cross-group segments excluded")+wxString::Format(": %llu\n",static_cast<unsigned long long>(filtered.excluded_incoming_segments))+
                            _L("Visible G0 / G1 XY records")+wxString::Format(": %llu / %llu",static_cast<unsigned long long>(filtered.visible.g0_records),static_cast<unsigned long long>(filtered.visible.g1_records)));
                    }catch(const std::exception& e){preview->SetBitmap(wxNullBitmap);status->SetValue(from_u8(e.what()));}
                    dialog.Layout();
                };
                auto refresh=[&]{
                    current.reset();preview->SetBitmap(wxNullBitmap);group->Clear();group->Enable(false);
                    const int selected=layer->GetValue();
                    prev->Enable(selected>1);next->Enable(selected<int(result.layers.size()));
                    try{
                        wxBusyCursor busy;
                        current=read_arc_sla_layer(path,result,size_t(selected-1));
                        group->Append(_L("All path groups"));
                        for(size_t i=0;i<current->groups.size();++i)group->Append(wxString::Format("%llu: ",static_cast<unsigned long long>(i+1))+from_u8(current->groups[i]));
                        group->SetSelection(0);group->Enable(true);render();
                    }catch(const std::exception& e){status->SetValue(from_u8(e.what()));dialog.Layout();}
                };
                prev->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){if(layer->GetValue()>1){layer->SetValue(layer->GetValue()-1);refresh();}});
                next->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){if(layer->GetValue()<int(result.layers.size())){layer->SetValue(layer->GetValue()+1);refresh();}});
                load_layer->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){refresh();});
                longest->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){if(result.longest_trace_layer){layer->SetValue(int(result.longest_trace_layer));refresh();}});
                save_stats->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){
                    try{
                        std::string destination;wxString fixture;
                        if(smoke_mode&&wxGetEnv("ENTROPY_WORKSPACE_SMOKE_ARC_STATISTICS",&fixture)){
                            wxUnsetEnv("ENTROPY_WORKSPACE_SMOKE_ARC_STATISTICS");
                            const auto output=into_path(fixture);const auto source=into_path(from_u8(path));
                            if(output.parent_path()==source.parent_path()&&output.filename()=="workspace-arc-statistics.csv")destination=into_u8(fixture);
                        }
                        if(destination.empty()){
                            wxFileDialog file(&dialog,_L("Export original layer statistics CSV"),"","arc-layer-statistics.csv","CSV (*.csv)|*.csv",wxFD_SAVE);
                            if(file.ShowModal()!=wxID_OK)return;destination=into_u8(file.GetPath());
                        }
                        bool saved=false;
                        if(smoke_mode)saved=save_arc_sla_layer_statistics_csv(path,result,destination);
                        else{
                            wxProgressDialog progress(_L("Export original layer statistics CSV"),_L("Reviewing original layer framing and XY records..."),100,&dialog,wxPD_AUTO_HIDE|wxPD_CAN_ABORT|wxPD_APP_MODAL);
                            saved=save_arc_sla_layer_statistics_csv(path,result,destination,[&](uint64_t done,uint64_t total){return progress.Update(total?int(done*100/total):0);});
                        }
                        status->SetValue(saved?_L("Original layer statistics CSV saved. Raw XY units, not a printer job."):_L("Original exposure export canceled. No output created."));
                    }catch(const std::exception& e){status->SetValue(from_u8(e.what()));}
                });
                group->Bind(wxEVT_CHOICE,[&](wxCommandEvent&){render();});
                auto invalidate=[&]{if(current&&current->layer==uint32_t(layer->GetValue()))return;current.reset();preview->SetBitmap(wxNullBitmap);group->Enable(false);status->SetValue(_L("Load the selected original layer to refresh the preview."));prev->Enable(layer->GetValue()>1);next->Enable(layer->GetValue()<int(result.layers.size()));};
                layer->Bind(wxEVT_SPINCTRL,[&](wxSpinEvent&){invalidate();});
                layer->Bind(wxEVT_TEXT,[&](wxCommandEvent&){invalidate();});
                refresh();dialog.CentreOnParent();resin_ui::show_dialog(dialog);
            }catch(const std::exception& e){
                wxMessageBox(from_u8(e.what()),_L("Legacy laser SLA job inspection"),wxOK|wxICON_ERROR,this);
            }
        });

        auto* arc_config=new wxButton(workspace,wxID_ANY,_L("Inspect ARC configuration sources"));
        arc_config->SetName("entropy-sla-arc-config");
        arc_config->SetToolTip(_L("Review the factory slicer CFG and separate controller configuration as read-only sources."));
        // Retain the existing action handler; the dedicated laser workspace is its visible entry.
        arc_config->Hide();
        arc_config->Bind(wxEVT_UPDATE_UI,[this](wxUpdateUIEvent& evt){
            evt.Enable(is_entropy_laser_sla_workspace()&&m_plater&&m_plater->printer_technology()==ptSLA);
        });
        arc_config->Bind(wxEVT_BUTTON,[this](wxCommandEvent&){
            if(!is_entropy_laser_sla_workspace() || !m_plater||m_plater->printer_technology()!=ptSLA)return;
            std::string factory_path,controller_path;
            wxString smoke,cfg,board,model_path;
            if(wxGetEnv("ENTROPY_WORKSPACE_GUI_SMOKE",&smoke)&&smoke=="1"&&
               wxGetEnv("ENTROPY_WORKSPACE_SMOKE_ARC_CFG",&cfg)&&wxGetEnv("ENTROPY_WORKSPACE_SMOKE_ARC_CONTROLLER",&board)&&
               wxGetEnv("ENTROPY_WORKSPACE_SMOKE_MODEL",&model_path)){
                wxUnsetEnv("ENTROPY_WORKSPACE_SMOKE_ARC_CFG");wxUnsetEnv("ENTROPY_WORKSPACE_SMOKE_ARC_CONTROLLER");
                const auto parent=into_path(model_path).parent_path(),f=into_path(cfg),b=into_path(board);
                if(f.parent_path()==parent&&b.parent_path()==parent&&f.filename()=="workspace-arc-factory.cfg"&&b.filename()=="workspace-arc-controller.gcode"){
                    factory_path=into_u8(cfg);controller_path=into_u8(board);
                }
            }
            if(factory_path.empty()){
                wxFileDialog file(this,_L("Select factory slicer CFG"),"","","CFG (*.cfg)|*.cfg",wxFD_OPEN|wxFD_FILE_MUST_EXIST);
                if(file.ShowModal()!=wxID_OK)return;factory_path=into_u8(file.GetPath());
            }
            if(controller_path.empty()){
                wxFileDialog file(this,_L("Select recorded controller configuration"),"","","G-code (*.gcode)|*.gcode",wxFD_OPEN|wxFD_FILE_MUST_EXIST);
                if(file.ShowModal()!=wxID_OK)return;controller_path=into_u8(file.GetPath());
            }
            try{
                const auto factory=inspect_arc_factory_cfg(factory_path);
                const auto controller=inspect_arc_controller_config(controller_path);
                const auto comparisons=compare_arc_build_area(factory,controller);
                auto raw=[](const std::string& value){
                    if(value.empty())return wxString();
                    const auto converted=wxString::FromUTF8(value.data(),value.size());
                    if(!converted.empty())return converted;
                    wxString hex;
                    for(unsigned char c:value)hex+=wxString::Format("\\x%02X",unsigned(c));
                    return hex;
                };
                wxString detail=_L("Factory slicer source")+"\n";
                detail+=_L("Factory CFG settings")+wxString::Format(": %llu\n",static_cast<unsigned long long>(factory.settings.size()));
                detail+=_L("Duplicate exact CFG keys")+wxString::Format(": %llu\n",static_cast<unsigned long long>(factory.duplicate_keys));
                for(const auto& field:factory.settings)
                    detail+="["+raw(field.section)+"] "+raw(field.key)+"="+raw(field.value)+wxString::Format("  (L%llu)\n",static_cast<unsigned long long>(field.line));
                detail+="\n"+_L("Recorded controller source")+"\n";
                detail+=_L("Controller records")+wxString::Format(": %llu\n",static_cast<unsigned long long>(controller.records.size()));
                detail+=_L("Duplicate command tags / fields")+wxString::Format(": %llu / %llu\n",static_cast<unsigned long long>(controller.duplicate_tags),static_cast<unsigned long long>(controller.duplicate_fields));
                for(const auto& row:controller.records){
                    detail+=raw(row.tag);
                    for(const auto& field:row.fields)detail+=" "+wxString::Format("%c",field.key)+raw(field.value);
                    detail+=wxString::Format("  (L%llu)\n",static_cast<unsigned long long>(row.line));
                }
                if(controller.non_ascii_comments)detail+=_L("Non-ASCII controller comments were retained in the source and not decoded.")+"\n";
                detail+="\n"+_L("Numerical cross-check: slicer build area vs recorded controller travel fields")+"\n";
                for(const auto& row:comparisons){
                    wxString status;
                    switch(row.match){
                        case ArcSourceMatch::NumericallyEqual:status=_L("Same numeric value");break;
                        case ArcSourceMatch::NumericallyDifferent:status=_L("Different numeric values");break;
                        case ArcSourceMatch::NonNumeric:status=_L("Not a numeric comparison");break;
                        default:status=_L("Missing or ambiguous source field");break;
                    }
                    detail+=raw(row.cfg_key)+" = "+raw(row.cfg_value)+" | "+raw(row.controller_tag)+" "+wxString::Format("%c",row.field)+" = "+raw(row.controller_value)+" | "+status+"\n";
                }
                detail+="\n"+_L("Raw values, including unknown enumerations, remain unchanged. Equality does not confirm the same physical meaning or valid calibration. No settings are applied, transmitted, exported or executed.");
                wxDialog dialog(this,wxID_ANY,_L("ARC configuration source inspection"),wxDefaultPosition,FromDIP(wxSize(740,600)),wxDEFAULT_DIALOG_STYLE|wxRESIZE_BORDER);
                dialog.SetName("entropy-sla-arc-config-dialog");
                auto* layout=new wxBoxSizer(wxVERTICAL);
                auto* box=new wxTextCtrl(&dialog,wxID_ANY,detail,wxDefaultPosition,wxDefaultSize,wxTE_MULTILINE|wxTE_READONLY);
                box->SetName("entropy-sla-arc-config-detail");layout->Add(box,1,wxEXPAND|wxALL,FromDIP(8));
                layout->Add(dialog.CreateSeparatedButtonSizer(wxOK),0,wxEXPAND|wxALL,FromDIP(8));
                dialog.SetSizer(layout);dialog.CentreOnParent();resin_ui::show_dialog(dialog);
            }catch(const std::exception& e){wxMessageBox(from_u8(e.what()),_L("ARC configuration source inspection"),wxOK|wxICON_ERROR,this);}
        });

        // Independent geometric laser vector analysis from the exact
        // native merged exposure layer. Never emit printer commands here.
        auto* laser_vectors=new wxButton(workspace,wxID_ANY,_L("Laser SLA vector analysis"));
        laser_vectors->SetName("entropy-sla-laser-vectors");
        laser_vectors->SetToolTip(_L("Preview contour and clipped hatch geometry. This is not a laser printer job."));
        // Retain the existing action handler; the dedicated laser workspace is its visible entry.
        laser_vectors->Hide();
        laser_vectors->Bind(wxEVT_UPDATE_UI,[this,exposure_ready](wxUpdateUIEvent& evt) {
            evt.Enable(is_entropy_laser_sla_workspace()&&exposure_ready());
        });
        laser_vectors->Bind(wxEVT_BUTTON,[this,exposure_ready](wxCommandEvent&) {
            if(!is_entropy_laser_sla_workspace() || !exposure_ready())return;
            const int plate=m_plater->get_partplate_list().get_curr_plate_index();
            const auto stamp=m_plater->sla_print().step_state_with_timestamp(slapsRasterize).timestamp;
            const auto layers=m_plater->sla_print().exposure_layer_heights();
            if(layers.empty()||layers.size()>size_t(std::numeric_limits<int>::max()))return;
            wxDialog dialog(this,wxID_ANY,_L("Laser SLA vector analysis"),wxDefaultPosition,FromDIP(wxSize(790,680)),
                wxDEFAULT_DIALOG_STYLE|wxRESIZE_BORDER);
            dialog.SetName("entropy-sla-laser-dialog");
            auto* layout=new wxBoxSizer(wxVERTICAL);
            auto* help=new wxStaticText(&dialog,wxID_ANY,_L("Native merged model/support/pad geometry in scene coordinates. Yellow contours, cyan fill lines or concentric rings, and magenta cross-grid lines respect holes and separate regions. Geometric analysis only: no laser power, speed, beam compensation or device commands."));
            help->Wrap(FromDIP(735));layout->Add(help,0,wxALL|wxEXPAND,FromDIP(8));
            auto* row=new wxBoxSizer(wxHORIZONTAL);
            row->Add(new wxStaticText(&dialog,wxID_ANY,_L("Layer")),0,wxALIGN_CENTER_VERTICAL|wxALL,FromDIP(4));
            auto* layer=new wxSpinCtrl(&dialog,wxID_ANY,"1",wxDefaultPosition,FromDIP(wxSize(95,-1)),wxSP_ARROW_KEYS,1,int(layers.size()),1);
            layer->SetName("entropy-sla-laser-layer");row->Add(layer,0,wxALL,FromDIP(4));
            row->Add(new wxStaticText(&dialog,wxID_ANY,_L("Hatch spacing (mm)")),0,wxALIGN_CENTER_VERTICAL|wxALL,FromDIP(4));
            auto* spacing=new wxTextCtrl(&dialog,wxID_ANY,"0.5",wxDefaultPosition,FromDIP(wxSize(70,-1)));
            spacing->SetName("entropy-sla-laser-spacing");spacing->SetToolTip(_L("Geometric spacing 0.005–5 mm, subject to actual layer work and segment limits."));row->Add(spacing,0,wxALL,FromDIP(4));
            row->Add(new wxStaticText(&dialog,wxID_ANY,_L("Hatch angle (degrees)")),0,wxALIGN_CENTER_VERTICAL|wxALL,FromDIP(4));
            auto* angle=new wxTextCtrl(&dialog,wxID_ANY,"0",wxDefaultPosition,FromDIP(wxSize(65,-1)));
            angle->SetName("entropy-sla-laser-angle");row->Add(angle,0,wxALL,FromDIP(4));
            auto* calculate=new wxButton(&dialog,wxID_ANY,_L("Calculate vector geometry"));calculate->SetName("entropy-sla-laser-calculate");
            row->Add(calculate,0,wxALL,FromDIP(4));layout->Add(row,0,wxALL|wxEXPAND,FromDIP(4));
            auto* alternate=new wxCheckBox(&dialog,wxID_ANY,_L("Alternate hatch orientation by 90° each layer"));
            alternate->SetName("entropy-sla-laser-alternate");alternate->SetValue(false);
            auto* modes=new wxBoxSizer(wxHORIZONTAL);modes->Add(alternate,0,wxALIGN_CENTER_VERTICAL|wxALL,FromDIP(4));
            auto* concentric=new wxCheckBox(&dialog,wxID_ANY,_L("Concentric inward-offset geometry"));
            concentric->SetName("entropy-sla-laser-concentric");concentric->SetValue(false);
            concentric->SetToolTip(_L("Generate closed inward rings from actual regions and holes until empty. Geometric spacing 0.005–5 mm; no device commands."));
            modes->Add(concentric,0,wxALIGN_CENTER_VERTICAL|wxALL,FromDIP(4));
            auto* grid=new wxCheckBox(&dialog,wxID_ANY,_L("Cross-grid fill"));
            grid->SetName("entropy-sla-laser-grid");grid->SetValue(false);
            grid->SetToolTip(_L("Two independent clipped fill sets at perpendicular angles."));modes->Add(grid,0,wxALIGN_CENTER_VERTICAL|wxALL,FromDIP(4));
            layout->Add(modes,0,wxEXPAND|wxLEFT|wxRIGHT,FromDIP(4));
            auto* contour_row=new wxBoxSizer(wxHORIZONTAL);
            contour_row->Add(new wxStaticText(&dialog,wxID_ANY,_L("Contour passes (0–10)")),0,wxALIGN_CENTER_VERTICAL|wxALL,FromDIP(4));
            auto* contour_passes=new wxSpinCtrl(&dialog,wxID_ANY,"1",wxDefaultPosition,FromDIP(wxSize(80,-1)),wxSP_ARROW_KEYS,0,10,1);
            contour_passes->SetName("entropy-sla-laser-contour-passes");contour_row->Add(contour_passes,0,wxALL,FromDIP(4));
            contour_row->Add(new wxStaticText(&dialog,wxID_ANY,_L("Contour gap (mm)")),0,wxALIGN_CENTER_VERTICAL|wxALL,FromDIP(4));
            auto* contour_gap=new wxTextCtrl(&dialog,wxID_ANY,"0.4",wxDefaultPosition,FromDIP(wxSize(85,-1)));
            contour_gap->SetName("entropy-sla-laser-contour-gap");contour_gap->Enable(false);contour_row->Add(contour_gap,0,wxALL,FromDIP(4));
            contour_row->Add(new wxStaticText(&dialog,wxID_ANY,_L("Fill density (%)")),0,wxALIGN_CENTER_VERTICAL|wxALL,FromDIP(4));
            auto* density=new wxSpinCtrl(&dialog,wxID_ANY,"100",wxDefaultPosition,FromDIP(wxSize(80,-1)),wxSP_ARROW_KEYS,5,100,100);
            density->SetName("entropy-sla-laser-density");density->SetToolTip(_L("Effective geometric spacing = base spacing × 100 / density. Not a resin or device setting."));contour_row->Add(density,0,wxALL,FromDIP(4));
            layout->Add(contour_row,0,wxEXPAND|wxLEFT|wxRIGHT|wxBOTTOM,FromDIP(4));
            auto* short_row=new wxBoxSizer(wxHORIZONTAL);short_row->Add(new wxStaticText(&dialog,wxID_ANY,_L("Short fill threshold (mm, zero disables)")),0,wxALIGN_CENTER_VERTICAL|wxALL,FromDIP(4));
            auto* short_threshold=new wxTextCtrl(&dialog,wxID_ANY,"0",wxDefaultPosition,FromDIP(wxSize(85,-1)));
            short_threshold->SetName("entropy-sla-laser-short-threshold");short_threshold->SetToolTip(_L("Orange-red: actual fill segments strictly shorter than the threshold (0–100 mm). Contours remain distinct. Geometry only."));short_row->Add(short_threshold,0,wxALL,FromDIP(4));
            short_row->Add(new wxStaticText(&dialog,wxID_ANY,_L("First layer geometric passes (1–10)")),0,wxALIGN_CENTER_VERTICAL|wxALL,FromDIP(4));
            auto* first_passes=new wxSpinCtrl(&dialog,wxID_ANY,"1",wxDefaultPosition,FromDIP(wxSize(75,-1)),wxSP_ARROW_KEYS,1,10,1);
            first_passes->SetName("entropy-sla-laser-first-passes");first_passes->SetToolTip(_L("Weights actual first layer geometry length only; ordinary layers remain one pass. No duplicated segments, device timing or commands."));short_row->Add(first_passes,0,wxALL,FromDIP(4));layout->Add(short_row,0,wxEXPAND|wxLEFT|wxRIGHT,FromDIP(4));
            auto* preview=new wxStaticBitmap(&dialog,wxID_ANY,wxNullBitmap);preview->SetName("entropy-sla-laser-preview");
            layout->Add(preview,0,wxALIGN_CENTER|wxALL,FromDIP(6));
            auto* detail=new wxTextCtrl(&dialog,wxID_ANY,"",wxDefaultPosition,FromDIP(wxSize(720,105)),wxTE_MULTILINE|wxTE_READONLY);
            detail->SetName("entropy-sla-laser-detail");layout->Add(detail,1,wxALL|wxEXPAND,FromDIP(8));
            auto* actions=new wxBoxSizer(wxHORIZONTAL);
            auto* save=new wxButton(&dialog,wxID_ANY,_L("Export vector analysis CSV"));save->SetName("entropy-sla-laser-save");save->Enable(false);
            actions->Add(save,0,wxALL,FromDIP(4));
            auto* save_stack=new wxButton(&dialog,wxID_ANY,_L("Export all layers vector ZIP"));
            save_stack->SetName("entropy-sla-laser-stack-save");actions->Add(save_stack,0,wxALL,FromDIP(4));actions->AddStretchSpacer();actions->Add(new wxButton(&dialog,wxID_OK,_L("OK")),0,wxALL,FromDIP(4));
            layout->Add(actions,0,wxEXPAND|wxALL,FromDIP(4));
            auto* status=new wxStaticText(&dialog,wxID_ANY,"");status->SetName("entropy-sla-laser-status");
            layout->Add(status,0,wxALL|wxEXPAND,FromDIP(4));dialog.SetSizer(layout);dialog.CentreOnParent();
            std::optional<SLALaserVectorPlan> plan;
            auto refresh=[&] {
                plan.reset();save->Enable(false);status->SetLabel("");
                try {
                    double pitch=0.,degrees=0.,gap=.4,short_mm=0.;
                    const size_t passes=size_t(contour_passes->GetValue());
                    if(!spacing->GetValue().ToDouble(&pitch)||(!concentric->GetValue()&&!angle->GetValue().ToDouble(&degrees))||(passes>1&&!contour_gap->GetValue().ToDouble(&gap))||!short_threshold->GetValue().ToDouble(&short_mm))
                        throw std::runtime_error("Invalid laser vector settings.");
                    if(!exposure_ready() || plate!=m_plater->get_partplate_list().get_curr_plate_index() ||
                       stamp!=m_plater->sla_print().step_state_with_timestamp(slapsRasterize).timestamp)
                        throw std::runtime_error("SLA layer geometry changed. Reopen this analysis after slicing.");
                    wxBusyCursor busy;
                    const size_t selected=size_t(layer->GetValue()-1);
                    auto calculated=m_plater->sla_print().laser_vector_layer(selected,pitch,
                        concentric->GetValue()?0.:sla_laser_vector_angle(degrees,!grid->GetValue()&&alternate->GetValue(),selected),concentric->GetValue(),passes,gap,grid->GetValue(),double(density->GetValue()),short_mm,size_t(first_passes->GetValue()));
                    double lo_x=std::numeric_limits<double>::infinity(),hi_x=-lo_x,lo_y=lo_x,hi_y=-lo_x;
                    for(const auto* group:{&calculated.contours,&calculated.hatches})for(const auto& seg:*group)for(const auto& p:{seg.start,seg.end}) {
                        lo_x=std::min(lo_x,p.x());hi_x=std::max(hi_x,p.x());lo_y=std::min(lo_y,p.y());hi_y=std::max(hi_y,p.y());
                    }
                    constexpr int w=680,h=345;
                    wxBitmap bmp(w,h,24);
                    if(!bmp.IsOk())throw std::runtime_error("Cannot allocate vector preview.");
                    {
                        wxMemoryDC dc(bmp);dc.SetBackground(wxBrush(wxColour(20,28,39)));dc.Clear();
                        if((!calculated.contours.empty()||!calculated.hatches.empty()) && std::isfinite(lo_x)&&std::isfinite(lo_y)&&hi_x>=lo_x&&hi_y>=lo_y) {
                            const double scale=std::min((w-32.)/std::max(hi_x-lo_x,1.e-6),(h-32.)/std::max(hi_y-lo_y,1.e-6));
                            auto draw=[&](auto begin,auto end,const wxColour& color,bool fill){
                                dc.SetPen(wxPen(color,1));bool last_short=false;
                                for(auto it=begin;it!=end;++it) {const auto& q=*it;
                                    const bool short_line=fill&&calculated.is_short_fill(q);
                                    if(short_line!=last_short){dc.SetPen(wxPen(short_line?wxColour(255,115,80):color,1));last_short=short_line;}
                                    dc.DrawLine(int(std::lround(w*.5+(q.start.x()-(lo_x+hi_x)*.5)*scale)),
                                        int(std::lround(h*.5-(q.start.y()-(lo_y+hi_y)*.5)*scale)),
                                        int(std::lround(w*.5+(q.end.x()-(lo_x+hi_x)*.5)*scale)),
                                        int(std::lround(h*.5-(q.end.y()-(lo_y+hi_y)*.5)*scale)));
                                }
                            };
                            if(calculated.grid){
                                const auto split=calculated.hatches.begin()+calculated.grid_primary_segments;
                                draw(calculated.hatches.begin(),split,wxColour(56,216,237),true);
                                draw(split,calculated.hatches.end(),wxColour(238,94,212),true);
                            }else draw(calculated.hatches.begin(),calculated.hatches.end(),wxColour(56,216,237),true);
                            draw(calculated.contours.begin(),calculated.contours.end(),wxColour(255,205,65),false);
                        }
                        dc.SelectObject(wxNullBitmap);
                    }
                    preview->SetBitmap(bmp);
                    detail->SetValue(_L("Analyzed layer")+wxString::Format(": %llu, Z %.4f mm\n",static_cast<unsigned long long>(calculated.layer_index+1),calculated.z_mm)+
                        (calculated.concentric?_L("Concentric inward-offset geometry")+"\n":calculated.grid?_L("Cross-grid angles")+wxString::Format(": %.3f° / %.3f°\n",calculated.angle_degrees,std::fmod(calculated.angle_degrees+90.,180.)):_L("Effective hatch angle")+wxString::Format(": %.3f°\n",calculated.angle_degrees))+
                        _L("Base / effective spacing and fill density")+wxString::Format(": %.4f / %.4f mm, %.1f%%\n",calculated.base_spacing_mm,calculated.spacing_mm,calculated.density_percent)+
                        _L("Merged section area")+wxString::Format(": %.4f mm²\n",calculated.area_mm2)+
                        _L("Requested / applied contour passes")+wxString::Format(": %llu / %llu\n",static_cast<unsigned long long>(calculated.requested_contour_passes),static_cast<unsigned long long>(calculated.applied_contour_passes))+
                        _L("Contour segments")+wxString::Format(": %llu, %.4f mm\n",static_cast<unsigned long long>(calculated.contours.size()),calculated.contour_length_mm)+
                        (calculated.concentric?_L("Concentric segments"):calculated.grid?_L("Cross-grid segments"):_L("Hatch segments"))+wxString::Format(": %llu, %.4f mm",static_cast<unsigned long long>(calculated.hatches.size()),calculated.hatch_length_mm)+
                        (calculated.grid?wxString::Format(" (%llu / %llu)",static_cast<unsigned long long>(calculated.grid_primary_segments),static_cast<unsigned long long>(calculated.hatches.size()-calculated.grid_primary_segments)):wxString())+
                        (calculated.short_fill_threshold_mm>0.?wxString("\n")+_L("Short fill segments / length")+wxString::Format(": %llu, %.4f mm",static_cast<unsigned long long>(calculated.short_fill_segments),calculated.short_fill_length_mm):wxString())+
                        wxString("\n")+_L("Layer geometric passes / weighted length")+wxString::Format(": %llu, %.4f mm",static_cast<unsigned long long>(calculated.geometry_passes),calculated.weighted_contour_length_mm()+calculated.weighted_fill_length_mm()));
                    plan=std::move(calculated);save->Enable(true);dialog.Layout();
                }catch(const std::exception& e){detail->SetValue(from_u8(e.what()));preview->SetBitmap(wxNullBitmap);dialog.Layout();}
            };
            auto stale=[&](wxCommandEvent&){plan.reset();save->Enable(false);status->SetLabel(_L("Recalculate vector geometry after changing settings."));};
            concentric->Bind(wxEVT_CHECKBOX,[&](wxCommandEvent& event){if(concentric->GetValue())grid->SetValue(false);angle->Enable(!concentric->GetValue());alternate->Enable(!concentric->GetValue()&&!grid->GetValue());stale(event);});
            grid->Bind(wxEVT_CHECKBOX,[&](wxCommandEvent& event){if(grid->GetValue())concentric->SetValue(false);angle->Enable(!concentric->GetValue());alternate->Enable(!concentric->GetValue()&&!grid->GetValue());stale(event);});
            contour_passes->Bind(wxEVT_SPINCTRL,[&](wxSpinEvent&){contour_gap->Enable(contour_passes->GetValue()>1);plan.reset();save->Enable(false);status->SetLabel(_L("Recalculate vector geometry after changing settings."));});
            contour_passes->Bind(wxEVT_TEXT,[&](wxCommandEvent& event){contour_gap->Enable(contour_passes->GetValue()>1);stale(event);});contour_gap->Bind(wxEVT_TEXT,stale);
            density->Bind(wxEVT_SPINCTRL,[&](wxSpinEvent&){plan.reset();save->Enable(false);status->SetLabel(_L("Recalculate vector geometry after changing settings."));});density->Bind(wxEVT_TEXT,stale);short_threshold->Bind(wxEVT_TEXT,stale);
            first_passes->Bind(wxEVT_SPINCTRL,[&](wxSpinEvent&){plan.reset();save->Enable(false);status->SetLabel(_L("Recalculate vector geometry after changing settings."));});first_passes->Bind(wxEVT_TEXT,stale);
            spacing->Bind(wxEVT_TEXT,stale);angle->Bind(wxEVT_TEXT,stale);alternate->Bind(wxEVT_CHECKBOX,stale);layer->Bind(wxEVT_SPINCTRL,[&](wxSpinEvent&){plan.reset();save->Enable(false);status->SetLabel(_L("Recalculate vector geometry after changing settings."));});
            calculate->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){refresh();});
            save->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){
                if(!plan)return;
                wxString requested,smoke,model;
                std::string destination;
                if(wxGetEnv("ENTROPY_WORKSPACE_GUI_SMOKE",&smoke)&&smoke=="1"&&
                   wxGetEnv("ENTROPY_WORKSPACE_SMOKE_LASER_OUTPUT",&requested)&&
                   wxGetEnv("ENTROPY_WORKSPACE_SMOKE_MODEL",&model)) {
                    wxUnsetEnv("ENTROPY_WORKSPACE_SMOKE_LASER_OUTPUT");
                    const auto path=into_path(requested);
                    if(path.parent_path()==into_path(model).parent_path()&&(path.filename()=="workspace-laser-vector-analysis.csv"||path.filename()=="workspace-laser-vector-concentric.csv"||path.filename()=="workspace-laser-vector-zero-contour.csv"||path.filename()=="workspace-laser-vector-multi-contour.csv"||path.filename()=="workspace-laser-vector-grid.csv"||path.filename()=="workspace-laser-vector-density.csv"||path.filename()=="workspace-laser-vector-short.csv"||path.filename()=="workspace-laser-vector-first-pass.csv"))
                        destination=into_u8(requested);
                }
                if(destination.empty()){
                    wxFileDialog file(&dialog,_L("Export vector analysis CSV"),"","sla-vector-analysis.csv","CSV (*.csv)|*.csv",wxFD_SAVE|wxFD_OVERWRITE_PROMPT);
                    if(file.ShowModal()!=wxID_OK)return;destination=into_u8(file.GetPath());
                }
                const auto target=into_path(from_u8(destination));
                const auto temp=target.parent_path()/boost::filesystem::unique_path("sla-vector-%%%%-%%%%-%%%%.tmp");
                try {
                    const std::string bytes=plan->csv();
                    std::ofstream out(std::filesystem::u8path(temp.string()),std::ios::binary|std::ios::trunc);
                    out.write(bytes.data(),std::streamsize(bytes.size()));out.close();
                    if(!out)throw std::runtime_error("Cannot write vector analysis CSV.");
                    const auto error=Slic3r::rename_file(temp.string(),destination);
                    if(error)throw std::runtime_error(error.message());
                    status->SetLabel(_L("Vector analysis CSV saved. Not a printer job."));
                }catch(const std::exception& e){
                    boost::system::error_code ignored;boost::filesystem::remove(temp,ignored);status->SetLabel(from_u8(e.what()));
                }
                dialog.Layout();
            });
            save_stack->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){
                std::string destination;bool smoke_mode=false;wxString requested,smoke,model;
                if(wxGetEnv("ENTROPY_WORKSPACE_GUI_SMOKE",&smoke)&&smoke=="1"&&
                   wxGetEnv("ENTROPY_WORKSPACE_SMOKE_LASER_STACK_OUTPUT",&requested)&&
                   wxGetEnv("ENTROPY_WORKSPACE_SMOKE_MODEL",&model)) {
                    wxUnsetEnv("ENTROPY_WORKSPACE_SMOKE_LASER_STACK_OUTPUT");
                    const auto path=into_path(requested);
                    if(path.parent_path()==into_path(model).parent_path()&&(path.filename()=="workspace-laser-vector-stack.zip"||path.filename()=="workspace-laser-vector-concentric.zip"||path.filename()=="workspace-laser-vector-multi-contour.zip"||path.filename()=="workspace-laser-vector-grid.zip"||path.filename()=="workspace-laser-vector-density.zip"||path.filename()=="workspace-laser-vector-short.zip"||path.filename()=="workspace-laser-vector-first-pass.zip")){
                        destination=into_u8(requested);smoke_mode=true;
                    }
                }
                double pitch=0.,degrees=0.,gap=.4,short_mm=0.;
                const bool ring_mode=concentric->GetValue(),grid_mode=grid->GetValue();const size_t passes=size_t(contour_passes->GetValue());const double fill_density=double(density->GetValue());const size_t first_geometry_passes=size_t(first_passes->GetValue());
                if(!spacing->GetValue().ToDouble(&pitch)||(!ring_mode&&!angle->GetValue().ToDouble(&degrees))||(passes>1&&!contour_gap->GetValue().ToDouble(&gap))||!short_threshold->GetValue().ToDouble(&short_mm)){
                    status->SetLabel(_L("Invalid vector analysis settings."));return;
                }
                if(destination.empty()){
                    wxFileDialog file(&dialog,_L("Export all layers vector ZIP"),"","sla-vector-analysis.zip","ZIP (*.zip)|*.zip",wxFD_SAVE|wxFD_OVERWRITE_PROMPT);
                    if(file.ShowModal()!=wxID_OK)return;destination=into_u8(file.GetPath());
                }
                const auto target=into_path(from_u8(destination));
                const auto temp=target.parent_path()/boost::filesystem::unique_path("sla-vector-stack-%%%%-%%%%-%%%%.tmp");
                auto unchanged=[&]{
                    return exposure_ready() && plate==m_plater->get_partplate_list().get_curr_plate_index() &&
                        stamp==m_plater->sla_print().step_state_with_timestamp(slapsRasterize).timestamp;
                };
                try {
                    if(!unchanged())throw std::runtime_error("SLA geometry changed. Reopen this vector analysis.");
                    SLALaserVectorStackSummary report;
                    {
                        Zipper zip(temp.string(),Zipper::FAST_COMPRESSION);
                        if(smoke_mode)report=m_plater->sla_print().export_laser_vector_stack(zip,pitch,degrees,!ring_mode&&!grid_mode&&alternate->GetValue(),{},ring_mode,passes,gap,grid_mode,fill_density,short_mm,first_geometry_passes);
                        else {
                            wxProgressDialog progress(_L("Export all layers vector ZIP"),_L("Clipping real layer polygons and writing vector analysis..."),
                                100,&dialog,wxPD_APP_MODAL|wxPD_AUTO_HIDE|wxPD_CAN_ABORT);
                            report=m_plater->sla_print().export_laser_vector_stack(zip,pitch,degrees,!ring_mode&&!grid_mode&&alternate->GetValue(),
                                [&](size_t done,size_t count){
                                    if(!unchanged())throw std::runtime_error("SLA geometry changed during export.");
                                    return progress.Update(int(100*done/count));
                                },ring_mode,passes,gap,grid_mode,fill_density,short_mm,first_geometry_passes);
                        }
                        if(report.complete)zip.finalize();
                    }
                    if(!report.complete){
                        boost::system::error_code ignored;boost::filesystem::remove(temp,ignored);
                        status->SetLabel(_L("Vector stack export canceled. No output created."));
                    }else {
                        if(!unchanged())throw std::runtime_error("SLA geometry changed during export.");
                        const auto error=Slic3r::rename_file(temp.string(),destination);if(error)throw std::runtime_error(error.message());
                        status->SetLabel(_L("Complete vector analysis ZIP saved. Not a printer job.")+
                            wxString::Format(" %llu / %llu / %llu",static_cast<unsigned long long>(report.layers),
                                static_cast<unsigned long long>(report.contour_segments),static_cast<unsigned long long>(report.hatch_segments)));
                    }
                }catch(const std::exception& e){
                    boost::system::error_code ignored;boost::filesystem::remove(temp,ignored);status->SetLabel(from_u8(e.what()));
                }
                dialog.Layout();
            });
            refresh();resin_ui::show_dialog(dialog);
        });

        // A separate analysis workspace keeps legacy evidence and new slice
        // geometry in their own coordinate systems; none is a device job.

        auto* variable_vectors=new wxButton(workspace,wxID_ANY,_L("Variable layer SLA analysis"));
        variable_vectors->SetName("entropy-sla-variable-vectors");variable_vectors->Hide();
        variable_vectors->Bind(wxEVT_UPDATE_UI,[this,exposure_ready](wxUpdateUIEvent& e){e.Enable(is_entropy_laser_sla_workspace()&&exposure_ready());});
        variable_vectors->Bind(wxEVT_BUTTON,[this,exposure_ready](wxCommandEvent&){
            if(!is_entropy_laser_sla_workspace() || !exposure_ready())return;
            const int plate=m_plater->get_partplate_list().get_curr_plate_index();
            PartPlate* const workspace_plate=m_plater->get_partplate_list().get_curr_plate();
            if(!workspace_plate)return;
            const auto stamp=m_plater->sla_print().step_state_with_timestamp(slapsRasterize).timestamp;
            auto current=[&]{return exposure_ready()&&plate==m_plater->get_partplate_list().get_curr_plate_index()&&
                workspace_plate==m_plater->get_partplate_list().get_curr_plate()&&
                stamp==m_plater->sla_print().step_state_with_timestamp(slapsRasterize).timestamp;};
            wxDialog dialog(this,wxID_ANY,_L("Variable layer SLA analysis"),wxDefaultPosition,FromDIP(wxSize(850,690)),wxDEFAULT_DIALOG_STYLE|wxRESIZE_BORDER);
            dialog.SetName("entropy-sla-variable-dialog");
            auto* layout=new wxBoxSizer(wxVERTICAL);
            // The parameter region has its own scroll viewport. It must never consume
            // the result page's useful height on a 768px desktop.
            auto* parameters=new wxScrolledWindow(&dialog,wxID_ANY,wxDefaultPosition,dialog.FromDIP(wxSize(-1,192)),wxVSCROLL|wxHSCROLL);
            parameters->SetName("entropy-sla-variable-parameter-viewport");
            parameters->SetScrollRate(FromDIP(10),FromDIP(10));
            auto* parameter_layout=new wxBoxSizer(wxVERTICAL);parameters->SetSizer(parameter_layout);
            auto* help=new wxStaticText(parameters,wxID_ANY,_L("One physical Z schedule for models, hollow cavities, drain holes, supports and pads. Geometry analysis only; not calibrated exposure, laser power or a printer job."));
            help->Wrap(FromDIP(680));parameter_layout->Add(help,0,wxEXPAND|wxALL,FromDIP(8));
            auto* capacity=new wxStaticText(parameters,wxID_ANY,_L("Variable geometry limits: planning 1M triangle profiles, sections 120M triangle-layer work and 12,000 layers. Over-limit geometry is refused, not simplified. Fixed LCD slicing is unchanged."));
            capacity->Wrap(FromDIP(680));parameter_layout->Add(capacity,0,wxLEFT|wxRIGHT|wxBOTTOM,FromDIP(6));
            auto* heights=new wxWrapSizer(wxHORIZONTAL);
            auto text=[&](wxBoxSizer* row,const wxString& label,const wxString& value,const char* name){
                auto* pair=new wxBoxSizer(wxHORIZONTAL);
                pair->Add(new wxStaticText(parameters,wxID_ANY,label),0,wxALIGN_CENTER_VERTICAL|wxALL,FromDIP(3));
                auto* control=new wxTextCtrl(parameters,wxID_ANY,value,wxDefaultPosition,FromDIP(wxSize(65,-1)));
                control->SetName(name);pair->Add(control,0,wxALL,FromDIP(3));row->Add(pair,0,wxALIGN_CENTER_VERTICAL);return control;
            };
            auto* minimum=text(heights,_L("Minimum layer height (mm)"),"0.025","entropy-sla-variable-min");
            auto* maximum=text(heights,_L("Maximum layer height (mm)"),"0.15","entropy-sla-variable-max");
            auto* base=text(heights,_L("Adhesion height (mm)"),"0.05","entropy-sla-variable-base");
            auto* first=text(heights,_L("First layer height (mm)"),"0.05","entropy-sla-variable-first");
            parameter_layout->Add(heights,0,wxEXPAND|wxALL,FromDIP(3));
            auto* detail_heights=new wxStaticText(parameters,wxID_ANY,_L("Allowed heights: 0.025 / 0.03 / 0.05 / 0.10 / 0.15 mm."));
            parameter_layout->Add(detail_heights,0,wxLEFT|wxRIGHT,FromDIP(8));
            auto* settings=new wxWrapSizer(wxHORIZONTAL);
            auto spin=[&](wxBoxSizer* row,const wxString& label,int min,int max,int value,const char* name,wxWindow* host=nullptr){
                if(!host)host=parameters;
                auto* pair=new wxBoxSizer(wxHORIZONTAL);
                pair->Add(new wxStaticText(host,wxID_ANY,label),0,wxALIGN_CENTER_VERTICAL|wxALL,FromDIP(3));
                auto* ctl=new wxSpinCtrl(host,wxID_ANY,wxString::Format("%d",value),wxDefaultPosition,FromDIP(wxSize(75,-1)),wxSP_ARROW_KEYS,min,max,value);
                ctl->SetName(name);pair->Add(ctl,0,wxALL,FromDIP(3));row->Add(pair,0,wxALIGN_CENTER_VERTICAL);return ctl;
            };
            auto* quality=spin(settings,_L("Geometry quality (%)"),0,100,65,"entropy-sla-variable-quality");
            auto* adhesion=spin(settings,_L("Adhesion layers"),0,100,3,"entropy-sla-variable-adhesion");
            auto* smoothing=spin(settings,_L("Smoothing radius"),0,16,2,"entropy-sla-variable-smoothing");
            auto* keep=new wxCheckBox(parameters,wxID_ANY,_L("Preserve finest local height"));keep->SetValue(true);
            keep->SetName("entropy-sla-variable-keep");settings->Add(keep,0,wxALIGN_CENTER_VERTICAL|wxALL,FromDIP(3));
            parameter_layout->Add(settings,0,wxEXPAND|wxALL,FromDIP(3));
            parameter_layout->Add(new wxStaticText(parameters,wxID_ANY,_L("Manual zones: bottom, top, height (mm), one per line; leave empty for automatic.")),0,wxLEFT|wxRIGHT,FromDIP(8));
            auto* zones=new wxTextCtrl(parameters,wxID_ANY,"",wxDefaultPosition,FromDIP(wxSize(540,42)),wxTE_MULTILINE);
            zones->SetName("entropy-sla-variable-zones");parameter_layout->Add(zones,0,wxEXPAND|wxALL,FromDIP(5));
            auto* path_options=new wxWrapSizer(wxHORIZONTAL);
            auto* spacing=text(path_options,_L("Hatch spacing (mm)"),"0.5","entropy-sla-variable-spacing");
            auto* angle=text(path_options,_L("Hatch angle (degrees)"),"0","entropy-sla-variable-angle");
            auto* alternate=new wxCheckBox(parameters,wxID_ANY,_L("Alternate hatch orientation by 90° each layer"));alternate->SetValue(false);
            alternate->SetName("entropy-sla-variable-alternate");
            parameter_layout->Add(path_options,0,wxEXPAND|wxALL,FromDIP(3));
            auto* fill_options=new wxWrapSizer(wxHORIZONTAL);
            wxArrayString fill_modes;fill_modes.Add(_L("Clipped hatch"));fill_modes.Add(_L("Concentric inward-offset geometry"));fill_modes.Add(_L("Cross-grid fill"));
            auto* fill_mode=new wxChoice(parameters,wxID_ANY,wxDefaultPosition,FromDIP(wxSize(165,-1)),fill_modes);fill_mode->SetSelection(0);
            fill_mode->SetName("entropy-sla-variable-mode");fill_options->Add(fill_mode,0,wxALL,FromDIP(3));fill_options->Add(alternate,0,wxALIGN_CENTER_VERTICAL|wxALL,FromDIP(3));
            auto* contour_passes=spin(fill_options,_L("Contour passes (0–10)"),0,10,1,"entropy-sla-variable-contour-passes");
            auto* contour_gap=text(fill_options,_L("Contour gap (mm)"),"0.4","entropy-sla-variable-contour-gap");
            contour_gap->Enable(false);parameter_layout->Add(fill_options,0,wxEXPAND|wxALL,FromDIP(3));
            auto* fine_options=new wxWrapSizer(wxHORIZONTAL);
            auto* density=spin(fine_options,_L("Fill density (%)"),5,100,100,"entropy-sla-variable-density");
            auto* short_threshold=text(fine_options,_L("Short fill threshold (mm, zero disables)"),"0","entropy-sla-variable-short");
            auto* first_passes=spin(fine_options,_L("First layer geometric passes (1–10)"),1,10,1,"entropy-sla-variable-first-passes");
            parameter_layout->Add(fine_options,0,wxEXPAND|wxALL,FromDIP(3));
            // Use a bounded viewport, even when the wrap sizers need more rows.
            parameters->SetMinSize(FromDIP(wxSize(480,192)));
            parameter_layout->Layout();parameters->FitInside();
            layout->Add(parameters,0,wxEXPAND|wxALL,FromDIP(3));
            auto* actions=new wxWrapSizer(wxHORIZONTAL);
            auto* calculate=new wxButton(&dialog,wxID_ANY,_L("Calculate actual variable sections"));calculate->SetName("entropy-sla-variable-calculate");
            actions->Add(calculate,0,wxALL,FromDIP(3));
            auto* cancel_calculation=new wxButton(&dialog,wxID_ANY,_L("Cancel variable calculation"));cancel_calculation->SetName("entropy-sla-variable-cancel");cancel_calculation->Enable(false);
            auto* layer=spin(actions,_L("Layer"),1,1,1,"entropy-sla-variable-layer",&dialog);layer->Enable(false);
            actions->Add(cancel_calculation,0,wxALL,FromDIP(3));
            layout->Add(actions,0,wxEXPAND|wxLEFT|wxRIGHT,FromDIP(3));
            auto* geometry_progress=new wxGauge(&dialog,wxID_ANY,100,wxDefaultPosition,FromDIP(wxSize(240,10)));geometry_progress->SetName("entropy-sla-variable-progress-gauge");geometry_progress->SetValue(0);
            layout->Add(geometry_progress,0,wxEXPAND|wxLEFT|wxRIGHT,FromDIP(6));
            auto* legend=new wxStaticText(&dialog,wxID_ANY,_L("Chart: cyan layer height, gold merged area, magenta selected Z. Preview: gold model, magenta support, green pad, cyan fill."));legend->Wrap(FromDIP(790));layout->Add(legend,0,wxALL,FromDIP(4));
            // Keep the real high-resolution chart and preview, but don't force
            // both on-screen above the export controls on a small monitor.
            auto* analysis_book=new wxNotebook(&dialog,wxID_ANY);analysis_book->SetName("entropy-sla-variable-visual-pages");
            auto* chart_page=new wxScrolledWindow(analysis_book,wxID_ANY,wxDefaultPosition,wxDefaultSize,wxHSCROLL|wxVSCROLL);
            chart_page->SetScrollRate(FromDIP(10),FromDIP(10));
            auto* chart_layout=new wxBoxSizer(wxVERTICAL);chart_page->SetSizer(chart_layout);
            auto* chart=new wxStaticBitmap(chart_page,wxID_ANY,wxNullBitmap);chart->SetName("entropy-sla-variable-chart");
            chart_layout->Add(chart,0,wxALL,FromDIP(4));analysis_book->AddPage(chart_page,_L("Layer height and area"),true);
            auto* preview_page=new wxScrolledWindow(analysis_book,wxID_ANY,wxDefaultPosition,wxDefaultSize,wxHSCROLL|wxVSCROLL);
            preview_page->SetScrollRate(FromDIP(10),FromDIP(10));
            auto* preview_layout=new wxBoxSizer(wxVERTICAL);preview_page->SetSizer(preview_layout);
            auto* preview=new wxStaticBitmap(preview_page,wxID_ANY,wxNullBitmap);preview->SetName("entropy-sla-variable-preview");
            preview_layout->Add(preview,0,wxALL,FromDIP(4));analysis_book->AddPage(preview_page,_L("Section and path preview"));
            auto* detail_page=new wxPanel(analysis_book,wxID_ANY);
            auto* detail_layout=new wxBoxSizer(wxVERTICAL);detail_page->SetSizer(detail_layout);
            auto* detail=new wxTextCtrl(detail_page,wxID_ANY,"",wxDefaultPosition,FromDIP(wxSize(460,110)),wxTE_MULTILINE|wxTE_READONLY);
            detail->SetName("entropy-sla-variable-detail");detail_layout->Add(detail,1,wxEXPAND|wxALL,FromDIP(6));
            analysis_book->AddPage(detail_page,_L("Detailed report"));analysis_book->SetMinSize(FromDIP(wxSize(460,210)));
            layout->Add(analysis_book,1,wxEXPAND|wxALL,FromDIP(5));
            auto* bottom=new wxWrapSizer(wxHORIZONTAL);
            auto* csv=new wxButton(&dialog,wxID_ANY,_L("Export variable layer CSV"));csv->SetName("entropy-sla-variable-csv");csv->Enable(false);
            auto* vector_save=new wxButton(&dialog,wxID_ANY,_L("Export vector analysis CSV"));vector_save->SetName("entropy-sla-variable-vector-csv");vector_save->Enable(false);
            auto* stack_save=new wxButton(&dialog,wxID_ANY,_L("Export all layers vector ZIP"));stack_save->SetName("entropy-sla-variable-vector-zip");stack_save->Enable(false);
            auto* process=new wxButton(&dialog,wxID_ANY,_L("Layer process profiles (offline)"));process->SetName("entropy-sla-variable-process");process->Enable(false);
            auto* scene_preview=new wxButton(&dialog,wxID_ANY,_L("3D physical layer preview"));scene_preview->SetName("entropy-sla-variable-3d");scene_preview->Enable(false);
            auto* offline_plan=new wxButton(&dialog,wxID_ANY,_L("Complete offline planning report"));offline_plan->SetName("entropy-sla-variable-offline-plan");offline_plan->Enable(false);
            bottom->Add(csv,0,wxALL,FromDIP(3));bottom->Add(vector_save,0,wxALL,FromDIP(3));bottom->Add(stack_save,0,wxALL,FromDIP(3));bottom->Add(process,0,wxALL,FromDIP(3));bottom->Add(scene_preview,0,wxALL,FromDIP(3));
            bottom->Add(new wxButton(&dialog,wxID_OK,_L("OK")),0,wxALL,FromDIP(3));layout->Add(bottom,0,wxEXPAND|wxALL,FromDIP(4));
            auto* work_stats=new wxButton(&dialog,wxID_ANY,_L("Offline work statistics"));work_stats->SetName("entropy-sla-variable-work-statistics");work_stats->Enable(false);
            auto* handoff=new wxButton(&dialog,wxID_ANY,_L("Original-slicer handoff ZIP"));handoff->SetName("entropy-sla-variable-handoff");handoff->Enable(false);
            auto* arc_draft=new wxButton(&dialog,wxID_ANY,_L("ARC offline scan draft ZIP"));arc_draft->SetName("entropy-sla-variable-arc-draft");arc_draft->Enable(false);
            auto* report_row=new wxWrapSizer(wxHORIZONTAL);report_row->Add(arc_draft,0,wxALL,FromDIP(4));report_row->Add(handoff,0,wxALL,FromDIP(4));report_row->Add(work_stats,0,wxALL,FromDIP(4));report_row->Add(offline_plan,0,wxALL,FromDIP(4));layout->Add(report_row,0,wxEXPAND);
            auto* status=new wxStaticText(&dialog,wxID_ANY,"");status->SetName("entropy-sla-variable-status");layout->Add(status,0,wxEXPAND|wxALL,FromDIP(4));
            dialog.SetSizer(layout);dialog.SetMinSize(FromDIP(wxSize(700,550)));dialog.CentreOnParent();
            std::optional<sla::VariableSLAStack> stack;std::optional<SLALaserVectorPlan> vectors;wxString profile_text,auxiliary_text,override_text,segment_text,travel_text,mechanism_text;
            auto numeric_text=[](double value){
                std::ostringstream out;out.imbue(std::locale::classic());out<<std::setprecision(15)<<value;return from_u8(out.str());
            };
            try{
                const auto& raw=workspace_plate->variable_sla_workspace();
                if(!raw.empty()){
                    const auto saved=sla::decode_variable_workspace(raw);const auto& l=saved.layers;const auto& v=saved.vectors;
                    minimum->ChangeValue(numeric_text(l.min_mm));maximum->ChangeValue(numeric_text(l.max_mm));
                    base->ChangeValue(numeric_text(l.base_mm));first->ChangeValue(numeric_text(l.first_mm));
                    quality->SetValue(int(std::lround(l.quality*100.)));adhesion->SetValue(int(l.adhesion_layers));smoothing->SetValue(int(l.smoothing_radius));keep->SetValue(l.keep_minimum);
                    wxString zone_text;
                    for(const auto& z:l.zones)zone_text+=numeric_text(z.bottom_mm)+","+numeric_text(z.top_mm)+","+numeric_text(z.height_mm)+"\n";
                    zones->ChangeValue(zone_text);
                    spacing->ChangeValue(numeric_text(v.spacing_mm));angle->ChangeValue(numeric_text(v.angle_degrees));
                    alternate->SetValue(v.alternate);fill_mode->SetSelection(v.concentric?1:v.grid?2:0);
                    angle->Enable(!v.concentric);alternate->Enable(!v.concentric&&!v.grid);
                    contour_passes->SetValue(int(v.contour_passes));contour_gap->ChangeValue(numeric_text(v.contour_gap_mm));contour_gap->Enable(v.contour_passes>1);
                    density->SetValue(int(std::lround(v.density_percent)));short_threshold->ChangeValue(numeric_text(v.short_threshold_mm));first_passes->SetValue(int(v.first_layer_passes));
                    profile_text=from_u8(saved.profiles);auxiliary_text=from_u8(saved.auxiliary);override_text=from_u8(saved.overrides);segment_text=from_u8(saved.segment_profiles);travel_text=from_u8(saved.travel_reference);mechanism_text=from_u8(saved.mechanism_reference);
                    status->SetLabel(_L("Saved laser analysis settings restored for this plate."));
                }
            }catch(const std::exception& e){status->SetLabel(_L("Could not restore plate laser analysis settings: ")+from_u8(e.what()));}

            struct VariableJob {
                std::atomic<bool> cancel{false},done{false};
                std::atomic<int> phase{int(sla::VariableSLAProgressPhase::Planning)};
                std::atomic<size_t> completed{0},total{0};
                std::thread worker;
                std::optional<sla::VariableSLAStack> result;
                std::string error;
            };
            std::shared_ptr<VariableJob> job;wxTimer job_timer;bool close_pending=false;
            auto request_cancel=[&]{
                if(job){
                    job->cancel.store(true,std::memory_order_release);
                    cancel_calculation->Enable(false);
                    status->SetLabel(_L("Canceling variable layer calculation..."));
                }
            };
            auto clear=[&]{
                request_cancel();stack.reset();vectors.reset();csv->Enable(false);vector_save->Enable(false);stack_save->Enable(false);process->Enable(false);scene_preview->Enable(false);offline_plan->Enable(false);work_stats->Enable(false);handoff->Enable(false);arc_draft->Enable(false);layer->Enable(false);
                chart->SetBitmap(wxNullBitmap);preview->SetBitmap(wxNullBitmap);chart_page->FitInside();preview_page->FitInside();detail->Clear();
                if(!job)status->SetLabel(_L("Recalculate actual variable sections after changing layer settings."));
            };
            auto inputs=[&]{
                sla::VariableSLAOptions o;
                if(!minimum->GetValue().ToDouble(&o.min_mm)||!maximum->GetValue().ToDouble(&o.max_mm)||
                   !base->GetValue().ToDouble(&o.base_mm)||!first->GetValue().ToDouble(&o.first_mm))
                    throw std::runtime_error("Invalid physical layer height.");
                o.quality=quality->GetValue()/100.;o.adhesion_layers=size_t(adhesion->GetValue());
                o.smoothing_radius=size_t(smoothing->GetValue());o.keep_minimum=keep->GetValue();
                std::istringstream lines(into_u8(zones->GetValue()));lines.imbue(std::locale::classic());
                std::string line;
                while(std::getline(lines,line)) {
                    if(line.find_first_not_of(" \t\r")==std::string::npos)continue;
                    std::replace(line.begin(),line.end(),',',' ');
                    std::istringstream entry(line);entry.imbue(std::locale::classic());sla::VariableSLAZone z;std::string extra;
                    if(!(entry>>z.bottom_mm>>z.top_mm>>z.height_mm)||(entry>>extra)||o.zones.size()>=100)
                        throw std::runtime_error("Invalid manual layer zone; expected three numeric values.");
                    o.zones.push_back(z);
                }
                return o;
            };
            auto vector_options=[&]{
                sla::VariableLaserOptions o;
                o.concentric=fill_mode->GetSelection()==1;o.grid=fill_mode->GetSelection()==2;
                o.alternate=!o.concentric&&!o.grid&&alternate->GetValue();o.density_percent=density->GetValue();
                o.contour_passes=size_t(contour_passes->GetValue());o.first_layer_passes=size_t(first_passes->GetValue());o.overrides=sla::parse_variable_overrides(into_u8(override_text));o.segment_profiles=sla::parse_variable_segment_profiles(into_u8(segment_text));o.travel_reference=sla::parse_variable_travel_reference(into_u8(travel_text));
                if(!spacing->GetValue().ToDouble(&o.spacing_mm)||(!o.concentric&&!angle->GetValue().ToDouble(&o.angle_degrees))||
                   (o.contour_passes>1&&!contour_gap->GetValue().ToDouble(&o.contour_gap_mm))||!short_threshold->GetValue().ToDouble(&o.short_threshold_mm))
                    throw std::runtime_error("Invalid variable vector geometry settings.");
                return o;
            };
            auto refresh=[&]{
                vectors.reset();vector_save->Enable(false);stack_save->Enable(false);process->Enable(false);scene_preview->Enable(false);offline_plan->Enable(false);work_stats->Enable(false);handoff->Enable(false);arc_draft->Enable(false);
                if(!stack||!current())return;
                try{
                    const size_t idx=size_t(layer->GetValue()-1);
                    if(idx>=stack->sections.size())return;
                    const auto& row=stack->sections[idx];const auto& slab=stack->schedule.layers[idx];
                    const auto& all=stack->schedule.layers;
                    constexpr int cw=720,ch=105;
                    wxBitmap plot(cw,ch,24);
                    {wxMemoryDC dc(plot);dc.SetBackground(wxBrush(wxColour(20,28,39)));dc.Clear();
                     const auto x=[&](double z){return 12+int(std::lround((cw-24)*z/stack->schedule.total_height_mm));};
                     const auto y=[&](double t){return ch-12-int(std::lround((ch-24)*std::min(.15,t)/.15));};
                     const auto ay=[&](double a){return ch-12-int(std::lround((ch-24)*a/std::max(1.e-9,stack->peak_area_mm2)));};
                     for(size_t i=0;i<all.size();++i) {
                         const auto& v=all[i];
                         dc.SetPen(wxPen(wxColour(56,216,237),1));dc.DrawLine(x(v.bottom_mm),y(v.height_mm),x(v.top_mm),y(v.height_mm));
                         dc.SetPen(wxPen(wxColour(255,190,60),1));dc.DrawLine(x(v.bottom_mm),ay(stack->sections[i].merged_area_mm2),x(v.top_mm),ay(stack->sections[i].merged_area_mm2));
                         if(i+1<all.size()){dc.SetPen(wxPen(wxColour(56,216,237),1));dc.DrawLine(x(v.top_mm),y(v.height_mm),x(v.top_mm),y(all[i+1].height_mm));}
                     }
                     dc.SetPen(wxPen(wxColour(238,94,212),2));dc.DrawLine(x(slab.sample_mm),4,x(slab.sample_mm),ch-4);dc.SelectObject(wxNullBitmap);}
                    chart->SetBitmap(plot);chart_page->FitInside();
                    auto vector=sla::variable_laser_layer(*stack,idx,vector_options());
                    constexpr int pw=720,ph=230;wxBitmap geometry(pw,ph,24);
                    {wxMemoryDC dc(geometry);dc.SetBackground(wxBrush(wxColour(20,28,39)));dc.Clear();
                     double lx=std::numeric_limits<double>::infinity(),ly=lx,hx=-lx,hy=-lx;
                     for(const auto& p:row.merged)for(const auto& v:p.contour.points){
                         const double x=unscaled<double>(v.x()),y=unscaled<double>(v.y());lx=std::min(lx,x);ly=std::min(ly,y);hx=std::max(hx,x);hy=std::max(hy,y);
                     }
                     if(std::isfinite(lx)&&hx>=lx&&hy>=ly) {
                         const double scale=std::min((pw-24.)/std::max(hx-lx,1.e-6),(ph-24.)/std::max(hy-ly,1.e-6));
                         auto point=[&](double x,double y){return wxPoint(int(std::lround(pw*.5+(x-(lx+hx)*.5)*scale)),int(std::lround(ph*.5-(y-(ly+hy)*.5)*scale)));};
                         for(size_t k=0;k<vector.hatches.size();++k){const auto& v=vector.hatches[k];
                             dc.SetPen(wxPen(vector.is_short_fill(v)?wxColour(255,115,80):vector.grid&&k>=vector.grid_primary_segments?wxColour(176,100,255):wxColour(56,216,237),1));
                             dc.DrawLine(point(v.start.x(),v.start.y()),point(v.end.x(),v.end.y()));}
                         dc.SetPen(wxPen(wxColour(255,180,55),1));for(const auto& v:vector.contours)dc.DrawLine(point(v.start.x(),v.start.y()),point(v.end.x(),v.end.y()));
                         auto draw=[&](const ExPolygons& sections,const wxColour& color){
                             dc.SetPen(wxPen(color,1));auto loop=[&](const Polygon& p){for(size_t i=0;i<p.points.size();++i){
                                 const auto& a=p.points[i];const auto& b=p.points[(i+1)%p.points.size()];dc.DrawLine(point(unscaled<double>(a.x()),unscaled<double>(a.y())),point(unscaled<double>(b.x()),unscaled<double>(b.y())));}};
                             for(const auto& p:sections){loop(p.contour);for(const auto& hole:p.holes)loop(hole);}
                         };
                         draw(row.pad,wxColour(112,191,112));draw(row.support,wxColour(238,94,212));draw(row.model,wxColour(255,205,65));
                     }dc.SelectObject(wxNullBitmap);}
                    preview->SetBitmap(geometry);preview_page->FitInside();
                    detail->SetValue(_L("Variable geometry layers")+wxString::Format(": %llu | Z %.3f mm\n",static_cast<unsigned long long>(all.size()),stack->schedule.total_height_mm)+
                        _L("Selected physical layer")+wxString::Format(": %llu | %.3f – %.3f mm | %.3f mm\n",static_cast<unsigned long long>(idx+1),slab.bottom_mm,slab.top_mm,slab.height_mm)+
                        _L("Model / support / pad / merged area")+wxString::Format(": %.3f / %.3f / %.3f / %.3f mm²\n",row.model_area_mm2,row.support_area_mm2,row.pad_area_mm2,row.merged_area_mm2)+
                        _L("Merged geometry volume / peak area")+wxString::Format(": %.3f mm³ / %.3f mm²\n",stack->merged_volume_mm3,stack->peak_area_mm2)+
                        _L("Hatch segments")+wxString::Format(": %llu, %.3f mm",static_cast<unsigned long long>(vector.hatches.size()),vector.hatch_length_mm));
                    vectors=std::move(vector);vector_save->Enable(true);stack_save->Enable(true);process->Enable(true);scene_preview->Enable(true);offline_plan->Enable(true);work_stats->Enable(true);handoff->Enable(true);arc_draft->Enable(true);status->SetLabel(_L("Variable layer geometry ready. Not a printer job."));dialog.Layout();
                }catch(const std::exception& e){preview->SetBitmap(wxNullBitmap);detail->SetValue(from_u8(e.what()));dialog.Layout();}
            };

            auto display_failure=[&](const std::string& error){
                detail->SetValue(error=="Variable SLA geometry exceeds the triangle budget."?_L("Variable layer planning exceeds the triangle budget. No geometry was simplified."):
                    error=="Variable SLA mesh-layer work budget exceeded."?_L("Variable layer exact sectioning exceeds the triangle-layer budget. Fixed LCD data is unchanged."):
                    error=="Variable SLA geometry exceeds the layer budget."?_L("Variable layer exact sectioning exceeds the layer count budget."):from_u8(error));dialog.Layout();
            };
            job_timer.Bind(wxEVT_TIMER,[&](wxTimerEvent&){
                if(!job){job_timer.Stop();return;}
                if(!current())request_cancel();
                if(!job->done.load(std::memory_order_acquire)){
                    if(job->cancel.load(std::memory_order_acquire)){status->SetLabel(_L("Canceling variable layer calculation..."));return;}
                    const auto phase=static_cast<sla::VariableSLAProgressPhase>(job->phase.load(std::memory_order_acquire));
                    const auto count=job->total.load(std::memory_order_relaxed),n=std::min(count,job->completed.load(std::memory_order_relaxed));
                    wxString label=phase==sla::VariableSLAProgressPhase::Planning?_L("Planning physical Z layers"):
                        phase==sla::VariableSLAProgressPhase::Objects?_L("Slicing actual model and support objects"):
                        phase==sla::VariableSLAProgressPhase::CrossSupports?_L("Slicing actual cross-model supports"):
                        phase==sla::VariableSLAProgressPhase::Merge?_L("Merging actual layer sections"):_L("Finalizing variable layer analysis");
                    geometry_progress->SetValue(count?int(n*100/count):0);
                    status->SetLabel(label+wxString::Format(": %llu / %llu",static_cast<unsigned long long>(n),static_cast<unsigned long long>(count)));return;
                }
                auto finished=std::move(job);
                if(finished->worker.joinable())finished->worker.join();
                job_timer.Stop();calculate->Enable(true);cancel_calculation->Enable(false);
                if(close_pending){dialog.EndModal(wxID_OK);return;}
                if(finished->cancel.load(std::memory_order_acquire)||!current()){
                    geometry_progress->SetValue(0);status->SetLabel(_L("Variable layer calculation canceled. Previous LCD result unchanged."));return;
                }
                if(!finished->error.empty()||!finished->result){
                    geometry_progress->SetValue(0);display_failure(finished->error.empty()?"Variable SLA worker did not return geometry.":finished->error);return;
                }
                auto result=std::move(*finished->result);
                if(result.sections.empty()||result.sections.size()>size_t(std::numeric_limits<int>::max())){
                    display_failure("Invalid variable geometry layer count.");return;
                }
                const auto first_valid=std::find_if(result.sections.begin(),result.sections.end(),[](const auto& row){return row.merged_area_mm2>0.;});
                const auto selected=int(std::distance(result.sections.begin(),first_valid))+1;
                stack=std::move(result);layer->SetRange(1,int(stack->sections.size()));layer->SetValue(selected);layer->Enable(true);csv->Enable(true);
                geometry_progress->SetValue(100);refresh();
            });
            calculate->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){
                if(job)return;
                clear();try{
                    if(!current())throw std::runtime_error("SLA geometry changed; reopen after slicing.");
                    const auto options=inputs();
                    status->SetLabel(_L("Capturing current plate geometry snapshot"));
                    // Capture while native print is idle on the UI thread.
                    // Actual layer planning, slicing and unions use only owned
                    // data in the independent worker, never a live Print.
                    auto snapshot=m_plater->sla_print().capture_variable_sla_geometry();
                    auto state=std::make_shared<VariableJob>();
                    job=state;calculate->Enable(false);cancel_calculation->Enable(true);geometry_progress->SetValue(0);
                    state->worker=std::thread([state,snapshot=std::move(snapshot),options]() mutable {
                        try{
                            sla::VariableSLAAnalysisControl control;
                            control.cancel=[state]{
                                if(state->cancel.load(std::memory_order_acquire))throw SlicingError("Variable SLA calculation canceled.");
                            };
                            control.progress=[state](sla::VariableSLAProgressPhase phase,size_t done,size_t total){
                                state->total.store(total,std::memory_order_relaxed);state->completed.store(done,std::memory_order_relaxed);
                                state->phase.store(int(phase),std::memory_order_release);
                            };
                            state->result=sla::variable_sla_sections_from_snapshot(snapshot,options,control);
                        }catch(const std::exception& e){state->error=e.what();}catch(...){state->error="Unknown variable SLA worker failure.";}
                        state->done.store(true,std::memory_order_release);
                    });
                    status->SetLabel(_L("Planning physical Z layers"));job_timer.Start(50);
                }catch(const std::exception& e){
                    if(job){job->cancel.store(true,std::memory_order_release);if(job->worker.joinable())job->worker.join();job.reset();}
                    job_timer.Stop();calculate->Enable(true);cancel_calculation->Enable(false);display_failure(e.what());
                }
            });
            cancel_calculation->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){request_cancel();});
            auto stale=[&](wxCommandEvent&){clear();dialog.Layout();};
            for(auto* c:{minimum,maximum,base,first,zones})c->Bind(wxEVT_TEXT,stale);
            for(auto* c:{quality,adhesion,smoothing}){c->Bind(wxEVT_TEXT,stale);c->Bind(wxEVT_SPINCTRL,[&](wxSpinEvent&){clear();dialog.Layout();});}
            keep->Bind(wxEVT_CHECKBOX,stale);
            layer->Bind(wxEVT_SPINCTRL,[&](wxSpinEvent&){refresh();});
            layer->Bind(wxEVT_TEXT,[&](wxCommandEvent&){if(stack&&layer->IsEnabled())refresh();});
            spacing->Bind(wxEVT_TEXT,[&](wxCommandEvent&){vectors.reset();vector_save->Enable(false);refresh();});
            angle->Bind(wxEVT_TEXT,[&](wxCommandEvent&){vectors.reset();vector_save->Enable(false);refresh();});
            alternate->Bind(wxEVT_CHECKBOX,[&](wxCommandEvent&){refresh();});
            fill_mode->Bind(wxEVT_CHOICE,[&](wxCommandEvent&){angle->Enable(fill_mode->GetSelection()!=1);alternate->Enable(fill_mode->GetSelection()==0);refresh();});
            for(auto* c:{contour_passes,density,first_passes}){
                c->Bind(wxEVT_SPINCTRL,[&](wxSpinEvent&){contour_gap->Enable(contour_passes->GetValue()>1);refresh();});
                c->Bind(wxEVT_TEXT,[&](wxCommandEvent&){contour_gap->Enable(contour_passes->GetValue()>1);refresh();});
            }
            contour_gap->Bind(wxEVT_TEXT,[&](wxCommandEvent&){refresh();});short_threshold->Bind(wxEVT_TEXT,[&](wxCommandEvent&){refresh();});
            auto save_geometry=[&](bool vector){
                if(!stack||!current()||(vector&&!vectors))return;
                std::string destination;wxString smoke,requested,model;
                const char* env=vector?"ENTROPY_WORKSPACE_SMOKE_VARIABLE_VECTOR":"ENTROPY_WORKSPACE_SMOKE_VARIABLE_CSV";
                const char* name=vector?"workspace-variable-vectors.csv":"workspace-variable-layers.csv";
                if(wxGetEnv("ENTROPY_WORKSPACE_GUI_SMOKE",&smoke)&&smoke=="1"&&wxGetEnv(env,&requested)&&wxGetEnv("ENTROPY_WORKSPACE_SMOKE_MODEL",&model)){
                    wxUnsetEnv(env);const auto path=into_path(requested);
                    if(path.parent_path()==into_path(model).parent_path()&&path.filename()==name)destination=into_u8(requested);
                }
                if(destination.empty()){
                    wxFileDialog file(&dialog,_L("Export variable layer CSV"),"",from_u8(name),"CSV (*.csv)|*.csv",wxFD_SAVE|wxFD_OVERWRITE_PROMPT);
                    if(file.ShowModal()!=wxID_OK)return;destination=into_u8(file.GetPath());
                }
                const auto target=into_path(from_u8(destination));const auto temp=target.parent_path()/boost::filesystem::unique_path("sla-variable-%%%%-%%%%.tmp");
                try{const auto bytes=vector?vectors->csv():stack->csv();
                    std::ofstream out(std::filesystem::u8path(temp.string()),std::ios::binary|std::ios::trunc);out.write(bytes.data(),std::streamsize(bytes.size()));out.close();
                    if(!out)throw std::runtime_error("Cannot write variable geometry CSV.");
                    const auto error=Slic3r::rename_file(temp.string(),destination);if(error)throw std::runtime_error(error.message());
                    status->SetLabel(_L("Variable geometry CSV saved. Not a printer job."));
                }catch(const std::exception& e){boost::system::error_code ignored;boost::filesystem::remove(temp,ignored);status->SetLabel(from_u8(e.what()));}
            };
            csv->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){save_geometry(false);});
            vector_save->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){save_geometry(true);});
            stack_save->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){
                if(!stack||!vectors||!current())return;
                std::string destination;bool smoke_mode=false;wxString smoke,requested,model;
                if(wxGetEnv("ENTROPY_WORKSPACE_GUI_SMOKE",&smoke)&&smoke=="1"&&wxGetEnv("ENTROPY_WORKSPACE_SMOKE_VARIABLE_ZIP",&requested)&&wxGetEnv("ENTROPY_WORKSPACE_SMOKE_MODEL",&model)){
                    wxUnsetEnv("ENTROPY_WORKSPACE_SMOKE_VARIABLE_ZIP");const auto path=into_path(requested);
                    if(path.parent_path()==into_path(model).parent_path()&&path.filename()=="workspace-variable-vector-stack.zip"){destination=into_u8(requested);smoke_mode=true;}
                }
                if(destination.empty()){wxFileDialog file(&dialog,_L("Export all layers vector ZIP"),"","sla-variable-vector-analysis.zip","ZIP (*.zip)|*.zip",wxFD_SAVE|wxFD_OVERWRITE_PROMPT);
                    if(file.ShowModal()!=wxID_OK)return;destination=into_u8(file.GetPath());}
                const auto target=into_path(from_u8(destination));const auto temp=target.parent_path()/boost::filesystem::unique_path("sla-variable-%%%%-%%%%.tmp");
                try{
                    const auto o=vector_options();SLALaserVectorStackSummary result;
                    {Zipper zip(temp.string(),Zipper::NO_COMPRESSION);
                     if(smoke_mode)result=sla::export_variable_laser_stack(*stack,zip,o);
                     else{wxProgressDialog progress(_L("Export all layers vector ZIP"),_L("Calculating actual vector geometry..."),100,&dialog,wxPD_AUTO_HIDE|wxPD_CAN_ABORT|wxPD_APP_MODAL);
                         result=sla::export_variable_laser_stack(*stack,zip,o,[&](size_t i,size_t total){return current()&&progress.Update(int(100*i/total));});}
                     if(result.complete)zip.finalize();}
                    if(!result.complete||!current()){boost::system::error_code ignored;boost::filesystem::remove(temp,ignored);status->SetLabel(_L("Export canceled."));return;}
                    const auto error=Slic3r::rename_file(temp.string(),destination);if(error)throw std::runtime_error(error.message());
                    status->SetLabel(_L("Complete vector analysis ZIP saved. Not a printer job."));
                }catch(const std::exception& e){boost::system::error_code ignored;boost::filesystem::remove(temp,ignored);status->SetLabel(from_u8(e.what()));}
            });


            scene_preview->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){
                if(!stack||!vectors||!current())return;
                try {
                    const auto bounds=sla::variable_preview_bounds(*stack);
                    const auto vo=vector_options();
                    const auto profiles=sla::parse_variable_process_profiles(into_u8(profile_text));
                    wxDialog viewer(&dialog,wxID_ANY,_L("3D physical layer preview"),wxDefaultPosition,FromDIP(wxSize(840,660)),wxDEFAULT_DIALOG_STYLE|wxRESIZE_BORDER);
                    viewer.SetName("entropy-sla-variable-3d-dialog");
                    auto* layout3d=new wxBoxSizer(wxVERTICAL);
                    auto* guide=new wxStaticText(&viewer,wxID_ANY,_L("Actual section slabs and neutral path geometry. Orbit by dragging, zoom with the wheel; playback shows geometric order, not device movement or timing."));
                    guide->Wrap(FromDIP(790));layout3d->Add(guide,0,wxEXPAND|wxALL,FromDIP(6));
                    auto* top=new wxBoxSizer(wxHORIZONTAL);
                    top->Add(new wxStaticText(&viewer,wxID_ANY,_L("Layer")),0,wxALIGN_CENTER_VERTICAL|wxALL,FromDIP(3));
                    auto* index=new wxSpinCtrl(&viewer,wxID_ANY,wxString::Format("%d",layer->GetValue()),wxDefaultPosition,FromDIP(wxSize(82,-1)),wxSP_ARROW_KEYS,1,int(stack->sections.size()),layer->GetValue());
                    index->SetName("entropy-sla-variable-3d-layer");top->Add(index,0,wxALL,FromDIP(3));
                    auto* history=new wxCheckBox(&viewer,wxID_ANY,_L("Show sampled history"));history->SetValue(true);history->SetName("entropy-sla-variable-3d-history");top->Add(history,0,wxALIGN_CENTER_VERTICAL|wxALL,FromDIP(3));
                    auto* sample=new wxSpinCtrl(&viewer,wxID_ANY,"30",wxDefaultPosition,FromDIP(wxSize(70,-1)),wxSP_ARROW_KEYS,1,100,30);
                    sample->SetName("entropy-sla-variable-3d-samples");top->Add(sample,0,wxALL,FromDIP(3));
                    wxArrayString choices;choices.Add(_L("Component colors"));choices.Add(_L("Layer height"));choices.Add(_L("Reference exposure (uncalibrated)"));choices.Add(_L("Reference fill power (uncalibrated)"));choices.Add(_L("Reference fill speed (uncalibrated)"));
                    auto* colors=new wxChoice(&viewer,wxID_ANY,wxDefaultPosition,FromDIP(wxSize(220,-1)),choices);colors->SetSelection(0);colors->SetName("entropy-sla-variable-3d-colors");top->Add(colors,0,wxALL,FromDIP(3));
                    auto* reset_view=new wxButton(&viewer,wxID_ANY,_L("Reset view"));top->Add(reset_view,0,wxALL,FromDIP(3));
                    auto* show_travel=new wxCheckBox(&viewer,wxID_ANY,_L("Show neutral travel"));show_travel->SetName("entropy-sla-variable-3d-travel");top->Add(show_travel,0,wxALIGN_CENTER_VERTICAL|wxALL,FromDIP(3));
                    layout3d->Add(top,0,wxEXPAND|wxALL,FromDIP(4));
                    constexpr int width=780,height=400;
                    auto* bitmap=new wxStaticBitmap(&viewer,wxID_ANY,wxNullBitmap,wxDefaultPosition,FromDIP(wxSize(width,height)));
                    bitmap->SetName("entropy-sla-variable-3d-bitmap");layout3d->Add(bitmap,0,wxALIGN_CENTER|wxALL,FromDIP(6));
                    auto* playback=new wxBoxSizer(wxHORIZONTAL);
                    auto* play=new wxButton(&viewer,wxID_ANY,_L("Play paths"));play->SetName("entropy-sla-variable-3d-play");playback->Add(play,0,wxALL,FromDIP(3));
                    auto* slider=new wxSlider(&viewer,wxID_ANY,1000,0,1000,wxDefaultPosition,FromDIP(wxSize(650,-1)));slider->SetName("entropy-sla-variable-3d-progress");
                    playback->Add(slider,1,wxEXPAND|wxALL,FromDIP(4));layout3d->Add(playback,0,wxEXPAND|wxALL,FromDIP(3));
                    auto* note=new wxTextCtrl(&viewer,wxID_ANY,"",wxDefaultPosition,FromDIP(wxSize(780,65)),wxTE_MULTILINE|wxTE_READONLY);
                    note->SetName("entropy-sla-variable-3d-status");layout3d->Add(note,1,wxEXPAND|wxALL,FromDIP(5));
                    layout3d->Add(new wxButton(&viewer,wxID_OK,_L("OK")),0,wxALL|wxALIGN_RIGHT,FromDIP(5));
                    viewer.SetSizer(layout3d);viewer.CentreOnParent();
                    std::optional<sla::VariablePreviewScene> scene;
                    double yaw=.70,pitch=.57,zoom=1.;
                    bool dragging=false;wxPoint last;
                    wxTimer animation;
                    const auto center=(bounds.low+bounds.high)*.5;
                    const double extent=std::max(.001,(bounds.high-bounds.low).norm());
                    auto paint=[&]{
                        if(!scene)return;
                        try{
                            const double cy=std::cos(yaw),sy=std::sin(yaw),cp=std::cos(pitch),sp=std::sin(pitch);
                            const double scale=std::min(width-35.,height-35.)/extent*zoom;
                            auto project=[&](const Vec3d& v){
                                const Vec3d q=v-center;double x=cy*q.x()-sy*q.y(),y=sy*q.x()+cy*q.y();
                                return Vec3d(width*.5+x*scale,height*.5-(sp*y+cp*q.z())*scale,cp*y-sp*q.z());
                            };
                            auto pixel=[](const Vec3d& p){return wxPoint(int(std::lround(p.x())),int(std::lround(p.y())));};
                            wxBitmap image(width,height,24);
                            {wxMemoryDC dc(image);dc.SetBackground(wxBrush(wxColour(20,28,39)));dc.Clear();
                             struct Face{std::array<Vec3d,3> p;double depth;size_t i;};
                             std::vector<Face> faces;faces.reserve(scene->triangles.size());
                             double scalar_min=std::numeric_limits<double>::infinity(),scalar_max=-scalar_min;
                             for(size_t i=0;i<scene->triangles.size();++i){
                                 const auto& t=scene->triangles[i];
                                 auto a=project(t.points[0]),b=project(t.points[1]),c=project(t.points[2]);
                                 faces.push_back({{a,b,c},(a.z()+b.z()+c.z())/3.,i});
                                 if(t.scalar){scalar_min=std::min(scalar_min,*t.scalar);scalar_max=std::max(scalar_max,*t.scalar);}
                             }
                             if(colors->GetSelection()==3||colors->GetSelection()==4)for(const auto& path:scene->paths){
                                 const auto& value=colors->GetSelection()==3?path.power_reference:path.speed_reference;
                                 if(value){scalar_min=std::min(scalar_min,*value);scalar_max=std::max(scalar_max,*value);}
                             }
                             std::stable_sort(faces.begin(),faces.end(),[](const auto& a,const auto& b){return a.depth>b.depth;});
                             dc.SetPen(*wxTRANSPARENT_PEN);
                             const Vec3d light(-.35,.25,.9);
                             auto tint=[&](const sla::VariablePreviewTriangle& t){
                                 std::array<double,3> rgb{};
                                 if(colors->GetSelection()==0){
                                     if(t.role==sla::VariablePreviewRole::Model)rgb={255.,195.,65.};
                                     else if(t.role==sla::VariablePreviewRole::Support)rgb={230.,85.,204.};
                                     else rgb={95.,200.,115.};
                                 }else if(!t.scalar)rgb={125.,135.,145.};
                                 else{const double k=scalar_max>scalar_min?std::clamp((*t.scalar-scalar_min)/(scalar_max-scalar_min),0.,1.):.5;
                                     rgb={60.+190.*k,185.-75.*k,245.-180.*k};}
                                 const Vec3d n=(t.points[1]-t.points[0]).cross(t.points[2]-t.points[0]);
                                 const double norm=n.norm();const double shade=(t.historical?.72:1.)*(.78+(norm>1.e-9?.22*std::abs(n.dot(light)/norm/light.norm()):0.));
                                 return wxColour(int(std::clamp(rgb[0]*shade,0.,255.)),int(std::clamp(rgb[1]*shade,0.,255.)),int(std::clamp(rgb[2]*shade,0.,255.)));
                             };
                             for(const auto& f:faces){const wxPoint points[3]{pixel(f.p[0]),pixel(f.p[1]),pixel(f.p[2])};dc.SetBrush(wxBrush(tint(scene->triangles[f.i])));dc.DrawPolygon(3,points);}
                             const size_t visible=sla::variable_preview_visible_paths(scene->paths.size(),slider->GetValue());
                             if(show_travel->GetValue()){
                                 dc.SetPen(wxPen(wxColour(205,210,225),1,wxPENSTYLE_SHORT_DASH));
                                 for(const auto& travel:scene->travel)if(travel.after_scan<visible)dc.DrawLine(pixel(project(travel.a)),pixel(project(travel.b)));
                             }
                             for(size_t i=0;i<visible;++i){const auto& path=scene->paths[i];
                                 wxColour c=path.role==sla::VariablePreviewRole::Contour?wxColour(255,205,65):
                                     path.role==sla::VariablePreviewRole::CrossFill?wxColour(180,115,255):
                                     path.role==sla::VariablePreviewRole::ShortFill?wxColour(255,115,80):wxColour(56,216,237);
                                 if(colors->GetSelection()==3||colors->GetSelection()==4){
                                     const auto& value=colors->GetSelection()==3?path.power_reference:path.speed_reference;
                                     if(!value)c=wxColour(125,135,145);
                                     else{const double k=scalar_max>scalar_min?std::clamp((*value-scalar_min)/(scalar_max-scalar_min),0.,1.):.5;
                                         c=wxColour(int(60.+190.*k),int(185.-75.*k),int(245.-180.*k));}
                                 }
                                 dc.SetPen(wxPen(c,1));dc.DrawLine(pixel(project(path.a)),pixel(project(path.b)));
                             } dc.SelectObject(wxNullBitmap);}
                            bitmap->SetBitmap(image);
                            note->SetValue(_L("Displayed physical layers")+wxString::Format(": %llu / %llu | Z %.3f mm\n",static_cast<unsigned long long>(scene->displayed_layers.size()),static_cast<unsigned long long>(scene->history_total+1),scene->z_mm)+
                                _L("Visible neutral path segments")+wxString::Format(": %llu / %llu",static_cast<unsigned long long>(sla::variable_preview_visible_paths(scene->paths.size(),slider->GetValue())),static_cast<unsigned long long>(scene->paths.size()))+
                                "\n"+_L("Visible neutral travel gaps")+wxString::Format(": %llu / %llu",static_cast<unsigned long long>(show_travel->GetValue()?std::count_if(scene->travel.begin(),scene->travel.end(),[&](const auto& g){return g.after_scan<sla::variable_preview_visible_paths(scene->paths.size(),slider->GetValue());}):0),static_cast<unsigned long long>(scene->travel.size()))+
                                (colors->GetSelection()>=2?"\n"+_L("Gray means no explicit reference profile. No calibrated process is inferred."):wxString()));
                        }catch(const std::exception& e){bitmap->SetBitmap(wxNullBitmap);note->SetValue(from_u8(e.what()));}
                    };
                    auto rebuild=[&]{
                        animation.Stop();play->SetLabel(_L("Play paths"));
                        try{
                            if(!current())throw std::runtime_error("Variable geometry changed; reopen the analysis.");
                            scene=sla::variable_preview_scene(*stack,size_t(index->GetValue()-1),vo,history->GetValue(),size_t(sample->GetValue()),
                                sla::VariablePreviewColor(colors->GetSelection()),profiles,120000);
                            paint();
                        }catch(const std::exception& e){scene.reset();bitmap->SetBitmap(wxNullBitmap);note->SetValue(from_u8(e.what()));}
                    };
                    index->Bind(wxEVT_SPINCTRL,[&](wxSpinEvent&){rebuild();});
                    index->Bind(wxEVT_TEXT,[&](wxCommandEvent&){rebuild();});
                    sample->Bind(wxEVT_SPINCTRL,[&](wxSpinEvent&){rebuild();});
                    history->Bind(wxEVT_CHECKBOX,[&](wxCommandEvent&){rebuild();});colors->Bind(wxEVT_CHOICE,[&](wxCommandEvent&){rebuild();});
                    show_travel->Bind(wxEVT_CHECKBOX,[&](wxCommandEvent&){paint();});
                    slider->Bind(wxEVT_SLIDER,[&](wxCommandEvent&){animation.Stop();play->SetLabel(_L("Play paths"));paint();});
                    animation.Bind(wxEVT_TIMER,[&](wxTimerEvent&){
                        const int next=std::min(1000,slider->GetValue()+20);slider->SetValue(next);paint();
                        if(next==1000){animation.Stop();play->SetLabel(_L("Play paths"));}
                    });
                    play->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){
                        if(animation.IsRunning()){animation.Stop();play->SetLabel(_L("Play paths"));return;}
                        if(!scene)return;if(slider->GetValue()>=1000)slider->SetValue(0);paint();
                        play->SetLabel(_L("Pause paths"));animation.Start(50);
                    });
                    bitmap->Bind(wxEVT_LEFT_DOWN,[&](wxMouseEvent& e){dragging=true;last=e.GetPosition();if(!bitmap->HasCapture())bitmap->CaptureMouse();});
                    bitmap->Bind(wxEVT_MOTION,[&](wxMouseEvent& e){
                        if(!dragging)return;const auto now=e.GetPosition();yaw+=(now.x-last.x)*.012;pitch=std::clamp(pitch+(now.y-last.y)*.012,-1.45,1.45);last=now;paint();
                    });
                    bitmap->Bind(wxEVT_LEFT_UP,[&](wxMouseEvent&){dragging=false;if(bitmap->HasCapture())bitmap->ReleaseMouse();});
                    bitmap->Bind(wxEVT_MOUSE_CAPTURE_LOST,[&](wxMouseCaptureLostEvent&){dragging=false;});
                    bitmap->Bind(wxEVT_MOUSEWHEEL,[&](wxMouseEvent& e){zoom=std::clamp(zoom*std::pow(1.12,e.GetWheelRotation()/120.),.3,5.);paint();});
                    reset_view->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){yaw=.70;pitch=.57;zoom=1.;paint();});
                    rebuild();resin_ui::show_dialog(viewer);animation.Stop();if(bitmap->HasCapture())bitmap->ReleaseMouse();
                }catch(const std::exception& e){status->SetLabel(from_u8(e.what()));}
            });
            process->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){
                if(!stack||!vectors||!current())return;
                wxDialog profiles(&dialog,wxID_ANY,_L("Layer process profiles (offline)"),wxDefaultPosition,FromDIP(wxSize(860,700)),wxDEFAULT_DIALOG_STYLE|wxRESIZE_BORDER);
                profiles.SetName("entropy-sla-variable-process-dialog");
                auto* panel=new wxBoxSizer(wxVERTICAL);
                auto* instructions=new wxStaticText(&profiles,wxID_ANY,_L("Enter only your own validated reference values: A (adhesion) or N (normal), actual thickness mm, exposure seconds, fill power %, fill speed mm/s, contour power %, contour speed mm/s. One row per role and exact thickness. Blank stays missing; zero power stays zero. This is offline planning metadata, never a device job."));
                instructions->Wrap(FromDIP(770));panel->Add(instructions,0,wxEXPAND|wxALL,FromDIP(8));
                auto* input=new wxTextCtrl(&profiles,wxID_ANY,profile_text,wxDefaultPosition,FromDIP(wxSize(770,120)),wxTE_MULTILINE);
                input->SetName("entropy-sla-variable-process-input");panel->Add(input,0,wxEXPAND|wxALL,FromDIP(6));
                auto* range_help=new wxStaticText(&profiles,wxID_ANY,_L("Physical layer overrides: first, last (inclusive, one-based), passes (1–100), exposure s, fill power %, fill speed mm/s, contour power %, contour speed mm/s. '-' inherits the exact role/thickness entry or stays unknown. Ranges may not overlap or exceed actual layers."));
                range_help->Wrap(FromDIP(800));panel->Add(range_help,0,wxEXPAND|wxLEFT|wxRIGHT,FromDIP(6));
                auto* overrides=new wxTextCtrl(&profiles,wxID_ANY,override_text,wxDefaultPosition,FromDIP(wxSize(790,80)),wxTE_MULTILINE);
                overrides->SetName("entropy-sla-variable-process-overrides");panel->Add(overrides,0,wxEXPAND|wxALL,FromDIP(6));
                auto* segment_help=new wxStaticText(&profiles,wxID_ANY,_L("Segment class references (positive threshold enables; zero disables and preserves references): A or N, short power %, short speed mm/s, regular power %, regular speed mm/s. Short is strictly below threshold; equal or greater is regular. '-' inherits the resolved layer reference or remains unknown."));
                segment_help->Wrap(FromDIP(810));panel->Add(segment_help,0,wxEXPAND|wxLEFT|wxRIGHT,FromDIP(6));
                auto* segment_input=new wxTextCtrl(&profiles,wxID_ANY,segment_text,wxDefaultPosition,FromDIP(wxSize(790,66)),wxTE_MULTILINE);
                segment_input->SetName("entropy-sla-variable-process-segments");panel->Add(segment_input,0,wxEXPAND|wxALL,FromDIP(5));
                auto* row=new wxBoxSizer(wxHORIZONTAL);
                auto* review=new wxButton(&profiles,wxID_ANY,_L("Review actual layer profiles"));review->SetName("entropy-sla-variable-process-review");
                row->Add(review,0,wxALL,FromDIP(3));
                auto* load_profile=new wxButton(&profiles,wxID_ANY,_L("Load reference profile CSV"));row->Add(load_profile,0,wxALL,FromDIP(3));
                auto* save_profile=new wxButton(&profiles,wxID_ANY,_L("Save reference profile CSV"));row->Add(save_profile,0,wxALL,FromDIP(3));
                panel->Add(row,0,wxEXPAND|wxALL,FromDIP(3));
                auto* summary=new wxTextCtrl(&profiles,wxID_ANY,"",wxDefaultPosition,FromDIP(wxSize(770,250)),wxTE_MULTILINE|wxTE_READONLY);
                summary->SetName("entropy-sla-variable-process-summary");panel->Add(summary,1,wxEXPAND|wxALL,FromDIP(6));
                auto* footer=new wxBoxSizer(wxHORIZONTAL);
                auto* report_save=new wxButton(&profiles,wxID_ANY,_L("Export offline layer process CSV"));report_save->SetName("entropy-sla-variable-process-save");report_save->Enable(false);
                footer->Add(report_save,0,wxALL,FromDIP(3));footer->AddStretchSpacer();footer->Add(new wxButton(&profiles,wxID_OK,_L("OK")),0,wxALL,FromDIP(3));
                panel->Add(footer,0,wxEXPAND|wxALL,FromDIP(4));
                auto* process_status=new wxStaticText(&profiles,wxID_ANY,"");process_status->SetName("entropy-sla-variable-process-status");panel->Add(process_status,0,wxEXPAND|wxALL,FromDIP(5));
                profiles.SetSizer(panel);profiles.CentreOnParent();
                std::optional<sla::VariableProcessReport> report;
                auto refresh_profiles=[&]{
                    report.reset();report_save->Enable(false);
                    try{
                        if(!current())throw std::runtime_error("SLA geometry changed; reopen after slicing.");
                        const auto table=sla::parse_variable_process_profiles(into_u8(input->GetValue()));
                        auto vector=vector_options();vector.overrides=sla::parse_variable_overrides(into_u8(overrides->GetValue()));sla::validate_variable_overrides(vector.overrides,stack->sections.size());vector.segment_profiles=sla::parse_variable_segment_profiles(into_u8(segment_input->GetValue()));
                        bool smoke_mode=false;wxString smoke;
                        smoke_mode=wxGetEnv("ENTROPY_WORKSPACE_GUI_SMOKE",&smoke)&&smoke=="1";
                        sla::VariableProcessReport result;
                        if((table.empty()&&vector.overrides.empty()&&vector.segment_profiles.empty())||smoke_mode)result=sla::inspect_variable_process(*stack,vector,table);
                        else{
                            wxProgressDialog progress(_L("Review actual layer profiles"),_L("Calculating actual vector geometry..."),100,&profiles,wxPD_AUTO_HIDE|wxPD_CAN_ABORT|wxPD_APP_MODAL);
                            int last=-1;
                            result=sla::inspect_variable_process(*stack,vector,table,[&](size_t i,size_t total){
                                const int percent=int(100*i/total);if(!current())return false;
                                if(percent==last)return true;last=percent;return progress.Update(percent);
                            });
                        }
                        wxString out=_L("Explicit / missing / zero-power layers")+wxString::Format(": %llu / %llu / %llu\n",static_cast<unsigned long long>(result.explicit_rows),static_cast<unsigned long long>(result.missing),static_cast<unsigned long long>(result.zero_power))+
                            _L("Overridden / partially configured layers")+wxString::Format(": %llu / %llu\n",static_cast<unsigned long long>(result.overridden),static_cast<unsigned long long>(result.partial))+
                            _L("Known scan-only estimate (seconds)")+wxString::Format(": %.6f\n",result.known_scan_only_seconds)+
                            _L("Only actual vector length divided by explicitly supplied speed, including geometric repetitions. No acceleration, travel, dwell, fluid motion or total print time; no calibration.")+"\n\n"+
                            _L("Actual required role and layer thickness")+"\n";
                        using Key=std::pair<bool,int>;struct Count{size_t n=0;const sla::VariableProcessRow* first=nullptr;};
                        std::map<Key,Count> counts;
                        for(const auto& layer:result.layers){auto& c=counts[{layer.slab.adhesion,sla::variable_process_height_um(layer.slab.height_mm)}];++c.n;if(!c.first)c.first=&layer;}
                        for(const auto& kv:counts){const auto* v=kv.second.first;
                            out+=wxString(kv.first.first?"A":"N")+wxString::Format(" %.3f mm | %llu | ",kv.first.second*.001,static_cast<unsigned long long>(kv.second.n))+
                                (v->status==sla::VariableProcessStatus::Missing?_L("Missing profile"):v->status==sla::VariableProcessStatus::Partial?_L("Partial reference"):v->status==sla::VariableProcessStatus::ZeroPower?_L("Explicit zero power"):_L("Explicit, not calibrated"))+"\n";
                        }
                        if(!vector.overrides.empty()){
                            out+="\n"+_L("Explicit physical layer ranges")+"\n";
                            for(const auto& r:vector.overrides)out+=wxString::Format("%llu–%llu | ",static_cast<unsigned long long>(r.first),static_cast<unsigned long long>(r.last))+(r.passes?wxString::Format("%llu",static_cast<unsigned long long>(*r.passes)):_L("Inherit"))+" "+_L("passes")+"\n";
                        }
                        if(result.has_segment_profiles){
                            out+="\n"+_L("Short / regular fill segments")+wxString::Format(": %llu / %llu\n",static_cast<unsigned long long>(result.short_segments),static_cast<unsigned long long>(result.regular_segments))+
                                _L("Weighted short / regular fill length (mm)")+wxString::Format(": %.6f / %.6f\n",result.weighted_short_mm,result.weighted_regular_mm)+
                                _L("Known short / regular fill time (seconds)")+wxString::Format(": %.6f / %.6f\n",result.known_short_scan_seconds,result.known_regular_scan_seconds);
                        }
                        summary->SetValue(out);report=std::move(result);report_save->Enable(true);
                        process_status->SetLabel(_L("Offline layer metadata reviewed. Not a printer job."));
                    }catch(const std::exception& e){summary->SetValue(from_u8(e.what()));process_status->SetLabel("");}
                };
                input->Bind(wxEVT_TEXT,[&](wxCommandEvent&){report.reset();report_save->Enable(false);process_status->SetLabel(_L("Review actual layer profiles"));});
                overrides->Bind(wxEVT_TEXT,[&](wxCommandEvent&){report.reset();report_save->Enable(false);process_status->SetLabel(_L("Review actual layer profiles"));});
                segment_input->Bind(wxEVT_TEXT,[&](wxCommandEvent&){report.reset();report_save->Enable(false);process_status->SetLabel(_L("Review actual layer profiles"));});
                review->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){refresh_profiles();});
                load_profile->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){
                    wxFileDialog file(&profiles,_L("Load reference profile CSV"),"","","CSV (*.csv)|*.csv",wxFD_OPEN|wxFD_FILE_MUST_EXIST);
                    if(file.ShowModal()!=wxID_OK)return;
                    try{const auto path=into_path(file.GetPath());if(boost::filesystem::file_size(path)>65536)throw std::runtime_error("Profile CSV exceeds input limit.");
                        std::ifstream in(std::filesystem::u8path(path.string()),std::ios::binary);
                        if(!in)throw std::runtime_error("Cannot read profile CSV.");
                        const std::string bytes((std::istreambuf_iterator<char>(in)),std::istreambuf_iterator<char>());
                        sla::parse_variable_process_profiles(bytes);input->SetValue(from_u8(bytes));refresh_profiles();
                    }catch(const std::exception& e){process_status->SetLabel(from_u8(e.what()));}
                });
                auto save_text=[&](bool is_report){
                    if(!current()||(is_report&&!report))return;
                    std::string destination;wxString smoke,request,model;
                    if(is_report&&wxGetEnv("ENTROPY_WORKSPACE_GUI_SMOKE",&smoke)&&smoke=="1"&&wxGetEnv("ENTROPY_WORKSPACE_SMOKE_VARIABLE_PROCESS",&request)&&wxGetEnv("ENTROPY_WORKSPACE_SMOKE_MODEL",&model)){
                        wxUnsetEnv("ENTROPY_WORKSPACE_SMOKE_VARIABLE_PROCESS");const auto p=into_path(request);
                        if(p.parent_path()==into_path(model).parent_path()&&p.filename()=="workspace-variable-process.csv")destination=into_u8(request);
                    }
                    try{
                        const auto bytes=is_report?report->csv():into_u8(input->GetValue());
                        if(!is_report)sla::parse_variable_process_profiles(bytes);
                        if(destination.empty()){
                            wxFileDialog file(&profiles,is_report?_L("Export offline layer process CSV"):_L("Save reference profile CSV"),"",
                                is_report?"sla-variable-layer-process.csv":"sla-variable-reference-profiles.csv","CSV (*.csv)|*.csv",wxFD_SAVE|wxFD_OVERWRITE_PROMPT);
                            if(file.ShowModal()!=wxID_OK)return;destination=into_u8(file.GetPath());
                        }
                        const auto target=into_path(from_u8(destination));const auto temp=target.parent_path()/boost::filesystem::unique_path("sla-variable-process-%%%%.tmp");
                        try{std::ofstream out(std::filesystem::u8path(temp.string()),std::ios::binary|std::ios::trunc);out.write(bytes.data(),std::streamsize(bytes.size()));out.close();
                            if(!out)throw std::runtime_error("Cannot write offline profile CSV.");
                            const auto error=Slic3r::rename_file(temp.string(),destination);if(error)throw std::runtime_error(error.message());
                        }catch(...){boost::system::error_code ignored;boost::filesystem::remove(temp,ignored);throw;}
                        process_status->SetLabel(_L("Offline profile CSV saved. Not a printer job."));
                    }catch(const std::exception& e){process_status->SetLabel(from_u8(e.what()));}
                };
                report_save->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){save_text(true);});
                save_profile->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){save_text(false);});
                refresh_profiles();
                profiles.Bind(wxEVT_BUTTON,[&](wxCommandEvent&){try{
                    sla::parse_variable_process_profiles(into_u8(input->GetValue()));
                    sla::validate_variable_overrides(sla::parse_variable_overrides(into_u8(overrides->GetValue())),stack->sections.size());
                    sla::parse_variable_segment_profiles(into_u8(segment_input->GetValue()));profiles.EndModal(wxID_OK);
                }catch(const std::exception& e){process_status->SetLabel(from_u8(e.what()));}},wxID_OK);
                if(resin_ui::show_dialog(profiles)==wxID_OK){profile_text=input->GetValue();override_text=overrides->GetValue();override_text.Replace("\r\n","\n");segment_text=segment_input->GetValue();segment_text.Replace("\r\n","\n");refresh();}
            });

            offline_plan->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){
                if(!stack||!vectors||!current())return;
                wxDialog planner(&dialog,wxID_ANY,_L("Complete offline planning report"),wxDefaultPosition,FromDIP(wxSize(900,760)),wxDEFAULT_DIALOG_STYLE|wxRESIZE_BORDER);
                planner.SetName("entropy-sla-variable-offline-dialog");
                auto* layout_offline=new wxBoxSizer(wxVERTICAL);
                auto* help=new wxStaticText(&planner,wxID_ANY,_L("Explicit offline assumptions only. One row per A (adhesion) or N (normal): upward distance mm, upward speed mm/s, downward distance mm, downward speed mm/s, wait s, liquid-level s, recoating s, pump s, pump interval in physical layers. Use '-' for unknown, 0 duration/distance to explicitly disable. A configured interval counts from physical layer one. No device commands or calibrated settings."));
                help->Wrap(FromDIP(812));layout_offline->Add(help,0,wxEXPAND|wxALL,FromDIP(8));
                auto* input=new wxTextCtrl(&planner,wxID_ANY,auxiliary_text,wxDefaultPosition,FromDIP(wxSize(810,120)),wxTE_MULTILINE);
                input->SetName("entropy-sla-variable-offline-input");layout_offline->Add(input,0,wxEXPAND|wxALL,FromDIP(6));
                auto* move_help=new wxStaticText(&planner,wxID_ANY,_L("Neutral non-printing travel assumptions: speed mm/s, jump wait seconds per gap, start and stop delay seconds per contiguous scan run. Use '-' for unknown; empty disables the timing assumptions. No home, cross-layer motion or actual laser control is inferred."));
                move_help->Wrap(FromDIP(812));layout_offline->Add(move_help,0,wxEXPAND|wxALL,FromDIP(6));
                auto* travel_input=new wxTextCtrl(&planner,wxID_ANY,travel_text);
                travel_input->SetName("entropy-sla-variable-offline-travel");layout_offline->Add(travel_input,0,wxEXPAND|wxALL,FromDIP(5));
                auto* mechanism_help=new wxStaticText(&planner,wxID_ANY,_L("Auxiliary mechanism schedule (offline): kind, first, last, interval, wait s, distance mm, speed mm/s, reference. Interval starts at the first physical layer. Kinds: Z_UP, Z_DOWN, LAYER_WAIT, LIQUID_LEVEL, SCRAPER, PUMP, DETACH_DOWN, DETACH_UP, CALIBRATION, RESIN_TEMP. '-' unknown or unused; 0 explicitly disables duration/distance. PUMP reference is power %, RESIN_TEMP reference is temperature °C only. Covered legacy phases are replaced, never counted twice."));
                mechanism_help->Wrap(FromDIP(850));layout_offline->Add(mechanism_help,0,wxEXPAND|wxALL,FromDIP(6));
                auto* mechanism_input=new wxTextCtrl(&planner,wxID_ANY,mechanism_text,wxDefaultPosition,FromDIP(wxSize(840,83)),wxTE_MULTILINE);
                mechanism_input->SetName("entropy-sla-variable-offline-mechanisms");layout_offline->Add(mechanism_input,0,wxEXPAND|wxALL,FromDIP(5));


                auto* review=new wxButton(&planner,wxID_ANY,_L("Review configured phase times"));review->SetName("entropy-sla-variable-offline-review");layout_offline->Add(review,0,wxALIGN_RIGHT|wxALL,FromDIP(4));
                auto* summary=new wxTextCtrl(&planner,wxID_ANY,"",wxDefaultPosition,FromDIP(wxSize(810,250)),wxTE_MULTILINE|wxTE_READONLY);
                summary->SetName("entropy-sla-variable-offline-summary");layout_offline->Add(summary,1,wxEXPAND|wxALL,FromDIP(6));
                auto* buttons=new wxBoxSizer(wxHORIZONTAL);
                auto* export_json=new wxButton(&planner,wxID_ANY,_L("Export planning-only JSON"));export_json->SetName("entropy-sla-variable-offline-save");export_json->Enable(false);
                buttons->Add(export_json,0,wxALL,FromDIP(4));buttons->AddStretchSpacer();buttons->Add(new wxButton(&planner,wxID_OK,_L("OK")),0,wxALL,FromDIP(4));
                layout_offline->Add(buttons,0,wxEXPAND|wxALL,FromDIP(4));auto* state=new wxStaticText(&planner,wxID_ANY,"");
                state->SetName("entropy-sla-variable-offline-status");layout_offline->Add(state,0,wxEXPAND|wxALL,FromDIP(4));planner.SetSizer(layout_offline);planner.CentreOnParent();
                std::optional<sla::VariableOfflineReport> report;
                auto refresh_offline=[&]{
                    report.reset();export_json->Enable(false);
                    try{
                        if(!current())throw std::runtime_error("SLA geometry changed; reopen after slicing.");
                        const auto timing=sla::parse_variable_auxiliary_profiles(into_u8(input->GetValue()));
                        const auto refs=sla::parse_variable_process_profiles(into_u8(profile_text));auto vo=vector_options();vo.travel_reference=sla::parse_variable_travel_reference(into_u8(travel_input->GetValue()));
                        const auto mechanisms=sla::parse_variable_mechanisms(into_u8(mechanism_input->GetValue()));
                        wxString smoke;const bool smoke_mode=wxGetEnv("ENTROPY_WORKSPACE_GUI_SMOKE",&smoke)&&smoke=="1";
                        sla::VariableOfflineReport data;
                        if((refs.empty()&&!vo.travel_reference)||smoke_mode)data=sla::inspect_variable_offline_plan(*stack,vo,refs,timing,{},mechanisms);
                        else{wxProgressDialog progress(_L("Review configured phase times"),_L("Calculating actual vector geometry..."),100,&planner,wxPD_AUTO_HIDE|wxPD_CAN_ABORT|wxPD_APP_MODAL);
                             int previous=-1;data=sla::inspect_variable_offline_plan(*stack,vo,refs,timing,[&](size_t i,size_t total){
                                 const int percent=int(100*i/total);if(!current())return false;if(percent==previous)return true;previous=percent;return progress.Update(percent);},mechanisms);}
                        wxString out=_L("Complete / incomplete-input layers")+wxString::Format(": %llu / %llu\n",static_cast<unsigned long long>(data.complete_input_layers),static_cast<unsigned long long>(data.missing_input_layers))+
                            _L("Missing auxiliary phases")+wxString::Format(": %llu\n",static_cast<unsigned long long>(data.missing_auxiliary_phases))+
                            _L("Known scan-only estimate (seconds)")+wxString::Format(": %.6f\n",data.process.known_scan_only_seconds)+
                            _L("Known auxiliary phase sum (seconds)")+wxString::Format(": %.6f\n",data.known_auxiliary_seconds)+
                            _L("Known configured phase sum (seconds)")+wxString::Format(": %.6f\n",data.known_phase_seconds)+
                            _L("Unknown input remains unknown. Exposure reference is metadata, not added again as a dwell. This sum is not measured printer time and excludes unmodeled hardware actions.")+"\n";
                        if(data.process.has_travel_reference)
                            out+=_L("Neutral non-printing gaps / runs")+wxString::Format(": %llu / %llu\n",static_cast<unsigned long long>(data.process.travel_gaps),static_cast<unsigned long long>(data.process.travel_runs))+
                                _L("Weighted non-printing travel (mm)")+wxString::Format(": %.6f\n",data.process.weighted_travel_mm)+
                                _L("Known travel and delay estimate (seconds)")+wxString::Format(": %.6f\n",data.process.known_travel_seconds)+
                                _L("Missing travel phases")+wxString::Format(": %llu\n",static_cast<unsigned long long>(data.process.missing_travel_phases));
                        else out+=_L("No travel timing assumptions configured.")+"\n";
                        if(!mechanisms.empty())out+=_L("Scheduled / incomplete mechanism phases")+wxString::Format(": %llu / %llu\n",static_cast<unsigned long long>(data.scheduled_mechanism_events),static_cast<unsigned long long>(data.missing_mechanism_events))+
                            _L("Known mechanism time included in auxiliary total (seconds)")+wxString::Format(": %.6f\n",data.known_mechanism_seconds)+
                            _L("Explicit resin temperature references")+wxString::Format(": %llu\n",static_cast<unsigned long long>(data.temperature_references));
                        summary->SetValue(out);report=std::move(data);export_json->Enable(true);state->SetLabel(_L("Offline geometry planning report ready. Not a printer job."));
                    }catch(const std::exception& e){summary->SetValue(from_u8(e.what()));state->SetLabel("");}
                };
                input->Bind(wxEVT_TEXT,[&](wxCommandEvent&){report.reset();export_json->Enable(false);state->SetLabel(_L("Review configured phase times"));});
                travel_input->Bind(wxEVT_TEXT,[&](wxCommandEvent&){report.reset();export_json->Enable(false);state->SetLabel(_L("Review configured phase times"));});
                mechanism_input->Bind(wxEVT_TEXT,[&](wxCommandEvent&){report.reset();export_json->Enable(false);state->SetLabel(_L("Review configured phase times"));});
                review->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){refresh_offline();});
                export_json->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){
                    if(!report||!current())return;
                    std::string destination;bool smoke_mode=false;wxString smoke,request,model;
                    if(wxGetEnv("ENTROPY_WORKSPACE_GUI_SMOKE",&smoke)&&smoke=="1"&&wxGetEnv("ENTROPY_WORKSPACE_SMOKE_VARIABLE_OFFLINE_JSON",&request)&&wxGetEnv("ENTROPY_WORKSPACE_SMOKE_MODEL",&model)){
                        wxUnsetEnv("ENTROPY_WORKSPACE_SMOKE_VARIABLE_OFFLINE_JSON");const auto p=into_path(request);
                        if(p.parent_path()==into_path(model).parent_path()&&p.filename()=="workspace-variable-offline.json"){destination=into_u8(request);smoke_mode=true;}
                    }
                    if(destination.empty()){wxFileDialog file(&planner,_L("Export planning-only JSON"),"","sla-variable-offline-plan.json","JSON (*.json)|*.json",wxFD_SAVE|wxFD_OVERWRITE_PROMPT);
                        if(file.ShowModal()!=wxID_OK)return;destination=into_u8(file.GetPath());}
                    const auto target=into_path(from_u8(destination));const auto temp=target.parent_path()/boost::filesystem::unique_path("sla-offline-%%%%.tmp");
                    try{
                        const auto timing=sla::parse_variable_auxiliary_profiles(into_u8(input->GetValue()));
                        const auto refs=sla::parse_variable_process_profiles(into_u8(profile_text));auto vo=vector_options();vo.travel_reference=sla::parse_variable_travel_reference(into_u8(travel_input->GetValue()));
                        const auto mechanisms=sla::parse_variable_mechanisms(into_u8(mechanism_input->GetValue()));
                        std::string json;
                        if(smoke_mode)json=sla::export_variable_offline_json(*stack,vo,refs,timing,{},mechanisms);
                        else{wxProgressDialog progress(_L("Export planning-only JSON"),_L("Calculating actual vector geometry..."),100,&planner,wxPD_AUTO_HIDE|wxPD_CAN_ABORT|wxPD_APP_MODAL);
                             int previous=-1;json=sla::export_variable_offline_json(*stack,vo,refs,timing,[&](size_t i,size_t n){const int percent=int(100*i/n);if(!current())return false;if(percent==previous)return true;previous=percent;return progress.Update(percent);},mechanisms);}
                        if(!current())throw std::runtime_error("SLA geometry changed during offline export.");
                        std::ofstream out(std::filesystem::u8path(temp.string()),std::ios::binary|std::ios::trunc);out.write(json.data(),std::streamsize(json.size()));out.close();if(!out)throw std::runtime_error("Cannot write offline JSON.");
                        const auto error=Slic3r::rename_file(temp.string(),destination);if(error)throw std::runtime_error(error.message());
                        state->SetLabel(_L("Offline planning JSON saved. Not a printer job."));
                    }catch(const std::exception& e){boost::system::error_code ignored;boost::filesystem::remove(temp,ignored);state->SetLabel(from_u8(e.what()));}
                });
                planner.Bind(wxEVT_BUTTON,[&](wxCommandEvent&){try{
                    sla::parse_variable_auxiliary_profiles(into_u8(input->GetValue()));sla::parse_variable_travel_reference(into_u8(travel_input->GetValue()));
                    sla::validate_variable_mechanisms(sla::parse_variable_mechanisms(into_u8(mechanism_input->GetValue())),stack->sections.size());planner.EndModal(wxID_OK);
                }catch(const std::exception& e){state->SetLabel(from_u8(e.what()));}},wxID_OK);
                refresh_offline();if(resin_ui::show_dialog(planner)==wxID_OK){auxiliary_text=input->GetValue();auxiliary_text.Replace("\r\n","\n");travel_text=travel_input->GetValue();mechanism_text=mechanism_input->GetValue();mechanism_text.Replace("\r\n","\n");}
            });
            work_stats->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){
                if(!stack||!vectors||!current())return;
                try{
                    const auto vo=vector_options();
                    const auto refs=sla::parse_variable_process_profiles(into_u8(profile_text));
                    const auto aux=sla::parse_variable_auxiliary_profiles(into_u8(auxiliary_text));
                    const auto mechanisms=sla::parse_variable_mechanisms(into_u8(mechanism_text));
                    wxString smoke;const bool smoke_mode=wxGetEnv("ENTROPY_WORKSPACE_GUI_SMOKE",&smoke)&&smoke=="1";
                    sla::VariableWorkStatistics stats;
                    if(smoke_mode)stats=sla::inspect_variable_work_statistics(*stack,vo,refs,aux,mechanisms);
                    else{wxProgressDialog progress(_L("Offline work statistics"),_L("Calculating actual vector geometry..."),100,&dialog,wxPD_APP_MODAL|wxPD_AUTO_HIDE|wxPD_CAN_ABORT);
                        int previous=-1;stats=sla::inspect_variable_work_statistics(*stack,vo,refs,aux,mechanisms,[&](size_t k,size_t n){
                            const int value=int(100*k/n);if(!current())return false;if(value==previous)return true;previous=value;return progress.Update(value);
                        });}
                    wxDialog viewer(&dialog,wxID_ANY,_L("Offline work statistics"),wxDefaultPosition,FromDIP(wxSize(900,720)),wxDEFAULT_DIALOG_STYLE|wxRESIZE_BORDER);
                    viewer.SetName("entropy-sla-variable-work-dialog");auto* lo=new wxBoxSizer(wxVERTICAL);
                    auto* summary=new wxTextCtrl(&viewer,wxID_ANY,"",wxDefaultPosition,FromDIP(wxSize(850,175)),wxTE_MULTILINE|wxTE_READONLY);
                    summary->SetName("entropy-sla-variable-work-summary");
                    const auto num=[](size_t n){return static_cast<unsigned long long>(n);};
                    summary->SetValue(_L("Physical layers / complete / incomplete")+wxString::Format(": %llu / %llu / %llu\n",num(stats.layers.size()),num(stats.complete_layers),num(stats.incomplete_layers))+
                        _L("Unique contour / short / regular fill segments")+wxString::Format(": %llu / %llu / %llu\n",num(stats.contours),num(stats.short_fill),num(stats.regular_fill))+
                        _L("Repeated scan visits / neutral travel gaps / runs")+wxString::Format(": %llu / %llu / %llu\n",num(stats.scan_visits),num(stats.travel_gaps),num(stats.runs))+
                        _L("Neutral vector CSV payload lines / bytes")+wxString::Format(": %llu / %llu\n",num(stats.csv_lines),num(stats.csv_bytes))+
                        _L("Weighted contour / short / regular / travel length (mm)")+wxString::Format(": %.3f / %.3f / %.3f / %.3f\n",stats.weighted_contour_mm,stats.weighted_short_mm,stats.weighted_regular_mm,stats.weighted_travel_mm)+
                        _L("Known scan / auxiliary / travel phase time (seconds)")+wxString::Format(": %.3f / %.3f / ",stats.known_scan_seconds,stats.known_auxiliary_seconds)+(stats.travel_assumed?wxString::Format("%.3f",stats.known_travel_seconds):_L("Not configured"))+"\n"+
                        _L("Known configured phase sum (seconds)")+wxString::Format(": %.3f\n",stats.known_phase_seconds)+
                        _L("Mechanism time is a subset of auxiliary time. Unknown input is not zero. CSV payload size is not ZIP or printer G-code size, and the time is not measured printer duration."));
                    lo->Add(summary,0,wxALL|wxEXPAND,FromDIP(6));
                    auto* controls=new wxBoxSizer(wxHORIZONTAL);
                    wxArrayString names;names.Add(_L("Merged area (mm²)"));names.Add(_L("Weighted scan length (mm)"));names.Add(_L("Neutral travel distance (mm)"));names.Add(_L("Known configured phase seconds"));names.Add(_L("Repeated scan visits"));
                    auto* metric=new wxChoice(&viewer,wxID_ANY,wxDefaultPosition,FromDIP(wxSize(250,-1)),names);metric->SetName("entropy-sla-variable-work-metric");metric->SetSelection(0);
                    auto* selected=new wxSpinCtrl(&viewer,wxID_ANY,"1",wxDefaultPosition,FromDIP(wxSize(86,-1)),wxSP_ARROW_KEYS,1,int(stats.layers.size()),1);selected->SetName("entropy-sla-variable-work-layer");
                    controls->Add(metric,0,wxALL|wxALIGN_CENTER_VERTICAL,FromDIP(4));controls->Add(new wxStaticText(&viewer,wxID_ANY,_L("Layer")),0,wxALIGN_CENTER_VERTICAL|wxALL,FromDIP(4));controls->Add(selected,0,wxALL|wxALIGN_CENTER_VERTICAL,FromDIP(4));
                    lo->Add(controls,0,wxEXPAND);
                    auto* chart=new wxStaticBitmap(&viewer,wxID_ANY,wxNullBitmap);chart->SetName("entropy-sla-variable-work-chart");lo->Add(chart,0,wxALL|wxALIGN_CENTER_HORIZONTAL,FromDIP(5));
                    auto* detail=new wxTextCtrl(&viewer,wxID_ANY,"",wxDefaultPosition,FromDIP(wxSize(850,100)),wxTE_MULTILINE|wxTE_READONLY);
                    detail->SetName("entropy-sla-variable-work-detail");lo->Add(detail,1,wxALL|wxEXPAND,FromDIP(6));
                    auto* buttons=new wxBoxSizer(wxHORIZONTAL);auto* save=new wxButton(&viewer,wxID_ANY,_L("Export work statistics CSV"));save->SetName("entropy-sla-variable-work-save");buttons->Add(save,0,wxALL,FromDIP(4));buttons->AddStretchSpacer();buttons->Add(new wxButton(&viewer,wxID_OK,_L("OK")),0,wxALL,FromDIP(4));lo->Add(buttons,0,wxEXPAND);
                    auto* state=new wxStaticText(&viewer,wxID_ANY,"");state->SetName("entropy-sla-variable-work-status");lo->Add(state,0,wxALL|wxEXPAND,FromDIP(4));
                    auto refresh_work=[&]{
                        auto value=[&](const sla::VariableWorkLayer& r){switch(metric->GetSelection()){case 1:return r.weighted_contour_mm+r.weighted_short_mm+r.weighted_regular_mm;case 2:return r.weighted_travel_mm;case 3:return r.known_phase_seconds;case 4:return double(r.scan_visits);default:return r.merged_area_mm2;}};
                        double peak=0.;for(const auto& r:stats.layers)peak=std::max(peak,value(r));
                        constexpr int w=790,h=230;wxBitmap b(w,h,24);
                        {wxMemoryDC dc(b);dc.SetBackground(wxBrush(wxColour(20,28,39)));dc.Clear();dc.SetPen(wxPen(wxColour(75,95,120),1));
                         for(int k=0;k<=4;++k)dc.DrawLine(12,12+k*(h-30)/4,w-12,12+k*(h-30)/4);
                         auto x=[&](size_t k){return 12+int(std::lround(double(w-24)*k/std::max<size_t>(stats.layers.size()-1,1)));};
                         auto y=[&](double v){return h-18-int(std::lround((h-30)*(peak>0.?v/peak:0.)));};
                         for(size_t k=0;k<stats.layers.size();++k){const auto& r=stats.layers[k];dc.SetPen(wxPen(metric->GetSelection()==3&&!r.input_complete?wxColour(255,150,85):wxColour(56,216,237),1));dc.DrawLine(x(k),h-18,x(k),y(value(r)));}
                         const size_t idx=size_t(selected->GetValue()-1);dc.SetPen(wxPen(wxColour(235,105,205),2));dc.DrawLine(x(idx),5,x(idx),h-8);dc.SetTextForeground(wxColour(225,233,244));dc.DrawText(wxString::Format("%.3f",peak),18,2);dc.SelectObject(wxNullBitmap);}
                        chart->SetBitmap(b);
                        const auto& r=stats.layers[size_t(selected->GetValue()-1)];
                        detail->SetValue(_L("Actual physical layer")+wxString::Format(": %llu | Z %.6f mm | %.6f mm\n",num(r.layer),r.z_mm,r.height_mm)+
                            _L("Repeated scan visits / neutral travel gaps / runs")+wxString::Format(": %llu / %llu / %llu\n",num(r.scan_visits),num(r.travel_gaps),num(r.runs))+
                            _L("Known configured phase sum (seconds)")+wxString::Format(": %.6f | ",r.known_phase_seconds)+(r.input_complete?_L("Complete input"):_L("Incomplete input"))+
                            "\n"+_L("Peak area layer / peak known-time layer")+wxString::Format(": %llu / %llu",num(stats.peak_area_layer),num(stats.peak_known_time_layer)));
                    };
                    metric->Bind(wxEVT_CHOICE,[&](wxCommandEvent&){refresh_work();});selected->Bind(wxEVT_SPINCTRL,[&](wxSpinEvent&){refresh_work();});
                    save->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){
                        if(!current())return;std::string destination;wxString flag,request,model;
                        if(wxGetEnv("ENTROPY_WORKSPACE_GUI_SMOKE",&flag)&&flag=="1"&&wxGetEnv("ENTROPY_WORKSPACE_SMOKE_VARIABLE_WORK_CSV",&request)&&wxGetEnv("ENTROPY_WORKSPACE_SMOKE_MODEL",&model)){
                            wxUnsetEnv("ENTROPY_WORKSPACE_SMOKE_VARIABLE_WORK_CSV");const auto p=into_path(request);if(p.parent_path()==into_path(model).parent_path()&&p.filename()=="workspace-variable-work-stat.csv")destination=into_u8(request);
                        }
                        if(destination.empty()){wxFileDialog file(&viewer,_L("Export work statistics CSV"),"","sla-work-statistics.csv","CSV (*.csv)|*.csv",wxFD_SAVE|wxFD_OVERWRITE_PROMPT);if(file.ShowModal()!=wxID_OK)return;destination=into_u8(file.GetPath());}
                        const auto dest=into_path(from_u8(destination)),temp=dest.parent_path()/boost::filesystem::unique_path("sla-work-%%%%.tmp");
                        try{const auto bytes=stats.csv();std::ofstream out(std::filesystem::u8path(temp.string()),std::ios::binary);out.write(bytes.data(),std::streamsize(bytes.size()));out.close();if(!out)throw std::runtime_error("Cannot write offline work statistics.");
                            const auto ec=Slic3r::rename_file(temp.string(),dest.string());if(ec)throw std::runtime_error(ec.message());state->SetLabel(_L("Work statistics CSV saved. Not a printer job.")+wxString::Format(" | %llu bytes",num(bytes.size())));
                        }catch(const std::exception& e){boost::system::error_code ignored;boost::filesystem::remove(temp,ignored);state->SetLabel(from_u8(e.what()));}
                    });
                    viewer.SetSizer(lo);viewer.CentreOnParent();refresh_work();resin_ui::show_dialog(viewer);
                }catch(const std::exception& e){status->SetLabel(from_u8(e.what()));}
            });

            handoff->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){
                if(!stack||!vectors||!current()||!is_entropy_laser_sla_workspace())return;
                wxDialog transfer(&dialog,wxID_ANY,_L("Original-slicer handoff ZIP"),wxDefaultPosition,FromDIP(wxSize(830,535)),wxDEFAULT_DIALOG_STYLE|wxRESIZE_BORDER);
                transfer.SetName("entropy-sla-handoff-dialog");auto* handoff_layout=new wxBoxSizer(wxVERTICAL);
                auto* intro=new wxStaticText(&transfer,wxID_ANY,_L("Export the actual aligned model, supports and pad STL for your authorized original GnomeSlic, with offline planning and work statistics. Combined components are not Boolean welded; the original slicer may reposition or reslice them. Proprietary G-code is not generated because the target job protocol and coordinate calibration are not verified."));
                intro->Wrap(FromDIP(780));handoff_layout->Add(intro,0,wxEXPAND|wxALL,FromDIP(8));
                std::optional<sla::LaserMachineProfile> active_machine;
                try{const auto bank=sla::decode_laser_machine_bank(wxGetApp().app_config->get("entropy_laser_machine_bank"));
                    if(!bank.profiles.empty())active_machine=bank.profiles.at(bank.active);}
                catch(const std::exception& e){wxMessageBox(from_u8(e.what()),_L("Laser machine profiles"),wxOK|wxICON_WARNING,&transfer);}
                auto* include_machine=new wxCheckBox(&transfer,wxID_ANY,_L("Include active offline laser machine reference (no hardware settings applied)"));
                include_machine->SetName("entropy-sla-handoff-machine");include_machine->Enable(bool(active_machine));include_machine->SetValue(bool(active_machine));
                handoff_layout->Add(include_machine,0,wxALL,FromDIP(6));
                if(active_machine)handoff_layout->Add(new wxStaticText(&transfer,wxID_ANY,_L("Selected reference")+": "+from_u8(active_machine->name)),0,wxALL,FromDIP(4));
                auto* evidence=new wxButton(&transfer,wxID_ANY,_L("Inspect an optional original ARC job as evidence"));evidence->SetName("entropy-sla-handoff-evidence");
                handoff_layout->Add(evidence,0,wxALL|wxALIGN_LEFT,FromDIP(6));std::optional<ArcSlaJobInspection> source;
                auto* information=new wxTextCtrl(&transfer,wxID_ANY,_L("Compatibility evidence still required: exact manufacturer job specification and firmware/model identity, verified coordinate units/origin and calibration, process parameter semantics and target-machine validation."),
                    wxDefaultPosition,FromDIP(wxSize(775,150)),wxTE_MULTILINE|wxTE_READONLY);
                information->SetName("entropy-sla-handoff-info");handoff_layout->Add(information,1,wxEXPAND|wxALL,FromDIP(6));
                auto* actions=new wxBoxSizer(wxHORIZONTAL);auto* save=new wxButton(&transfer,wxID_ANY,_L("Export original-slicer handoff ZIP"));save->SetName("entropy-sla-handoff-save");actions->Add(save,0,wxALL,FromDIP(5));actions->AddStretchSpacer();actions->Add(new wxButton(&transfer,wxID_OK,_L("OK")),0,wxALL,FromDIP(5));handoff_layout->Add(actions,0,wxEXPAND);
                auto* notice=new wxStaticText(&transfer,wxID_ANY,"");notice->SetName("entropy-sla-handoff-status");handoff_layout->Add(notice,0,wxEXPAND|wxALL,FromDIP(5));transfer.SetSizer(handoff_layout);transfer.CentreOnParent();
                evidence->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){
                    std::string path;bool source_smoke=false;wxString smoke,request,model;
                    if(wxGetEnv("ENTROPY_WORKSPACE_GUI_SMOKE",&smoke)&&smoke=="1"&&wxGetEnv("ENTROPY_WORKSPACE_SMOKE_HANDOFF_SOURCE",&request)&&wxGetEnv("ENTROPY_WORKSPACE_SMOKE_MODEL",&model)){
                        wxUnsetEnv("ENTROPY_WORKSPACE_SMOKE_HANDOFF_SOURCE");const auto p=into_path(request);
                        if(p.parent_path()==into_path(model).parent_path()&&p.filename()=="workspace-handoff-source.gcode"){path=into_u8(request);source_smoke=true;}
                    }
                    if(path.empty()){wxFileDialog file(&transfer,_L("Select legacy laser SLA job"),"","","G-code (*.gcode)|*.gcode",wxFD_OPEN|wxFD_FILE_MUST_EXIST);if(file.ShowModal()!=wxID_OK)return;path=into_u8(file.GetPath());}
                    try{
                        ArcSlaJobInspection parsed;
                        if(source_smoke)parsed=inspect_arc_sla_job(path);
                        else{wxProgressDialog progress(_L("Inspect an optional original ARC job as evidence"),_L("Reviewing original layer framing and XY records..."),100,&transfer,wxPD_APP_MODAL|wxPD_AUTO_HIDE|wxPD_CAN_ABORT);parsed=inspect_arc_sla_job(path,[&](uint64_t done,uint64_t total){return progress.Update(total?int((done*100)/total):0);});}
                        if(parsed.canceled)return;
                        information->SetValue(_L("Original source evidence only")+wxString::Format(": %llu / %llu\n",static_cast<unsigned long long>(parsed.file_size),static_cast<unsigned long long>(parsed.lines))+
                            _L("Declared / observed legacy layers")+wxString::Format(": %u / %llu\n",parsed.declared_layers,static_cast<unsigned long long>(parsed.layers.size()))+
                            _L("Physical XY range not checked; coordinate scale and origin are unverified.")+"\n"+
                            _L("Target printer job protocol and parameter semantics still require manufacturer evidence."));
                        source=std::move(parsed);
                    }catch(const std::exception& e){source.reset();information->SetValue(from_u8(e.what()));}
                });
                save->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){
                    if(!current()||!is_entropy_laser_sla_workspace())return;std::string destination;bool smoke_mode=false;wxString smoke,request,model;
                    if(wxGetEnv("ENTROPY_WORKSPACE_GUI_SMOKE",&smoke)&&smoke=="1"&&wxGetEnv("ENTROPY_WORKSPACE_SMOKE_HANDOFF_ZIP",&request)&&wxGetEnv("ENTROPY_WORKSPACE_SMOKE_MODEL",&model)){
                        wxUnsetEnv("ENTROPY_WORKSPACE_SMOKE_HANDOFF_ZIP");const auto p=into_path(request);
                        if(p.parent_path()==into_path(model).parent_path()&&p.filename()=="workspace-original-handoff.zip"){destination=into_u8(request);smoke_mode=true;}
                    }
                    if(destination.empty()){wxFileDialog file(&transfer,_L("Export original-slicer handoff ZIP"),"","original-slicer-handoff.zip",_L("ZIP archive (*.zip)")+"|*.zip",wxFD_SAVE|wxFD_OVERWRITE_PROMPT);if(file.ShowModal()!=wxID_OK)return;destination=into_u8(file.GetPath());}
                    const auto dest=into_path(from_u8(destination)),temp=dest.parent_path()/boost::filesystem::unique_path("sla-handoff-%%%%.zip");
                    try{
                        if(!current())throw std::runtime_error("Native geometry changed during original-slicer handoff.");
                        const auto components=m_plater->sla_print().geometry_components();
                        const auto vo=vector_options();const auto refs=sla::parse_variable_process_profiles(into_u8(profile_text));
                        const auto aux=sla::parse_variable_auxiliary_profiles(into_u8(auxiliary_text));const auto rules=sla::parse_variable_mechanisms(into_u8(mechanism_text));
                        const auto reference=include_machine->GetValue()?active_machine:std::optional<sla::LaserMachineProfile>{};
                        sla::LaserHandoffSummary result;
                        {Zipper zip(temp.string(),Zipper::FAST_COMPRESSION);
                         if(smoke_mode)result=sla::export_laser_original_handoff(zip,components,*stack,vo,refs,aux,rules,reference,source);
                         else{
                            wxProgressDialog progress(_L("Export original-slicer handoff ZIP"),_L("Calculating actual vector geometry..."),100,&transfer,wxPD_APP_MODAL|wxPD_AUTO_HIDE|wxPD_CAN_ABORT);
                            int prior=-1;result=sla::export_laser_original_handoff(zip,components,*stack,vo,refs,aux,rules,reference,source,[&](size_t k,size_t n){
                                const int value=int(100*k/n);if(!current())return false;if(value==prior)return true;prior=value;return progress.Update(value);});
                         }
                         zip.finalize();}
                        if(!current())throw std::runtime_error("Native geometry changed during original-slicer handoff.");
                        const auto ec=Slic3r::rename_file(temp.string(),dest.string());if(ec)throw std::runtime_error(ec.message());
                        notice->SetLabel(_L("Original-slicer handoff saved. Not a printer job.")+wxString::Format(" | %llu",static_cast<unsigned long long>(result.files)));
                    }catch(const std::exception& e){boost::system::error_code ignored;boost::filesystem::remove(temp,ignored);notice->SetLabel(from_u8(e.what()));}
                });
                resin_ui::show_dialog(transfer);
            });

            arc_draft->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){
                if(!stack||!vectors||!current()||!is_entropy_laser_sla_workspace())return;
                wxDialog draft(&dialog,wxID_ANY,_L("ARC offline scan draft ZIP"),wxDefaultPosition,FromDIP(wxSize(780,690)),wxDEFAULT_DIALOG_STYLE|wxRESIZE_BORDER);
                draft.SetName("entropy-sla-arc-draft-dialog");auto* panel=new wxBoxSizer(wxVERTICAL);
                auto* intro=new wxStaticText(&draft,wxID_ANY,_L("Offline lexical draft only. Actual native scan segments will be written as observed ARC XY record forms and re-read for verification. No machine initialization, Z motion, laser switching, auxiliary mechanisms or terminal record is generated. Do not send this draft to a printer."));
                intro->Wrap(FromDIP(730));panel->Add(intro,0,wxEXPAND|wxALL,FromDIP(7));
                const auto bounds=sla::variable_preview_bounds(*stack);
                const double ox=65.-(bounds.low.x()+bounds.high.x())*.5,oy=65.-(bounds.low.y()+bounds.high.y())*.5;
                auto field=[&](const wxString& caption,const wxString& value,const char* name){
                    panel->Add(new wxStaticText(&draft,wxID_ANY,caption),0,wxLEFT|wxTOP,FromDIP(5));
                    auto* c=new wxTextCtrl(&draft,wxID_ANY,value);c->SetName(name);panel->Add(c,0,wxEXPAND|wxALL,FromDIP(5));return c;};
                auto* mapping=field(_L("Raw coordinate assumption: scale, offset X, offset Y, max X, max Y (not calibrated)"),
                    "1,"+numeric_text(ox)+","+numeric_text(oy)+",130,130","entropy-sla-arc-draft-map");
                auto* tokens=field(_L("Raw reference E/F tokens: first layer, contour, fill (six integers)"),"40,1000,20,500,30,1000","entropy-sla-arc-draft-pairs");
                auto* short_pair=field(_L("Optional short-fill raw E/F (empty inherits fill)"),"","entropy-sla-arc-draft-short");
                auto* frame_intro=new wxStaticText(&draft,wxID_ANY,_L("Optional complete original-frame candidate: select an original job with the same physical Z schedule and matching path group sequence. Its literal control records and raw E/F references remain unchanged. Offline review only; no printer approval."));
                frame_intro->Wrap(FromDIP(730));panel->Add(frame_intro,0,wxEXPAND|wxALL,FromDIP(5));
                auto* z_offset=field(_L("Explicit nominal original raw Z offset (not calibrated)"),"0","entropy-sla-arc-frame-z");
                auto* source_row=new wxBoxSizer(wxHORIZONTAL);auto* browse_frame=new wxButton(&draft,wxID_ANY,_L("Select original ARC frame"));browse_frame->SetName("entropy-sla-arc-frame-source");
                auto* source_label=new wxStaticText(&draft,wxID_ANY,_L("No original job selected"));source_row->Add(browse_frame,0,wxALL,FromDIP(4));source_row->Add(source_label,1,wxALIGN_CENTER_VERTICAL|wxALL,FromDIP(4));panel->Add(source_row,0,wxEXPAND);
                std::string frame_source;
                auto* status_draft=new wxStaticText(&draft,wxID_ANY,"");status_draft->SetName("entropy-sla-arc-draft-status");panel->Add(status_draft,0,wxEXPAND|wxALL,FromDIP(5));
                auto* buttons=new wxBoxSizer(wxHORIZONTAL);auto* save_draft=new wxButton(&draft,wxID_ANY,_L("Export ARC offline scan draft ZIP"));save_draft->SetName("entropy-sla-arc-draft-save");
                buttons->Add(save_draft,0,wxALL,FromDIP(5));
                auto* save_frame=new wxButton(&draft,wxID_ANY,_L("Export complete ARC frame candidate"));save_frame->SetName("entropy-sla-arc-frame-save");save_frame->Enable(false);buttons->Add(save_frame,0,wxALL,FromDIP(5));buttons->AddStretchSpacer();buttons->Add(new wxButton(&draft,wxID_OK,_L("OK")),0,wxALL,FromDIP(5));panel->Add(buttons,0,wxEXPAND);
                auto* recipe_note=new wxStaticText(&draft,wxID_ANY,_L("Observed reference cycle: independent 0.10 mm first layer and 0.03 or 0.05 mm regular fixed grid, with two geometric contours and current clipped fill spacing. Source raw E/F fields are retained. If source or native group pattern does not match, export is refused."));
                recipe_note->Wrap(FromDIP(730));panel->Add(recipe_note,0,wxEXPAND|wxALL,FromDIP(5));
                auto* save_recipe=new wxButton(&draft,wxID_ANY,_L("Export ARC reference-cycle candidate"));save_recipe->SetName("entropy-sla-arc-recipe-save");save_recipe->Enable(false);panel->Add(save_recipe,0,wxALL|wxALIGN_RIGHT,FromDIP(6));draft.SetSizer(panel);draft.CentreOnParent();
                save_draft->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){
                    if(!current()||!is_entropy_laser_sla_workspace())return;
                    try{
                        auto values=[](const wxString& value){std::string s=into_u8(value);std::replace(s.begin(),s.end(),',',' ');return s;};
                        ArcDraftConfig config;std::string extra;std::istringstream map_input(values(mapping->GetValue()));map_input.imbue(std::locale::classic());
                        if(!(map_input>>config.scale>>config.offset_x>>config.offset_y>>config.width>>config.height)||(map_input>>extra))
                            throw std::runtime_error("Expected five explicit raw coordinate mapping values.");
                        auto parse_pair=[](long long e,long long f){if(e<0||e>1000000||f<1||f>1000000)throw std::runtime_error("Invalid raw E/F reference.");return ArcDraftRawPair{unsigned(e),unsigned(f)};};
                        std::istringstream token_input(values(tokens->GetValue()));long long fe,ff,ce,cf,ie,iff;
                        if(!(token_input>>fe>>ff>>ce>>cf>>ie>>iff)||(token_input>>extra))throw std::runtime_error("Expected six raw integer E/F reference values.");
                        config.first=parse_pair(fe,ff);config.contour=parse_pair(ce,cf);config.fill=parse_pair(ie,iff);
                        if(!short_pair->GetValue().IsEmpty()){
                            std::istringstream short_input(values(short_pair->GetValue()));long long se,sf;
                            if(!(short_input>>se>>sf)||(short_input>>extra))throw std::runtime_error("Expected two short-fill raw integer E/F values.");
                            config.short_fill=parse_pair(se,sf);
                        }
                        validate_arc_draft_config(config);
                        std::string destination;bool smoke_mode=false;wxString smoke,request,model;
                        if(wxGetEnv("ENTROPY_WORKSPACE_GUI_SMOKE",&smoke)&&smoke=="1"&&wxGetEnv("ENTROPY_WORKSPACE_SMOKE_ARC_DRAFT_ZIP",&request)&&wxGetEnv("ENTROPY_WORKSPACE_SMOKE_MODEL",&model)){
                            wxUnsetEnv("ENTROPY_WORKSPACE_SMOKE_ARC_DRAFT_ZIP");const auto p=into_path(request);
                            if(p.parent_path()==into_path(model).parent_path()&&p.filename()=="workspace-arc-offline-draft.zip"){destination=into_u8(request);smoke_mode=true;}
                        }
                        if(destination.empty()){
                            wxFileDialog file(&draft,_L("Export ARC offline scan draft ZIP"),"","arc-offline-scan-draft.zip",_L("ZIP archive (*.zip)")+"|*.zip",wxFD_SAVE|wxFD_OVERWRITE_PROMPT);
                            if(file.ShowModal()!=wxID_OK)return;destination=into_u8(file.GetPath());
                        }
                        const auto dest=into_path(from_u8(destination)),temp=dest.parent_path()/boost::filesystem::unique_path("arc-offline-draft-%%%%.zip");
                        try{
                            sla::VariableArcDraftSummary result;const auto vo=vector_options();
                            {Zipper zip(temp.string(),Zipper::FAST_COMPRESSION);
                             if(smoke_mode)result=sla::export_variable_arc_scan_draft(zip,*stack,vo,config);
                             else{wxProgressDialog progress(_L("Export ARC offline scan draft ZIP"),_L("Calculating actual vector geometry..."),100,&draft,wxPD_APP_MODAL|wxPD_AUTO_HIDE|wxPD_CAN_ABORT);
                                  int previous=-1;result=sla::export_variable_arc_scan_draft(zip,*stack,vo,config,[&](size_t k,size_t n){if(!current())return false;const int value=int(k*100/n);if(value==previous)return true;previous=value;return progress.Update(value);});}
                             zip.finalize();}
                            if(!current())throw std::runtime_error("Native geometry changed during ARC offline draft.");
                            const auto error=Slic3r::rename_file(temp.string(),dest.string());if(error)throw std::runtime_error(error.message());
                            status_draft->SetLabel(_L("ARC draft saved and re-read. Not a printer job.")+wxString::Format(" | %llu XY",static_cast<unsigned long long>(result.xy_records))+" | "+_L("Collapsed at raw precision")+wxString::Format(": %llu",static_cast<unsigned long long>(result.collapsed_visits)));
                        }catch(...){boost::system::error_code error;boost::filesystem::remove(temp,error);throw;}
                    }catch(const std::exception& e){status_draft->SetLabel(from_u8(e.what()));}
                });
                browse_frame->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){
                    wxString smoke,request,model;std::string path;
                    if(wxGetEnv("ENTROPY_WORKSPACE_GUI_SMOKE",&smoke)&&smoke=="1"&&wxGetEnv("ENTROPY_WORKSPACE_SMOKE_ARC_FRAME_SOURCE",&request)&&wxGetEnv("ENTROPY_WORKSPACE_SMOKE_MODEL",&model)){
                        wxUnsetEnv("ENTROPY_WORKSPACE_SMOKE_ARC_FRAME_SOURCE");const auto p=into_path(request);
                        if(p.parent_path()==into_path(model).parent_path()&&p.filename()=="workspace-arc-frame-source.gcode")path=into_u8(request);
                    }
                    if(path.empty()&&wxGetEnv("ENTROPY_WORKSPACE_GUI_SMOKE",&smoke)&&smoke=="1"&&wxGetEnv("ENTROPY_WORKSPACE_SMOKE_ARC_RECIPE_SOURCE",&request)&&wxGetEnv("ENTROPY_WORKSPACE_SMOKE_MODEL",&model)){
                        wxUnsetEnv("ENTROPY_WORKSPACE_SMOKE_ARC_RECIPE_SOURCE");const auto p=into_path(request);
                        if(p.parent_path()==into_path(model).parent_path()&&p.filename()=="workspace-arc-recipe-source.gcode")path=into_u8(request);
                    }
                    if(path.empty()){wxFileDialog file(&draft,_L("Select original ARC frame"),"","","G-code (*.gcode)|*.gcode",wxFD_OPEN|wxFD_FILE_MUST_EXIST);
                        if(file.ShowModal()!=wxID_OK)return;path=into_u8(file.GetPath());}
                    frame_source=path;source_label->SetLabel(from_path(into_path(from_u8(path)).filename()));save_frame->Enable(true);save_recipe->Enable(true);draft.Layout();
                });
                save_frame->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){
                    if(frame_source.empty()||!current()||!is_entropy_laser_sla_workspace())return;
                    try{
                        std::string raw=into_u8(mapping->GetValue()),extra;std::replace(raw.begin(),raw.end(),',',' ');std::istringstream in(raw);in.imbue(std::locale::classic());ArcDraftConfig config;double oz=0.;
                        if(!(in>>config.scale>>config.offset_x>>config.offset_y>>config.width>>config.height)||(in>>extra)||!z_offset->GetValue().ToDouble(&oz)||!std::isfinite(oz))
                            throw std::runtime_error("Invalid explicit ARC template raw coordinate or Z offset.");
                        validate_arc_draft_config(config);std::string destination;bool smoke_mode=false;wxString smoke,request,model;
                        if(wxGetEnv("ENTROPY_WORKSPACE_GUI_SMOKE",&smoke)&&smoke=="1"&&wxGetEnv("ENTROPY_WORKSPACE_SMOKE_ARC_FRAME_ZIP",&request)&&wxGetEnv("ENTROPY_WORKSPACE_SMOKE_MODEL",&model)){
                            wxUnsetEnv("ENTROPY_WORKSPACE_SMOKE_ARC_FRAME_ZIP");const auto p=into_path(request);
                            if(p.parent_path()==into_path(model).parent_path()&&p.filename()=="workspace-arc-frame-candidate.zip"){destination=into_u8(request);smoke_mode=true;}
                        }
                        if(destination.empty()){wxFileDialog file(&draft,_L("Export complete ARC frame candidate"),"","arc-frame-candidate-review.zip",_L("ZIP archive (*.zip)")+"|*.zip",wxFD_SAVE|wxFD_OVERWRITE_PROMPT);if(file.ShowModal()!=wxID_OK)return;destination=into_u8(file.GetPath());}
                        const auto dest=into_path(from_u8(destination)),temp=dest.parent_path()/boost::filesystem::unique_path("arc-frame-candidate-%%%%.zip");
                        try{
                            if(dest==into_path(from_u8(frame_source)))throw std::runtime_error("Output cannot overwrite the original ARC source.");
                            const auto vo=vector_options();sla::VariableArcFrameSummary result;
                            {Zipper zip(temp.string(),Zipper::FAST_COMPRESSION);
                             if(smoke_mode)result=sla::export_variable_arc_frame_candidate(zip,*stack,vo,config,oz,frame_source);
                             else{wxProgressDialog progress(_L("Export complete ARC frame candidate"),_L("Comparing explicit original records..."),100,&draft,wxPD_APP_MODAL|wxPD_AUTO_HIDE|wxPD_CAN_ABORT);int previous=-1;
                                  result=sla::export_variable_arc_frame_candidate(zip,*stack,vo,config,oz,frame_source,[&](size_t k,size_t n){if(!current())return false;const int value=int(k*100/n);if(value==previous)return true;previous=value;return progress.Update(value);});}
                             zip.finalize();}
                            if(!current())throw std::runtime_error("Native geometry changed during ARC template candidate.");
                            const auto error=Slic3r::rename_file(temp.string(),dest.string());if(error)throw std::runtime_error(error.message());
                            status_draft->SetLabel(_L("Complete ARC frame candidate saved for offline review. Not approved for machine use.")+wxString::Format(" | %llu",static_cast<unsigned long long>(result.visits)));
                        }catch(...){boost::system::error_code error;boost::filesystem::remove(temp,error);throw;}
                    }catch(const std::exception& e){status_draft->SetLabel(from_u8(e.what()));}
                });
                save_recipe->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){
                    if(frame_source.empty()||!current()||!is_entropy_laser_sla_workspace())return;
                    try{
                        std::string raw=into_u8(mapping->GetValue()),extra;std::replace(raw.begin(),raw.end(),',',' ');std::istringstream in(raw);in.imbue(std::locale::classic());ArcDraftConfig config;
                        if(!(in>>config.scale>>config.offset_x>>config.offset_y>>config.width>>config.height)||(in>>extra))throw std::runtime_error("Invalid explicit ARC recipe raw coordinate mapping.");
                        validate_arc_draft_config(config);std::string destination;bool smoke_mode=false;wxString smoke,request,model;
                        if(wxGetEnv("ENTROPY_WORKSPACE_GUI_SMOKE",&smoke)&&smoke=="1"&&wxGetEnv("ENTROPY_WORKSPACE_SMOKE_ARC_RECIPE_ZIP",&request)&&wxGetEnv("ENTROPY_WORKSPACE_SMOKE_MODEL",&model)){
                            wxUnsetEnv("ENTROPY_WORKSPACE_SMOKE_ARC_RECIPE_ZIP");const auto p=into_path(request);
                            if(p.parent_path()==into_path(model).parent_path()&&p.filename()=="workspace-arc-reference-recipe.zip"){destination=into_u8(request);smoke_mode=true;}
                        }
                        if(destination.empty()){wxFileDialog file(&draft,_L("Export ARC reference-cycle candidate"),"","arc-reference-recipe-review.zip",_L("ZIP archive (*.zip)")+"|*.zip",wxFD_SAVE|wxFD_OVERWRITE_PROMPT);if(file.ShowModal()!=wxID_OK)return;destination=into_u8(file.GetPath());}
                        const auto dest=into_path(from_u8(destination)),temp=dest.parent_path()/boost::filesystem::unique_path("arc-reference-recipe-%%%%.zip");
                        try{
                            if(dest==into_path(from_u8(frame_source)))throw std::runtime_error("Output cannot overwrite the original ARC source.");
                            auto snapshot=m_plater->sla_print().capture_variable_sla_geometry();auto vo=vector_options();
                            if(smoke_mode){
                                // Separate real closed cube smoke geometry with a non-integral
                                // terminal nominal slab. Production always uses the actual plate.
                                snapshot={};sla::VariableSLAObjectSnapshot object;
                                object.shell=make_cube(4,4,.31);object.bed=object.shell.bounding_box().min.z();object.instances.push_back({Point(0,0),0.});
                                snapshot.objects.push_back(std::move(object));vo.spacing_mm=.2;vo.contour_gap_mm=.1;vo.density_percent=100.;vo.alternate=false;vo.angle_degrees=0.;
                            }
                            sla::ArcRecipeExportSummary result;
                            {Zipper zip(temp.string(),Zipper::FAST_COMPRESSION);
                             if(smoke_mode)result=sla::export_arc_reference_recipe_candidate(zip,snapshot,vo,config,frame_source);
                             else{wxProgressDialog progress(_L("Export ARC reference-cycle candidate"),_L("Calculating actual vector geometry..."),100,&draft,wxPD_APP_MODAL|wxPD_AUTO_HIDE|wxPD_CAN_ABORT);int previous=-1;
                                  result=sla::export_arc_reference_recipe_candidate(zip,snapshot,vo,config,frame_source,[&](size_t k,size_t n){if(!current())return false;const int value=int(k*100/n);if(value==previous)return true;previous=value;return progress.Update(value);});}
                             zip.finalize();}
                            if(!current())throw std::runtime_error("Native geometry changed during ARC reference recipe candidate.");
                            const auto error=Slic3r::rename_file(temp.string(),dest.string());if(error)throw std::runtime_error(error.message());
                            status_draft->SetLabel(_L("ARC reference-cycle candidate saved. Not approved for machine use.")+wxString::Format(" | %llu / %llu",static_cast<unsigned long long>(result.source_layers),static_cast<unsigned long long>(result.target_layers)));
                        }catch(...){boost::system::error_code error;boost::filesystem::remove(temp,error);throw;}
                    }catch(const std::exception& e){status_draft->SetLabel(from_u8(e.what()));}
                });
                resin_ui::show_dialog(draft);
            });

            auto persist_workspace=[&]()->bool{
                try {
                    if(!current())throw std::runtime_error("SLA plate or geometry changed; settings not saved.");
                    sla::VariableWorkspaceState state;state.layers=inputs();state.vectors=vector_options();state.profiles=into_u8(profile_text);state.auxiliary=into_u8(auxiliary_text);state.overrides=into_u8(override_text);state.segment_profiles=into_u8(segment_text);state.travel_reference=into_u8(travel_text);state.mechanism_reference=into_u8(mechanism_text);
                    // Remember valid inactive vector inputs without activating them.
                    double inactive=0.;
                    if(state.vectors.concentric&&angle->GetValue().ToDouble(&inactive)&&std::isfinite(inactive)&&inactive>=0.&&inactive<180.)state.vectors.angle_degrees=inactive;
                    if(state.vectors.contour_passes<=1&&contour_gap->GetValue().ToDouble(&inactive)&&std::isfinite(inactive)&&inactive>=.01&&inactive<=3.)state.vectors.contour_gap_mm=inactive;
                    auto encoded=sla::encode_variable_workspace(state);
                    if(encoded==sla::encode_variable_workspace(sla::VariableWorkspaceState{}))encoded.clear();
                    if(encoded!=workspace_plate->variable_sla_workspace()){
                        m_plater->take_snapshot(_u8L("Edit plate laser SLA analysis settings"));
                        workspace_plate->set_variable_sla_workspace(encoded);
                        m_plater->update_project_dirty_from_presets();m_plater->set_plater_dirty(true);m_plater->update_title_dirty_status();
                    }
                    status->SetLabel(_L("Laser analysis settings saved for this plate. Save the 3MF project to keep them."));
                    return true;
                }catch(const std::exception& e){
                    status->SetLabel(_L("Laser analysis settings were not saved: ")+from_u8(e.what()));dialog.Layout();return false;
                }
            };
            dialog.Bind(wxEVT_BUTTON,[&](wxCommandEvent&){
                if(persist_workspace()){if(job){close_pending=true;request_cancel();}else dialog.EndModal(wxID_OK);}
            },wxID_OK);
            dialog.Bind(wxEVT_CLOSE_WINDOW,[&](wxCloseEvent& event){
                if(persist_workspace()){
                    if(job&&event.CanVeto()){close_pending=true;request_cancel();event.Veto();return;}
                    event.Skip();return;
                }
                if(wxMessageBox(_L("Some laser analysis settings are invalid. Close without saving those changes?"),_L("Variable layer SLA analysis"),wxYES_NO|wxNO_DEFAULT|wxICON_WARNING,&dialog)==wxYES){event.Skip();return;}
                if(event.CanVeto())event.Veto();
            });
            resin_ui::show_dialog(dialog);job_timer.Stop();
            if(job){job->cancel.store(true,std::memory_order_release);if(job->worker.joinable())job->worker.join();job.reset();}
        });

        auto* machine_profiles=new wxButton(selector,wxID_ANY,_L("Laser machine profiles"));
        machine_profiles->SetName("entropy-laser-machine-profiles");
        resin_ui::decorate(machine_profiles,"config",20);
        selector_sizer->Insert(3,machine_profiles,0,wxALIGN_CENTER_VERTICAL|wxALL,FromDIP(4));
        machine_profiles->Bind(wxEVT_UPDATE_UI,[this,machine_profiles,selector](wxUpdateUIEvent& e){
            const bool visible=is_entropy_laser_sla_workspace();
            if(machine_profiles->IsShown()!=visible){machine_profiles->Show(visible);selector->Layout();}
            e.Enable(visible);
        });
        machine_profiles->Bind(wxEVT_BUTTON,[this](wxCommandEvent&){
            if(!is_entropy_laser_sla_workspace())return;
            try{
                auto bank=sla::decode_laser_machine_bank(wxGetApp().app_config->get("entropy_laser_machine_bank"));
                if(bank.profiles.empty())bank.profiles.push_back(sla::empty_laser_machine_profile(into_u8(_L("New laser profile"))));
                wxDialog dlg(this,wxID_ANY,_L("Independent laser machine reference library"),wxDefaultPosition,FromDIP(wxSize(1040,720)),wxDEFAULT_DIALOG_STYLE|wxRESIZE_BORDER);
                dlg.SetName("entropy-laser-machine-dialog");
                auto* layout=new wxBoxSizer(wxVERTICAL);
                auto* help=new wxStaticText(&dlg,wxID_ANY,_L("Original CFG values are offline references, not verified machine settings. Unknown is shown as <unknown>; zero and original enum text remain distinct. Nothing is applied to the LCD configuration or transmitted to hardware."));
                help->Wrap(FromDIP(990));layout->Add(help,0,wxALL|wxEXPAND,FromDIP(8));
                auto* top=new wxBoxSizer(wxHORIZONTAL);
                auto* choice=new wxChoice(&dlg,wxID_ANY);choice->SetName("entropy-laser-machine-choice");
                auto* name=new wxTextCtrl(&dlg,wxID_ANY);name->SetName("entropy-laser-machine-name");
                top->Add(choice,1,wxALL|wxEXPAND,FromDIP(5));top->Add(name,1,wxALL|wxEXPAND,FromDIP(5));
                auto* make=new wxButton(&dlg,wxID_ANY,_L("New laser profile"));make->SetName("entropy-laser-machine-new");
                auto* duplicate=new wxButton(&dlg,wxID_ANY,_L("Duplicate laser profile"));
                auto* import=new wxButton(&dlg,wxID_ANY,_L("Import factory CFG or profile JSON"));import->SetName("entropy-laser-machine-import");
                top->Add(make,0,wxALL,FromDIP(5));top->Add(duplicate,0,wxALL,FromDIP(5));top->Add(import,0,wxALL,FromDIP(5));layout->Add(top,0,wxEXPAND);
                auto* grid=new wxGrid(&dlg,wxID_ANY,wxDefaultPosition,wxDefaultSize);
                grid->SetName("entropy-laser-machine-grid");grid->CreateGrid(0,5);
                for(int c=0;c<5;++c)grid->SetColLabelValue(c,std::array<wxString,5>{_L("Parameter group"),_L("Parameter"),_L("Original key"),_L("Imported reference"),_L("Editable offline reference")}[c]);
                grid->SetColSize(0,FromDIP(100));grid->SetColSize(1,FromDIP(190));grid->SetColSize(2,FromDIP(178));grid->SetColSize(3,FromDIP(205));grid->SetColSize(4,FromDIP(210));
                grid->SetRowLabelSize(FromDIP(38));grid->DisableDragRowSize();layout->Add(grid,1,wxEXPAND|wxALL,FromDIP(7));
                auto* bottom=new wxBoxSizer(wxHORIZONTAL);
                auto* restore=new wxButton(&dlg,wxID_ANY,_L("Restore imported reference"));restore->SetName("entropy-laser-machine-restore");
                auto* save=new wxButton(&dlg,wxID_ANY,_L("Export offline profile JSON"));save->SetName("entropy-laser-machine-export");
                auto* ok=new wxButton(&dlg,wxID_OK,_L("Save laser profiles"));ok->SetName("entropy-laser-machine-save");
                bottom->Add(restore,0,wxALL,FromDIP(4));bottom->Add(save,0,wxALL,FromDIP(4));bottom->AddStretchSpacer();
                bottom->Add(ok,0,wxALL,FromDIP(4));bottom->Add(new wxButton(&dlg,wxID_CANCEL,_L("Cancel")),0,wxALL,FromDIP(4));layout->Add(bottom,0,wxEXPAND);
                auto* status=new wxStaticText(&dlg,wxID_ANY,"");status->SetName("entropy-laser-machine-status");layout->Add(status,0,wxALL|wxEXPAND,FromDIP(5));
                dlg.SetSizer(layout);dlg.CentreOnParent();
                std::vector<sla::LaserMachineKey> visible_keys;
                const wxString unknown="<unknown>";
                auto display=[&](const std::optional<std::string>& v){return v?from_u8(*v):unknown;};
                auto group=[](const std::string& g)->wxString{
                    if(g=="general")return _L("General reference");
                    if(g=="platform")return _L("Build area");
                    if(g=="scan")return _L("Scan reference");
                    if(g=="layer")return _L("Layer reference");
                    if(g=="zaxis")return _L("Z axis reference");
                    if(g=="scraper")return _L("Scraper reference");
                    if(g=="detach")return _L("Release reference");
                    if(g=="calibration")return _L("Calibration reference");
                    if(g=="pump")return _L("Pump reference");
                    if(g=="delay")return _L("Laser delay reference");
                    return _L("Unknown original field");
                };
                auto unique_name=[&](std::string base){
                    if(base.empty())base="Laser profile";
                    if(base.size()>110)base="Laser profile";
                    const auto used=[&](const std::string& n){return std::any_of(bank.profiles.begin(),bank.profiles.end(),[&](const auto& p){return p.name==n;});};
                    std::string result=base;for(unsigned i=2;used(result);++i)result=base+" "+std::to_string(i);return result;
                };
                auto refresh=[&]{
                    grid->DisableCellEditControl();grid->BeginBatch();
                    if(grid->GetNumberRows())grid->DeleteRows(0,grid->GetNumberRows());
                    visible_keys.clear();choice->Clear();
                    for(const auto& p:bank.profiles)choice->Append(from_u8(p.name));
                    choice->SetSelection(int(bank.active));const auto& p=bank.profiles[bank.active];name->ChangeValue(from_u8(p.name));
                    for(const auto& row:p.fields)visible_keys.push_back(row.first);
                    std::stable_sort(visible_keys.begin(),visible_keys.end(),[](const auto& a,const auto& b){
                        const auto* ad=sla::laser_machine_definition(a);const auto* bd=sla::laser_machine_definition(b);
                        if(bool(ad)!=bool(bd))return ad!=nullptr;
                        if(ad&&bd&&std::string(ad->group)!=bd->group)return std::string(ad->group)<bd->group;
                        return a<b;
                    });
                    grid->AppendRows(int(visible_keys.size()));
                    size_t known=0,changed=0;
                    for(size_t i=0;i<visible_keys.size();++i){
                        const auto& k=visible_keys[i];const auto& v=p.fields.at(k);const auto* def=sla::laser_machine_definition(k);
                        if(v.current)++known;if(v.current!=v.reference)++changed;
                        const int r=int(i);grid->SetCellValue(r,0,group(def?def->group:""));
                        grid->SetCellValue(r,1,def?wxGetTranslation(from_u8(def->label)):_L("Unknown original field"));
                        grid->SetCellValue(r,2,from_u8(k.first+"."+k.second));grid->SetCellValue(r,3,display(v.reference));grid->SetCellValue(r,4,display(v.current));
                        for(int col=0;col<4;++col)grid->SetReadOnly(r,col,true);
                        grid->SetReadOnly(r,4,def==nullptr);
                    }
                    grid->EndBatch();
                    status->SetLabel(_L("Reference fields / configured / edited")+wxString::Format(": %llu / %llu / %llu",static_cast<unsigned long long>(visible_keys.size()),static_cast<unsigned long long>(known),static_cast<unsigned long long>(changed)));
                };
                auto commit_edits=[&]()->bool{
                    try{
                        grid->SaveEditControlValue();grid->DisableCellEditControl();
                        auto candidate=bank;auto& p=candidate.profiles[candidate.active];p.name=into_u8(name->GetValue());
                        for(size_t i=0;i<visible_keys.size();++i){
                            const auto& k=visible_keys[i];const auto& original=p.fields.at(k).current;const auto v=grid->GetCellValue(int(i),4);
                            if(v==display(original))continue;
                            sla::edit_laser_machine_reference(p,k,v==unknown?std::optional<std::string>{}:std::optional<std::string>{into_u8(v)});
                        }
                        (void)sla::encode_laser_machine_bank(candidate);bank=std::move(candidate);return true;
                    }catch(const std::exception& e){status->SetLabel(from_u8(e.what()));return false;}
                };
                choice->Bind(wxEVT_CHOICE,[&](wxCommandEvent&){
                    int next=choice->GetSelection();if(next<0||size_t(next)>=bank.profiles.size())return;
                    if(commit_edits()){bank.active=size_t(next);refresh();}else choice->SetSelection(int(bank.active));
                });
                make->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){
                    if(!commit_edits())return;if(bank.profiles.size()>=16){status->SetLabel(_L("Profile limit reached"));return;}
                    bank.profiles.push_back(sla::empty_laser_machine_profile(unique_name(into_u8(_L("New laser profile")))));bank.active=bank.profiles.size()-1;refresh();
                });
                duplicate->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){
                    if(!commit_edits())return;if(bank.profiles.size()>=16){status->SetLabel(_L("Profile limit reached"));return;}
                    auto p=bank.profiles[bank.active];p.name=unique_name(p.name);bank.profiles.push_back(std::move(p));bank.active=bank.profiles.size()-1;refresh();
                });
                restore->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){
                    sla::restore_laser_machine_reference(bank.profiles[bank.active]);refresh();status->SetLabel(_L("Imported reference restored locally. No hardware settings changed."));
                });
                import->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){
                    if(!commit_edits())return;std::string path;wxString smoke,request,model;
                    if(wxGetEnv("ENTROPY_WORKSPACE_GUI_SMOKE",&smoke)&&smoke=="1"&&wxGetEnv("ENTROPY_WORKSPACE_SMOKE_LASER_MACHINE_CFG",&request)&&wxGetEnv("ENTROPY_WORKSPACE_SMOKE_MODEL",&model)){
                        wxUnsetEnv("ENTROPY_WORKSPACE_SMOKE_LASER_MACHINE_CFG");const auto p=into_path(request);
                        if(p.parent_path()==into_path(model).parent_path()&&p.filename()=="workspace-laser-machine.cfg")path=into_u8(request);
                    }
                    if(path.empty()){wxFileDialog file(&dlg,_L("Import factory CFG or profile JSON"),"","","CFG / JSON (*.cfg;*.json)|*.cfg;*.json",wxFD_OPEN|wxFD_FILE_MUST_EXIST);if(file.ShowModal()!=wxID_OK)return;path=into_u8(file.GetPath());}
                    try{
                        const auto p=into_path(from_u8(path));auto candidate=bank;
                        if(p.extension()==".json"){
                            if(boost::filesystem::file_size(p)>sla::laser_machine_bank_limit)throw std::runtime_error("Laser machine reference bank exceeds size limit.");
                            std::ifstream in(std::filesystem::u8path(path),std::ios::binary);std::string bytes((std::istreambuf_iterator<char>(in)),std::istreambuf_iterator<char>());
                            auto other=sla::decode_laser_machine_bank(bytes);if(other.profiles.empty())throw std::runtime_error("No offline profiles to import.");
                            if(candidate.profiles.size()+other.profiles.size()>16)throw std::runtime_error("Profile limit reached.");
                            for(auto& profile:other.profiles){
                                const auto base=profile.name;unsigned seq=2;
                                while(std::any_of(candidate.profiles.begin(),candidate.profiles.end(),[&](const auto& x){return x.name==profile.name;}))profile.name=base+" "+std::to_string(seq++);
                                candidate.profiles.push_back(std::move(profile));
                            }
                        }else{
                            if(candidate.profiles.size()>=16)throw std::runtime_error("Profile limit reached.");
                            candidate.profiles.push_back(sla::import_laser_machine_profile(inspect_arc_factory_cfg(path),unique_name(p.stem().string())));
                        }
                        candidate.active=candidate.profiles.size()-1;(void)sla::encode_laser_machine_bank(candidate);bank=std::move(candidate);refresh();
                    }catch(const std::exception& e){status->SetLabel(from_u8(e.what()));}
                });
                save->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){
                    if(!commit_edits())return;
                    wxFileDialog file(&dlg,_L("Export offline profile JSON"),"","laser-reference-profiles.json","JSON (*.json)|*.json",wxFD_SAVE|wxFD_OVERWRITE_PROMPT);
                    if(file.ShowModal()!=wxID_OK)return;const auto dest=into_path(file.GetPath());const auto temp=dest.parent_path()/boost::filesystem::unique_path("laser-profile-%%%%.tmp");
                    try{
                        const auto bytes=sla::encode_laser_machine_bank(bank);
                        std::ofstream out(std::filesystem::u8path(temp.string()),std::ios::binary);out.write(bytes.data(),std::streamsize(bytes.size()));out.close();if(!out)throw std::runtime_error("Cannot write offline profile file.");
                        const auto ec=Slic3r::rename_file(temp.string(),dest.string());if(ec)throw std::runtime_error(ec.message());
                        status->SetLabel(_L("Offline profile JSON saved. Not a printer job."));
                    }catch(const std::exception& e){boost::system::error_code ignored;boost::filesystem::remove(temp,ignored);status->SetLabel(from_u8(e.what()));}
                });
                dlg.Bind(wxEVT_BUTTON,[&](wxCommandEvent&){
                    if(!commit_edits())return;
                    try{wxGetApp().app_config->set("entropy_laser_machine_bank",sla::encode_laser_machine_bank(bank));dlg.EndModal(wxID_OK);}
                    catch(const std::exception& e){status->SetLabel(from_u8(e.what()));}
                },wxID_OK);
                refresh();resin_ui::show_dialog(dlg);
            }catch(const std::exception& e){wxMessageBox(from_u8(e.what()),_L("Laser machine profiles"),wxOK|wxICON_ERROR,this);}
        });

        auto* laser_workspace=new wxButton(groups[OutputTools],wxID_ANY,_L("Laser SLA analysis workspace"));
        laser_workspace->SetName("entropy-sla-laser-workspace");
        add_tool(laser_workspace,OutputTools,"hub");
        laser_workspace->Bind(wxEVT_UPDATE_UI,[this,laser_workspace,workspace](wxUpdateUIEvent& evt){
            const bool visible=is_entropy_laser_sla_workspace();
            if(laser_workspace->IsShown()!=visible){laser_workspace->Show(visible);workspace->Layout();workspace->FitInside();}
            evt.Enable(visible);
        });
        laser_workspace->Bind(wxEVT_BUTTON,[this,arc_check,arc_config,laser_vectors,variable_vectors,exposure_ready](wxCommandEvent&){
            if(!is_entropy_laser_sla_workspace())return;
            wxButton* selected=nullptr;
            {
                wxDialog dialog(this,wxID_ANY,_L("Laser SLA analysis workspace"),wxDefaultPosition,FromDIP(wxSize(780,550)),
                    wxDEFAULT_DIALOG_STYLE|wxRESIZE_BORDER);
                dialog.SetName("entropy-sla-laser-workspace-dialog");
                auto* layout=new wxBoxSizer(wxVERTICAL);
                auto* intro=new wxStaticText(&dialog,wxID_ANY,_L("Separate workflows for new slice geometry, legacy job evidence and factory configuration. No device commands are generated or executed."));
                intro->Wrap(FromDIP(680));layout->Add(intro,0,wxALL|wxEXPAND,FromDIP(10));
                const bool ready=exposure_ready();
                wxString availability=ready?
                    _L("Native slice geometry ready")+wxString::Format(": %llu",static_cast<unsigned long long>(m_plater->sla_print().exposure_layer_heights().size())):
                    _L("Slice the active resin plate first to enable native geometry analysis.");
                auto* state=new wxStaticText(&dialog,wxID_ANY,availability);
                state->SetName("entropy-sla-laser-workspace-status");layout->Add(state,0,wxALL|wxEXPAND,FromDIP(8));
                auto section=[&](const wxString& title,const wxString& description,const wxString& name,wxButton* target,bool enabled){
                    auto* card=new wxStaticBoxSizer(wxVERTICAL,&dialog,title);
                    auto* label=new wxStaticText(card->GetStaticBox(),wxID_ANY,description);
                    label->Wrap(FromDIP(640));card->Add(label,0,wxALL|wxEXPAND,FromDIP(6));
                    auto* open=new wxButton(card->GetStaticBox(),wxID_ANY,_L("Open analysis"));
                    resin_ui::decorate(open,target==laser_vectors?"vector":target==variable_vectors?"variable":target==arc_check?"arc":"config",28);
                    open->SetName(name);open->Enable(enabled);card->Add(open,0,wxALL|wxALIGN_RIGHT,FromDIP(6));
                    open->Bind(wxEVT_BUTTON,[&dialog,&selected,target](wxCommandEvent&){selected=target;dialog.EndModal(wxID_OK);});
                    layout->Add(card,0,wxALL|wxEXPAND,FromDIP(6));
                };
                section(_L("Native slice vector geometry"),_L("Analyze current plate contours and hatch lines in scene millimeters; export neutral geometry only."),
                    "entropy-sla-laser-workspace-native",laser_vectors,ready);
                section(_L("Variable layer physical geometry"),_L("Plan shared layer heights, inspect real cross sections and export neutral layer statistics and vectors."),
                    "entropy-sla-laser-workspace-variable",variable_vectors,ready);
                section(_L("Original ARC job evidence"),_L("Inspect original raw XY records, layer paths and statistics. Raw coordinates are not calibrated scene millimeters."),
                    "entropy-sla-laser-workspace-arc",arc_check,true);
                section(_L("Factory and controller source evidence"),_L("Compare the original configuration files without applying, rewriting or transmitting settings."),
                    "entropy-sla-laser-workspace-config",arc_config,true);
                layout->AddStretchSpacer();
                layout->Add(dialog.CreateSeparatedButtonSizer(wxCANCEL),0,wxALL|wxEXPAND,FromDIP(8));
                dialog.SetSizerAndFit(layout);dialog.SetMinSize(dialog.GetSize());dialog.CentreOnParent();
                if(resin_ui::show_dialog(dialog)!=wxID_OK)selected=nullptr;
            }
            if(!selected||!is_entropy_laser_sla_workspace())return;
            if((selected==laser_vectors||selected==variable_vectors)&&!exposure_ready())return;
            // End the selector before launching the existing native dialog.
            // The selection cannot accidentally invoke an unrelated tool.
            wxCommandEvent launch(wxEVT_BUTTON,selected->GetId());launch.SetEventObject(selected);
            selected->GetEventHandler()->ProcessEvent(launch);
        });

        // The original desktop software checks detached regions against the
        // preceding layer including supports. Use the actual native merged
        // layers, not a second mesh slicer or the selected object's raw shell.
        auto* islands = new wxButton(groups[InspectTools], wxID_ANY, _L("Island detection"));
        islands->SetName("entropy-sla-island-check");
        add_tool(islands,InspectTools,"islands");
        islands->Bind(wxEVT_UPDATE_UI, [this, islands, workspace, exposure_ready](wxUpdateUIEvent& evt) {
            const bool visible = m_plater && m_plater->printer_technology() == ptSLA;
            if (islands->IsShown() != visible) { islands->Show(visible); workspace->Layout();workspace->FitInside(); }
            evt.Enable(exposure_ready());
        });
        islands->Bind(wxEVT_BUTTON, [this, exposure_ready](wxCommandEvent&) {
            if (!exposure_ready()) return;
            const int plate = m_plater->get_partplate_list().get_curr_plate_index();
            wxTextEntryDialog threshold(this, _L("Minimum island area in square millimeters (0 - 1000)"),
                _L("Island detection"), "0.01");
            if (threshold.ShowModal() != wxID_OK || !exposure_ready() ||
                plate != m_plater->get_partplate_list().get_curr_plate_index()) return;
            double min_area = 0.;
            if (!threshold.GetValue().ToDouble(&min_area) || !std::isfinite(min_area) ||
                min_area < 0. || min_area > 1000.) {
                wxMessageBox(_L("Enter a valid island area from 0 to 1000."), _L("Island detection"), wxOK | wxICON_WARNING, this);
                return;
            }
            SLAIslandReport report;
            try {
                wxBusyCursor busy;
                report = m_plater->sla_print().island_report(min_area);
            } catch (const std::exception &e) {
                wxMessageBox(from_u8(e.what()), _L("Island detection"), wxOK | wxICON_ERROR, this);
                return;
            }
            wxString summary = _L("Layers checked") + wxString::Format(": %llu\n", static_cast<unsigned long long>(report.checked_layers)) +
                _L("Layers with islands") + wxString::Format(": %llu\n", static_cast<unsigned long long>(report.affected_layers)) +
                _L("Disconnected regions") + wxString::Format(": %llu\n", static_cast<unsigned long long>(report.disconnected_regions)) +
                _L("Total disconnected area") + wxString::Format(": %.3f mm²\n", report.disconnected_area_mm2) +
                _L("Checks model, supports and pad together. Weak but connected regions may still fail in printing.");
            if (report.findings.empty()) {
                wxMessageBox(summary, _L("Island detection"), wxOK | wxICON_INFORMATION, this);
                return;
            }
            if (report.disconnected_regions > report.findings.size())
                summary += "\n" + _L("Showing the first 100 regions; totals include all detected regions.");
            summary += "\n" + _L("Select a region to jump to its exposure layer (XY is the bounding box center).");
            wxArrayString choices;
            for (const auto &finding : report.findings)
                choices.Add(wxString::Format(_L("Layer %llu | Z %.3f mm | X %.2f Y %.2f | Area %.4f mm²"),
                    static_cast<unsigned long long>(finding.layer + 1), finding.z_mm,
                    finding.region.center_x_mm, finding.region.center_y_mm, finding.region.area_mm2));
            wxSingleChoiceDialog choose(this, summary, _L("Island detection"), choices);
            if (choose.ShowModal() != wxID_OK || !exposure_ready() ||
                plate != m_plater->get_partplate_list().get_curr_plate_index()) return;
            const int idx = choose.GetSelection();
            if (idx >= 0 && size_t(idx) < report.findings.size())
                m_plater->show_sla_island_layers(report.affected_layer_indices, min_area, report.findings[size_t(idx)].layer);
        });

        auto* repair_islands = new wxButton(groups[InspectTools], wxID_ANY, _L("Add island supports"));
        repair_islands->SetName("entropy-sla-island-repair");
        add_tool(repair_islands,InspectTools,"repair");
        repair_islands->Bind(wxEVT_UPDATE_UI, [this, repair_islands, workspace, exposure_ready](wxUpdateUIEvent& evt) {
            const bool visible = m_plater && m_plater->printer_technology() == ptSLA;
            if (repair_islands->IsShown() != visible) { repair_islands->Show(visible); workspace->Layout();workspace->FitInside(); }
            evt.Enable(exposure_ready());
        });
        *run_origin_repair=[this,exposure_ready,requested_origin_repair,last_repair_review](){
            const auto requested_sources=*requested_origin_repair;requested_origin_repair->clear();
            const std::optional<size_t> initial_source=requested_sources.size()==1?std::optional<size_t>(requested_sources.front()):std::nullopt;
            const auto initial_batch=requested_sources.size()>1?requested_sources:std::vector<size_t>{};
            if (!exposure_ready()) return;
            const auto* print = &m_plater->sla_print();
            const auto stamp = print->step_state_with_timestamp(slapsRasterize).timestamp;
            const int plate = m_plater->get_partplate_list().get_curr_plate_index();
            SLAIslandSupportPlan plan;
            try {
                wxBusyCursor busy;
                plan = print->island_support_plan(.01,1,1.5,{},.20,initial_source,initial_batch);
            } catch (const std::exception& e) {
                wxMessageBox(from_u8(e.what()), _L("Add island supports"), wxOK | wxICON_ERROR, this);
                return;
            }
            std::optional<size_t> prepared_weak_layer,prepared_source_layer=initial_source;std::vector<size_t> prepared_batch=initial_batch;double prepared_ratio=.20;
            auto summarize=[&] {
                wxString text=(prepared_weak_layer?_L("Uncovered weak regions"):_L("Disconnected regions"))+wxString::Format(": %llu\n",static_cast<unsigned long long>(plan.regions))+
                    _L("New surface contacts")+wxString::Format(": %llu\n",static_cast<unsigned long long>(plan.added_points))+
                    _L("Regions without a new contact")+wxString::Format(": %llu\n",static_cast<unsigned long long>(plan.unresolved_regions))+
                    _L("Requested geometric contacts")+wxString::Format(": %llu\n",static_cast<unsigned long long>(plan.requested_contacts))+
                    _L("Regions reaching requested contact count")+wxString::Format(": %llu\n",static_cast<unsigned long long>(plan.fully_sampled_regions));
                if(prepared_source_layer)text+="\n"+_L("Selected isolated source layer")+wxString::Format(": %llu",static_cast<unsigned long long>(*prepared_source_layer+1));
                if(!prepared_batch.empty()){text+="\n"+_L("Selected isolated source layers")+wxString::Format(": %llu | ",static_cast<unsigned long long>(prepared_batch.size()));for(size_t i=0;i<std::min(size_t(20),prepared_batch.size());++i){if(i)text+=", ";text+=wxString::Format("%llu",static_cast<unsigned long long>(prepared_batch[i]+1));}if(prepared_batch.size()>20)text+="…";}
                if(plan.limited)text+="\n"+_L("Island repair exceeded its work limit. No partial edits will be applied.");
                else if(plan.edits.empty())text+="\n"+_L("No new contact was found. Enable supports on affected models, or place supports manually.");
                return text+"\n"+_L("Existing contacts will be retained. Affected automatic contacts become editable manual contacts; instances of the same model share contacts.")+
                    "\n"+_L("Contact spacing is geometric only, not a support strength guarantee. Review islands after reslicing.");
            };
            wxDialog confirm(this, wxID_ANY, _L("Add island supports"), wxDefaultPosition,
                wxDefaultSize, wxDEFAULT_DIALOG_STYLE | wxRESIZE_BORDER);
            confirm.SetName("entropy-sla-island-repair-confirm");
            auto* content = new wxBoxSizer(wxVERTICAL);
            auto* summary = new wxStaticText(&confirm, wxID_ANY, summarize());
            summary->SetName("entropy-sla-island-plan-summary");summary->Wrap(FromDIP(510));
            content->Add(summary,1,wxEXPAND|wxALL,FromDIP(12));
            auto* weak_mode=new wxCheckBox(&confirm,wxID_ANY,_L("Plan contacts for a weak contact layer instead of disconnected islands"));
            weak_mode->SetName("entropy-sla-repair-weak");content->Add(weak_mode,0,wxEXPAND|wxALL,FromDIP(8));
            auto* settings=new wxFlexGridSizer(6,2,FromDIP(6),FromDIP(6));
            settings->Add(new wxStaticText(&confirm,wxID_ANY,_L("Weak contact layer number")),0,wxALIGN_CENTER_VERTICAL);
            const size_t available_layers=std::min<size_t>(print->print_layers().size(),20000);
            auto* weak_layer=new wxSpinCtrl(&confirm,wxID_ANY,"1",wxDefaultPosition,wxDefaultSize,wxSP_ARROW_KEYS,1,int(std::max<size_t>(available_layers,1)),1);
            weak_layer->SetName("entropy-sla-repair-weak-layer");weak_layer->Enable(false);settings->Add(weak_layer,1,wxEXPAND);
            settings->Add(new wxStaticText(&confirm,wxID_ANY,_L("Minimum layer contact (%)")),0,wxALIGN_CENTER_VERTICAL);
            auto* weak_ratio=new wxTextCtrl(&confirm,wxID_ANY,"20");
            weak_ratio->SetName("entropy-sla-repair-weak-ratio");weak_ratio->Enable(false);settings->Add(weak_ratio,1,wxEXPAND);
            settings->Add(new wxStaticText(&confirm,wxID_ANY,_L("Isolated source layer (0 = all islands)")),0,wxALIGN_CENTER_VERTICAL);
            auto* source_layer=new wxSpinCtrl(&confirm,wxID_ANY,"0",wxDefaultPosition,wxDefaultSize,wxSP_ARROW_KEYS,0,int(available_layers),initial_source?int(*initial_source+1):0);
            source_layer->SetName("entropy-sla-repair-source-layer");source_layer->SetValue(initial_source?int(*initial_source+1):0);settings->Add(source_layer,1,wxEXPAND);
            settings->Add(new wxStaticText(&confirm,wxID_ANY,_L("Multiple source layers (comma separated)")),0,wxALIGN_CENTER_VERTICAL);
            wxString initial_list;for(size_t i=0;i<initial_batch.size();++i){if(i)initial_list+=",";initial_list+=wxString::Format("%llu",static_cast<unsigned long long>(initial_batch[i]+1));}
            auto* batch_layers=new wxTextCtrl(&confirm,wxID_ANY,initial_list);batch_layers->SetName("entropy-sla-repair-source-batch");settings->Add(batch_layers,1,wxEXPAND);
            weak_mode->Bind(wxEVT_CHECKBOX,[weak_mode,weak_layer,weak_ratio,source_layer,batch_layers](wxCommandEvent&){weak_layer->Enable(weak_mode->GetValue());weak_ratio->Enable(weak_mode->GetValue());source_layer->Enable(!weak_mode->GetValue());batch_layers->Enable(!weak_mode->GetValue());});
            settings->Add(new wxStaticText(&confirm,wxID_ANY,_L("Maximum contacts per island (1–8)")),0,wxALIGN_CENTER_VERTICAL);
            auto* contact_count=new wxSpinCtrl(&confirm,wxID_ANY,"1",wxDefaultPosition,wxDefaultSize,wxSP_ARROW_KEYS,1,8,1);
            contact_count->SetName("entropy-sla-island-contact-count");settings->Add(contact_count,1,wxEXPAND);
            settings->Add(new wxStaticText(&confirm,wxID_ANY,_L("Minimum XY contact spacing (mm)")),0,wxALIGN_CENTER_VERTICAL);
            auto* spacing=new wxTextCtrl(&confirm,wxID_ANY,"1.5");
            spacing->SetName("entropy-sla-island-contact-spacing");settings->Add(spacing,1,wxEXPAND);
            settings->AddGrowableCol(1);content->Add(settings,0,wxEXPAND|wxALL,FromDIP(10));
            auto* visual=new resin_ui::ToolDiagram(&confirm,"island",[&]{return std::vector<double>{double(contact_count->GetValue()),resin_ui::read_numeric(spacing),weak_mode->GetValue()?1.:0.,resin_ui::read_numeric(weak_ratio)};});
            content->Add(visual,0,wxALIGN_CENTER_HORIZONTAL|wxALL,FromDIP(5));
            contact_count->Bind(wxEVT_SPINCTRL,[&](wxSpinEvent& e){visual->refresh();e.Skip();});
            spacing->Bind(wxEVT_TEXT,[&](wxCommandEvent& e){visual->refresh();e.Skip();});
            weak_ratio->Bind(wxEVT_TEXT,[&](wxCommandEvent& e){visual->refresh();e.Skip();});
            weak_mode->Bind(wxEVT_CHECKBOX,[&](wxCommandEvent& e){visual->refresh();e.Skip();});
            auto* recalc=new wxButton(&confirm,wxID_ANY,_L("Recalculate verified contacts"));
            recalc->SetName("entropy-sla-island-recalculate");content->Add(recalc,0,wxALL|wxALIGN_RIGHT,FromDIP(8));
            auto* buttons = new wxBoxSizer(wxHORIZONTAL);
            buttons->AddStretchSpacer();
            auto* yes = new wxButton(&confirm, wxID_YES, _L("Add island supports"));
            auto* no = new wxButton(&confirm, wxID_NO, _L("Cancel"));
            int prepared_count=1;double prepared_spacing=1.5;
            auto read_weak=[&](std::optional<size_t>& layer,double& ratio){
                layer.reset();ratio=.20;
                if(!weak_mode->GetValue())return true;
                double percent=0.;if(!weak_ratio->GetValue().ToDouble(&percent)||!std::isfinite(percent)||percent<=0.||percent>100.)return false;
                if(weak_layer->GetValue()<1||size_t(weak_layer->GetValue())>available_layers)return false;
                layer=size_t(weak_layer->GetValue()-1);ratio=percent/100.;return true;
            };
            auto read_source=[&]()->std::optional<size_t>{return !weak_mode->GetValue()&&source_layer->GetValue()>0?std::optional<size_t>(size_t(source_layer->GetValue()-1)):std::nullopt;};
            auto read_batch=[&](std::vector<size_t>& result){result.clear();if(weak_mode->GetValue())return true;
                wxString raw=batch_layers->GetValue();raw.Trim(true).Trim(false);if(raw.empty())return true;raw.Replace(wxString::FromUTF8("，"),",");if(read_source()||raw.length()>2000)return false;
                while(!raw.empty()){const int comma=raw.Find(',');wxString token=comma==wxNOT_FOUND?raw:raw.Left(size_t(comma));token.Trim(true).Trim(false);unsigned long long n=0;
                    if(token.empty()||!token.ToULongLong(&n)||!n||n>available_layers||result.size()>=200)return false;result.push_back(size_t(n-1));
                    if(comma==wxNOT_FOUND)break;raw=raw.Mid(size_t(comma)+1);if(raw.empty())return false;}
                std::sort(result.begin(),result.end());return std::adjacent_find(result.begin(),result.end())==result.end();};
            yes->Enable(!plan.edits.empty()&&!plan.limited);
            recalc->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){
                double value=0.,ratio=.20;std::optional<size_t> layer;std::vector<size_t> batch;
                if(!read_batch(batch)){summary->SetLabel(_L("Choose up to 200 distinct source layers, without a single-layer selection."));yes->Enable(false);confirm.Layout();return;}
                if(!read_weak(layer,ratio)){summary->SetLabel(_L("Select a valid completed weak contact layer and percentage."));yes->Enable(false);confirm.Layout();return;}
                if(!spacing->GetValue().ToDouble(&value)||!std::isfinite(value)||value<.5||value>20.){
                    summary->SetLabel(_L("Enter XY spacing between 0.5 and 20 mm."));yes->Enable(false);confirm.Layout();return;
                }
                if(!exposure_ready()||plate!=m_plater->get_partplate_list().get_curr_plate_index()||
                    &m_plater->sla_print()!=print||print->step_state_with_timestamp(slapsRasterize).timestamp!=stamp){
                    summary->SetLabel(_L("Plate geometry changed. Reopen the print report."));yes->Enable(false);confirm.Layout();return;
                }
                try{
                    wxBusyCursor busy;
                    const auto source=read_source();plan=print->island_support_plan(.01,size_t(contact_count->GetValue()),value,layer,ratio,source,batch);
                    prepared_count=contact_count->GetValue();prepared_spacing=value;prepared_weak_layer=layer;prepared_ratio=ratio;prepared_source_layer=source;prepared_batch=batch;
                    summary->SetLabel(summarize());summary->Wrap(FromDIP(510));
                    yes->Enable(!plan.edits.empty()&&!plan.limited);confirm.Layout();confirm.Fit();
                }catch(const std::exception& e){summary->SetLabel(from_u8(e.what()));yes->Enable(false);confirm.Layout();}
            });
            yes->Bind(wxEVT_BUTTON,[&](wxCommandEvent&){
                double value=0.,ratio=.20;std::optional<size_t> layer;std::vector<size_t> batch;
                if(!read_batch(batch)||batch!=prepared_batch||!read_weak(layer,ratio)||layer!=prepared_weak_layer||read_source()!=prepared_source_layer||std::abs(ratio-prepared_ratio)>1e-9||contact_count->GetValue()!=prepared_count||!spacing->GetValue().ToDouble(&value)||
                   std::abs(value-prepared_spacing)>1e-9||plan.edits.empty()||plan.limited){
                    summary->SetLabel(_L("Recalculate verified contacts before applying changed settings."));confirm.Layout();return;
                }
                confirm.EndModal(wxID_YES);
            });
            no->Bind(wxEVT_BUTTON, [&confirm](wxCommandEvent&) { confirm.EndModal(wxID_NO); });
            buttons->Add(yes, 0, wxALL, FromDIP(4));
            buttons->Add(no, 0, wxALL, FromDIP(4));
            no->SetDefault();
            content->Add(buttons, 0, wxEXPAND | wxALL, FromDIP(8));
            confirm.SetSizerAndFit(content);
            if (resin_ui::show_dialog(confirm) != wxID_YES ||
                !exposure_ready() || plate != m_plater->get_partplate_list().get_curr_plate_index() ||
                &m_plater->sla_print() != print || print->step_state_with_timestamp(slapsRasterize).timestamp != stamp)
                return;
            // Resolve all edit targets before applying any, so a stale plate or
            // deleted object cannot cause a partial repair. A single snapshot
            // restores all object edits with one undo.
            std::vector<ModelObject*> objects;
            auto& model_objects = m_plater->model().objects;
            for (const auto& edit : plan.edits) {
                const auto it = std::find_if(model_objects.begin(), model_objects.end(),
                    [&](const ModelObject* object) { return object && object->id() == edit.object_id; });
                if (it == model_objects.end()) return;
                objects.push_back(*it);
            }
            // Save a real pre-edit slice baseline only after explicit confirmation.
            last_repair_review->reset();
            try{wxBusyCursor busy;const auto old_islands=print->island_report();auto old_merged=print->merged_chain_report();
                if(!old_merged.invalid&&!old_merged.limited){RepairReviewSnapshot snapshot;snapshot.print=print;snapshot.plate=plate;snapshot.stamp=stamp;snapshot.contacts=plan.added_points;snapshot.before_islands=old_islands.disconnected_regions;snapshot.before_merged=std::move(old_merged);snapshot.expected_edits=plan.edits;
                    for(const auto* o:model_objects)if(o)snapshot.objects.push_back(o->id());*last_repair_review=std::move(snapshot);}}
            catch(const std::exception&){last_repair_review->reset();} // Baseline unavailable must not prevent a confirmed repair.
            m_plater->take_snapshot("Add island supports");
            for (size_t i = 0; i < objects.size(); ++i)
                objects[i]->replace_sla_support_points(std::move(plan.edits[i].points));
            m_plater->reslice();
        };
        repair_islands->Bind(wxEVT_BUTTON,[run_origin_repair](wxCommandEvent&){if(*run_origin_repair)(*run_origin_repair)();});

        auto* geometry = new wxButton(groups[OutputTools], wxID_ANY, _L("Export SLA geometry"));
        geometry->SetName("entropy-sla-geometry-export");
        add_tool(geometry,OutputTools,"geometry");
        geometry->Bind(wxEVT_UPDATE_UI, [this, geometry, workspace, exposure_ready](wxUpdateUIEvent& evt) {
            const bool visible = m_plater && m_plater->printer_technology() == ptSLA;
            if (geometry->IsShown() != visible) { geometry->Show(visible); workspace->Layout();workspace->FitInside(); }
            evt.Enable(exposure_ready());
        });
        geometry->Bind(wxEVT_BUTTON, [this, exposure_ready](wxCommandEvent&) {
            if (!exposure_ready()) return;
            const int plate = m_plater->get_partplate_list().get_curr_plate_index();
            wxArrayString modes;
            modes.Add(_L("Model only (STL)"));
            modes.Add(_L("Supports and pad only (STL)"));
            modes.Add(_L("Model, supports and pad combined (STL)"));
            modes.Add(_L("Separate aligned components (ZIP)"));
            wxSingleChoiceDialog choice(this, _L("Export geometry from the completed current plate. All components retain shared placement."),
                _L("Export SLA geometry"), modes);
            if (choice.ShowModal() != wxID_OK || !exposure_ready() ||
                plate != m_plater->get_partplate_list().get_curr_plate_index()) return;
            const int mode = choice.GetSelection();
            if (mode < 0 || mode > 3) return;
            wxFileDialog file(this, _L("Export SLA geometry"), "", mode == 3 ? "sla-geometry.zip" : "sla-geometry.stl",
                mode == 3 ? _L("ZIP archive (*.zip)") + "|*.zip" : _L("STL file (*.stl)") + "|*.stl", wxFD_SAVE | wxFD_OVERWRITE_PROMPT);
            if (file.ShowModal() != wxID_OK || !exposure_ready() ||
                plate != m_plater->get_partplate_list().get_curr_plate_index()) return;
            const auto dest = into_path(file.GetPath());
            const auto temp = dest.parent_path() / boost::filesystem::unique_path(mode == 3 ?
                "sla-geometry-%%%%-%%%%-%%%%.zip" : "sla-geometry-%%%%-%%%%-%%%%.stl");
            try {
                wxBusyCursor busy;
                if (mode == 3) {
                    Zipper zip(temp.string(), Zipper::FAST_COMPRESSION);
                    m_plater->sla_print().export_geometry_components(zip);
                    zip.finalize();
                } else {
                    const auto components = m_plater->sla_print().geometry_components();
                    auto mesh = components.combined(mode != 1, mode != 0, mode != 0);
                    if (mesh.empty()) throw std::runtime_error(into_u8(_L("No geometry for the selected export mode.")));
                    if (!mesh.write_binary(temp.string().c_str()))
                        throw std::runtime_error(into_u8(_L("Failed to write SLA component STL.")));
                }
                const auto error = Slic3r::rename_file(temp.string(), dest.string());
                if (error) throw std::runtime_error(error.message());
            } catch (const std::exception &e) {
                boost::system::error_code ignored;
                boost::filesystem::remove(temp, ignored);
                wxMessageBox(from_u8(e.what()), _L("Export SLA geometry"), wxOK | wxICON_ERROR, this);
                return;
            }
            wxMessageBox(_L("SLA geometry exported. Components retain alignment; this is not a printer job."),
                _L("Export SLA geometry"), wxOK | wxICON_INFORMATION, this);
        });
        workspace->SetSizer(workspace_sizer);
        workspace->Layout();workspace->FitInside();
        sizer->Add(workspace, 0, wxEXPAND);
    }

    sizer->Add(m_main_sizer, 1, wxEXPAND);
    SetSizerAndFit(sizer);
    // initialize layout from config
    update_layout();
    sizer->SetSizeHints(this);

    #ifdef __WXMSW__
    // SetMaximize causes the window to overlap the taskbar, due to the fact this window has wxMAXIMIZE_BOX off
    // https://forums.wxwidgets.org/viewtopic.php?t=50634
    // Fix it here
    this->Bind(wxEVT_MAXIMIZE, [this](auto &e) {
        wxDisplay display(this);
        auto      size = display.GetClientArea().GetSize();
        auto      pos  = display.GetClientArea().GetPosition();
        HWND      hWnd = GetHandle();
        RECT      borderThickness;
        SetRectEmpty(&borderThickness);
        AdjustWindowRectEx(&borderThickness, GetWindowLongPtr(hWnd, GWL_STYLE), FALSE, 0);
        const auto max_size = size + wxSize{-borderThickness.left + borderThickness.right, -borderThickness.top + borderThickness.bottom};
        const auto current_size = GetSize();
        SetSize({std::min(max_size.x, current_size.x), std::min(max_size.y, current_size.y)});
        Move(pos + wxPoint{borderThickness.left, borderThickness.top});
        e.Skip();
    });

#endif // __WXMSW__
 

    // BBS
    Fit();

    const wxSize min_size = wxGetApp().get_min_size(); //wxSize(76*wxGetApp().em_unit(), 49*wxGetApp().em_unit());

    SetMinSize(min_size/*wxSize(760, 490)*/);
    SetSize(wxSize(FromDIP(1200), FromDIP(800)));

    Layout();

    update_title();

    // declare events
    Bind(wxEVT_CLOSE_WINDOW, [this](wxCloseEvent& event) {
        BOOST_LOG_TRIVIAL(info) << __FUNCTION__<< ": mainframe received close_widow event";
        if (event.CanVeto() && m_plater->get_view3D_canvas3D()->get_gizmos_manager().is_in_editing_mode(true)) {
            // prevents to open the save dirty project dialog
            event.Veto();
            BOOST_LOG_TRIVIAL(info) << __FUNCTION__<< "cancelled by gizmo in editing";
            return;
        }

        //BBS:
        //if (event.CanVeto() && !wxGetApp().check_and_save_current_preset_changes(_L("Application is closing"), _L("Closing Application while some presets are modified."))) {
        //    event.Veto();
        //    return;
        //}
        auto check = [](bool yes_or_no) {
            if (yes_or_no)
                return true;
            return wxGetApp().check_and_save_current_preset_changes(_L("Closing application"), _L("Closing Application while some presets are modified."));
        };

        // BBS: close save project
        int result;
        if (event.CanVeto() && ((result = m_plater->close_with_confirm(check)) == wxID_CANCEL)) {
            event.Veto();
            BOOST_LOG_TRIVIAL(info) << __FUNCTION__<< "cancelled by close_with_confirm selection";
            return;
        }
        if (event.CanVeto() && !wxGetApp().check_print_host_queue()) {
            event.Veto();
            return;
        }

    #if 0 // BBS
        //if (m_plater != nullptr) {
        //    int saved_project = m_plater->save_project_if_dirty(_L("Closing Application. Current project is modified."));
        //    if (saved_project == wxID_CANCEL) {
        //        event.Veto();
        //        return;
        //    }
        //    // check unsaved changes only if project wasn't saved
        //    else if (plater()->is_project_dirty() && saved_project == wxID_NO && event.CanVeto() &&
        //             (plater()->is_presets_dirty() && !wxGetApp().check_and_save_current_preset_changes(_L("Application is closing"), _L("Closing Application while some presets are modified.")))) {
        //        event.Veto();
        //        return;
        //    }
        //}
    #endif

        MarkdownTip::ExitTip();
        // Prevent queued selection/UI refresh work from running as normal during reset.
        wxGetApp().set_closing(true);
        wxGetApp().start_exit_watchdog();

        m_plater->reset();
        this->shutdown();
        // propagate event

        wxGetApp().remove_mall_system_dialog();
        event.Skip();
        BOOST_LOG_TRIVIAL(info) << __FUNCTION__<< ": mainframe finished process close_widow event";
    });

    //FIXME it seems this method is not called on application start-up, at least not on Windows. Why?
    // The same applies to wxEVT_CREATE, it is not being called on startup on Windows.
    Bind(wxEVT_ACTIVATE, [this](wxActivateEvent& event) {
        if (m_plater != nullptr && event.GetActive())
            m_plater->on_activate();
        event.Skip();
    });

// OSX specific issue:
// When we move application between Retina and non-Retina displays, The legend on a canvas doesn't redraw
// So, redraw explicitly canvas, when application is moved
//FIXME maybe this is useful for __WXGTK3__ as well?
#if __APPLE__
    Bind(wxEVT_MOVE, [](wxMoveEvent& event) {
        wxGetApp().plater()->get_current_canvas3D()->set_as_dirty();
        wxGetApp().plater()->get_current_canvas3D()->request_extra_frame();
        event.Skip();
    });
#endif

    update_ui_from_settings();    // FIXME (?)

    if (m_plater != nullptr) {
        // BBS
        update_slice_print_status(eEventSliceUpdate, true, true);

        // BBS: backup project
        if (wxGetApp().app_config->get("backup_switch") == "true") {
            std::string backup_interval;
            if (!wxGetApp().app_config->get("app", "backup_interval", backup_interval))
                backup_interval = "10";
            Slic3r::set_backup_interval(boost::lexical_cast<long>(backup_interval));
        } else {
            Slic3r::set_backup_interval(0);
        }
        Slic3r::set_backup_callback([this](int action) {
            if (action == 0) {
                wxPostEvent(this, wxCommandEvent(EVT_BACKUP_POST));
            }
            else if (action == 1) {
                if (!m_plater->up_to_date(false, true)) {
                    m_plater->export_3mf(m_plater->model().get_backup_path() + "/.3mf", SaveStrategy::Backup);
                    m_plater->up_to_date(true, true);
                }
            }
         });
        Bind(EVT_BACKUP_POST, [](wxCommandEvent& e) {
            Slic3r::run_backup_ui_tasks();
            });
;    }
    this->Bind(wxEVT_CHAR_HOOK, [this](wxKeyEvent &evt) {
#ifdef __APPLE__
        if (evt.CmdDown() && (evt.GetKeyCode() == 'H')) {
            //call parent_menu hide behavior
            return;}
        if (evt.CmdDown() && (!evt.ShiftDown()) && (evt.GetKeyCode() == 'M')) {
            this->Iconize();
            return;
        }
        if (evt.CmdDown() && evt.RawControlDown() && evt.GetKeyCode() == 'F') {
            EnableFullScreenView(true);
            if (IsFullScreen()) {
                ShowFullScreen(false);
            } else {
                ShowFullScreen(true);
            }
            return;}
#endif
        if (!handle_global_shortcut(KeyChord::from_event(evt)))
            evt.Skip();
    });

    Bind(wxEVT_SHOW, [](wxShowEvent &evt) {
        DeviceManager *manger = wxGetApp().getDeviceManager();
        if (manger) {
            evt.IsShown() ? manger->start_refresher() : manger->stop_refresher();
        }
    });

#ifdef _MSW_DARK_MODE
    wxGetApp().UpdateDarkUIWin(this);
#endif // _MSW_DARK_MODE

    wxGetApp().persist_window_geometry(this, true);
    wxGetApp().persist_window_geometry(&m_settings_dialog, true);
}

bool MainFrame::handle_global_shortcut(const KeyChord& chord)
{
    // CHAR_HOOK runs before the focused window, so leave text-editing keys to a focused text field and
    // the keys ImGui owns to the focused canvas.
    wxWindow* const focus = wxWindow::FindFocus();
    if (chord.edits_text() && focus_is_text_field(focus))
        return false;
    if (const ImGuiWrapper* imgui = focused_canvas_imgui(focus); imgui != nullptr && imgui->owns_key(chord))
        return false;

    const std::optional<Shortcut> shortcut = wxGetApp().shortcuts().lookup(ShortcutContext::Global, chord);
    if (!shortcut.has_value())
        return false;

    switch (*shortcut) {
    case Shortcut::GoToHome:    m_tabpanel->SelectPageByName(TAB_ID_HOME); break;
#ifdef SLIC3R_CAD
    case Shortcut::GoToDesign:  m_tabpanel->SelectPageByName(TAB_ID_DESIGN); break;
#endif
    case Shortcut::GoToPrepare: m_tabpanel->SelectPageByName(TAB_ID_PREPARE); break;
    case Shortcut::GoToPreview: m_tabpanel->SelectPageByName(TAB_ID_PREVIEW); break;
    case Shortcut::GoToDevice:
        if (!m_tabpanel->SelectPageByName(TAB_ID_MONITOR))
            m_tabpanel->SelectPageByName(TAB_ID_MONITOR_WEB);
        break;
    case Shortcut::GoToMultiDevice: m_tabpanel->SelectPageByName(TAB_ID_MULTI_DEVICE); break;
    case Shortcut::GoToProject:     m_tabpanel->SelectPageByName(TAB_ID_PROJECT); break;
    case Shortcut::GoToCalibration: m_tabpanel->SelectPageByName(TAB_ID_CALIBRATION); break;
    case Shortcut::TabNext:
    case Shortcut::TabPrevious: {
        // Cycle through the tab bar, wrapping around at either end
        const int count = int(m_tabpanel->GetPageCount());
        int       sel   = m_tabpanel->GetSelection();
        if (count > 1 && sel != wxNOT_FOUND) {
            const int step = (*shortcut == Shortcut::TabNext) ? 1 : count - 1;
            // Skip a tab that vetoes the switch, such as Device without the network plug-in
            for (int tried = 1; tried < count; ++tried) {
                sel = (sel + step) % count;
                m_tabpanel->SetSelection(size_t(sel));
                if (m_tabpanel->GetSelection() == sel)
                    break;
            }
            // Focus the tab bar on any page but the canvases, since CHAR_HOOK gets no keys while a web page has focus
            wxWindow* const page = m_tabpanel->GetCurrentPage();
            bool keeps_focus = page == m_plater;
#ifdef SLIC3R_CAD
            keeps_focus = keeps_focus || page == m_design_page;
#endif
            if (!keeps_focus)
                m_tabpanel->GetBtnsListCtrl()->SetFocus();
        }
        break;
    }
    case Shortcut::SlicePlate:
        if (m_slice_enable) {
            wxGetApp().plater()->update(true, true);
            wxPostEvent(m_plater, SimpleEvent(EVT_GLTOOLBAR_SLICE_PLATE));
            m_tabpanel->SelectPageByName(TAB_ID_PREVIEW);
        }
        break;
    case Shortcut::PrintPlate:
        m_plater->apply_background_progress();
        m_print_enable = get_enable_print_status();
        m_print_btn->Enable(m_print_enable);
        if (m_print_enable) {
            if (wxGetApp().preset_bundle->use_bbl_network() || wxGetApp().app_config->get_bool("use_printer_agents"))
                wxPostEvent(m_plater, SimpleEvent(EVT_GLTOOLBAR_PRINT_PLATE));
            else
                wxPostEvent(m_plater, SimpleEvent(EVT_GLTOOLBAR_SEND_GCODE));
        }
        return false;
    case Shortcut::ExportSlicedFile:
        if (can_export_gcode())
            wxPostEvent(m_plater, SimpleEvent(EVT_GLTOOLBAR_EXPORT_SLICED_FILE));
        return false;
    case Shortcut::PrintHostQueue: m_printhost_queue_dlg->Show(); break;
    case Shortcut::SpeedDial:
        if (!wxGetApp().app_config->get_bool("enable_speed_dial") || (chord == KeyChord{ WXK_SPACE } && focus_keeps_space(wxWindow::FindFocus())))
            return false;
        // Deferred out of the native key-event stack: open_speed_dial() may create a WebView and run script.
        CallAfter([] { wxGetApp().open_speed_dial(); });
        break;
    case Shortcut::NewProject: m_plater->new_project(); break;
    case Shortcut::OpenProject: m_plater->load_project(); break;
    case Shortcut::SaveProjectAs:
        if (can_save_as())
            m_plater->save_project(true);
        break;
    case Shortcut::SaveProject:
        if (can_save())
            m_plater->save_project();
        break;
    case Shortcut::Search:
        if (m_plater && is_prepare_or_preview_tab())
            m_plater->sidebar().can_search();
        return false;
    case Shortcut::Preferences:
        // Orca: Use GUI_App::open_preferences instead of direct call so windows associations are updated on exit
        wxGetApp().open_preferences();
        plater()->get_current_canvas3D()->force_set_focus();
        break;
    case Shortcut::ImportModel:
        if (can_add_models() && m_plater)
            m_plater->add_file();
        break;
    case Shortcut::Publish3mf:
        if (can_export_model())
            publish_project();
        break;
    case Shortcut::Quit:
        Close(false);
        break;
    case Shortcut::ShowLabels:
        if (m_plater && m_plater->is_view3D_shown()) {
            m_plater->show_view3D_labels(!m_plater->are_view3D_labels_shown());
            m_plater->get_current_canvas3D()->post_event(SimpleEvent(wxEVT_PAINT));
        }
        break;
    case Shortcut::ShowCollisionVolumes:
        if (m_plater && m_plater->is_view3D_shown() && m_plater->printer_technology() == ptFFF)
            m_plater->show_collision_volumes(!m_plater->are_collision_volumes_shown());
        break;
    case Shortcut::ViewDefault:
        if (m_plater) {
            select_view("plate");
            m_plater->get_current_canvas3D()->zoom_to_bed();
        }
        break;
    case Shortcut::ViewTop:    select_view("top"); break;
    case Shortcut::ViewBottom: select_view("bottom"); break;
    case Shortcut::ViewFront:  select_view("front"); break;
    case Shortcut::ViewRear:   select_view("rear"); break;
    case Shortcut::ViewLeft:   select_view("left"); break;
    case Shortcut::ViewRight:  select_view("right"); break;
    case Shortcut::ViewPlate:
        if (m_plater)
            m_plater->get_current_canvas3D()->select_plate();
        break;
    default: return false;
    }
    return true;
}

DiffPresetDialog* MainFrame::make_diff_dialog()
{
    auto* dialog = new DiffPresetDialog(this);

    auto get_tab = [](Preset::Type type) {
        Tab* null_tab = nullptr;
        for (Tab* tab : wxGetApp().tabs_list)
            if (tab->type() == type)
                return tab;
        return null_tab;
    };

    auto transfer = [dialog, get_tab](Preset::Type type) {
        get_tab(type)->transfer_options(dialog->get_left_preset_name(type),
                                        dialog->get_right_preset_name(type),
                                        dialog->get_selected_options(type));
    };

    auto process_options = [dialog](std::function<void(Preset::Type)> process) {
        const Preset::Type diff_dlg_type = dialog->view_type();
        if (diff_dlg_type == Preset::TYPE_INVALID) {
            for (const Preset::Type& type : dialog->types_list() )
                process(type);
        }
        else
            process(diff_dlg_type);
    };

    dialog->Bind(EVT_DIFF_DIALOG_TRANSFER, [process_options, transfer](SimpleEvent&) { process_options(transfer); });
    return dialog;
}


#ifdef __WXMSW__

// Orca: Fix maximized window overlaps taskbar when taskbar auto hide is enabled (#8085)
// Adopted from https://gist.github.com/MortenChristiansen/6463580
static void AdjustWorkingAreaForAutoHide(const HWND hWnd, MINMAXINFO* mmi)
{
    const auto taskbarHwnd = FindWindowA("Shell_TrayWnd", nullptr);
    if (!taskbarHwnd) {
        return;
    }
    const auto monitorContainingApplication = MonitorFromWindow(hWnd, MONITOR_DEFAULTTONULL);
    const auto monitorWithTaskbarOnIt = MonitorFromWindow(taskbarHwnd, MONITOR_DEFAULTTONULL);
    if (monitorContainingApplication != monitorWithTaskbarOnIt) {
        return;
    }
    APPBARDATA abd;
    abd.cbSize = sizeof(APPBARDATA);
    abd.hWnd   = taskbarHwnd;

    // Find if task bar has auto-hide enabled
    const auto uState = (UINT) SHAppBarMessage(ABM_GETSTATE, &abd);
    if ((uState & ABS_AUTOHIDE) != ABS_AUTOHIDE) {
        return;
    }

    RECT borderThickness;
    SetRectEmpty(&borderThickness);
    AdjustWindowRectEx(&borderThickness, GetWindowLongPtr(hWnd, GWL_STYLE) & ~WS_CAPTION, FALSE, 0);

    // Determine taskbar position
    SHAppBarMessage(ABM_GETTASKBARPOS, &abd);
    const auto& rc = abd.rc;
    if (rc.top == rc.left && rc.bottom > rc.right) {
        // Left
        const auto offset = borderThickness.left + 2;
        mmi->ptMaxPosition.x += offset;
        mmi->ptMaxTrackSize.x -= offset;
        mmi->ptMaxSize.x -= offset;
    } else if (rc.top == rc.left && rc.bottom < rc.right) {
        // Top
        const auto offset = borderThickness.top + 2;
        mmi->ptMaxPosition.y += offset;
        mmi->ptMaxTrackSize.y -= offset;
        mmi->ptMaxSize.y -= offset;
    } else if (rc.top > rc.left) {
        // Bottom
        const auto offset = borderThickness.bottom + 2;
        mmi->ptMaxSize.y -= offset;
        mmi->ptMaxTrackSize.y -= offset;
    } else {
        // Right
        const auto offset = borderThickness.right + 2;
        mmi->ptMaxSize.x -= offset;
        mmi->ptMaxTrackSize.x -= offset;
    }
}

WXLRESULT MainFrame::MSWWindowProc(WXUINT nMsg, WXWPARAM wParam, WXLPARAM lParam)
{
    HWND hWnd = GetHandle();
    /* When we have a custom titlebar in the window, we don't need the non-client area of a normal window
     * to be painted. In order to achieve this, we handle the "WM_NCCALCSIZE" which is responsible for the
     * size of non-client area of a window and set the return value to 0. Also we have to tell the
     * application to not paint this area on activate and deactivation events so we also handle
     * "WM_NCACTIVATE" message. */
    switch (nMsg) {
    case WM_NCACTIVATE: {
        /* Returning 0 from this message disable the window from receiving activate events which is not
        desirable. However When a visual style is not active (?) for this window, "lParam" is a handle to an
        optional update region for the nonclient area of the window. If this parameter is set to -1,
        DefWindowProc does not repaint the nonclient area to reflect the state change. */
        lParam = -1;
        break;
    }
    /* To remove the standard window frame, you must handle the WM_NCCALCSIZE message, specifically when
    its wParam value is TRUE and the return value is 0 */
    case WM_NCCALCSIZE:
        if (wParam) {
            WINDOWPLACEMENT wPos;
            // GetWindowPlacement fail if this member is not set correctly.
            wPos.length = sizeof(wPos);
            GetWindowPlacement(hWnd, &wPos);
            NCCALCSIZE_PARAMS *sz = reinterpret_cast<NCCALCSIZE_PARAMS *>(lParam);
            RECT borderThickness;
            SetRectEmpty(&borderThickness);
            // Use & ~WS_CAPTION to get only the border thickness, not the caption height.
            // wxWidgets 3.3 adds WS_CAPTION when wxMINIMIZE_BOX/wxMAXIMIZE_BOX/wxCLOSE_BOX is set,
            // but we use a custom titlebar so we must exclude the caption from NC area calculations.
            AdjustWindowRectEx(&borderThickness, GetWindowLongPtr(hWnd, GWL_STYLE) & ~WS_CAPTION, FALSE, NULL);
            borderThickness.left *= -1;
            borderThickness.top *= -1;
            if (wPos.showCmd != SW_SHOWMAXIMIZED) {
                // Add 1 pixel to the top border to make the window resizable from the top border
                sz->rgrc[0].top += 1;
            } else {
                // When maximized, Windows extends the window beyond the screen by the border thickness.
                // Strip the full border overshoot so the client area matches the work area.
                sz->rgrc[0].top += borderThickness.top;
            }
            sz->rgrc[0].left += borderThickness.left;
            sz->rgrc[0].right -= borderThickness.right;
            sz->rgrc[0].bottom -= borderThickness.bottom;
            return 0;
        }
        break;

    case WM_NCHITTEST: {
        if (IsMaximized()) {
            // When maximized, no resize border
            return HTCAPTION;
        }

        // Allow resizing from top of the title bar
        wxPoint mouse_pos = ::wxGetMousePosition();
        if (m_topbar->GetScreenRect().GetBottom() >= mouse_pos.y) {
            RECT borderThickness;
            SetRectEmpty(&borderThickness);
            AdjustWindowRectEx(&borderThickness, GetWindowLongPtr(hWnd, GWL_STYLE) & ~WS_CAPTION, FALSE, NULL);
            borderThickness.left *= -1;
            borderThickness.top *= -1;
            wxPoint client_pos = this->ScreenToClient(mouse_pos);

            bool on_top_border = client_pos.y <= borderThickness.top;

            // And to allow diagonally resizing, we check if mouse is at window corner
            if (client_pos.x <= borderThickness.left) {
                return on_top_border ? HTTOPLEFT : HTLEFT;
            } else if (client_pos.x >= GetClientSize().x - borderThickness.right) {
                return on_top_border ? HTTOPRIGHT : HTRIGHT;
            }

            return on_top_border ? HTTOP : HTCAPTION;
        }
        break;
    }

    case WM_GETMINMAXINFO: {
        auto mmi = (MINMAXINFO*) lParam;
        HandleGetMinMaxInfo(mmi);
        AdjustWorkingAreaForAutoHide(hWnd, mmi);
        return 0;
    }
    }
    return wxFrame::MSWWindowProc(nMsg, wParam, lParam);
}

#endif

void  MainFrame::show_log_window()
{
    m_log_window = new wxLogWindow(this, _L("Logging"), true, false);
    m_log_window->Show();
}

//BBS GUI refactor: remove unused layout new/dlg
void MainFrame::update_layout()
{
    auto restore_to_creation = [this]() {
        auto clean_sizer = [](wxSizer* sizer) {
            while (!sizer->GetChildren().IsEmpty()) {
                sizer->Detach(0);
            }
        };

        // On Linux m_plater needs to be removed from m_tabpanel before to reparent it
        int plater_page_id = m_tabpanel->FindPage(m_plater);
        if (plater_page_id != wxNOT_FOUND)
            m_tabpanel->RemovePage(plater_page_id);

        if (m_plater->GetParent() != this)
            m_plater->Reparent(this);

        if (m_tabpanel->GetParent() != this)
            m_tabpanel->Reparent(this);

        plater_page_id = (m_plater_page != nullptr) ? m_tabpanel->FindPage(m_plater_page) : wxNOT_FOUND;
        if (plater_page_id != wxNOT_FOUND) {
            m_tabpanel->DeletePage(plater_page_id);
            m_plater_page = nullptr;
        }

        clean_sizer(m_main_sizer);
        clean_sizer(m_settings_dialog.GetSizer());

        if (m_settings_dialog.IsShown())
            m_settings_dialog.Close();

        m_tabpanel->Hide();
        m_plater->Hide();

        Layout();
    };

    //BBS GUI refactor: remove unused layout new/dlg
    //ESettingsLayout layout = wxGetApp().is_gcode_viewer() ? ESettingsLayout::GCodeViewer : ESettingsLayout::Old;
    ESettingsLayout layout =  ESettingsLayout::Old;

    if (m_layout == layout)
        return;

    wxBusyCursor busy;

    Freeze();

    // Remove old settings
    if (m_layout != ESettingsLayout::Unknown)
        restore_to_creation();

    ESettingsLayout old_layout = m_layout;
    m_layout = layout;

    // From the very beginning the Print settings should be selected
    //m_last_selected_tab = m_layout == ESettingsLayout::Dlg ? TAB_ID_HOME : TAB_ID_PREPARE;
    m_last_selected_tab = TAB_ID_PREPARE;

    // Set new settings
    switch (m_layout)
    {
    case ESettingsLayout::Old:
    {
        m_plater->Reparent(m_tabpanel);
        // Right after Home — or first, when there is no Home tab (PositionAfter() would
        // append instead, and by now the other built-in tabs are already in place).
        const int home_idx = m_tabpanel->FindPageByName(TAB_ID_HOME);
        size_t prepare_pos = (home_idx == wxNOT_FOUND) ? 0 : static_cast<size_t>(home_idx) + 1;
#ifdef SLIC3R_CAD
        // Design sits between Home and Prepare, so it goes in first and pushes Prepare along.
        // The page only exists when the experimental CAD feature is enabled.
        if (m_design_page != nullptr) {
            m_design_page->Reparent(m_tabpanel);
            m_tabpanel->InsertPage(prepare_pos++, TAB_ID_DESIGN, m_design_page, _L("Design"), "tab_design_active");
        }
#endif
        m_tabpanel->InsertPage(prepare_pos, TAB_ID_PREPARE, m_plater, _L("Prepare"), "tab_3d_active");
        m_tabpanel->InsertPage(prepare_pos + 1, TAB_ID_PREVIEW, m_plater, _L("Preview"), "tab_preview_active");
        m_main_sizer->Add(m_tabpanel, 1, wxEXPAND | wxTOP, 0);

        m_tabpanel->Bind(wxCUSTOMEVT_NOTEBOOK_SEL_CHANGED, [this](wxCommandEvent& evt)
        {
            // jump to 3deditor under preview_only mode
            if (evt.GetId() == m_tabpanel->FindPageByName(TAB_ID_PREPARE)) {
                Sidebar& sidebar = GUI::wxGetApp().sidebar();
                if (sidebar.need_auto_sync_after_connect_printer()) {
                    sidebar.set_need_auto_sync_after_connect_printer(false);
                    sidebar.sync_extruder_list();
                }

                m_plater->update(true);

                if (!preview_only_hint())
                    return;
            }
            evt.Skip();
        });

        m_plater->Show();
        m_tabpanel->Show();

        break;
    }
    case ESettingsLayout::GCodeViewer:
    {
        m_main_sizer->Add(m_plater, 1, wxEXPAND);
        //BBS: add bed exclude area
        m_plater->set_bed_shape({{0.0, 0.0}, {200.0, 0.0}, {200.0, 200.0}, {0.0, 200.0}}, {}, {}, 0.0, {}, {}, {}, {}, true);
        m_plater->get_collapse_toolbar().set_enabled(false);
        m_plater->enable_sidebar(false);
        m_plater->Show();
        break;
    }
    default:
        break;
    }

    //BBS GUI refactor: remove unused layout new/dlg
//#ifdef __APPLE__
//    // Using SetMinSize() on Mac messes up the window position in some cases
//    // cf. https://groups.google.com/forum/#!topic/wx-users/yUKPBBfXWO0
//    // So, if we haven't possibility to set MinSize() for the MainFrame,
//    // set the MinSize() as a half of regular  for the m_plater and m_tabpanel, when settings layout is in slNew mode
//    // Otherwise, MainFrame will be maximized by height
//    if (m_layout == ESettingsLayout::New) {
//        wxSize size = wxGetApp().get_min_size();
//        size.SetHeight(int(0.5 * size.GetHeight()));
//        m_plater->SetMinSize(size);
//        m_tabpanel->SetMinSize(size);
//    }
//#endif

#ifdef __APPLE__
    m_plater->sidebar().change_top_border_for_mode_sizer(m_layout != ESettingsLayout::Old);
#endif

    Layout();
    Thaw();
}

#ifdef __WXGTK__
void MainFrame::update_edge_panels()
{
    if (!m_edge_bottom) return;

    bool hide = IsMaximized() || IsFullScreen();
    m_edge_bottom->Show(!hide);
    m_edge_left->Show(!hide);
    m_edge_right->Show(!hide);
    if (hide) return;

    constexpr int B = ResizeEdgePanel::BORDER_PX;
    wxSize cs = GetClientSize();
    m_edge_bottom->SetSize(0, cs.y - B, cs.x, B);
    m_edge_left->SetSize(0, 0, B, cs.y);
    m_edge_right->SetSize(cs.x - B, 0, B, cs.y);

    m_edge_bottom->Raise();
    m_edge_left->Raise();
    m_edge_right->Raise();
}
#endif

// Called when closing the application and when switching the application language.
void MainFrame::shutdown()
{
    BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << "MainFrame::shutdown enter";
    m_idle.stop();
    if (ProjectPanel* project = ProjectPanel::if_built())
        project->shutdown();
    m_plugin_pages.shutdown();
    if (m_plater != nullptr)
        m_plater->remove_dock_panes();
#ifdef SLIC3R_CAD
    if (DesignPanel* design = DesignPanel::if_built())
        design->shutdown();
#endif
#ifdef __WXGTK__
    // Edge panels are child windows — wxWidgets destroys them automatically.
    m_edge_bottom = nullptr;
    m_edge_left   = nullptr;
    m_edge_right  = nullptr;
#endif
    // BBS: backup
    Slic3r::set_backup_callback(nullptr);
#ifdef _WIN32
	if (m_hDeviceNotify) {
		::UnregisterDeviceNotification(HDEVNOTIFY(m_hDeviceNotify));
		m_hDeviceNotify = nullptr;
	}
 	if (m_ulSHChangeNotifyRegister) {
        SHChangeNotifyDeregister(m_ulSHChangeNotifyRegister);
        m_ulSHChangeNotifyRegister = 0;
 	}
#endif // _WIN32

    if (m_plater != nullptr) {
        m_plater->get_ui_job_worker().cancel_all();

        // Unbinding of wxWidgets event handling in canvases needs to be done here because on MAC,
        // when closing the application using Command+Q, a mouse event is triggered after this lambda is completed,
        // causing a crash
        m_plater->unbind_canvas_event_handlers();

        // Cleanup of canvases' volumes needs to be done here or a crash may happen on some Linux Debian flavours
        m_plater->reset_canvas_volumes();
    }

    // Weird things happen as the Paint messages are floating around the windows being destructed.
    // Avoid the Paint messages by hiding the main window.
    // Also the application closes much faster without these unnecessary screen refreshes.
    // In addition, there were some crashes due to the Paint events sent to already destructed windows.
    this->Show(false);

    if (m_settings_dialog.IsShown())
        // call Close() to trigger call to lambda defined into GUI_App::persist_window_geometry()
        m_settings_dialog.Close();

    if (m_plater != nullptr) {
        // Stop the background thread (Windows and Linux).
        // Disconnect from a 3DConnextion driver (OSX).
        m_plater->get_mouse3d_controller().shutdown();
        // Store the device parameter database back to appconfig.
        m_plater->get_mouse3d_controller().save_config(*wxGetApp().app_config);
    }

    // stop agent
    NetworkAgent* agent = wxGetApp().getAgent();
    if (agent)
        agent->track_enable(false);

    // Stop the background thread of the removable drive manager, so that no new updates will be sent to the Plater.
    //wxGetApp().removable_drive_manager()->shutdown();
	//stop listening for messages from other instances
	wxGetApp().other_instance_message_handler()->shutdown(this);
    // Save the slic3r.ini.Usually the ini file is saved from "on idle" callback,
    // but in rare cases it may not have been called yet.
    if(wxGetApp().app_config->dirty())
        wxGetApp().app_config->save();
//         if (m_plater)
//             m_plater->print = undef;
//         Slic3r::GUI::deregister_on_request_update_callback();

    // set to null tabs and a plater
    // to avoid any manipulations with them from App->wxEVT_IDLE after of the mainframe closing
    wxGetApp().tabs_list.clear();
    wxGetApp().model_tabs_list.clear();
    wxGetApp().shutdown();
    // BBS: why clear ?
    //wxGetApp().plater_ = nullptr;

    BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << "MainFrame::shutdown exit";
}

void MainFrame::update_filament_tab_ui()
{
    wxGetApp().get_tab(Preset::Type::TYPE_FILAMENT)->reload_config();
    wxGetApp().get_tab(Preset::Type::TYPE_FILAMENT)->update_dirty();
    wxGetApp().get_tab(Preset::Type::TYPE_FILAMENT)->update_tab_ui();
}

void MainFrame::update_title()
{
    return;
}

void MainFrame::show_publish_button(bool show)
{
    // m_publish_btn->Show(show);
    // Layout();
}

void MainFrame::update_title_colour_after_set_title()
{
#ifdef __APPLE__
    set_title_colour_after_set_title(GetHandle());
#endif
}

void MainFrame::show_option(bool show)
{
    if (!show) {
        if (m_slice_btn->IsShown()) {
            m_slice_btn->Hide();
            m_print_btn->Hide();
            m_slice_option_btn->Hide();
            m_print_option_btn->Hide();
            Layout();
        }
    } else {
        if (!m_slice_btn->IsShown()) {
            m_slice_btn->Show();
            m_print_btn->Show();
            m_slice_option_btn->Show();
            m_print_option_btn->Show();
            Layout();
        }
    }
}

void MainFrame::set_undo_redo_enabled(bool undo, bool redo)
{
#ifndef __APPLE__
    m_topbar->EnableUndoRedo(undo, redo);
#else
    (void) undo; (void) redo;   // macOS has no top bar; Edit asks the tab when it opens
#endif
}

#ifdef SLIC3R_CAD
DesignPanel* MainFrame::shown_design_panel() const
{
    DesignPanel* design = DesignPanel::if_built();
    return (design != nullptr && m_design_page != nullptr && m_design_page->IsShownOnScreen()) ? design : nullptr;
}
#endif

void MainFrame::init_tabpanel() {
    // wxNB_NOPAGETHEME: Disable Windows Vista theme for the Notebook background. The theme performance is terrible on
    // Windows 10 with multiple high resolution displays connected.
    // BBS
    wxBoxSizer *side_tools = create_side_tools();
    m_tabpanel = new Notebook(this, wxID_ANY, wxDefaultPosition, wxDefaultSize, side_tools,
                              wxNB_TOP | wxTAB_TRAVERSAL | wxNB_NOPAGETHEME);
    m_tabpanel->SetBackgroundColour(*wxWHITE);

#ifndef __WXOSX__ // Don't call SetFont under OSX to avoid name cutting in ObjectList
    m_tabpanel->SetFont(Slic3r::GUI::wxGetApp().normal_font());
#endif
    m_tabpanel->Hide();
    m_settings_dialog.set_tabpanel(m_tabpanel);

#ifdef __WXMSW__
    m_tabpanel->Bind(wxEVT_BOOKCTRL_PAGE_CHANGED, [this](wxBookCtrlEvent& e) {
#else
    m_tabpanel->Bind(wxEVT_NOTEBOOK_PAGE_CHANGED, [this](wxBookCtrlEvent& e) {
#endif
        // A page's own book (the Calibration page's Tabbook) emits the same event, and it propagates
        // up here. Treating it as a main tab change resets the selected tab and the undo/redo state,
        // and the SetFocus() below re-activates the main window on wxGTK, which dismisses the Speed
        // Dial when the page is built in the background while the dial is open.
        if (e.GetEventObject() != m_tabpanel) {
            e.Skip();
            return;
        }
        //BBS
        wxWindow* panel = m_tabpanel->GetCurrentPage();
        //wxString page_text = m_tabpanel->GetPageText(sel);
        m_last_selected_tab = m_tabpanel->GetSelectedPageName();
        if (panel == m_plater) {
            if (m_last_selected_tab == TAB_ID_PREPARE) {
                wxPostEvent(m_plater, SimpleEvent(EVT_GLVIEWTOOLBAR_3D));
                m_param_panel->OnActivate();
            }
            else if (m_last_selected_tab == TAB_ID_PREVIEW) {
                m_plater->reset_check_status();
                if (!m_plater->check_ams_status(m_slice_select == eSliceAll))
                    return;
                wxPostEvent(m_plater, SimpleEvent(EVT_GLVIEWTOOLBAR_PREVIEW));
                m_param_panel->OnActivate();
            }
            fit_tab_labels(); // ORCA on switching prepare / preview
        }
        //else if (panel == m_param_panel)
        //    m_param_panel->OnActivate();
#ifdef SLIC3R_CAD
        else if (m_design_page != nullptr && panel == m_design_page) {
            // Re-sync the Design bed to the active printer: the panel is built before the
            // printer profile is fully applied, so its bed must refresh on activation or the
            // grid (true bed) spills past the stale default bed quad.
            DesignPanel::ensure()->on_tab_shown();
        }
#endif
        else if (panel == m_monitor_page) {
            //monitor
        }
#ifdef SLIC3R_CAD
        // Any page that is not Design takes the Design status line down with it — see
        // DesignPanel::on_tab_hidden for why the popup does not follow the page on its own.
        if (DesignPanel* design = DesignPanel::if_built(); design != nullptr && panel != m_design_page)
            design->on_tab_hidden();
#endif
#ifndef __APPLE__
        if (m_last_selected_tab == TAB_ID_PREPARE) {
            m_topbar->EnableUndoRedoItems();
        }
        else {
            m_topbar->DisableUndoRedoItems();
        }
#endif
#ifdef SLIC3R_CAD
        // Design keeps its own history, and the top bar's Undo/Redo drive it while it is shown.
        if (m_design_page != nullptr && panel == m_design_page)
            DesignPanel::ensure()->update_undo_redo_buttons();
#endif

        if (panel)
            panel->SetFocus();
    });

    if (wxGetApp().is_editor()) {
        m_home_page = new LazyPage<WebViewPanel>(m_tabpanel, TAB_ID_HOME, 10);
        m_lazy_pages.push_back(m_home_page);
        Bind(EVT_LOAD_URL, [this](wxCommandEvent &evt) {
            wxString url = evt.GetString();
            select_tab(TAB_ID_HOME);
            WebViewPanel::ensure()->load_url(url);
        });
        m_tabpanel->AddPage(TAB_ID_HOME, m_home_page, "", "tab_home_active");
        m_param_panel = new ParamsPanel(m_tabpanel, wxID_ANY, wxDefaultPosition, wxDefaultSize, wxBK_LEFT | wxTAB_TRAVERSAL);
    }

    m_plater = new Plater(this, this);
    m_plater->SetBackgroundColour(*wxWHITE);
    m_plater->Hide();

    wxGetApp().plater_ = m_plater;

#ifdef SLIC3R_CAD
    // The experimental feature is off by default, and when it is off the page is never
    // created, so the tab does not appear at all (the preference takes effect on the next
    // start, like the other feature toggles). Nor in the G-code viewer, which has no Design tab to put
    // it in — and no business opening a control socket onto one.
    if (wxGetApp().is_enable_cad_feature() && wxGetApp().is_editor()) {
        // Experimental and heavy enough that building it unasked would cost more than it saves.
        m_design_page = new LazyPage<DesignPanel>(this, TAB_ID_DESIGN, -1);
        m_lazy_pages.push_back(m_design_page);
        start_mcp_control_if_enabled();   // opens the MCP socket iff ORCA_CAD_MCP is set
    }
#endif

    create_preset_tabs();

        //BBS add pages
    m_monitor_page = new LazyPage<MonitorPanel>(m_tabpanel, TAB_ID_MONITOR, 20);
    m_lazy_pages.push_back(m_monitor_page);
    m_tabpanel->AddPage(TAB_ID_MONITOR, m_monitor_page, _L("Device"), "tab_monitor_active");

    m_printer_view_page = new LazyPage<PrinterWebView>(m_tabpanel, TAB_ID_MONITOR_WEB, 50, [this](wxWindow* parent) {
        auto* view = new PrinterWebView(parent);
        if (!m_printer_url.empty())
            view->load_url(m_printer_url, m_printer_api_key);
        return view;
    });
    m_lazy_pages.push_back(m_printer_view_page);
    Bind(EVT_LOAD_PRINTER_URL, [this](LoadPrinterViewEvent &evt) {
        //select_tab(MainFrame::tpMonitor);
        m_printer_url     = evt.GetString();
        m_printer_api_key = evt.GetAPIkey();
        if (PrinterWebView* view = PrinterWebView::if_built())
            view->load_url(m_printer_url, m_printer_api_key);
    });

    m_multi_machine_page = new LazyPage<MultiMachinePage>(m_tabpanel, TAB_ID_MULTI_DEVICE, 40);
    m_lazy_pages.push_back(m_multi_machine_page);
    if (wxGetApp().is_enable_multi_machine()) {
        // TODO: change the bitmap
        m_tabpanel->AddPage(TAB_ID_MULTI_DEVICE, m_multi_machine_page, _L("Multi-device"), "tab_multi_active");
    }

    m_project_page = new LazyPage<ProjectPanel>(m_tabpanel, TAB_ID_PROJECT, 60);
    m_lazy_pages.push_back(m_project_page);
    m_tabpanel->AddPage(TAB_ID_PROJECT, m_project_page, _L("Project"), "tab_auxiliary_active");

    // show_device() removes this tab for printers without the Bambu device tab, and the page
    // then never builds its panel.
    m_calibration_page = new LazyPage<CalibrationPanel>(m_tabpanel, TAB_ID_CALIBRATION, 30);
    m_lazy_pages.push_back(m_calibration_page);
    m_tabpanel->AddPage(TAB_ID_CALIBRATION, m_calibration_page, _L("Calibration"), "tab_calibration_active");

    // Plugin pages are appended after the built-in tabs; their ids are namespaced
    // (plugin.<plugin_key>.<name>) so they can't collide with the built-in TAB_ID_* constants.
    m_plugin_pages.initialize(m_tabpanel);

    if (m_plater) {
        // load initial config
        auto full_config = wxGetApp().preset_bundle->full_config();
        m_plater->on_config_change(full_config);

        // Show a correct number of filament fields.
        // nozzle_diameter is undefined when SLA printer is selected
        // BBS
        if (full_config.has("filament_colour")) {
            m_plater->on_filament_count_change(full_config.option<ConfigOptionStrings>("filament_colour")->values.size());
        }
    }
}

// SoftFever
void MainFrame::show_device(bool should_use_native) {
    auto idx = -1;

    const bool use_printer_agents = wxGetApp().app_config->get_bool("use_printer_agents");

    // The web Device page is the extra tab printer-agents mode shows alongside the native one.
    // Printers that drive the native Bambu device tab have nothing to put in it, so they don't
    // get it — otherwise a Bambu user sees two Device tabs, one of them permanently empty.
    const bool want_web_device_tab = use_printer_agents && wxGetApp().preset_bundle != nullptr &&
                                     !wxGetApp().preset_bundle->use_bbl_device_tab();

    // Remove the extra page before switching to any layout that shouldn't have it.
    if (!want_web_device_tab) {
        if ((idx = m_tabpanel->FindPageByName(TAB_ID_MONITOR_WEB)) != wxNOT_FOUND) {
            m_printer_view_page->Show(false);
            m_tabpanel->RemovePage(idx);
        }
    }

    if (use_printer_agents) {
        if (!m_monitor_page->in_book()) {
            if ((idx = m_tabpanel->FindPage(m_printer_view_page)) != wxNOT_FOUND) {
                m_printer_view_page->Show(false);
                m_tabpanel->RemovePage(idx);
            }
            m_monitor_page->Show(false);
            m_tabpanel->InsertPage(m_tabpanel->PositionAfter({TAB_ID_PREVIEW}), TAB_ID_MONITOR, m_monitor_page,
                                   _L("Device"), "tab_monitor_active");
        }

        if (wxGetApp().is_enable_multi_machine()) {
            // TODO: change the bitmap
            if (!m_multi_machine_page->in_book()) {
                m_multi_machine_page->Show(false);
                // Past the web Device tab when it is already there, so enabling multi-machine
                // later can't wedge this page between the two Device tabs.
                m_tabpanel->InsertPage(m_tabpanel->PositionAfter({TAB_ID_MONITOR_WEB, TAB_ID_MONITOR}),
                                       TAB_ID_MULTI_DEVICE, m_multi_machine_page, _L("Multi-device"), "tab_multi_active");
            }
        }
        if (!m_calibration_page->in_book()) {
            m_calibration_page->Show(false);
            m_tabpanel->InsertPage(m_tabpanel->PositionAfter({TAB_ID_PROJECT}), TAB_ID_CALIBRATION, m_calibration_page,
                                   _L("Calibration"), "tab_calibration_active");
        }

        if (want_web_device_tab) {
            if ((idx = m_tabpanel->FindPage(m_printer_view_page)) == wxNOT_FOUND) {
                m_printer_view_page->Show(false);
                // Immediately right of the native Device tab, not at the end of the tab bar.
                m_tabpanel->InsertPage(m_tabpanel->PositionAfter({TAB_ID_MONITOR}), TAB_ID_MONITOR_WEB,
                                       m_printer_view_page, _L("Device (Web)"), "tab_monitor_active");
            } else {
                m_tabpanel->SetPageText(idx, _L("Device (Web)"));
            }
        }

#ifdef _MSW_DARK_MODE
        wxGetApp().UpdateDarkUIWin(this);
#endif // _MSW_DARK_MODE

        fit_tab_labels(); // ORCA on printer change
        m_plugin_pages.relayout(); // re-sync plugin tabs against the native tabs just mutated above
        if (m_prebuild_started)
            m_idle.start();
        return;
    }

    if (should_use_native) {
        if (m_monitor_page->in_book()) {
            fit_tab_labels(); // ORCA on printer change - same button layout
            return;
        }
        // Remove printer view
        if ((idx = m_tabpanel->FindPage(m_printer_view_page)) != wxNOT_FOUND) {
            m_printer_view_page->Show(false);
            m_tabpanel->RemovePage(idx);
        }

        // Insert monitor page
        m_monitor_page->Show(false);
        m_tabpanel->InsertPage(m_tabpanel->PositionAfter({TAB_ID_PREVIEW}), TAB_ID_MONITOR, m_monitor_page,
                               _L("Device"), "tab_monitor_active");

        if (wxGetApp().is_enable_multi_machine()) {
            // TODO: change the bitmap
            m_multi_machine_page->Show(false);
            m_tabpanel->InsertPage(m_tabpanel->PositionAfter({TAB_ID_MONITOR}), TAB_ID_MULTI_DEVICE, m_multi_machine_page,
                                   _L("Multi-device"), "tab_multi_active");
        }
        m_calibration_page->Show(false);
        // Last of the built-in tabs, but plugin tabs already sit past it — anchor rather than
        // append, so its position doesn't depend on the relayout() below running afterwards.
        m_tabpanel->InsertPage(m_tabpanel->PositionAfter({TAB_ID_PROJECT}), TAB_ID_CALIBRATION, m_calibration_page,
                               _L("Calibration"), "tab_calibration_active");

#ifdef _MSW_DARK_MODE
        wxGetApp().UpdateDarkUIWin(this);
#endif // _MSW_DARK_MODE

    } else {
        if (m_printer_view_page->in_book()) {
            fit_tab_labels(); // ORCA on printer change - same button layout
            return;
        }
        if ((idx = m_tabpanel->FindPage(m_calibration_page)) != wxNOT_FOUND) {
            m_calibration_page->Show(false);
            m_tabpanel->RemovePage(idx);
        }
        if ((idx = m_tabpanel->FindPage(m_multi_machine_page)) != wxNOT_FOUND) {
            m_multi_machine_page->Show(false);
            m_tabpanel->RemovePage(idx);
        }
        if ((idx = m_tabpanel->FindPage(m_monitor_page)) != wxNOT_FOUND) {
            m_monitor_page->Show(false);
            m_tabpanel->RemovePage(idx);
        }
        m_printer_view_page->Show(false);
        m_tabpanel->InsertPage(m_tabpanel->PositionAfter({TAB_ID_PREVIEW}), TAB_ID_MONITOR, m_printer_view_page,
                               _L("Device"), "tab_monitor_active");
    }
    fit_tab_labels(); // ORCA on printer change
    m_plugin_pages.relayout(); // re-sync plugin tabs against the native tabs just mutated above
    if (m_prebuild_started)
        m_idle.start();
}

bool MainFrame::is_prepare_or_preview_tab() const
{
    const wxString tab = m_tabpanel->GetSelectedPageName();
    return tab == TAB_ID_PREPARE || tab == TAB_ID_PREVIEW;
}

void MainFrame::fit_tab_labels()
{
    if (!m_tabpanel || !m_slice_option_btn) // ignore layout change while slice/print buttons not visible
        return;

    auto* ctrl  = m_tabpanel->GetBtnsListCtrl();
    auto* sizer = ctrl->GetBtnsSizer();
    int   count = sizer->GetItemCount();

    // Restore all
    for (size_t i = 1; i < count; ++i)
        ctrl->SetCompact(i, false);
    m_tabpanel->Refresh();
    Layout();

    // Compact (last to first)
    for (size_t i = count - 1; i >= 1; --i) {
        int right = ScreenToClient(m_slice_option_btn->ClientToScreen({})).x;
        int left  = sizer->GetSize().GetWidth();
        // The overflow button sits between the tab buttons and the side tools, so it is not free space.
        if (const wxWindow* overflow = ctrl->GetOverflowButton())
            left += overflow->GetSize().GetWidth();
        if (right - left - FromDIP(15) > 0) return;
        ctrl->SetCompact(i, true);
        m_tabpanel->Refresh();
        Layout();
    }
}

bool MainFrame::preview_only_hint()
{
    if (m_plater && (m_plater->only_gcode_mode() || (m_plater->using_exported_file()))) {
        BOOST_LOG_TRIVIAL(info) << boost::format("skipped tab switch from %1% to %2% in preview mode")%m_tabpanel->GetSelectedPageName() %wxString(TAB_ID_PREPARE);

        ConfirmBeforeSendDialog confirm_dlg(this, wxID_ANY, _L("Warning"));
        confirm_dlg.Bind(EVT_SECONDARY_CHECK_CONFIRM, [this](wxCommandEvent& e) {
            preview_only_to_editor = true;
        });
        confirm_dlg.update_btn_label(_L("Yes"), _L("No"));
        auto filename = m_plater->get_preview_only_filename();

        // TRN %s is a file name.
        confirm_dlg.update_text(wxString::Format(_L("%s will be closed before creating a new model. Do you want to continue?"), from_u8(filename)));
        confirm_dlg.on_show();
        if (preview_only_to_editor) {
            m_plater->new_project();
            preview_only_to_editor = false;
        }

        return false;
    }

    return true;
}

#ifdef WIN32
void MainFrame::register_win32_callbacks()
{
    //static GUID GUID_DEVINTERFACE_USB_DEVICE  = { 0xA5DCBF10, 0x6530, 0x11D2, 0x90, 0x1F, 0x00, 0xC0, 0x4F, 0xB9, 0x51, 0xED };
    //static GUID GUID_DEVINTERFACE_DISK        = { 0x53f56307, 0xb6bf, 0x11d0, 0x94, 0xf2, 0x00, 0xa0, 0xc9, 0x1e, 0xfb, 0x8b };
    //static GUID GUID_DEVINTERFACE_VOLUME      = { 0x71a27cdd, 0x812a, 0x11d0, 0xbe, 0xc7, 0x08, 0x00, 0x2b, 0xe2, 0x09, 0x2f };
    static GUID GUID_DEVINTERFACE_HID           = { 0x4D1E55B2, 0xF16F, 0x11CF, { 0x88, 0xCB, 0x00, 0x11, 0x11, 0x00, 0x00, 0x30 } };

    // Register USB HID (Human Interface Devices) notifications to trigger the 3DConnexion enumeration.
    DEV_BROADCAST_DEVICEINTERFACE NotificationFilter = { 0 };
    NotificationFilter.dbcc_size = sizeof(DEV_BROADCAST_DEVICEINTERFACE);
    NotificationFilter.dbcc_devicetype = DBT_DEVTYP_DEVICEINTERFACE;
    NotificationFilter.dbcc_classguid = GUID_DEVINTERFACE_HID;
    m_hDeviceNotify = ::RegisterDeviceNotification(this->GetHWND(), &NotificationFilter, DEVICE_NOTIFY_WINDOW_HANDLE);

// or register for file handle change?
//      DEV_BROADCAST_HANDLE NotificationFilter = { 0 };
//      NotificationFilter.dbch_size = sizeof(DEV_BROADCAST_HANDLE);
//      NotificationFilter.dbch_devicetype = DBT_DEVTYP_HANDLE;

    // Using Win32 Shell API to register for media insert / removal events.
    LPITEMIDLIST ppidl;
    if (SHGetSpecialFolderLocation(this->GetHWND(), CSIDL_DESKTOP, &ppidl) == NOERROR) {
        SHChangeNotifyEntry shCNE;
        shCNE.pidl       = ppidl;
        shCNE.fRecursive = TRUE;
        // Returns a positive integer registration identifier (ID).
        // Returns zero if out of memory or in response to invalid parameters.
        m_ulSHChangeNotifyRegister = SHChangeNotifyRegister(this->GetHWND(),        // Hwnd to receive notification
            SHCNE_DISKEVENTS,                                                       // Event types of interest (sources)
            SHCNE_MEDIAINSERTED | SHCNE_MEDIAREMOVED,
            //SHCNE_UPDATEITEM,                                                     // Events of interest - use SHCNE_ALLEVENTS for all events
            WM_USER_MEDIACHANGED,                                                   // Notification message to be sent upon the event
            1,                                                                      // Number of entries in the pfsne array
            &shCNE);                                                                // Array of SHChangeNotifyEntry structures that
                                                                                    // contain the notifications. This array should
                                                                                    // always be set to one when calling SHChnageNotifyRegister
                                                                                    // or SHChangeNotifyDeregister will not work properly.
        assert(m_ulSHChangeNotifyRegister != 0);    // Shell notification failed
    } else {
        // Failed to get desktop location
        assert(false);
    }

    {
        static constexpr int device_count = 1;
        RAWINPUTDEVICE devices[device_count] = {};
        // multi-axis mouse (SpaceNavigator, etc.)
        devices[0].usUsagePage = 0x01;
        devices[0].usUsage = 0x08;
        if (! RegisterRawInputDevices(devices, device_count, sizeof(RAWINPUTDEVICE)))
            BOOST_LOG_TRIVIAL(error) << "RegisterRawInputDevices failed";
    }
}
#endif // _WIN32

void MainFrame::create_preset_tabs()
{
    wxGetApp().update_label_colours_from_appconfig();

    //BBS: GUI refactor
    //m_param_panel = new ParamsPanel(m_tabpanel, wxID_ANY, wxDefaultPosition, wxDefaultSize, wxBK_LEFT | wxTAB_TRAVERSAL);
    m_param_dialog = new ParamsDialog(m_plater);

    add_created_tab(new TabPrint(m_param_panel), "cog");
    add_created_tab(new TabPrintPlate(m_param_panel), "cog");
    add_created_tab(new TabPrintObject(m_param_panel), "cog");
    add_created_tab(new TabPrintPart(m_param_panel), "cog");
    add_created_tab(new TabPrintLayer(m_param_panel), "cog");
    add_created_tab(new TabFilament(m_param_dialog->panel()), "spool");
    // Keep resin process and material settings in the same native panels
    // as their FDM counterparts; ParamsPanel selects by printer technology.
    add_created_tab(new TabSLAPrint(m_param_panel), "cog");
    add_created_tab(new TabSLAMaterial(m_param_dialog->panel()), "spool");
    add_created_tab(new TabPrinter(m_param_dialog->panel()), "printer");

    m_param_panel->rebuild_panels();
    m_param_dialog->panel()->rebuild_panels();
    //m_tabpanel->AddPage(m_param_panel, "Parameters", "notebook_presets_active");
    //m_tabpanel->InsertPage(tpSettings, m_param_panel, _L("Parameters"), std::string("cog"));
}

void MainFrame::add_created_tab(Tab* panel,  const std::string& bmp_name /*= ""*/)
{
    panel->create_preset_tab();

    if (panel->type() == Preset::TYPE_PLATE) {
        wxGetApp().tabs_list.pop_back();
        wxGetApp().plate_tab = panel;
    }
    // BBS: model config
    if (panel->type() == Preset::TYPE_MODEL) {
        wxGetApp().tabs_list.pop_back();
        wxGetApp().model_tabs_list.push_back(panel);
    }
}

bool MainFrame::is_active_and_shown_tab(wxPanel* panel)
{
    if (panel == m_param_panel)
        panel = m_plater;
    else
        return m_param_dialog->IsShown();

    if (m_tabpanel->GetCurrentPage() != panel)
        return false;
    return true;
}

bool MainFrame::can_start_new_project() const
{
    /*return m_plater && (!m_plater->get_project_filename(".3mf").IsEmpty() ||
                        GetTitle().StartsWith('*')||
                        wxGetApp().has_current_preset_changes() ||
                        !m_plater->model().objects.empty());*/
    return (m_plater && !m_plater->is_background_process_slicing());
}

bool MainFrame::can_open_project() const
{
    return (m_plater && !m_plater->is_background_process_slicing());
}

bool  MainFrame::can_add_models() const
{
    return (m_plater && !m_plater->is_background_process_slicing() && !m_plater->only_gcode_mode() && !m_plater->using_exported_file());
}

bool MainFrame::can_save() const
{
    return (m_plater != nullptr) &&
        !m_plater->get_view3D_canvas3D()->get_gizmos_manager().is_in_editing_mode(false) &&
        m_plater->is_project_dirty() && !m_plater->using_exported_file() && !m_plater->only_gcode_mode();
}

bool MainFrame::can_save_as() const
{
    return (m_plater != nullptr) &&
        !m_plater->get_view3D_canvas3D()->get_gizmos_manager().is_in_editing_mode(false) && !m_plater->using_exported_file() && !m_plater->only_gcode_mode();
}

void MainFrame::save_project()
{
    save_project_as(m_plater->get_project_filename(".3mf"));
}

bool MainFrame::save_project_as(const wxString& filename)
{
    bool ret = (m_plater != nullptr) ? m_plater->export_3mf(into_path(filename)) : false;
    if (ret) {
//        wxGetApp().update_saved_preset_from_current_preset();
        m_plater->reset_project_dirty_after_save();
    }
    return ret;
}

void MainFrame::publish_project()
{
    if (m_plater == nullptr)
        return;
    // Seed the dialog from the session selection (a remembered state or a freshly loaded
    // published 3MF); a null pointer means "fresh", keeping the dirty defaults.
    std::vector<std::string> pending_keys;
    std::vector<Slic3r::PublishedMaterialEntry> pending_material;
    bool pending_legacy_process = false;
    const bool has_prior = m_plater->get_pending_published(pending_keys, pending_material, pending_legacy_process);
    PublishSettingsDialog dlg(this, has_prior ? &pending_keys : nullptr, has_prior ? &pending_material : nullptr,
                              pending_legacy_process);
    if (dlg.ShowModal() != wxID_OK)
        return;
    m_plater->set_pending_published(dlg.GetPublishedKeys(), dlg.GetPublishedMaterialKeys());
    m_plater->export_published_3mf(dlg.GetPublishedKeys(), dlg.GetPublishedMaterialKeys());
}

bool MainFrame::can_upload() const
{
    return true;
}

bool MainFrame::can_export_model() const
{
    return (m_plater != nullptr) && !m_plater->model().objects.empty();
}

bool MainFrame::can_export_toolpaths() const
{
    return (m_plater != nullptr) && (m_plater->printer_technology() == ptFFF) && m_plater->is_preview_shown() && m_plater->is_preview_loaded() && m_plater->has_toolpaths_to_export();
}

bool MainFrame::can_export_supports() const
{
    if ((m_plater == nullptr) || (m_plater->printer_technology() != ptSLA) || m_plater->model().objects.empty())
        return false;

    bool can_export = false;
    const PrintObjects& objects = m_plater->sla_print().objects();
    for (const SLAPrintObject* object : objects)
    {
        if (object->has_mesh(slaposPad) || object->has_mesh(slaposSupportTree))
        {
            can_export = true;
            break;
        }
    }
    return can_export;
}

bool MainFrame::can_export_gcode() const
{
    if(is_entropy_laser_sla_workspace())return false;
    if (m_plater == nullptr)
        return false;

    if (m_plater->model().objects.empty())
        return false;

    if (m_plater->is_export_gcode_scheduled())
        return false;

    // SLA readiness is native raster completion, not FDM G-code cache readiness.
    if (m_plater->printer_technology() == ptSLA)
        return !m_plater->is_background_process_slicing() &&
               !m_plater->is_background_process_update_scheduled() &&
               m_plater->sla_print().exposure_stack_ready();

    // TODO:: add other filters
    PartPlateList &part_plate_list = m_plater->get_partplate_list();
    PartPlate *current_plate = part_plate_list.get_curr_plate();
    if (!current_plate->is_slice_result_ready_for_print())
        return false;

    return true;
}

bool MainFrame::can_export_all_gcode() const
{
    if(is_entropy_laser_sla_workspace())return false;
    if (m_plater == nullptr)
        return false;

    if (m_plater->model().objects.empty())
        return false;

    if (m_plater->is_export_gcode_scheduled())
        return false;

    // TODO:: add other filters
    PartPlateList& part_plate_list = m_plater->get_partplate_list();
    return part_plate_list.is_all_slice_results_ready_for_print();
}

bool MainFrame::can_print_3mf() const
{
    if (m_plater && !m_plater->model().objects.empty()) {
        //
    }
    return true;
}

bool MainFrame::can_send_gcode() const
{
    if(is_entropy_laser_sla_workspace())return false;
    if (m_plater && !m_plater->model().objects.empty())
    {
        auto cfg = wxGetApp().preset_bundle->printers.get_edited_preset().config;

        const auto *print_host_opt = cfg.option<ConfigOptionString>("print_host");
        if (! print_host_opt) return false;
        else return !print_host_opt->value.empty();
    }
    return true;
}

/*bool MainFrame::can_export_gcode_sd() const
{
    if (m_plater == nullptr)
        return false;

    if (m_plater->model().objects.empty())
        return false;

    if (m_plater->is_export_gcode_scheduled())
        return false;

    // TODO:: add other filters

    return wxGetApp().removable_drive_manager()->status().has_removable_drives;
}

bool MainFrame::can_eject() const
{
	return wxGetApp().removable_drive_manager()->status().has_eject;
}*/

bool MainFrame::can_slice() const
{
#ifdef SUPPORT_BACKGROUND_PROCESSING
    bool bg_proc = wxGetApp().app_config->get("background_processing") == "1";
    return (m_plater != nullptr) ? !m_plater->model().objects.empty() && !bg_proc : false;
#else
    return (m_plater != nullptr) ? !m_plater->model().objects.empty() : false;
#endif
}

bool MainFrame::can_change_view() const
{
    switch (m_layout)
    {
    default:                   { return false; }
    //BBS GUI refactor: remove unused layout new/dlg
    case ESettingsLayout::Old: {
        int page_id = m_tabpanel->GetSelection();
        return page_id != wxNOT_FOUND && dynamic_cast<const Slic3r::GUI::Plater*>(m_tabpanel->GetPage((size_t)page_id)) != nullptr;
    }
    case ESettingsLayout::GCodeViewer: { return true; }
    }
}

bool MainFrame::can_clone() const {
    return can_select() && !m_plater->is_selection_empty();
}

bool MainFrame::can_select() const
{
    return (m_plater != nullptr) && (m_tabpanel->GetSelectedPageName() == TAB_ID_PREPARE) && !m_plater->model().objects.empty();
}

bool MainFrame::can_deselect() const
{
    return (m_plater != nullptr) && (m_tabpanel->GetSelectedPageName() == TAB_ID_PREPARE) && !m_plater->is_selection_empty();
}

bool MainFrame::can_delete() const
{
    return (m_plater != nullptr) && (m_tabpanel->GetSelectedPageName() == TAB_ID_PREPARE) && !m_plater->is_selection_empty();
}

bool MainFrame::can_delete_all() const
{
    return (m_plater != nullptr) && (m_tabpanel->GetSelectedPageName() == TAB_ID_PREPARE) && !m_plater->model().objects.empty();
}

bool MainFrame::can_reslice() const
{
    return (m_plater != nullptr) && !m_plater->model().objects.empty();
}

namespace {
// Orca: stable key persisted by the "remember last print action" preference. Reordering PrintSelectType
// must not silently remap a saved preference, so the key never derives from the enum value.
const char* print_select_type_key(MainFrame::PrintSelectType type)
{
    switch (type) {
    case MainFrame::ePrintAll:            return "print_all";
    case MainFrame::ePrintPlate:          return "print_plate";
    case MainFrame::eExportSlicedFile:    return "export_sliced_file";
    case MainFrame::eExportAllSlicedFile: return "export_all_sliced_file";
    case MainFrame::eExportGcode:         return "export_gcode";
    case MainFrame::eSendGcode:           return "send_gcode";
    case MainFrame::eSendToPrinter:       return "send_to_printer";
    case MainFrame::eSendToPrinterAll:    return "send_to_printer_all";
    case MainFrame::ePrintMultiMachine:   return "print_multi_machine";
    case MainFrame::eUploadGcode:         break; // Orca: no dropdown entry, never selectable
    }
    return "";
}

// Orca: single source for the print button and print dropdown labels
wxString print_select_type_label(MainFrame::PrintSelectType type)
{
    switch (type) {
    case MainFrame::ePrintAll:            return _L("Print all");
    case MainFrame::ePrintPlate:          return _L("Print plate");
    case MainFrame::eExportSlicedFile:    return _L("Export plate sliced file");
    case MainFrame::eExportAllSlicedFile: return _L("Export all sliced file");
    case MainFrame::eExportGcode:         return _L("Export G-code file");
    case MainFrame::eSendGcode:           return _L_CONTEXT("Print", "Verb");
    case MainFrame::eSendToPrinter:       return _L("Send");
    case MainFrame::eSendToPrinterAll:    return _L("Send all");
    case MainFrame::ePrintMultiMachine:   return _L("Send to Multi-device");
    case MainFrame::eUploadGcode:         break; // Orca: no dropdown entry, never selectable
    }
    return _L("Print plate");
}
} // namespace

std::vector<MainFrame::PrintSelectType> MainFrame::available_print_actions() const
{
    std::vector<PrintSelectType> actions;
    const auto preset_bundle      = wxGetApp().preset_bundle;
    const bool use_printer_agents = wxGetApp().app_config->get_bool("use_printer_agents");

    if (preset_bundle && !preset_bundle->is_bbl_vendor() && !use_printer_agents) {
        // ThirdParty actions
        actions.push_back(eSendGcode);
        // Orca: when the printer accepts a .gcode.3mf (the "Support 3MF as gcode" option),
        // also offer exporting the sliced .gcode.3mf bundle
        const auto* use_3mf_opt = preset_bundle->printers.get_edited_preset().config.option<ConfigOptionBool>("use_3mf");
        if (use_3mf_opt != nullptr && use_3mf_opt->value)
            actions.push_back(eExportSlicedFile);
        actions.push_back(eExportGcode);
        return actions;
    }

    // Orca Slicer actions
    bool support_send      = true;
    bool support_print_all = true;
    if (preset_bundle && !preset_bundle->use_bbl_network() && !use_printer_agents) {
        support_send = false; // All 3rd print hosts do not have the send options

        const auto& cfg           = preset_bundle->printers.get_edited_preset().config;
        const auto* host_type_opt = cfg.option<ConfigOptionEnum<PrintHostType>>("host_type");
        // Only simply print support uploading all plates
        support_print_all = host_type_opt != nullptr && host_type_opt->value == PrintHostType::htSimplyPrint;
    }

    actions.push_back(ePrintPlate);
    if (support_print_all)
        actions.push_back(ePrintAll);
    if (support_send) {
        actions.push_back(eSendToPrinter);
        actions.push_back(eSendToPrinterAll);
    }
    if (enable_multi_machine)
        actions.push_back(ePrintMultiMachine);
    actions.push_back(eExportSlicedFile);
    actions.push_back(eExportAllSlicedFile);
    actions.push_back(eExportGcode);
    return actions;
}

void MainFrame::select_print_action(PrintSelectType select_type)
{
    m_print_btn->SetLabel(print_select_type_label(select_type));
    m_print_select = select_type;
    remember_print_select(select_type);
    m_print_enable = get_enable_print_status();
    m_print_btn->Enable(m_print_enable);
    this->Layout();
    fit_tab_labels(); // ORCA on label change
}

void MainFrame::remember_print_select(PrintSelectType select_type)
{
    if (!wxGetApp().app_config->get_bool("remember_print_action"))
        return;
    // AppConfig is marked dirty here and flushed by the regular autosave
    wxGetApp().app_config->set("last_print_action", print_select_type_key(select_type));
}

bool MainFrame::get_remembered_print_select(PrintSelectType& out) const
{
    if (!wxGetApp().app_config->get_bool("remember_print_action"))
        return false;
    const std::string saved = wxGetApp().app_config->get("last_print_action");
    if (saved.empty())
        return false;
    // Orca: only restore an action the current printer actually offers in the dropdown
    for (PrintSelectType type : available_print_actions()) {
        if (saved == print_select_type_key(type)) {
            out = type;
            return true;
        }
    }
    return false;
}

wxBoxSizer* MainFrame::create_side_tools()
{
    enable_multi_machine = wxGetApp().is_enable_multi_machine();
    int em = em_unit();
    wxBoxSizer* sizer = new wxBoxSizer(wxHORIZONTAL);

    m_slice_select = eSlicePlate;
    m_print_select = ePrintPlate;

    auto slice_panel = new wxPanel(this,wxID_ANY,wxDefaultPosition,wxDefaultSize);
    auto print_panel = new wxPanel(this,wxID_ANY,wxDefaultPosition,wxDefaultSize);
    slice_panel->SetBackgroundColour(StateColor::darkModeColorFor(wxColour("#3B4446")));
    print_panel->SetBackgroundColour(StateColor::darkModeColorFor(wxColour("#3B4446")));

    m_slice_btn = new SideButton(slice_panel, _L("Slice plate"), "");
    m_slice_btn->SetName("entropy-workspace-slice");
    m_slice_option_btn = new SideButton(slice_panel, "", "sidebutton_dropdown", 0, 14);
    m_print_btn = new SideButton(print_panel, _L("Print plate"), "");
    m_print_btn->SetName("entropy-workspace-print");
    m_print_option_btn = new SideButton(print_panel, "", "sidebutton_dropdown", 0, 14);

    // Orca: restore the last used print/export action if the user opted to remember it
    PrintSelectType remembered_print_select;
    if (get_remembered_print_select(remembered_print_select)) {
        m_print_select = remembered_print_select;
        m_print_btn->SetLabel(print_select_type_label(remembered_print_select));
        fit_tab_labels(); // ORCA on label change
    }

    auto slice_sizer = new wxBoxSizer(wxHORIZONTAL);
    slice_sizer->Add(m_slice_option_btn, 0, wxRIGHT | wxALIGN_CENTER_VERTICAL, FromDIP(1));
    slice_sizer->Add(m_slice_btn, 0, wxLEFT | wxALIGN_CENTER_VERTICAL, FromDIP(1));
    slice_panel->SetSizer(slice_sizer);

    auto print_sizer = new wxBoxSizer(wxHORIZONTAL);
    print_sizer->Add(m_print_option_btn, 0, wxRIGHT | wxALIGN_CENTER_VERTICAL, FromDIP(1));
    print_sizer->Add(m_print_btn, 0, wxLEFT | wxALIGN_CENTER_VERTICAL, FromDIP(1));
    print_panel->SetSizer(print_sizer);

    update_side_button_style();
    m_slice_option_btn->Enable();
    m_print_option_btn->Enable();
    //sizer->Add(FromDIP(15), 0, 0, 0, 0);
    sizer->Add(slice_panel);
    sizer->Add(FromDIP(15), 0, 0, 0, 0);
    sizer->Add(print_panel);
    sizer->Add(FromDIP(19), 0, 0, 0, 0);

    sizer->Layout();

    m_filament_group_popup = new FilamentGroupPopup(m_slice_btn);

    auto try_hover_pop_up = [this]() {
#ifdef __APPLE__
        if (!IsActive()) {
            return;
        }
#endif
        wxPoint pos = m_slice_btn->ClientToScreen(wxPoint(0, 0));
        pos.y += m_slice_btn->GetRect().height * 1.25;
        pos.x -= (m_slice_option_btn->GetRect().width + FromDIP(380) * 0.6);
        auto curr_plate = this->m_plater->get_partplate_list().get_curr_plate();
        m_filament_group_popup->SetPosition(pos);
        m_filament_group_popup->tryPopup(m_plater, curr_plate, m_slice_select == eSliceAll);
        };

#ifndef __linux__
// in linux plateform, the pop up will taker over the mouse event and make the slice button cannot handle click event
    // this pannel is used to trigger hover when button is disabled
    slice_panel->Bind(wxEVT_ENTER_WINDOW, [this,try_hover_pop_up](auto& event) {
        if(!m_slice_option_pop_up || !m_slice_option_pop_up->IsShown())
            try_hover_pop_up();
        });

    slice_panel->Bind(wxEVT_LEAVE_WINDOW, [this](auto& event) {
        m_filament_group_popup->tryClose();
        });

    m_slice_btn->Bind(wxEVT_ENTER_WINDOW, [this, try_hover_pop_up](auto& event) {
        if (!m_slice_option_pop_up || !m_slice_option_pop_up->IsShown())
            try_hover_pop_up();
        });

    m_slice_btn->Bind(wxEVT_LEAVE_WINDOW, [this](auto& event) {
        m_filament_group_popup->tryClose();
        });
#endif

    m_slice_btn->Bind(wxEVT_BUTTON, [this](wxCommandEvent& event)
        {
            if (m_plater->printer_technology() == ptSLA) {
                m_plater->reslice();
                m_tabpanel->SelectPageByName(TAB_ID_PREVIEW);
                return;
            }

            //this->m_plater->select_view_3D("Preview");
            m_plater->exit_gizmo();
            m_plater->update(true, true);

            bool slice = true;

            auto curr_plate = m_plater->get_partplate_list().get_curr_plate();
            #ifdef __linux__
                PresetBundle* preset = wxGetApp().preset_bundle;
                bool force_show_fila_group_dlg        = (preset && preset->is_bbl_vendor() && preset->get_printer_extruder_count() == 2);
                slice = try_pop_up_before_slice(m_slice_select == eSliceAll, m_plater, curr_plate, force_show_fila_group_dlg);
            #else
                slice = try_pop_up_before_slice(m_slice_select == eSliceAll, m_plater, curr_plate, false);
            #endif

            if (slice) {
                if (m_slice_select == eSliceAll)
                    wxPostEvent(m_plater, SimpleEvent(EVT_GLTOOLBAR_SLICE_ALL));
                else
                    wxPostEvent(m_plater, SimpleEvent(EVT_GLTOOLBAR_SLICE_PLATE));
                this->m_tabpanel->SelectPageByName(TAB_ID_PREVIEW);
            }
        });

    m_print_btn->Bind(wxEVT_BUTTON, [this](wxCommandEvent& event)
        {
            if (m_plater->printer_technology() == ptSLA) {
                if(is_entropy_laser_sla_workspace()){
                    auto* hub=wxWindow::FindWindowByName("entropy-sla-laser-workspace",this);
                    if(hub){wxCommandEvent launch(wxEVT_BUTTON,hub->GetId());launch.SetEventObject(hub);hub->GetEventHandler()->ProcessEvent(launch);}
                }else m_plater->export_gcode(false);
                return;
            }
            //this->m_plater->select_view_3D("Preview");
            if (m_print_select == ePrintAll || m_print_select == ePrintPlate || m_print_select == ePrintMultiMachine)
            {
                m_plater->apply_background_progress();
                // check valid of print
                m_print_enable = get_enable_print_status();
                m_print_btn->Enable(m_print_enable);
                if (m_print_enable) {
                    if (m_print_select == ePrintAll)
                        wxPostEvent(m_plater, SimpleEvent(EVT_GLTOOLBAR_PRINT_ALL));
                    if (m_print_select == ePrintPlate)
                        wxPostEvent(m_plater, SimpleEvent(EVT_GLTOOLBAR_PRINT_PLATE));
                    if(m_print_select == ePrintMultiMachine)
                         wxPostEvent(m_plater, SimpleEvent(EVT_GLTOOLBAR_PRINT_MULTI_MACHINE));
                }
            }
            else if (m_print_select == eExportGcode)
                wxPostEvent(m_plater, SimpleEvent(EVT_GLTOOLBAR_EXPORT_GCODE));
            else if (m_print_select == eSendGcode)
                wxPostEvent(m_plater, SimpleEvent(EVT_GLTOOLBAR_SEND_GCODE));
            else if (m_print_select == eUploadGcode)
                wxPostEvent(m_plater, SimpleEvent(EVT_GLTOOLBAR_UPLOAD_GCODE));
            else if (m_print_select == eExportSlicedFile)
                wxPostEvent(m_plater, SimpleEvent(EVT_GLTOOLBAR_EXPORT_SLICED_FILE));
            else if (m_print_select == eExportAllSlicedFile)
                wxPostEvent(m_plater, SimpleEvent(EVT_GLTOOLBAR_EXPORT_ALL_SLICED_FILE));
            else if (m_print_select == eSendToPrinter)
                wxPostEvent(m_plater, SimpleEvent(EVT_GLTOOLBAR_SEND_TO_PRINTER));
            else if (m_print_select == eSendToPrinterAll)
                wxPostEvent(m_plater, SimpleEvent(EVT_GLTOOLBAR_SEND_TO_PRINTER_ALL));
            /* else if (m_print_select == ePrintMultiMachine)
                 wxPostEvent(m_plater, SimpleEvent(EVT_GLTOOLBAR_PRINT_MULTI_MACHINE));*/
        });

    m_slice_option_btn->Bind(wxEVT_BUTTON, [this](wxCommandEvent& event)
        {
            if(m_slice_option_pop_up)
                delete m_slice_option_pop_up;
            m_slice_option_pop_up = new SidePopup(this);
            SideButton* slice_all_btn = new SideButton(m_slice_option_pop_up, _L("Slice all"), "");
            slice_all_btn->SetCornerRadius(0);
            SideButton* slice_plate_btn = new SideButton(m_slice_option_pop_up, _L("Slice plate"), "");
            slice_plate_btn->SetCornerRadius(0);

            slice_all_btn->Bind(wxEVT_BUTTON, [this](wxCommandEvent&) {
                m_slice_btn->SetLabel(_L("Slice all"));
                m_slice_select = eSliceAll;
                m_slice_enable = get_enable_slice_status();
                m_slice_btn->Enable(m_slice_enable);
                this->Layout();
                fit_tab_labels(); // ORCA on label change
                if(m_slice_option_pop_up)
                    m_slice_option_pop_up->Dismiss();
                });

            slice_plate_btn->Bind(wxEVT_BUTTON, [this](wxCommandEvent&) {
                m_slice_btn->SetLabel(_L("Slice plate"));
                m_slice_select = eSlicePlate;
                m_slice_enable = get_enable_slice_status();
                m_slice_btn->Enable(m_slice_enable);
                this->Layout();
                fit_tab_labels(); // ORCA on label change
                if(m_slice_option_pop_up)
                    m_slice_option_pop_up->Dismiss();
                });
            m_slice_option_pop_up->append_button(slice_all_btn);
            m_slice_option_pop_up->append_button(slice_plate_btn);
            m_slice_option_pop_up->Popup(m_slice_btn);
        }
    );

    m_print_option_btn->Bind(wxEVT_BUTTON, [this](wxCommandEvent& event)
        {
            SidePopup* p = new SidePopup(this);
            for (PrintSelectType type : available_print_actions()) {
                SideButton* btn = new SideButton(p, print_select_type_label(type), "");
                btn->SetCornerRadius(0);
                btn->Bind(wxEVT_BUTTON, [this, p, type](wxCommandEvent&) {
                    select_print_action(type);
                    p->Dismiss();
                    });
                p->append_button(btn);
            }
            p->Popup(m_print_btn);
        }
    );

    /*
    Button * aux_btn = new Button(this, _L("Auxiliary"));
    aux_btn->SetBackgroundColour(0x3B4446);
    aux_btn->Bind(wxEVT_BUTTON, [](auto e) {
        wxGetApp().sidebar().show_auxiliary_dialog();
    });
    sizer->Add(aux_btn, 0, wxLEFT | wxALIGN_CENTER_VERTICAL, 1 * em / 10);
    */
    sizer->Add(FromDIP(19), 0, 0, 0, 0);

    return sizer;
}

bool MainFrame::get_enable_slice_status()
{
    bool enable = true;

    bool on_slicing = m_plater->is_background_process_slicing();
    if (on_slicing) {
        BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << boost::format(": on slicing, return false directly!");
        return false;
    }
    else if  (m_plater->only_gcode_mode() || m_plater->using_exported_file()) {
        BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << boost::format(": in gcode/exported 3mf mode, return false directly!");
        return false;
    }

    if (m_plater->printer_technology() == ptSLA)
        return !m_plater->model().objects.empty() && !m_plater->sla_print().finished();

    PartPlateList &part_plate_list = m_plater->get_partplate_list();
    PartPlate *current_plate = part_plate_list.get_curr_plate();

    if (m_slice_select == eSliceAll)
    {
        /*if (part_plate_list.is_all_slice_results_valid())
        {
            enable = false;
        }
        else if (!part_plate_list.is_all_plates_ready_for_slice())
        {
            enable = false;
        }*/
        //always enable slice_all button
        enable = true;
    }
    else if (m_slice_select == eSlicePlate)
    {
        if (current_plate->is_slice_result_valid())
        {
            enable = false;
        }
        else if (!current_plate->can_slice())
        {
            enable = false;
        }
    }

    // A mixed filament whose components were deleted, or whose components disagree in type,
    // cannot be resolved at slicing time. Block the slice until the user fixes it.
    if (enable && m_plater->sidebar().has_broken_mixed_filament())
        enable = false;

    BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << boost::format(": m_slice_select %1%, enable= %2% ")%m_slice_select %enable;
    return enable;
}

bool MainFrame::get_enable_print_status()
{
    if (m_plater->printer_technology() == ptSLA)
        return !m_plater->is_background_process_slicing() &&
               !m_plater->is_export_gcode_scheduled() &&
               m_plater->sla_print().exposure_stack_ready();
    bool enable = true;

    PartPlateList &part_plate_list = m_plater->get_partplate_list();
    PartPlate *current_plate = part_plate_list.get_curr_plate();
    bool is_all_plates = wxGetApp().plater()->get_preview_canvas3D()->is_all_plates_selected();
    if (m_print_select == ePrintAll)
    {
        if (!part_plate_list.is_all_slice_results_ready_for_print())
        {
            enable = false;
        }
    }
    else if (m_print_select == ePrintPlate)
    {
        if (!current_plate->is_slice_result_ready_for_print())
        {
            enable = false;
        }
        enable = enable && !is_all_plates;
    }
    else if (m_print_select == eExportGcode)
    {
        if (!current_plate->is_slice_result_valid())
        {
            enable = false;
        }
        enable = enable && !is_all_plates;
    }
    else if (m_print_select == eSendGcode)
    {
        if (!current_plate->is_slice_result_valid())
            enable = false;
        if (!can_send_gcode())
            enable = false;
        enable = enable && !is_all_plates;
    }
    else if (m_print_select == eUploadGcode)
    {
        if (!current_plate->is_slice_result_valid())
            enable = false;
        if (!can_send_gcode())
            enable = false;
        enable = enable && !is_all_plates;
    }
    else if (m_print_select == eExportSlicedFile)
    {
        if (!current_plate->is_slice_result_ready_for_export())
        {
            enable = false;
        }
        enable = enable && !is_all_plates;
	}
	else if (m_print_select == eSendToPrinter)
	{
		if (!current_plate->is_slice_result_ready_for_print())
		{
			enable = false;
		}
        enable = enable && !is_all_plates;
	}
    else if (m_print_select == eSendToPrinterAll)
    {
        if (!part_plate_list.is_all_slice_results_ready_for_print())
        {
            enable = false;
        }
    }
    else if (m_print_select == eExportAllSlicedFile)
    {
        if (!part_plate_list.is_all_slice_result_ready_for_export())
        {
            enable = false;
        }
    }
    else if (m_print_select == ePrintMultiMachine)
    {
        if (!current_plate->is_slice_result_ready_for_print())
        {
            enable = false;
        }
        enable = enable && !is_all_plates;
    }

    BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << boost::format(": m_print_select %1%, enable= %2% ")%m_print_select %enable;

    return enable;
}

void MainFrame::update_side_button_style()
{
    // BBS
    int em = em_unit();

    /*m_slice_btn->SetLayoutStyle(1);
    m_slice_btn->SetTextLayout(SideButton::EHorizontalOrientation::HO_Center, FromDIP(15));
    m_slice_btn->SetMinSize(wxSize(-1, FromDIP(24)));
    m_slice_btn->SetCornerRadius(FromDIP(12));
    m_slice_btn->SetExtraSize(wxSize(FromDIP(38), FromDIP(10)));
    m_slice_btn->SetBottomColour(wxColour(0x3B4446));*/
    StateColor m_btn_bg_enable = StateColor(
        std::pair<wxColour, int>(wxColour(0, 137, 123), StateColor::Pressed),
        std::pair<wxColour, int>(wxColour(48, 221, 112), StateColor::Hovered),
        std::pair<wxColour, int>(wxColour(0, 150, 136), StateColor::Normal)
    );

    // m_publish_btn->SetMinSize(wxSize(FromDIP(125), FromDIP(24)));
    // m_publish_btn->SetCornerRadius(FromDIP(12));
    // m_publish_btn->SetBackgroundColor(m_btn_bg_enable);
    // m_publish_btn->SetBorderColor(m_btn_bg_enable);
    // m_publish_btn->SetBackgroundColour(wxColour(59,68,70));
    // m_publish_btn->SetTextColor(StateColor::darkModeColorFor("#FFFFFE"));

    m_slice_btn->SetTextLayout(SideButton::EHorizontalOrientation::HO_Left, FromDIP(15));
    m_slice_btn->SetCornerRadius(FromDIP(12));
    m_slice_btn->SetExtraSize(wxSize(FromDIP(38), FromDIP(10)));
    m_slice_btn->SetMinSize(wxSize(-1, FromDIP(24)));

    m_slice_option_btn->SetTextLayout(SideButton::EHorizontalOrientation::HO_Center);
    m_slice_option_btn->SetCornerRadius(FromDIP(12));
    m_slice_option_btn->SetExtraSize(wxSize(FromDIP(10), FromDIP(10)));
    m_slice_option_btn->SetIconOffset(FromDIP(2));
    m_slice_option_btn->SetMinSize(wxSize(FromDIP(24), FromDIP(24)));

    m_print_btn->SetTextLayout(SideButton::EHorizontalOrientation::HO_Left, FromDIP(15));
    m_print_btn->SetCornerRadius(FromDIP(12));
    m_print_btn->SetExtraSize(wxSize(FromDIP(38), FromDIP(10)));
    m_print_btn->SetMinSize(wxSize(-1, FromDIP(24)));

    m_print_option_btn->SetTextLayout(SideButton::EHorizontalOrientation::HO_Center);
    m_print_option_btn->SetCornerRadius(FromDIP(12));
    m_print_option_btn->SetExtraSize(wxSize(FromDIP(10), FromDIP(10)));
    m_print_option_btn->SetIconOffset(FromDIP(2));
    m_print_option_btn->SetMinSize(wxSize(FromDIP(24), FromDIP(24)));

    // Keep panel backgrounds in sync with SideButton's darkModeColorFor(#3B4446) bottom strip
    auto bg = StateColor::darkModeColorFor(wxColour("#3B4446"));
    m_slice_btn->GetParent()->SetBackgroundColour(bg);
    m_print_btn->GetParent()->SetBackgroundColour(bg);
}

void MainFrame::update_slice_print_status(SlicePrintEventType event, bool can_slice, bool can_print)
{
    bool enable_print = true, enable_slice = true;

    if (!can_slice)
    {
        if (m_slice_select == eSlicePlate)
            enable_slice = false;
    }
    if (!can_print)
        enable_print = false;


    //process print logic
    if (enable_print)
    {
        enable_print = get_enable_print_status();
    }

    //process slice logic
    if (enable_slice)
    {
        enable_slice = get_enable_slice_status();
    }

    bool old_slice_status = m_slice_btn->IsEnabled();

    BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << boost::format(" m_slice_select %1%: can_slice= %2%, can_print %3%, enable_slice %4%, enable_print %5% ")%m_slice_select % can_slice %can_print %enable_slice %enable_print;
    m_print_btn->Enable(enable_print);
    m_slice_btn->Enable(enable_slice);
    m_slice_enable = enable_slice;
    m_print_enable = enable_print;

    if (!old_slice_status && enable_slice)
        m_plater->reset_check_status();

    if (wxGetApp().mainframe)
        wxGetApp().plater()->update_title_dirty_status();
}


void MainFrame::on_dpi_changed(const wxRect& suggested_rect)
{
    wxGetApp().update_fonts(this);
    this->SetFont(this->normal_font());

#ifdef _MSW_DARK_MODE
    // update common mode sizer
    if (!wxGetApp().tabs_as_menu())
        dynamic_cast<Notebook*>(m_tabpanel)->Rescale();
#endif

#ifndef __APPLE__
    // BBS
    m_topbar->Rescale();
#endif

    m_tabpanel->Rescale();

    update_side_button_style();

    m_slice_btn->Rescale();
    m_print_btn->Rescale();
    m_slice_option_btn->Rescale();
    m_print_option_btn->Rescale();

    // update Plater
    wxGetApp().plater()->msw_rescale();

    // update Tabs
    //BBS GUI refactor: remove unused layout new/dlg
    //if (m_layout != ESettingsLayout::Dlg) // Do not update tabs if the Settings are in the separated dialog
    m_param_panel->msw_rescale();
    // A panel mid-build gets the pass once it is complete.
    ProjectPanel::when_built([](ProjectPanel& project) { project.msw_rescale(); });
    MonitorPanel::when_built([](MonitorPanel& monitor) { monitor.msw_rescale(); });
    MultiMachinePage::when_built([](MultiMachinePage& multi_machine) { multi_machine.msw_rescale(); });
    CalibrationPanel::when_built([](CalibrationPanel& calibration) { calibration.msw_rescale(); });
#ifdef SLIC3R_CAD
    DesignPanel::when_built([](DesignPanel& design) { design.msw_rescale(); });
#endif

    // BBS
#if 0
    for (size_t id = 0; id < m_menubar->GetMenuCount(); id++)
        msw_rescale_menu(m_menubar->GetMenu(id));
#endif

    // Workarounds for correct Window rendering after rescale

    /* Even if Window is maximized during moving,
     * first of all we should imitate Window resizing. So:
     * 1. cancel maximization, if it was set
     * 2. imitate resizing
     * 3. set maximization, if it was set
     */
    const bool is_maximized = this->IsMaximized();
    if (is_maximized)
        this->Maximize(false);

    /* To correct window rendering (especially redraw of a status bar)
     * we should imitate window resizing.
     */
    const wxSize& sz = this->GetSize();
    this->SetSize(sz.x + 1, sz.y + 1);
    this->SetSize(sz);

    this->Maximize(is_maximized);

    fit_tab_labels(); // ORCA
}

void MainFrame::on_sys_color_changed()
{
    wxBusyCursor wait;

    // update label colors in respect to the system mode
    wxGetApp().init_label_colours();

#ifndef __WINDOWS__
    wxGetApp().force_colors_update();
    wxGetApp().update_ui_from_settings();
#endif //__APPLE__

#ifdef __WXMSW__
    wxGetApp().UpdateDarkUI(m_tabpanel);
 //   m_statusbar->update_dark_ui();
#ifdef _MSW_DARK_MODE
    // update common mode sizer
    if (!wxGetApp().tabs_as_menu())
        dynamic_cast<Notebook*>(m_tabpanel)->Rescale();
#endif
#endif

    if (DiffPresetDialog* dialog = DiffPresetDialog::if_built())
        dialog->on_sys_color_changed();

    // BBS
    m_tabpanel->Rescale();
    m_param_panel->msw_rescale();

    // update Plater
    wxGetApp().plater()->sys_color_changed();
    MonitorPanel::when_built([](MonitorPanel& monitor) { monitor.on_sys_color_changed(); });
    CalibrationPanel::when_built([](CalibrationPanel& calibration) { calibration.on_sys_color_changed(); });
#ifdef SLIC3R_CAD
    DesignPanel::when_built([](DesignPanel& design) { design.on_sys_color_changed(); });
#endif
    // update Tabs
    for (auto tab : wxGetApp().tabs_list)
        tab->sys_color_changed();
    for (auto tab : wxGetApp().model_tabs_list)
        tab->sys_color_changed();
    wxGetApp().plate_tab->sys_color_changed();

    MenuFactory::sys_color_changed(m_menubar);

    WebView::RecreateAll();

    this->Refresh();
}

// On macOS, we use system menu bar, which handles the key accelerators automatically and breaks key handling in normal typing
// See https://github.com/OrcaSlicer/OrcaSlicer/issues/8152
// So we disable some of the accelerators on macOS, by replacing the accelerator seperator to a hyphen.
#ifdef __APPLE__
static const wxString sep = " - ";
#else
static const wxString sep = "\t";
#endif

wxString MainFrame::shortcut_label(const wxString& label, Shortcut shortcut, bool accelerator)
{
    const ShortcutRegistry& shortcuts = wxGetApp().shortcuts();
    if (accelerator) {
        const std::string accel = shortcuts.accelerator(shortcut);
        if (!accel.empty())
            return label + "	" + from_u8(accel);
    }
    const std::string text = shortcuts.display(shortcut);
    return text.empty() ? label : label + sep + from_u8(text);
}

void MainFrame::update_shortcut_labels()
{
    for (const ShortcutMenuItem& entry : m_shortcut_menu_items)
        entry.item->SetItemLabel(shortcut_label(entry.label, entry.shortcut, entry.accelerator));
}

wxMenu* MainFrame::generate_help_menu()
{
    wxMenu* helpMenu = new wxMenu();

    // shortcut key
    append_shortcut_item(helpMenu, Shortcut::KeyboardShortcuts, false, _L("Keyboard Shortcuts"), _L("Show the list of keyboard shortcuts"),
        [](wxCommandEvent&) { wxGetApp().keyboard_shortcuts(ShortcutContext::Global); });
    // Show Beginner's Tutorial
    append_menu_item(helpMenu, wxID_ANY, _L("Setup Wizard"), _L("Setup Wizard"), [](wxCommandEvent &) {wxGetApp().ShowUserGuide();});

    helpMenu->AppendSeparator();

    // Open Config Folder
    append_menu_item(helpMenu, wxID_ANY, _L("Show Configuration Folder"), _L("Show Configuration Folder"),
        [](wxCommandEvent&) { Slic3r::GUI::desktop_open_datadir_folder(); });

    append_menu_item(helpMenu, wxID_ANY, _L("Migrate Filament Presets"),
        _L("Bring back filament presets that a profile update removed from printers they were made for"),
        [](wxCommandEvent&) { wxGetApp().check_legacy_user_filament_presets(true); });

    helpMenu->AppendSeparator();

    // Troubleshoot center
    append_menu_item(helpMenu, wxID_ANY, _L("Troubleshoot Center"), "",
        [](wxCommandEvent&) { wxGetApp().troubleshoot(); });

    append_menu_item(helpMenu, wxID_ANY, _L("Open Network Test"), _L("Open Network Test"), [](wxCommandEvent&) {
            NetworkTestDialog dlg(wxGetApp().mainframe);
            dlg.ShowModal();
        });

    if (wxGetApp().is_editor())
        append_menu_item(helpMenu, wxID_ANY, _L("Benchmark 3D Scene"), _L("Measure how fast the 3D scene renders in Prepare and Preview"),
            [](wxCommandEvent&) { run_scene_benchmark(); });

    helpMenu->AppendSeparator();

    append_menu_item(helpMenu, wxID_ANY, _L("Show Tip of the Day"), _L("Show Tip of the Day"), [](wxCommandEvent&) {
        wxGetApp().plater()->get_dailytips()->open();
        wxGetApp().plater()->get_current_canvas3D()->set_as_dirty();
        });

    // Report a bug
    //append_menu_item(helpMenu, wxID_ANY, _L("Report Bug(TODO)"), _L("Report a bug of OrcaSlicer"),
    //    [](wxCommandEvent&) {
    //        //TODO
    //    });
    // Check New Version
    append_menu_item(helpMenu, wxID_ANY, _L("Check for Updates"), _L("Check for Updates"),
        [](wxCommandEvent&) {
            wxGetApp().check_new_version_sf(true, 1);
        }, "", nullptr, []() {
            return true;
        });

    // About
#ifndef __APPLE__
    wxString about_title = wxString::Format(_L("&About %s"), SLIC3R_APP_FULL_NAME);
    append_menu_item(helpMenu, wxID_ANY, about_title, about_title,
            [](wxCommandEvent&) { Slic3r::GUI::about(); });
#endif

    return helpMenu;
}


static void add_common_publish_menu_items(wxMenu* publish_menu, MainFrame* mainFrame)
{
#ifndef __WINDOWS__
    append_menu_item(publish_menu, wxID_ANY, _L("Upload Models"), _L("Upload Models"),
        [](wxCommandEvent&) {
            if (!wxGetApp().getAgent()) {
                BOOST_LOG_TRIVIAL(info) << "publish: no agent";
                return;
            }

            json j;
            NetworkAgent* agent = GUI::wxGetApp().getAgent();

            //if (GUI::wxGetApp().plater()->model().objects.empty()) return;
            wxGetApp().open_publish_page_dialog();
        });

    append_menu_item(publish_menu, wxID_ANY, _L("Download Models"), _L("Download Models"),
        [](wxCommandEvent&) {
            if (!wxGetApp().getAgent()) {
                BOOST_LOG_TRIVIAL(info) << "publish: no agent";
                return;
}

            //if (GUI::wxGetApp().plater()->model().objects.empty()) return;
            wxGetApp().open_mall_page_dialog();
        });
#endif
}

void MainFrame::add_common_view_menu_items(wxMenu* view_menu, std::function<bool(void)> can_change_view)
{
    append_shortcut_item(view_menu, Shortcut::ViewDefault, true, _L("Default View"), _L("Default View"), [this](wxCommandEvent&) {
        select_view("plate");
        plater()->get_current_canvas3D()->zoom_to_bed();
        },
        "", nullptr, [can_change_view]() { return can_change_view(); }, this);
    //view_menu->AppendSeparator();
    //TRN To be shown in the main menu View->Top
    append_shortcut_item(view_menu, Shortcut::ViewTop, true, _L_CONTEXT("Top", "Camera View"), _L("Top View"), [this](wxCommandEvent&) { select_view("top"); },
        "", nullptr, [can_change_view]() { return can_change_view(); }, this);
    //TRN To be shown in the main menu View->Bottom
    append_shortcut_item(view_menu, Shortcut::ViewBottom, true, _L_CONTEXT("Bottom", "Camera View"), _L("Bottom View"), [this](wxCommandEvent&) { select_view("bottom"); },
        "", nullptr, [can_change_view]() { return can_change_view(); }, this);
    append_shortcut_item(view_menu, Shortcut::ViewFront, true, _L_CONTEXT("Front", "Camera View"), _L("Front View"), [this](wxCommandEvent&) { select_view("front"); },
        "", nullptr, [can_change_view]() { return can_change_view(); }, this);
    append_shortcut_item(view_menu, Shortcut::ViewRear, true, _L_CONTEXT("Rear", "Camera View"), _L("Rear View"), [this](wxCommandEvent&) { select_view("rear"); },
        "", nullptr, [can_change_view]() { return can_change_view(); }, this);
    append_shortcut_item(view_menu, Shortcut::ViewLeft, true, _L_CONTEXT("Left", "Camera View"), _L("Left View"), [this](wxCommandEvent &) { select_view("left"); },
        "", nullptr, [can_change_view]() { return can_change_view(); }, this);
    append_shortcut_item(view_menu, Shortcut::ViewRight, true, _L_CONTEXT("Right", "Camera View"), _L("Right View"), [this](wxCommandEvent &) { select_view("right"); },
        "", nullptr, [can_change_view]() { return can_change_view(); }, this);
}

void MainFrame::init_menubar_as_editor()
{
#ifdef __APPLE__
    m_menubar = new wxMenuBar();
#endif

    // File menu
    wxMenu* fileMenu = new wxMenu;
    {
#ifdef __APPLE__
        // New Window
        append_menu_item(fileMenu, wxID_ANY, _L("New Window"), _L("Start a new window"),
                         [](wxCommandEvent&) { start_new_slicer(); }, "", nullptr,
                         [this] { return m_plater != nullptr && wxGetApp().app_config->get("app", "single_instance") == "false"; }, this);
#endif
        // New Project
        append_shortcut_item(fileMenu, Shortcut::NewProject, true, _L("New Project"), _L("Start a new project"),
            [this](wxCommandEvent&) { if (m_plater) m_plater->new_project(); }, "", nullptr,
            [this](){return can_start_new_project(); }, this);
        // Open Project

#ifndef __APPLE__
        append_shortcut_item(fileMenu, Shortcut::OpenProject, true, _L("Open Project") + dots, _L("Open a project file"),
            [this](wxCommandEvent&) { if (m_plater) m_plater->load_project(); }, "menu_open", nullptr,
            [this](){return can_open_project(); }, this);
#else
        append_shortcut_item(fileMenu, Shortcut::OpenProject, true, _L("Open Project") + dots, _L("Open a project file"),
            [this](wxCommandEvent&) { if (m_plater) m_plater->load_project(); }, "", nullptr,
            [this](){return can_open_project(); }, this);
#endif

        // Recent Project
        wxMenu* recent_projects_menu = new wxMenu();
        wxMenuItem* recent_projects_submenu = append_submenu(fileMenu, recent_projects_menu, wxID_ANY, _L("Recent files"), "");
        m_recent_projects.UseMenu(recent_projects_menu);
        Bind(wxEVT_MENU, [this](wxCommandEvent& evt) {
            size_t file_id = evt.GetId() - wxID_FILE1;
            wxString filename = m_recent_projects.GetHistoryFile(file_id);
                open_recent_project(file_id, filename);
            }, wxID_FILE1, wxID_FILE1 + 49); // [5050, 5100)

        std::vector<std::string> recent_projects = wxGetApp().app_config->get_recent_projects();
        std::reverse(recent_projects.begin(), recent_projects.end());
        for (const std::string& project : recent_projects)
        {
            m_recent_projects.AddFileToHistory(from_u8(project));
        }
        m_recent_projects.LoadThumbnails();

        Bind(wxEVT_UPDATE_UI, [this](wxUpdateUIEvent& evt) { evt.Enable(can_open_project() && (m_recent_projects.GetCount() > 0)); }, recent_projects_submenu->GetId());

        // BBS: close save project
#ifndef __APPLE__
        append_shortcut_item(fileMenu, Shortcut::SaveProject, true, _L("Save Project"), _L("Save current project to file"),
            [this](wxCommandEvent&) { if (m_plater) m_plater->save_project(); }, "menu_save", nullptr,
            [this](){return m_plater != nullptr && can_save(); }, this);
#else
        append_shortcut_item(fileMenu, Shortcut::SaveProject, true, _L("Save Project"), _L("Save current project to file"),
            [this](wxCommandEvent&) { if (m_plater) m_plater->save_project(); }, "", nullptr,
            [this](){return m_plater != nullptr && can_save(); }, this);
#endif

#ifndef __APPLE__
        append_shortcut_item(fileMenu, Shortcut::SaveProjectAs, true, _L("Save Project as") + dots, _L("Save current project as"),
            [this](wxCommandEvent&) { if (m_plater) m_plater->save_project(true); }, "menu_save", nullptr,
            [this](){return m_plater != nullptr && can_save_as(); }, this);
#else
        append_shortcut_item(fileMenu, Shortcut::SaveProjectAs, true, _L("Save Project as") + dots, _L("Save current project as"),
            [this](wxCommandEvent&) { if (m_plater) m_plater->save_project(true); }, "", nullptr,
            [this](){return m_plater != nullptr && can_save_as(); }, this);
#endif

        // BBS: publish
        fileMenu->AppendSeparator();
        auto publish_handler = [this](wxCommandEvent&) { publish_project(); };

#ifndef __APPLE__
        append_shortcut_item(fileMenu, Shortcut::Publish3mf, true, _L("Publish 3MF") + dots, _L("Export a 3MF file with the selected settings embedded"),
            publish_handler, "menu_publish", nullptr,
            [this](){return can_export_model(); }, this);
#else
        append_shortcut_item(fileMenu, Shortcut::Publish3mf, true, _L("Publish 3MF") + dots, _L("Export a 3MF file with the selected settings embedded"),
            publish_handler, "", nullptr,
            [this](){return can_export_model(); }, this);
#endif


        fileMenu->AppendSeparator();

        // BBS
        wxMenu *import_menu = new wxMenu();
#ifndef __APPLE__
        append_shortcut_item(import_menu, Shortcut::ImportModel, true, _L("Import 3MF/STL/STEP/SVG/OBJ/AMF") + dots, _L("Load a model"),
            [this](wxCommandEvent&) { if (m_plater) {
            m_plater->add_file();
        } }, "menu_import", nullptr,
            [this](){return can_add_models(); }, this);
#else
        append_shortcut_item(import_menu, Shortcut::ImportModel, true, _L("Import 3MF/STL/STEP/SVG/OBJ/AMF") + dots, _L("Load a model"),
            [this](wxCommandEvent&) { if (m_plater) { m_plater->add_model(); } }, "", nullptr,
            [this](){return can_add_models(); }, this);
#endif
        append_menu_item(import_menu, wxID_ANY, _L("Import ZIP Archive") + dots, _L("Load models contained within a ZIP archive"),
            [this](wxCommandEvent&) { if (m_plater) m_plater->import_zip_archive(); }, "menu_import", nullptr,
            [this]() { return can_add_models(); });
        append_menu_item(import_menu, wxID_ANY, _L("Import Configs") + dots /*+ "\t" + ctrl + "I"*/, _L("Load configs"),
            [this](wxCommandEvent&) { load_config_file(); }, "menu_import", nullptr,
            [](){return true; }, this);

        append_submenu(fileMenu, import_menu, wxID_ANY, _L("Import"), "");


        wxMenu* export_menu = new wxMenu();
        // BBS export as STL
        append_menu_item(export_menu, wxID_ANY, _L("Export all objects as one STL") + dots, _L("Export all objects as one STL"),
            [this](wxCommandEvent&) { if (m_plater) m_plater->export_stl(); }, "menu_export_stl", nullptr,
            [this](){return can_export_model(); }, this);
        append_menu_item(export_menu, wxID_ANY, _L("Export all objects as STLs") + dots, _L("Export all objects as STLs"),
            [this](wxCommandEvent&) { if (m_plater) m_plater->export_stl(false, false, true); }, "menu_export_stl", nullptr,
            [this](){return can_export_model(); }, this);
        append_menu_item(export_menu, wxID_ANY, _L("Export all objects as one DRC") + dots, _L("Export all objects as one DRC"),
            [this](wxCommandEvent&) { if (m_plater) m_plater->export_stl(false, false, false, FT_DRC); }, "menu_export_stl", nullptr,
            [this](){return can_export_model(); }, this);
        append_menu_item(export_menu, wxID_ANY, _L("Export all objects as DRCs") + dots, _L("Export all objects as DRCs"),
            [this](wxCommandEvent&) { if (m_plater) m_plater->export_stl(false, false, true, FT_DRC); }, "menu_export_stl", nullptr,
            [this](){return can_export_model(); }, this);
        append_menu_item(export_menu, wxID_ANY, _L("Export Generic 3MF") + dots/* + "\t" + ctrl + "G"*/, _L("Export 3MF file without using some 3mf-extensions"),
            [this](wxCommandEvent&) { if (m_plater) m_plater->export_core_3mf(); }, "menu_export_sliced_file", nullptr,
            [this](){return can_export_model(); }, this);
        // BBS export .gcode.3mf
        append_shortcut_item(export_menu, Shortcut::ExportSlicedFile, true, _L("Export plate sliced file") + dots, _L("Export current sliced file"),
            [this](wxCommandEvent&) { if (m_plater) wxPostEvent(m_plater, SimpleEvent(EVT_GLTOOLBAR_EXPORT_SLICED_FILE)); }, "menu_export_sliced_file", nullptr,
            [this](){return can_export_gcode(); }, this);

        append_menu_item(export_menu, wxID_ANY, _L("Export all plate sliced file") + dots/* + "\t" + ctrl + "G"*/, _L("Export all plate sliced file"),
            [this](wxCommandEvent&) { if (m_plater) wxPostEvent(m_plater, SimpleEvent(EVT_GLTOOLBAR_EXPORT_ALL_SLICED_FILE)); }, "menu_export_sliced_file", nullptr,
            [this]() {return can_export_all_gcode(); }, this);

        append_menu_item(export_menu, wxID_ANY, _L("Export G-code") + dots/* + "\t" + ctrl + "G"*/, _L("Export current plate as G-code"),
            [this](wxCommandEvent&) { if (m_plater) m_plater->export_gcode(false); }, "menu_export_gcode", nullptr,
            [this]() {return can_export_gcode(); }, this);

        append_menu_item(export_menu, wxID_ANY, _L("Export toolpaths as OBJ") + dots, _L("Export toolpaths as OBJ"),
            [this](wxCommandEvent&) { if (m_plater != nullptr) m_plater->export_toolpaths_to_obj(); }, "menu_export_toolpaths", nullptr,
            [this]() {return can_export_toolpaths(); }, this);

        append_menu_item(
            export_menu, wxID_ANY, _L("Export Preset Bundle") + dots /* + "\t" + ctrl + "E"*/, _L("Export current configuration to files"),
            [this](wxCommandEvent &) { export_config(); },
            "menu_export_config", nullptr,
            []() { return true; }, this);

        append_submenu(fileMenu, export_menu, wxID_ANY, _L("Export"), "");

        fileMenu->AppendSeparator();

#ifndef __APPLE__
        append_shortcut_item(fileMenu, Shortcut::Quit, false, _L("Quit"), wxString::Format(_L("Quit")),
            [this](wxCommandEvent&) { Close(false); }, "menu_exit", nullptr);
#else
        append_menu_item(fileMenu, wxID_EXIT, _L("Quit"), wxString::Format(_L("Quit")),
            [this](wxCommandEvent&) { Close(false); }, "", nullptr);
#endif
    }

    // Edit menu
    wxMenu* editMenu = nullptr;
    if (m_plater != nullptr)
    {
        editMenu = new wxMenu();

    // Feeds the key to ImGui instead when ImGui has the focused canvas's keyboard, since the menu
    // handles its key equivalents before the canvas receives the key.
    auto handle_key_event = [](wxKeyEvent& evt) {
        const ImGuiWrapper* imgui = focused_canvas_imgui(wxWindow::FindFocus());
        if (imgui == nullptr || !imgui->owns_keyboard())
            return false;
        wxGetApp().imgui()->update_key_data(evt);
        wxGetApp().plater()->get_current_canvas3D()->render();
        return true;
    };
#ifndef __APPLE__
        // BBS undo
        append_shortcut_item(editMenu, Shortcut::Undo, true, _L("Undo"),
            _L("Undo"), [this](wxCommandEvent&) {
#ifdef SLIC3R_CAD
                if (DesignPanel* dp = shown_design_panel()) { dp->menu_undo_redo(false); return; }
#endif
                m_plater->undo(); },
            "menu_undo", nullptr, [this](){
#ifdef SLIC3R_CAD
                if (DesignPanel* dp = shown_design_panel()) return dp->menu_can_undo_redo(false);
#endif
                return m_plater->can_undo(); }, this);
        // BBS redo
        append_shortcut_item(editMenu, Shortcut::Redo, true, _L("Redo"),
            _L("Redo"), [this](wxCommandEvent&) {
#ifdef SLIC3R_CAD
                if (DesignPanel* dp = shown_design_panel()) { dp->menu_undo_redo(true); return; }
#endif
                m_plater->redo(); },
            "menu_redo", nullptr, [this](){
#ifdef SLIC3R_CAD
                if (DesignPanel* dp = shown_design_panel()) return dp->menu_can_undo_redo(true);
#endif
                return m_plater->can_redo(); }, this);
        editMenu->AppendSeparator();
        // BBS Cut TODO
        append_shortcut_item(editMenu, Shortcut::Cut, true, _L("Cut"),
            _L("Cut selection to clipboard"), [this](wxCommandEvent&) {m_plater->cut_selection_to_clipboard(); },
            "menu_cut", nullptr, [this]() {return m_plater->can_copy_to_clipboard(); }, this);
        // BBS Copy
        append_shortcut_item(editMenu, Shortcut::Copy, true, _L("Copy"),
            _L("Copy selection to clipboard"), [this](wxCommandEvent&) { m_plater->copy_selection_to_clipboard(); },
            "menu_copy", nullptr, [this](){return m_plater->can_copy_to_clipboard(); }, this);
        // BBS Paste
        append_shortcut_item(editMenu, Shortcut::Paste, true, _L("Paste"),
            _L("Paste clipboard"), [this](wxCommandEvent&) { m_plater->paste_from_clipboard(); },
            "menu_paste", nullptr, [this](){return m_plater->can_paste_from_clipboard(); }, this);
        // BBS Delete selected
        append_shortcut_item(editMenu, Shortcut::DeleteSelected, true, _L("Delete Selected"),
            _L("Deletes the current selection"),[this](wxCommandEvent&) { m_plater->remove_selected(); },
            "menu_remove", nullptr, [this](){return can_delete(); }, this);
        //BBS: delete all
        append_shortcut_item(editMenu, Shortcut::DeleteAll, true, _L("Delete All"),
            _L("Deletes all objects"),[this](wxCommandEvent&) { m_plater->delete_all_objects_from_model(); },
            "menu_remove", nullptr, [this](){return can_delete_all(); }, this);
        editMenu->AppendSeparator();
        // BBS Clone Selected
        append_shortcut_item(editMenu, Shortcut::CloneSelected, true, _L("Clone Selected"),
            _L("Clone copies of selections"),[this](wxCommandEvent&) {
                m_plater->clone_selection();
            },
            "menu_remove", nullptr, [this](){return can_clone(); }, this);
        editMenu->AppendSeparator();
        append_menu_item(editMenu, wxID_ANY, _L("Duplicate Current Plate"),
            _L("Duplicate the current plate"),[this](wxCommandEvent&) {
                m_plater->duplicate_plate();
            },
            "menu_remove", nullptr, [](){return true;}, this);
        editMenu->AppendSeparator();
#else
        // BBS undo
        append_shortcut_item(editMenu, Shortcut::Undo, false, _L("Undo"),
            _L("Undo"), [this, handle_key_event](wxCommandEvent&) {
                wxKeyEvent e;
                e.SetEventType(wxEVT_KEY_DOWN);
                e.SetControlDown(true);
                e.m_keyCode = 'Z';
                if (handle_key_event(e)) {
                    return;
                }
#ifdef SLIC3R_CAD
                if (DesignPanel* dp = shown_design_panel()) { dp->menu_undo_redo(false); return; }
#endif
                m_plater->undo(); },
            "", nullptr, [this](){
#ifdef SLIC3R_CAD
                if (DesignPanel* dp = shown_design_panel()) return dp->menu_can_undo_redo(false);
#endif
                return m_plater->can_undo(); }, this);
        // BBS redo
        append_shortcut_item(editMenu, Shortcut::Redo, false, _L("Redo"),
            _L("Redo"), [this, handle_key_event](wxCommandEvent&) {
                wxKeyEvent e;
                e.SetEventType(wxEVT_KEY_DOWN);
                e.SetControlDown(true);
                e.m_keyCode = 'Y';
                if (handle_key_event(e)) {
                    return;
                }
#ifdef SLIC3R_CAD
                if (DesignPanel* dp = shown_design_panel()) { dp->menu_undo_redo(true); return; }
#endif
                m_plater->redo(); },
            "", nullptr, [this](){
#ifdef SLIC3R_CAD
                if (DesignPanel* dp = shown_design_panel()) return dp->menu_can_undo_redo(true);
#endif
                return m_plater->can_redo(); }, this);
        editMenu->AppendSeparator();
        // BBS Cut TODO
        append_shortcut_item(editMenu, Shortcut::Cut, false, _L("Cut"),
            _L("Cut selection to clipboard"), [this, handle_key_event](wxCommandEvent&) {
                wxKeyEvent e;
                e.SetEventType(wxEVT_KEY_DOWN);
                e.SetControlDown(true);
                e.m_keyCode = 'X';
                if (handle_key_event(e)) {
                    return;
                }
                m_plater->cut_selection_to_clipboard(); },
            "", nullptr, [this]() {return m_plater->can_copy_to_clipboard(); }, this);
        // BBS Copy
        append_shortcut_item(editMenu, Shortcut::Copy, false, _L("Copy"),
            _L("Copy selection to clipboard"), [this, handle_key_event](wxCommandEvent&) {
                wxKeyEvent e;
                e.SetEventType(wxEVT_KEY_DOWN);
                e.SetControlDown(true);
                e.m_keyCode = 'C';
                if (handle_key_event(e)) {
                    return;
                }
                m_plater->copy_selection_to_clipboard(); },
            "", nullptr, [this](){return m_plater->can_copy_to_clipboard(); }, this);
        // BBS Paste
        append_shortcut_item(editMenu, Shortcut::Paste, false, _L("Paste"),
            _L("Paste clipboard"), [this, handle_key_event](wxCommandEvent&) {
                wxKeyEvent e;
                e.SetEventType(wxEVT_KEY_DOWN);
                e.SetControlDown(true);
                e.m_keyCode = 'V';
                if (handle_key_event(e)) {
                    return;
                }
                m_plater->paste_from_clipboard(); },
            "", nullptr, [this](){return m_plater->can_paste_from_clipboard(); }, this);
#if 0
        // BBS Delete selected
        append_shortcut_item(editMenu, Shortcut::DeleteSelected, true, _L("Delete Selected"),
            _L("Deletes the current selection"),[this](wxCommandEvent&) {
                m_plater->remove_selected();
            },
            "", nullptr, [this](){return can_delete(); }, this);
#endif
        //BBS: delete all
        append_shortcut_item(editMenu, Shortcut::DeleteAll, true, _L("Delete All"),
            _L("Deletes all objects"),[this, handle_key_event](wxCommandEvent&) {
                wxKeyEvent e;
                e.SetEventType(wxEVT_KEY_DOWN);
                e.SetControlDown(true);
                e.m_keyCode = 'D';
                if (handle_key_event(e)) {
                    return;
                }
                m_plater->delete_all_objects_from_model(); },
            "", nullptr, [this](){return can_delete_all(); }, this);
        editMenu->AppendSeparator();
        // BBS Clone Selected
        append_shortcut_item(editMenu, Shortcut::CloneSelected, true, _L("Clone Selected"),
            _L("Clone copies of selections"),[this, handle_key_event](wxCommandEvent&) {
                wxKeyEvent e;
                e.SetEventType(wxEVT_KEY_DOWN);
                e.SetControlDown(true);
                e.m_keyCode = 'M';
                if (handle_key_event(e)) {
                    return;
                }
                m_plater->clone_selection();
            },
            "", nullptr, [this](){return can_clone(); }, this);
        editMenu->AppendSeparator();
        append_menu_item(editMenu, wxID_ANY, _L("Duplicate Current Plate"),
            _L("Duplicate the current plate"),[this](wxCommandEvent&) {
                m_plater->duplicate_plate();
            },
            "", nullptr, [](){return true;}, this);
        editMenu->AppendSeparator();

#endif

        // BBS Select All
        append_shortcut_item(editMenu, Shortcut::SelectAll, false, _L("Select All"),
            _L("Selects all objects"), [this, handle_key_event](wxCommandEvent&) {
                wxKeyEvent e;
                e.SetEventType(wxEVT_KEY_DOWN);
                e.SetControlDown(true);
                e.m_keyCode = 'A';
                if (handle_key_event(e)) {
                    return;
                }
                m_plater->select_all(); },
            "", nullptr, [this](){return can_select(); }, this);
        // BBS Deslect All
        append_menu_item(editMenu, wxID_ANY, _L("Deselect All") + sep + _L_CONTEXT("Esc", "Keyboard Shortcut"),
            _L("Deselects all objects"), [this, handle_key_event](wxCommandEvent&) {
                wxKeyEvent e;
                e.SetEventType(wxEVT_KEY_DOWN);
                e.m_keyCode = WXK_ESCAPE;
                if (handle_key_event(e)) {
                    return;
                }
                m_plater->deselect_all(); },
            "", nullptr, [this](){return can_deselect(); }, this);
        //editMenu->AppendSeparator();
        //append_menu_check_item(editMenu, wxID_ANY, _L("Show Model Mesh(TODO)"),
        //    _L("Display triangles of models."), [this](wxCommandEvent& evt) {
        //        wxGetApp().app_config->set_bool("show_model_mesh", evt.GetInt() == 1);
        //    }, nullptr, [this]() {return can_select(); }, [this]() { return wxGetApp().app_config->get("show_model_mesh").compare("true") == 0; }, this);
        //append_menu_check_item(editMenu, wxID_ANY, _L("Show Model Shadow(TODO)"), _L("Display shadow of objects."),
        //    [this](wxCommandEvent& evt) {
        //        wxGetApp().app_config->set_bool("show_model_shadow", evt.GetInt() == 1);
        //    }, nullptr, [this]() {return can_select(); }, [this]() { return wxGetApp().app_config->get("show_model_shadow").compare("true") == 0; }, this);
        //editMenu->AppendSeparator();
        //append_menu_check_item(editMenu, wxID_ANY, _L("Show Printable Box(TODO)"), _L("Display printable box."),
        //    [this](wxCommandEvent& evt) {
        //        wxGetApp().app_config->set_bool("show_printable_box", evt.GetInt() == 1);
        //    }, nullptr, [this]() {return can_select(); }, [this]() { return wxGetApp().app_config->get("show_printable_box").compare("true") == 0; }, this);
    }

    // BBS

    //publish menu

    /*if (m_plater) {
        publishMenu = new wxMenu();
        add_common_publish_menu_items(publishMenu, this);
        publishMenu->AppendSeparator();
    }*/

    // View menu
    wxMenu* viewMenu = nullptr;
    if (m_plater) {
        viewMenu = new wxMenu();
        add_common_view_menu_items(viewMenu, std::bind(&MainFrame::can_change_view, this));
        viewMenu->AppendSeparator();

        //BBS perspective view
        wxWindowID camera_id_base = wxWindow::NewControlId(int(wxID_CAMERA_COUNT));
        auto perspective_item = append_menu_radio_item(viewMenu, wxID_CAMERA_PERSPECTIVE + camera_id_base, _L("Use Perspective View"), _L("Use Perspective View"),
            [](wxCommandEvent&) {
                wxGetApp().app_config->set_bool("use_perspective_camera", true);
                wxGetApp().update_ui_from_settings();
            }, nullptr);
        //BBS orthogonal view
        auto orthogonal_item = append_menu_radio_item(viewMenu, wxID_CAMERA_ORTHOGONAL + camera_id_base, _L("Use Orthogonal View"), _L("Use Orthogonal View"),
            [](wxCommandEvent&) {
                wxGetApp().app_config->set_bool("use_perspective_camera", false);
                wxGetApp().update_ui_from_settings();
            }, nullptr);
        this->Bind(wxEVT_UPDATE_UI, [viewMenu, camera_id_base](wxUpdateUIEvent& evt) {
                if (wxGetApp().app_config->get("use_perspective_camera").compare("true") == 0)
                    viewMenu->Check(wxID_CAMERA_PERSPECTIVE + camera_id_base, true);
                else
                    viewMenu->Check(wxID_CAMERA_ORTHOGONAL + camera_id_base, true);
            }, perspective_item->GetId());
        append_menu_check_item(viewMenu, wxID_ANY, _L("Auto Perspective"), _L("Automatically switch between orthographic and perspective when changing from top/bottom/side views."),
            [this](wxCommandEvent&) {
                wxGetApp().app_config->set_bool("auto_perspective", !wxGetApp().app_config->get_bool("auto_perspective"));
                m_plater->get_current_canvas3D()->post_event(SimpleEvent(wxEVT_PAINT));
            },
            this, [this]() { return is_prepare_or_preview_tab(); },
            []() { return wxGetApp().app_config->get_bool("auto_perspective"); }, this);

        viewMenu->AppendSeparator();
        wxMenuItem* gcode_window = append_menu_check_item(viewMenu, wxID_ANY, shortcut_label(_L("Show &G-code Window"), Shortcut::ToggleGcodeWindow, true), _L("Show G-code window in Preview scene."),
            [this](wxCommandEvent &) {
                wxGetApp().toggle_show_gcode_window();
                m_plater->get_current_canvas3D()->post_event(SimpleEvent(wxEVT_PAINT));
            },
            this, [this]() { return m_tabpanel->GetSelectedPageName() == TAB_ID_PREVIEW; },
            []() { return wxGetApp().show_gcode_window(); }, this);
        m_shortcut_menu_items.push_back({ gcode_window, Shortcut::ToggleGcodeWindow, _L("Show &G-code Window"), true });

        append_menu_check_item(
            viewMenu, wxID_ANY, _L("Show 3D Navigator"), _L("Show 3D navigator in Prepare and Preview scene."),
            [this](wxCommandEvent&) {
                wxGetApp().toggle_show_3d_navigator();
                m_plater->get_current_canvas3D()->post_event(SimpleEvent(wxEVT_PAINT));
            },
            this, [this]() { return is_prepare_or_preview_tab(); },
            []() { return wxGetApp().show_3d_navigator(); }, this);

        append_menu_check_item(viewMenu, wxID_ANY, _L("Show Gridlines"), _L("Show Gridlines on plate"),
            [this](wxCommandEvent&) {
                wxGetApp().toggle_show_plate_gridlines();
                m_plater->get_current_canvas3D()->post_event(SimpleEvent(wxEVT_PAINT));
            }, this,
            [this]() { return is_prepare_or_preview_tab(); },
            []() { return wxGetApp().show_plate_gridlines(); }, this);

        // IDEX/IQEX: toggle the per-carriage toolhead representation that appears during
        // G-code preview playback. Today this is the symbolic footprint box; if a future
        // change adds true toolhead model support (cf. printer bed models) this same toggle
        // governs that. Only relevant on Preview, and only meaningful when the active
        // printer is IDEX/IQEX — gated to keep the menu uncluttered for everyone else.
        append_menu_check_item(viewMenu, wxID_ANY, _L("Show IDEX/IQEX Toolhead"),
            _L("Show the IDEX/IQEX toolhead representation around each active nozzle in the G-code preview."),
            [this](wxCommandEvent&) {
                const bool current = wxGetApp().app_config->get("show_imex_toolhead_boxes") != "false";
                wxGetApp().app_config->set("show_imex_toolhead_boxes", current ? "false" : "true");
                m_plater->get_current_canvas3D()->post_event(SimpleEvent(wxEVT_PAINT));
            },
            this,
            [this]() {
                if (m_tabpanel->GetSelectedPageName() != TAB_ID_PREVIEW) return false;
                if (auto* pb = wxGetApp().preset_bundle) {
                    auto* o = pb->printers.get_edited_preset().config.option<ConfigOptionBool>("is_imex");
                    return o && o->value;
                }
                return false;
            },
            []() { return wxGetApp().app_config->get("show_imex_toolhead_boxes") != "false"; },
            this);

        append_menu_item(
            viewMenu, wxID_ANY, _L("Reset Window Layout"), _L("Reset to default window layout"),
            [this](wxCommandEvent&) { m_plater->reset_window_layout(); }, "", this,
            [this]() {
#ifdef SLIC3R_CAD
                if (shown_design_panel() != nullptr)
                    return true;
#endif
                return is_prepare_or_preview_tab() && m_plater->is_sidebar_enabled();
            },
            this);

        viewMenu->AppendSeparator();
        wxMenuItem* mouse3d_settings = append_menu_check_item(viewMenu, wxID_ANY, shortcut_label(_L("Show 3Dconnexion Settings"), Shortcut::Mouse3DSettings, true),
            _L("Show/Hide 3Dconnexion devices settings dialog"),
            [this](wxCommandEvent&) {
                Mouse3DController& controller = m_plater->get_mouse3d_controller();
                controller.show_settings_dialog(!controller.is_settings_dialog_shown());
                m_plater->get_current_canvas3D()->post_event(SimpleEvent(wxEVT_PAINT));
            },
            this, [this]() { return is_prepare_or_preview_tab() && m_plater->get_mouse3d_controller().can_show_settings_dialog(); },
            [this]() { return m_plater->get_mouse3d_controller().is_settings_dialog_shown(); }, this);
        m_shortcut_menu_items.push_back({ mouse3d_settings, Shortcut::Mouse3DSettings, _L("Show 3Dconnexion Settings"), true });

        viewMenu->AppendSeparator();
        wxMenuItem* show_labels = append_menu_check_item(viewMenu, wxID_ANY, shortcut_label(_L("Show &Labels"), Shortcut::ShowLabels, true), _L("Show object labels in 3D scene."),
            [this](wxCommandEvent&) { m_plater->show_view3D_labels(!m_plater->are_view3D_labels_shown()); m_plater->get_current_canvas3D()->post_event(SimpleEvent(wxEVT_PAINT)); }, this,
            [this]() { return m_plater->is_view3D_shown(); }, [this]() { return m_plater->are_view3D_labels_shown(); }, this);
        m_shortcut_menu_items.push_back({ show_labels, Shortcut::ShowLabels, _L("Show &Labels"), true });

        wxMenuItem* show_collision_volumes = append_menu_check_item(
            viewMenu, wxID_ANY, shortcut_label(_L("Show all collision volumes"), Shortcut::ShowCollisionVolumes, true),
            _L("Show the full height of every configured collision volume, including on an empty bed."),
            [this](wxCommandEvent&) { m_plater->show_collision_volumes(!m_plater->are_collision_volumes_shown()); }, this,
            [this]() { return m_plater->is_view3D_shown() && m_plater->printer_technology() == ptFFF; },
            [this]() { return m_plater->are_collision_volumes_shown(); }, this);
        m_shortcut_menu_items.push_back({ show_collision_volumes, Shortcut::ShowCollisionVolumes, _L("Show all collision volumes"), true });

        append_menu_check_item(viewMenu, wxID_ANY, _L("Show &Overhang"), _L("Show object overhang highlight in 3D scene."),
            [this](wxCommandEvent &) {
                m_plater->show_view3D_overhang(!m_plater->is_view3D_overhang_shown());
                m_plater->get_current_canvas3D()->post_event(SimpleEvent(wxEVT_PAINT));
            },
            this, [this]() { return m_plater->is_view3D_shown(); }, [this]() { return m_plater->is_view3D_overhang_shown(); }, this);

        append_menu_check_item(
            viewMenu, wxID_ANY, _L("Show Selected Outline (beta)"), _L("Show outline around selected object in 3D scene."),
            [this](wxCommandEvent&) {
                wxGetApp().toggle_show_outline();
                m_plater->get_current_canvas3D()->post_event(SimpleEvent(wxEVT_PAINT));
            },
            this, [this]() { return m_tabpanel->GetSelectedPageName() == TAB_ID_PREPARE; },
            []() { return wxGetApp().show_outline(); }, this);

        /*viewMenu->AppendSeparator();
        append_menu_check_item(viewMenu, wxID_ANY, _L("Show &Wireframe") + "\t" + ctrl + shift + _L("Enter"), _L("Show wireframes in 3D scene."),
            [this](wxCommandEvent&) { m_plater->toggle_show_wireframe(); m_plater->get_current_canvas3D()->post_event(SimpleEvent(wxEVT_PAINT)); }, this,
            [this]() { return m_plater->is_wireframe_enabled(); }, [this]() { return m_plater->is_show_wireframe(); }, this);*/

        //viewMenu->AppendSeparator();
        ////BBS orthogonal view
        //append_menu_check_item(viewMenu, wxID_ANY, _L("Show Edges(TODO)"), _L("Show Edges."),
        //    [this](wxCommandEvent& evt) {
        //        wxGetApp().app_config->set("show_build_edges", evt.GetInt() == 1 ? "true" : "false");
        //    }, nullptr, [this]() {return can_select(); }, [this]() {
        //        std::string show_build_edges = wxGetApp().app_config->get("show_build_edges");
        //        return show_build_edges.compare("true") == 0;
        //    }, this);
    }

    wxWindowID config_id_base = wxWindow::NewControlId(int(ConfigMenuCnt));
    //TODO remove
    //auto config_wizard_name = _(ConfigWizard::name(true) + "(Debug)");
    //const auto config_wizard_tooltip = from_u8((boost::format(_utf8(L("Run %s"))) % config_wizard_name).str());
    //auto config_item = new wxMenuItem(m_topbar->GetTopMenu(), ConfigMenuWizard + config_id_base, config_wizard_name, config_wizard_tooltip);
#ifdef __APPLE__
    wxWindowID bambu_studio_id_base = wxWindow::NewControlId(int(2));
    wxMenu* parent_menu = m_menubar->OSXGetAppleMenu();
    //auto preference_item = new wxMenuItem(parent_menu, OrcaSlicerMenuPreferences + bambu_studio_id_base, _L("Preferences") + "\t" + ctrl + ",", "");
#else
    wxMenu* parent_menu = m_topbar->GetTopMenu();
#endif

#ifdef __APPLE__
    wxString about_title = wxString::Format(_L("&About %s"), SLIC3R_APP_FULL_NAME);
    append_menu_item(
        parent_menu, wxID_ANY, _L(about_title), "",
        [](wxCommandEvent &) { Slic3r::GUI::about();},
        "", nullptr, []() { return true; }, this, 0);
    append_shortcut_item(
        parent_menu, Shortcut::Preferences, true, _L("Preferences"), "",
        [](wxCommandEvent &) {
            wxGetApp().open_preferences();
        },
        "", nullptr, []() { return true; }, this, 1);
    //parent_menu->Insert(1, preference_item);
#endif
    // Help menu
    auto helpMenu = generate_help_menu();

#ifndef __APPLE__
    m_topbar->SetFileMenu(fileMenu);
    if (editMenu)
        m_topbar->AddDropDownSubMenu(editMenu, _L_CONTEXT("Edit", "Menu"));
    if (viewMenu)
        m_topbar->AddDropDownSubMenu(viewMenu, _L("View"));
    //BBS add Preference

    append_shortcut_item(
        m_topbar->GetTopMenu(), Shortcut::Preferences, true, _L("Preferences"), "",
        [](wxCommandEvent &) {
            // Orca: Use GUI_App::open_preferences instead of direct call so windows associations are updated on exit
            wxGetApp().open_preferences();
        },
        "", nullptr, []() { return true; }, this);

    auto top_menu = m_topbar->GetTopMenu();
    top_menu->AppendSeparator();

    append_shortcut_item(
        top_menu, Shortcut::SpeedDial, false, _L("Open Speed Dial"), "",
        [](wxCommandEvent &) { wxGetApp().open_speed_dial(); },
        "", nullptr, []() { return true; }, this);
    top_menu->AppendSeparator();

    append_menu_item(
        top_menu, wxID_ANY, _L("Preset Bundle") + "\t", "",
        [this](wxCommandEvent &) {
            // Orca: Use GUI_App::open_preferences instead of direct call so windows associations are updated on exit
            wxGetApp().open_presetbundledialog();
            plater()->get_current_canvas3D()->force_set_focus();
        },
        "", nullptr, []() { return true; }, this);

    append_menu_item(
        top_menu, wxID_ANY, _L("Sync Presets"), _L("Pull and apply the latest presets from OrcaCloud"),
        [this](wxCommandEvent&) {
            if (!wxGetApp().is_user_login()) {
                MessageDialog info_dlg(this, _L("You must be logged in to sync presets from cloud."),
                    _L("Sync Presets"), wxOK | wxICON_INFORMATION);
                info_dlg.ShowModal();
                return;
            }
            if (m_plater)
                m_plater->get_notification_manager()->push_notification(
                    into_u8(_L("Syncing presets from cloud\u2026")));
            wxGetApp().restart_sync_user_preset();
        }, "", nullptr,
        []() {
            return wxGetApp().is_user_login() && !wxGetApp().app_config->get_stealth_mode();
        }, this);

    top_menu->AppendSeparator();
    append_menu_item(
        top_menu, wxID_ANY, _L("Plugins") + "\t", "",
        [](wxCommandEvent &) {
            wxGetApp().open_plugins_dialog();
        },
        "", nullptr, []() { return true; }, this);

    //m_topbar->AddDropDownMenuItem(preference_item);
    //m_topbar->AddDropDownMenuItem(printer_item);
    //m_topbar->AddDropDownMenuItem(language_item);
    //m_topbar->AddDropDownMenuItem(config_item);
    top_menu->AppendSeparator();
    m_topbar->AddDropDownSubMenu(helpMenu, _L("Help"));

    // SoftFever calibrations

    // Temperature
    append_menu_item(m_topbar->GetCalibMenu(), wxID_ANY, _L("Temperature"), _L("Temperature Calibration"),
        [this](wxCommandEvent&) { run_calibration(CalibKind::Temperature); }, "", nullptr,
        [this]() {return m_plater->is_view3D_shown();; }, this);

    // Max Volumetric Speed
    append_menu_item(m_topbar->GetCalibMenu(), wxID_ANY, _L("Max flowrate"), _L("Max flowrate"),
        [this](wxCommandEvent&) { run_calibration(CalibKind::MaxVolumetric); }, "", nullptr,
        [this]() {return m_plater->is_view3D_shown();; }, this);

    // Pressure Advance
    append_menu_item(m_topbar->GetCalibMenu(), wxID_ANY, _L("Pressure advance"), _L("Pressure advance"),
        [this](wxCommandEvent&) { run_calibration(CalibKind::PressureAdvance); }, "", nullptr,
        [this]() {return m_plater->is_view3D_shown();; }, this);

    // Flow rate (Wizard Dialog)
    append_menu_item(m_topbar->GetCalibMenu(), wxID_ANY, _L("Flow ratio"), _L("Flow Rate Calibration"),
        [this](wxCommandEvent&) { run_calibration(CalibKind::FlowRatio); }, "", nullptr,
        [this]() {return m_plater->is_view3D_shown();; }, this);

    // Retraction
    append_menu_item(m_topbar->GetCalibMenu(), wxID_ANY, _L("Retraction"), _L("Retraction"),
        [this](wxCommandEvent&) { run_calibration(CalibKind::Retraction); }, "", nullptr,
        [this]() {return m_plater->is_view3D_shown();; }, this);

    // Cornering
    append_menu_item(m_topbar->GetCalibMenu(), wxID_ANY, _L("Cornering"), _L("Cornering calibration"),
        [this](wxCommandEvent&) { run_calibration(CalibKind::Cornering); }, "", nullptr,
        [this]() {return m_plater->is_view3D_shown();; }, this);

    // Input Shaping (with submenu)
    auto input_shaping_menu = new wxMenu();
    append_menu_item(
        input_shaping_menu, wxID_ANY, _L("Input Shaping Frequency"), _L("Input Shaping Frequency"),
        [this](wxCommandEvent&) { run_calibration(CalibKind::InputShapingFreq); },
        "", nullptr,
        [this]() {return m_plater->is_view3D_shown();; }, this);
    append_menu_item(
        input_shaping_menu, wxID_ANY, _L("Input Shaping Damping/zeta factor"), _L("Input Shaping Damping/zeta factor"),
        [this](wxCommandEvent&) { run_calibration(CalibKind::InputShapingDamp); },
        "", nullptr,
        [this]() {return m_plater->is_view3D_shown();; }, this);
    m_topbar->GetCalibMenu()->AppendSubMenu(input_shaping_menu, _L("Input Shaping"));

    // VFA
    append_menu_item(m_topbar->GetCalibMenu(), wxID_ANY, _L("VFA"), _L("VFA"),
        [this](wxCommandEvent&) { run_calibration(CalibKind::VFA); }, "", nullptr,
        [this]() {return m_plater->is_view3D_shown();; }, this);

    // help
    append_menu_item(m_topbar->GetCalibMenu(), wxID_ANY, _L("Calibration Guide"), _L("Calibration Guide"), [](wxCommandEvent &)
                     { wxLaunchDefaultBrowser("https://www.orcaslicer.com/wiki/calibration_guide", wxBROWSER_NEW_WINDOW); }, "", nullptr, [this]()
                     {return m_plater->is_view3D_shown();; }, this);

#else
    // On Mac, the Apple menu ignores non-standard custom items, so add Preset Bundle to the File menu
    fileMenu->AppendSeparator();
    append_shortcut_item(
        fileMenu, Shortcut::SpeedDial, false, _L("Open Speed Dial"), "",
        [](wxCommandEvent&) { wxGetApp().open_speed_dial(); },
        "", nullptr, []() { return true; }, this);
    append_menu_item(
        fileMenu, wxID_ANY, _L("Preset Bundle"), "",
        [this](wxCommandEvent&) {
            wxGetApp().open_presetbundledialog();
            plater()->get_current_canvas3D()->force_set_focus();
        },
        "", nullptr, []() { return true; }, this);

    append_menu_item(
        fileMenu, wxID_ANY, _L("Sync Presets"), _L("Pull and apply the latest presets from OrcaCloud"),
        [this](wxCommandEvent&) {
            if (!wxGetApp().is_user_login()) {
                MessageDialog info_dlg(this, _L("You must be logged in to sync presets from cloud."),
                    _L("Sync Presets"), wxOK | wxICON_INFORMATION);
                info_dlg.ShowModal();
                return;
            }
            if (m_plater)
                m_plater->get_notification_manager()->push_notification(
                    into_u8(_L("Syncing presets from cloud\u2026")));
            wxGetApp().restart_sync_user_preset();
        }, "", nullptr,
        []() {
            return wxGetApp().is_user_login() && !wxGetApp().app_config->get_stealth_mode();
        }, this);

    fileMenu->AppendSeparator();
    append_menu_item(
        fileMenu, wxID_ANY, _L("Plugins"), "", [](wxCommandEvent&) { wxGetApp().open_plugins_dialog(); }, "", nullptr,
        []() { return true; }, this);

    fileMenu->AppendSeparator();

    m_menubar->Append(fileMenu, wxString::Format("&%s", _L("File")));
    if (editMenu)
        m_menubar->Append(editMenu, wxString::Format("&%s", _L_CONTEXT("Edit", "Menu")));
    if (viewMenu)
        m_menubar->Append(viewMenu, wxString::Format("&%s", _L("View")));
    /*if (publishMenu)
        m_menubar->Append(publishMenu, wxString::Format("&%s", _L("3D Models")));*/

    // SoftFever calibrations
    auto calib_menu = new wxMenu();

    // Temperature
    append_menu_item(calib_menu, wxID_ANY, _L("Temperature"), _L("Temperature"),
        [this](wxCommandEvent&) { run_calibration(CalibKind::Temperature); }, "", nullptr,
        [this]() {return m_plater->is_view3D_shown();; }, this);

    // Max Volumetric Speed
    append_menu_item(calib_menu, wxID_ANY, _L("Max flowrate"), _L("Max flowrate"),
        [this](wxCommandEvent&) { run_calibration(CalibKind::MaxVolumetric); }, "", nullptr,
        [this]() {return m_plater->is_view3D_shown();; }, this);

    // Pressure Advance
    append_menu_item(calib_menu, wxID_ANY, _L("Pressure advance"), _L("Pressure advance"),
        [this](wxCommandEvent&) { run_calibration(CalibKind::PressureAdvance); }, "", nullptr,
        [this]() {return m_plater->is_view3D_shown();; }, this);

    // Flowrate (with submenu)
    // ORCA: Flow rate (Wizard Dialog)
    append_menu_item(calib_menu, wxID_ANY, _L("Flow ratio"), _L("Flow Rate Calibration"),
        [this](wxCommandEvent&) { run_calibration(CalibKind::FlowRatio); }, "", nullptr,
        [this]() {return m_plater->is_view3D_shown();; }, this);

    // Retraction
    append_menu_item(calib_menu, wxID_ANY, _L("Retraction"), _L("Retraction"),
        [this](wxCommandEvent&) { run_calibration(CalibKind::Retraction); }, "", nullptr,
        [this]() {return m_plater->is_view3D_shown();; }, this);

    // Cornering
    append_menu_item(calib_menu, wxID_ANY, _L("Cornering"), _L("Cornering calibration"),
        [this](wxCommandEvent&) { run_calibration(CalibKind::Cornering); }, "", nullptr,
        [this]() {return m_plater->is_view3D_shown();; }, this);

    // Input Shaping (with submenu)
    auto input_shaping_menu = new wxMenu();
    append_menu_item(
        input_shaping_menu, wxID_ANY, _L("Input Shaping Frequency"), _L("Input Shaping Frequency"),
        [this](wxCommandEvent&) { run_calibration(CalibKind::InputShapingFreq); },
        "", nullptr,
        [this]() {return m_plater->is_view3D_shown();; }, this);
    append_menu_item(
        input_shaping_menu, wxID_ANY, _L("Input Shaping Damping/zeta factor"), _L("Input Shaping Damping/zeta factor"),
        [this](wxCommandEvent&) { run_calibration(CalibKind::InputShapingDamp); },
        "", nullptr,
        [this]() {return m_plater->is_view3D_shown();; }, this);
    calib_menu->AppendSubMenu(input_shaping_menu, _L("Input Shaping"));

    // VFA
    append_menu_item(calib_menu, wxID_ANY, _L("VFA"), _L("VFA"),
        [this](wxCommandEvent&) { run_calibration(CalibKind::VFA); }, "", nullptr,
        [this]() {return m_plater->is_view3D_shown();; }, this);
    // help
    append_menu_item(calib_menu, wxID_ANY, _L("Calibration Guide"), _L("Calibration Guide"),
        [](wxCommandEvent&) { wxLaunchDefaultBrowser("https://www.orcaslicer.com/wiki/calibration_guide", wxBROWSER_NEW_WINDOW); }, "", nullptr,
        [this]() {return m_plater->is_view3D_shown();; }, this);

    m_menubar->Append(calib_menu,wxString::Format("&%s", _L("Calibration")));
    if (helpMenu)
        m_menubar->Append(helpMenu, wxString::Format("&%s", _L("Help")));
    SetMenuBar(m_menubar);

#endif

#ifdef _MSW_DARK_MODE
    if (wxGetApp().tabs_as_menu())
        m_menubar->EnableTop(6, false);
#endif

#ifdef __APPLE__
    // This fixes a bug on Mac OS where the quit command doesn't emit window close events
    // wx bug: https://trac.wxwidgets.org/ticket/18328
    wxMenu* apple_menu = m_menubar->OSXGetAppleMenu();
    if (apple_menu != nullptr) {
        apple_menu->Bind(wxEVT_MENU, [this](wxCommandEvent &) {
            Close();
        }, wxID_EXIT);
    }
#endif // __APPLE__
}

void MainFrame::set_max_recent_count(int max)
{
    max = max < 0 ? 0 : max > 999 ? 999 : max;
    size_t count = m_recent_projects.GetCount();
    m_recent_projects.SetMaxFiles(max);
    if (count != m_recent_projects.GetCount()) {
        count = m_recent_projects.GetCount();
        std::vector<std::string> recent_projects;
        for (size_t i = 0; i < count; ++i) {
            recent_projects.push_back(into_u8(m_recent_projects.GetHistoryFile(i)));
        }
        wxGetApp().app_config->set_recent_projects(recent_projects);
        wxGetApp().app_config->save();
        if (WebViewPanel* home = WebViewPanel::if_built())
            home->SendRecentList(-1);
    }
}

void MainFrame::open_menubar_item(const wxString& menu_name,const wxString& item_name)
{
    if (m_menubar == nullptr)
        return;
    // Get menu object from menubar
    int     menu_index = m_menubar->FindMenu(menu_name);
    wxMenu* menu       = m_menubar->GetMenu(menu_index);
    if (menu == nullptr) {
        BOOST_LOG_TRIVIAL(error) << "Mainframe open_menubar_item function couldn't find menu: " << menu_name;
        return;
    }
    // Get item id from menu
    int     item_id   = menu->FindItem(item_name);
    if (item_id == wxNOT_FOUND)
    {
        // try adding three dots char
        item_id = menu->FindItem(item_name + dots);
    }
    if (item_id == wxNOT_FOUND)
    {
        BOOST_LOG_TRIVIAL(error) << "Mainframe open_menubar_item function couldn't find item: " << item_name;
        return;
    }
    // wxEVT_MENU will trigger item
    wxPostEvent((wxEvtHandler*)menu, wxCommandEvent(wxEVT_MENU, item_id));
}

void MainFrame::init_menubar_as_gcodeviewer()
{
    //BBS do not show gcode viewer mebu
#if 0
    wxMenu* fileMenu = new wxMenu;
    {
        append_menu_item(fileMenu, wxID_ANY, _L("&Open G-code") + dots + "\t" + ctrl + "O", _L("Open a G-code file"),
            [this](wxCommandEvent&) { if (m_plater != nullptr) m_plater->load_gcode(); }, "open", nullptr,
            [this]() {return m_plater != nullptr; }, this);
#ifdef __APPLE__
        append_menu_item(fileMenu, wxID_ANY, _L("Re&load from Disk") + dots + "\t" + ctrl + shift + "R",
            _L("Reload the plater from disk"), [this](wxCommandEvent&) { m_plater->reload_gcode_from_disk(); },
            "", nullptr, [this]() { return !m_plater->get_last_loaded_gcode().empty(); }, this);
#else
        append_menu_item(fileMenu, wxID_ANY, _L("Re&load from Disk") + sep + "F5",
            _L("Reload the plater from disk"), [this](wxCommandEvent&) { m_plater->reload_gcode_from_disk(); },
            "", nullptr, [this]() { return !m_plater->get_last_loaded_gcode().empty(); }, this);
#endif // __APPLE__
        fileMenu->AppendSeparator();
        append_menu_item(fileMenu, wxID_ANY, _L("Export &Toolpaths as OBJ") + dots, _L("Export toolpaths as OBJ"),
            [this](wxCommandEvent&) { if (m_plater != nullptr) m_plater->export_toolpaths_to_obj(); }, "export_plater", nullptr,
            [this]() {return can_export_toolpaths(); }, this);
        append_menu_item(fileMenu, wxID_ANY, _L("Open &Slicer") + dots, _L("Open Slicer"),
            [](wxCommandEvent&) { start_new_slicer(); }, "", nullptr,
            []() {return true; }, this);
        fileMenu->AppendSeparator();
        append_menu_item(fileMenu, wxID_EXIT, _L("&Quit"), wxString::Format(_L("Quit %s"), SLIC3R_APP_NAME),
            [this](wxCommandEvent&) { Close(false); });
    }

    // View menu
    wxMenu* viewMenu = nullptr;
    if (m_plater != nullptr) {
        viewMenu = new wxMenu();
        add_common_view_menu_items(viewMenu, std::bind(&MainFrame::can_change_view, this));
    }

    // helpmenu
    auto helpMenu = generate_help_menu();

    m_menubar = new wxMenuBar();
    m_menubar->Append(fileMenu, _L("&File"));
    if (viewMenu != nullptr) m_menubar->Append(viewMenu, _L("&View"));
    // Add additional menus from C++
    wxGetApp().add_config_menu(m_menubar);
    m_menubar->Append(helpMenu, _L("&Help"));
    SetMenuBar(m_menubar);

#ifdef __APPLE__
    // This fixes a bug on Mac OS where the quit command doesn't emit window close events
    // wx bug: https://trac.wxwidgets.org/ticket/18328
    wxMenu* apple_menu = m_menubar->OSXGetAppleMenu();
    if (apple_menu != nullptr) {
        apple_menu->Bind(wxEVT_MENU, [this](wxCommandEvent&) {
            Close();
            }, wxID_EXIT);
    }
#endif // __APPLE__
#endif
}

void MainFrame::update_menubar()
{
    if (wxGetApp().is_gcode_viewer())
        return;

    const bool is_fff = plater()->printer_technology() == ptFFF;
}

void MainFrame::reslice_now()
{
    if (m_plater)
        m_plater->reslice();
}

struct ConfigsOverwriteConfirmDialog : MessageDialog
{
    ConfigsOverwriteConfirmDialog(wxWindow *parent, wxString name, bool exported)
        : MessageDialog(parent,
                        wxString::Format(exported ? _L("A file exists with the same name: %s. Do you want to overwrite it\?") :
                                                  _L("A config exists with the same name: %s. Do you want to overwrite it\?"),
                                         name),
                        exported ? _L("Overwrite file") : _L("Overwrite config"),
                        wxYES_NO | wxNO_DEFAULT)
    {
        add_button(wxID_YESTOALL, false, _L("Yes to All"));
        add_button(wxID_NOTOALL, false, _L("No to All"));
    }
};

void MainFrame::export_config()
{
    ExportConfigsDialog export_configs_dlg(nullptr);
    export_configs_dlg.ShowModal();
    return;

    // Generate a cummulative configuration for the selected print, filaments and printer.
    wxDirDialog dlg(this, _L("Choose a directory"),
        from_u8(!m_last_config.IsEmpty() ? get_dir_name(m_last_config) : wxGetApp().app_config->get_last_dir()), wxDD_DEFAULT_STYLE | wxDD_DIR_MUST_EXIST);
    wxString path;
    if (dlg.ShowModal() == wxID_OK)
        path = dlg.GetPath();
    if (!path.IsEmpty()) {
        // Export the config bundle.
        wxGetApp().app_config->update_config_dir(into_u8(path));
        try {
            auto files = wxGetApp().preset_bundle->export_current_configs(into_u8(path), [this](std::string const & name) {
                    ConfigsOverwriteConfirmDialog dlg(this, from_u8(name), true);
                    int res = dlg.ShowModal();
                    int ids[]{wxID_NO, wxID_YES, wxID_NOTOALL, wxID_YESTOALL};
                    return std::find(ids, ids + 4, res) - ids;
            }, false);
            if (!files.empty())
                m_last_config = from_u8(files.back());
            MessageDialog dlg(this, wxString::Format(_L_PLURAL("There is %d config exported. (Only non-system configs)",
                "There are %d configs exported. (Only non-system configs)", files.size()), files.size()),
                              _L("Export Result"), wxOK);
            dlg.ShowModal();
        } catch (const std::exception &ex) {
            show_error(this, ex.what());
        }
    }
}

// Load a config file containing a Print, Filament & Printer preset.
void MainFrame::load_config_file()
{
    //BBS do not load config file
 //   if (!wxGetApp().check_and_save_current_preset_changes(_L("Loading profile file"), "", false))
 //       return;
    wxFileDialog dlg(this, _L("Select profile to load:"),
        !m_last_config.IsEmpty() ? get_dir_name(m_last_config) : wxGetApp().app_config->get_last_dir(),
        "config.json", _L("Config files (*.json;*.zip;*.orca_printer;*.orca_bundle;*.orca_filament)|*.json;*.zip;*.orca_printer;*.orca_bundle;*.orca_filament"), wxFD_OPEN | wxFD_MULTIPLE | wxFD_FILE_MUST_EXIST);
     wxArrayString files;
    if (dlg.ShowModal() != wxID_OK)
        return;
    dlg.GetPaths(files);
    std::vector<std::string> cfiles;
    for (auto file : files) {
        cfiles.push_back(into_u8(file));
        m_last_config = file;
    }
    bool update = false;
    wxGetApp().preset_bundle->import_presets(cfiles, [this](std::string const & name) {
            ConfigsOverwriteConfirmDialog dlg(this, from_u8(name), false);
            int           res = dlg.ShowModal();
            int           ids[]{wxID_NO, wxID_YES, wxID_NOTOALL, wxID_YESTOALL};
            return std::find(ids, ids + 4, res) - ids;
        },
        ForwardCompatibilitySubstitutionRule::Enable,
        *wxGetApp().app_config);
    if (!cfiles.empty()) {
        wxGetApp().app_config->update_config_dir(get_dir_name(cfiles.back()));
        wxGetApp().load_current_presets();
        BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << " presets has been import,and size is" << cfiles.size();
        NetworkAgent* agent = wxGetApp().getAgent();
        if (agent) {
            BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << " user is: " << agent->get_user_id();
        }
    }
    wxGetApp().preset_bundle->update_compatible(PresetSelectCompatibleType::Always);
    update_side_preset_ui();
    auto msg = wxString::Format(_L_PLURAL("There is %d config imported. (Only non-system and compatible configs)",
        "There are %d configs imported. (Only non-system and compatible configs)", cfiles.size()), cfiles.size());
    if(cfiles.empty())
        msg += _L("\nHint: Make sure you have added the corresponding printer before importing the configs.");
    MessageDialog dlg2(this,msg ,
                        _L("Import result"), wxOK);
    dlg2.ShowModal();
}

// Load a config file containing a Print, Filament & Printer preset from command line.
bool MainFrame::load_config_file(const std::string &path)
{
    try {
        ConfigSubstitutions config_substitutions = wxGetApp().preset_bundle->load_config_file(path, ForwardCompatibilitySubstitutionRule::Enable);
        if (!config_substitutions.empty())
            show_substitutions_info(config_substitutions, path);
    } catch (const std::exception &ex) {
        show_error(this, ex.what());
        return false;
    }
    wxGetApp().load_current_presets();
    if (Plater *plater = wxGetApp().plater())
        plater->normalize_bed_types(false);
    return true;
}

//BBS: export current config bundle as BBL default reference
//void MainFrame::export_current_configbundle()
//{
    // BBS do not export profile
   // if (!wxGetApp().check_and_save_current_preset_changes(_L("Exporting current profile bundle"),
   //     _L("Some presets are modified and the unsaved changes will not be exported into profile bundle."), false, true))
   //     return;

   // // validate current configuration in case it's dirty
   // auto err = wxGetApp().preset_bundle->full_config().validate();
   // if (! err.empty()) {
   //     show_error(this, err);
   //     return;
   // }
   // // Ask user for a file name.
   // wxFileDialog dlg(this, _L("Save BBL Default bundle as:"),
   //     !m_last_config.IsEmpty() ? get_dir_name(m_last_config) : wxGetApp().app_config->get_last_dir(),
   //     "BBL_config_bundle.ini",
   //     file_wildcards(FT_INI), wxFD_SAVE | wxFD_OVERWRITE_PROMPT);
   // wxString file;
   // if (dlg.ShowModal() == wxID_OK)
   //     file = dlg.GetPath();
   // if (!file.IsEmpty()) {
   //     // Export the config bundle.
   //     wxGetApp().app_config->update_config_dir(get_dir_name(file));
   //     try {
   //         wxGetApp().preset_bundle->export_current_configbundle(file.ToUTF8().data());
   //     } catch (const std::exception &ex) {
			//show_error(this, ex.what());
   //     }
   // }
//}

//BBS: export all the system preset configs to seperate files
/*void MainFrame::export_system_configs()
{
    // Ask user for a file name.
    wxDirDialog dlg(this, _L("choose a directory"),
        !m_last_config.IsEmpty() ? get_dir_name(m_last_config) : wxGetApp().app_config->get_last_dir(), wxDD_DEFAULT_STYLE | wxDD_DIR_MUST_EXIST);
    wxString path;
    if (dlg.ShowModal() == wxID_OK)
        path = dlg.GetPath();
    if (!path.IsEmpty()) {
        // Export the config bundle.
        wxGetApp().app_config->update_config_dir(path.ToStdString());
        try {
            wxGetApp().preset_bundle->export_system_configs(path.ToUTF8().data());
        } catch (const std::exception &ex) {
            show_error(this, ex.what());
        }
    }
}*/

//void MainFrame::export_configbundle(bool export_physical_printers /*= false*/)
//{
////    ; //BBS do not export config bundle
//}

// Loading a config bundle with an external file name used to be used
// to auto - install a config bundle on a fresh user account,
// but that behavior was not documented and likely buggy.
//void MainFrame::load_configbundle(wxString file/* = wxEmptyString, const bool reset_user_profile*/)
//{
//    ; //BBS do not import config bundle
//}

// Load a provied DynamicConfig into the Print / Filament / Printer tabs, thus modifying the active preset.
// Also update the plater with the new presets.
void MainFrame::load_config(const DynamicPrintConfig& config)
{
	PrinterTechnology printer_technology = wxGetApp().preset_bundle->printers.get_edited_preset().printer_technology();
	const auto       *opt_printer_technology = config.option<ConfigOptionEnum<PrinterTechnology>>("printer_technology");
	if (opt_printer_technology != nullptr && opt_printer_technology->value != printer_technology) {
		printer_technology = opt_printer_technology->value;
		this->plater()->set_printer_technology(printer_technology);
	}
#if 0
	for (auto tab : wxGetApp().tabs_list)
		if (tab->supports_printer_technology(printer_technology)) {
			if (tab->type() == Slic3r::Preset::TYPE_PRINTER)
				static_cast<TabPrinter*>(tab)->update_pages();
			tab->load_config(config);
		}
    if (m_plater)
        m_plater->on_config_change(config);
#else
	// Load the currently selected preset into the GUI, update the preset selection box.
    //FIXME this is not quite safe for multi-extruder printers,
    // as the number of extruders is not adjusted for the vector values.
    // (see PresetBundle::update_multi_material_filament_presets())
    // Better to call PresetBundle::load_config() instead?
    for (auto tab : wxGetApp().tabs_list)
        if (tab->supports_printer_technology(printer_technology)) {
            // Only apply keys, which are present in the tab's config. Ignore the other keys.
			for (const std::string &opt_key : tab->get_config()->diff(config))
				// Ignore print_settings_id, printer_settings_id, filament_settings_id etc.
				if (! boost::algorithm::ends_with(opt_key, "_settings_id"))
					tab->get_config()->option(opt_key)->set(config.option(opt_key));
        }

    wxGetApp().load_current_presets();
#endif
}

//BBS: GUI refactor
void MainFrame::select_tab(wxPanel* panel)
{
    if (!panel)
        return;
    if (panel == m_param_panel) {
        panel = m_plater;
    } else if (dynamic_cast<ParamsPanel*>(panel)) {
        wxGetApp().params_dialog()->Popup();
        return;
    }
    // Not panel->GetName(): Prepare and Preview share the single m_plater window, so the
    // window has no one correct name. The slot -> id lookup is the only correct resolution.
    int page_idx = m_tabpanel->FindPage(panel);
    wxString page_name = (page_idx == wxNOT_FOUND) ? wxString() : m_tabpanel->GetPageName(static_cast<size_t>(page_idx));
    if (page_name == TAB_ID_PREPARE && m_tabpanel->GetSelectedPageName() == TAB_ID_PREVIEW)
        return;
    //BBS GUI refactor: remove unused layout new/dlg
    /*if (page_idx != wxNOT_FOUND && m_layout == ESettingsLayout::Dlg)
        page_idx++;*/
    select_tab(page_name);
}

// Selects the Prepare page without the page-changed event, so the GL canvas is on screen
// and nothing else is built for the pass.
void MainFrame::select_prepare_for_gl_init()
{
    m_tabpanel->ChangeSelection(m_tabpanel->FindPageByName(TAB_ID_PREPARE));
}

// The book shows its first page as it is inserted, while the frame is hidden and nothing
// may build; the first show completes that page.
bool MainFrame::Show(bool show)
{
    const bool changed = DPIFrame::Show(show);
    if (show && changed && m_tabpanel != nullptr)
        if (wxWindow* page = m_tabpanel->GetCurrentPage())
            page->Show(true);
    return changed;
}

bool MainFrame::GLResourcesPrebuild::built() const
{
    return m_frame.m_plater != nullptr && m_frame.m_plater->canvas3D()->is_initialized() &&
           m_frame.m_plater->get_partplate_list().icon_textures_loaded();
}

bool MainFrame::GLResourcesPrebuild::build_step()
{
    GLCanvas3D* canvas = m_frame.m_plater->canvas3D();
#ifdef __WXGTK__
    // wx creates a GTK canvas's GL surface when the widget is realized, so the context can be
    // made current on it while hidden.
    gtk_widget_realize(canvas->get_wxglcanvas()->GetHandle());
#endif
    if (!canvas->make_current_for_postinit()) {
        // The first render of the canvas loads everything instead.
        BOOST_LOG_TRIVIAL(warning) << __FUNCTION__ << ": cannot make the GL context current on the hidden canvas";
        m_failed = true;
        return false;
    }
    switch (m_step) {
    case 0:
        m_failed = !wxGetApp().init_opengl();
        break;
    case 1: {
        const Size size = canvas->get_canvas_size();
        wxGetApp().imgui()->set_display_size(float(std::max(1, size.get_width())), float(std::max(1, size.get_height())));
        canvas->set_imgui_scaling();
        // Builds the font atlas without leaving a frame open at the hidden canvas's size.
        wxGetApp().imgui()->new_frame();
        wxGetApp().imgui()->end_frame();
        break;
    }
    case 2:
        // One texture per unit until none remain.
        if (m_frame.m_plater->get_partplate_list().load_next_plate_texture())
            return true;
        break;
    case 3:
        m_failed = !canvas->init();
        break;
    default:
        // Runs after init(), which sets the color mode the icons are drawn for.
        m_frame.m_plater->get_partplate_list().load_icon_textures();
        return false;
    }
    ++m_step;
    return !m_failed;
}

bool MainFrame::PrepareLayoutPrebuild::built() const
{
    // The book lays out the page it shows.
    const wxWindow* page = m_frame.m_tabpanel != nullptr ? m_frame.m_tabpanel->GetCurrentPage() : nullptr;
    return page == nullptr || page == m_frame.m_plater || page->GetSize() == m_laid_out_size;
}

bool MainFrame::PrepareLayoutPrebuild::build_step()
{
    // Sized as the book sizes the page it selects, so the selection finds nothing to lay out.
    const wxWindow* page = m_frame.m_tabpanel->GetCurrentPage();
    m_laid_out_size      = page->GetSize();
    m_frame.m_plater->SetSize(page->GetRect());
    return false;
}

// A page out of the book stays registered and is passed over; a negative order is never
// registered.
void MainFrame::prebuild_pages_when_idle()
{
    m_idle.clear();
    m_idle.add(m_gl_prebuild);
    if (m_param_panel)
        m_idle.add(m_param_panel->settings_page_prebuild());
    m_idle.add(m_prepare_layout_prebuild);
    for (LazyBase* page : m_lazy_pages)
        if (page->prebuild_order() >= 0)
            m_idle.add(*page);
    m_idle.add(*m_diff_dialog);
    BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << ": prebuild queue: " << m_idle.names();
    m_idle.start();
    m_prebuild_started = true;
}

//BBS
void MainFrame::jump_to_monitor(std::string dev_id)
{
    m_tabpanel->SelectPageByName(TAB_ID_MONITOR);
    if (!dev_id.empty()) {
        MonitorPanel::ensure()->select_machine(dev_id);
    }
}

void MainFrame::jump_to_multipage()
{
    if (!m_multi_machine_page->in_book())
        return;
    m_tabpanel->SelectPageByName(TAB_ID_MULTI_DEVICE);
    if (MultiMachinePage* page = m_multi_machine_page->ensure())
        page->jump_to_send_page();
}


//BBS GUI refactor: remove unused layout new/dlg
void MainFrame::select_tab(const wxString& id/* = wxString()*/)
{
    //bool tabpanel_was_hidden = false;

    // Controls on page are created on active page of active tab now.
    // We should select/activate tab before its showing to avoid an UI-flickering
    auto select = [this, id](bool was_hidden) {
        // when id is empty, it means we should show the last selected tab
        //BBS GUI refactor: remove unused layout new/dlg
        //size_t new_selection = tab == (size_t)(-1) ? m_last_selected_tab : (m_layout == ESettingsLayout::Dlg && tab != 0) ? tab - 1 : tab;
        wxString new_selection = id.empty() ? m_last_selected_tab : id;

        if (m_tabpanel->GetSelectedPageName() != new_selection)
            m_tabpanel->SelectPageByName(new_selection);
#ifdef _MSW_DARK_MODE
        /*if (wxGetApp().tabs_as_menu()) {
            if (Tab* cur_tab = dynamic_cast<Tab*>(m_tabpanel->GetPage(new_selection)))
                update_marker_for_tabs_menu((m_layout == ESettingsLayout::Old ? m_menubar : m_settings_dialog.menubar()), cur_tab->title(), m_layout == ESettingsLayout::Old);
            else if (tab == 0 && m_layout == ESettingsLayout::Old)
                m_plater->get_current_canvas3D()->render();
        }*/
#endif
        // Intentionally `id`, not `new_selection`: the fallback-to-last-tab path must not
        // trigger this render even when the last selected tab was Prepare.
        if (id == TAB_ID_PREPARE && m_layout == ESettingsLayout::Old)
            m_plater->canvas3D()->render();
        else if (was_hidden) {
            Tab* cur_tab = dynamic_cast<Tab*>(m_tabpanel->GetPageByName(new_selection));
            if (cur_tab)
                cur_tab->OnActivate();
        }
    };

    select(false);
}

void MainFrame::request_select_tab(const wxString& id)
{
    wxCommandEvent* evt = new wxCommandEvent(EVT_SELECT_TAB);
    evt->SetString(id);
    wxQueueEvent(this, evt);
}

int MainFrame::get_calibration_curr_tab() {
    if (CalibrationPanel* calibration = CalibrationPanel::if_built())
        return calibration->get_tabpanel()->GetSelection();
    return -1;
}

// Set a camera direction, zoom to all objects.
void MainFrame::select_view(const std::string& direction)
{
     if (m_plater)
         m_plater->select_view(direction);
}

// #ys_FIXME_to_delete
void MainFrame::on_presets_changed(SimpleEvent &event)
{
    auto *tab = dynamic_cast<Tab*>(event.GetEventObject());
    wxASSERT(tab != nullptr);
    if (tab == nullptr) {
        return;
    }

    // Update preset combo boxes(Print settings, Filament, Material, Printer) from their respective tabs.
    auto presets = tab->get_presets();
    if (m_plater != nullptr && presets != nullptr) {

        // FIXME: The preset type really should be a property of Tab instead
        Slic3r::Preset::Type preset_type = tab->type();
        if (preset_type == Slic3r::Preset::TYPE_INVALID) {
            wxASSERT(false);
            return;
        }

        if (wxGetApp().preset_bundle &&
            !tab->supports_printer_technology(wxGetApp().preset_bundle->printers.get_edited_preset().printer_technology()))
            return; // delayed preset event from a previously active workspace
        on_config_changed(tab->get_config());

        m_plater->sidebar().update_presets(preset_type);
    }
}

// #ys_FIXME_to_delete
void MainFrame::on_value_changed(wxCommandEvent& event)
{
    auto *tab = dynamic_cast<Tab*>(event.GetEventObject());
    wxASSERT(tab != nullptr);
    if (tab == nullptr)
        return;

    auto opt_key = event.GetString();
    if (m_plater) {
        if (wxGetApp().preset_bundle &&
            !tab->supports_printer_technology(wxGetApp().preset_bundle->printers.get_edited_preset().printer_technology()))
            return;
        on_config_changed(tab->get_config());
        if (opt_key == "extruders_count" && m_plater->printer_technology() == ptFFF) {
            auto value = event.GetInt();
            m_plater->on_filament_count_change(value);
        }
    }
}

void MainFrame::on_config_changed(DynamicPrintConfig* config) const
{
    if (!m_plater || !config)
        return;

    // A printer tab emits a partial printer configuration before the dependent
    // process/material tabs are refreshed. Never rebuild the platform from that
    // partial configuration across a technology boundary.
    auto* bundle = wxGetApp().preset_bundle;
    const auto* incoming = config->option<ConfigOptionEnum<PrinterTechnology>>("printer_technology");
    if (bundle) {
        const auto selected = bundle->printers.get_edited_preset().printer_technology();
        if (incoming && incoming->value != selected) {
            BOOST_LOG_TRIVIAL(info) << "Workspace switch: ignore stale printer config event";
            return;
        }
        const auto* current = m_plater->config() ? m_plater->config()->option<ConfigOptionEnum<PrinterTechnology>>("printer_technology") : nullptr;
        if (incoming && (m_plater->printer_technology() != selected || !current || current->value != selected)) {
            BOOST_LOG_TRIVIAL(info) << "Workspace switch: apply complete target config before GUI refresh";
            m_plater->on_config_change(bundle->full_config());
            return;
        }
    }
    m_plater->on_config_change(*config);
}

void MainFrame::set_print_button_to_default(PrintSelectType select_type)
{
    // Orca: keep the user's remembered print/export action instead of resetting it to the computed
    // default. get_remembered_print_select() already rejects anything this printer does not offer.
    PrintSelectType remembered;
    if (get_remembered_print_select(remembered))
        select_type = remembered;

    if (select_type == eUploadGcode)
        return; // unsupported: no dropdown entry exists for this action

    m_print_btn->SetLabel(print_select_type_label(select_type));
    m_print_select = select_type;
    // get_enable_print_status() already applies can_send_gcode() to the actions that need it
    if (m_print_enable)
        m_print_enable = get_enable_print_status();
    m_print_btn->Enable(m_print_enable);
    this->Layout();
}

void MainFrame::add_to_recent_projects(const wxString& filename)
{
    if (wxFileExists(filename))
    {
        m_recent_projects.AddFileToHistory(filename);
        std::vector<std::string> recent_projects;
        size_t count = m_recent_projects.GetCount();
        for (size_t i = 0; i < count; ++i)
        {
            recent_projects.push_back(into_u8(m_recent_projects.GetHistoryFile(i)));
        }
        wxGetApp().app_config->set_recent_projects(recent_projects);
        if (WebViewPanel* home = WebViewPanel::if_built())
            home->SendRecentList(0);
    }
}

std::wstring MainFrame::FileHistory::GetThumbnailUrl(int index) const
{
    if (m_thumbnails[index].empty()) return L"";
    std::wstringstream wss;
    wss << L"data:image/png;base64,";
    wss << wxBase64Encode(m_thumbnails[index].data(), m_thumbnails[index].size());
    return wss.str();
}

bool MainFrame::FileHistory::GetPublished(int index) const
{
    return index >= 0 && index < static_cast<int>(m_published_files.size()) && m_published_files[index];
}

void MainFrame::FileHistory::AddFileToHistory(const wxString &file)
{
    if (this->m_fileMaxFiles == 0)
        return;
    wxFileHistory::AddFileToHistory(file);
    if (m_load_called) {
        m_thumbnails.push_front(bbs_3mf_get_thumbnail(into_u8(file).c_str()));
        m_published_files.push_front(bbs_3mf_is_published(into_u8(file)));
    } else {
        m_thumbnails.push_front("");
        m_published_files.push_front(false);
    }
}

void MainFrame::FileHistory::RemoveFileFromHistory(size_t i)
{
    if (i >= m_thumbnails.size()) // FIX zero max
        return;
    wxFileHistory::RemoveFileFromHistory(i);
    m_thumbnails.erase(m_thumbnails.begin() + i);
    m_published_files.erase(m_published_files.begin() + i);
}

size_t MainFrame::FileHistory::FindFileInHistory(const wxString & file)
{
    return m_fileHistory.Index(file);
}

void MainFrame::FileHistory::LoadThumbnails()
{
    tbb::parallel_for(tbb::blocked_range<size_t>(0, GetCount()), [this](tbb::blocked_range<size_t> range) {
        for (size_t i = range.begin(); i < range.end(); ++i) {
            auto thumbnail = bbs_3mf_get_thumbnail(into_u8(GetHistoryFile(i)).c_str());
            if (!thumbnail.empty()) {
                m_thumbnails[i] = thumbnail;
            }
            m_published_files[i] = bbs_3mf_is_published(into_u8(GetHistoryFile(i)));
        }
    });
    m_load_called = true;
}

inline void MainFrame::FileHistory::SetMaxFiles(int max)
{
    m_fileMaxFiles  = max;
    size_t numFiles = m_fileHistory.size();
    while (numFiles > m_fileMaxFiles)
        RemoveFileFromHistory(--numFiles);
}

void MainFrame::get_recent_projects(boost::property_tree::wptree &tree, int images)
{
    for (size_t i = 0; i < m_recent_projects.GetCount(); ++i) {
        boost::property_tree::wptree item;
        std::wstring proj = m_recent_projects.GetHistoryFile(i).ToStdWstring();
        item.put(L"project_name", proj.substr(proj.find_last_of(L"/\\") + 1));
        item.put(L"path", proj);
        item.put(L"published", m_recent_projects.GetPublished(i) ? L"1" : L"0");
        boost::system::error_code ec;
        std::time_t t = boost::filesystem::last_write_time(proj, ec);
        if (!ec) {
            std::wstring time = wxDateTime(t).FormatISOCombined(' ').ToStdWstring();
            item.put(L"time", time);
            if (i <= images) {
                auto thumbnail = m_recent_projects.GetThumbnailUrl(i);
                if (!thumbnail.empty()) item.put(L"image", thumbnail);
            }
        } else {
            item.put(L"time", _L("File is missing"));
        }
        tree.push_back({L"", item});
    }
}

void MainFrame::open_recent_project(size_t file_id, wxString const & filename)
{
    if (file_id == size_t(-1)) {
        file_id = m_recent_projects.FindFileInHistory(filename);
    }
    if (wxFileExists(filename)) {
        CallAfter([this, filename] {
            if (wxGetApp().can_load_project())
                m_plater->load_project(filename);
        });
    }
    else
    {
        MessageDialog msg(this, _L("The project is no longer available."), _L("Error"), wxOK | wxYES_DEFAULT);
        if (msg.ShowModal() == wxID_YES)
        {
            m_recent_projects.RemoveFileFromHistory(file_id);
            std::vector<std::string> recent_projects;
            size_t count = m_recent_projects.GetCount();
            for (size_t i = 0; i < count; ++i)
            {
                recent_projects.push_back(into_u8(m_recent_projects.GetHistoryFile(i)));
            }
            wxGetApp().app_config->set_recent_projects(recent_projects);
            if (WebViewPanel* home = WebViewPanel::if_built())
                home->SendRecentList(-1);
        }
    }
}

void MainFrame::remove_recent_project(size_t file_id, wxString const &filename)
{
    if (file_id == size_t(-1)) {
        if (filename.IsEmpty())
            while (m_recent_projects.GetCount() > 0)
                m_recent_projects.RemoveFileFromHistory(0);
        else
            file_id = m_recent_projects.FindFileInHistory(filename);
    }
    if (file_id != size_t(-1))
        m_recent_projects.RemoveFileFromHistory(file_id);
    std::vector<std::string> recent_projects;
    size_t count = m_recent_projects.GetCount();
    for (size_t i = 0; i < count; ++i)
    {
        recent_projects.push_back(into_u8(m_recent_projects.GetHistoryFile(i)));
    }
    wxGetApp().app_config->set_recent_projects(recent_projects);
    if (WebViewPanel* home = WebViewPanel::if_built())
        home->SendRecentList(-1);
}

void MainFrame::load_url(wxString url)
{
    BOOST_LOG_TRIVIAL(trace) << "load_url:" << url;
    auto evt = new wxCommandEvent(EVT_LOAD_URL, this->GetId());
    evt->SetString(url);
    wxQueueEvent(this, evt);
}

void MainFrame::load_printer_url(wxString url, wxString apikey)
{
    BOOST_LOG_TRIVIAL(trace) << "load_printer_url:" << url;
    auto evt = new LoadPrinterViewEvent(EVT_LOAD_PRINTER_URL, this->GetId());
    evt->SetString(url);
    evt->SetAPIkey(apikey);
    wxQueueEvent(this, evt);
}

void MainFrame::load_printer_url()
{
    PresetBundle &preset_bundle = *wxGetApp().preset_bundle;
    if (preset_bundle.use_bbl_device_tab() && !wxGetApp().app_config->get_bool("use_printer_agents"))
        return;

    auto     cfg = preset_bundle.printers.get_edited_preset().config;
    if (cfg.opt_string("print_host").empty()) {
        if (auto *device_manager = wxGetApp().getDeviceManager()) {
            auto *machine = device_manager->get_selected_machine();
            if (!machine) {
                auto machines = device_manager->get_my_machine_list(device_manager->get_current_printer_agent_id());
                if (machines.size() == 1)
                    machine = machines.begin()->second;
            }
            if (machine && !machine->get_dev_ip().empty())
                cfg.opt_string("print_host") = machine->get_dev_ip();
        }
    }
    wxString url = from_u8(PrintHost::get_print_host_webui(&cfg));
    wxString apikey;
    const auto host_type = cfg.option<ConfigOptionEnum<PrintHostType>>("host_type")->value;
    if (cfg.has("printhost_apikey") && host_type != htSimplyPrint)
        apikey = cfg.opt_string("printhost_apikey");
    if (!url.empty()) {
        load_printer_url(url, apikey);
    }
}

bool MainFrame::is_printer_view() const { return m_tabpanel->GetSelectedPageName() == TAB_ID_MONITOR; }


void MainFrame::refresh_plugin_tips()
{
    if (WebViewPanel* home = WebViewPanel::if_built())
        home->ShowNetpluginTip();
}

void MainFrame::RunScript(wxString js)
{
    if (WebViewPanel* home = WebViewPanel::if_built())
        home->RunScript(js);
}

bool MainFrame::is_entropy_laser_sla_workspace() const
{
    return m_plater&&m_plater->printer_technology()==ptSLA&&m_entropy_laser_sla_workspace;
}

void MainFrame::refresh_entropy_workspace_actions()
{
    if(!m_plater)return;
    const auto pt=m_plater->printer_technology();
    // Native resin actions do not use the FFF plate/filament dispatch menu.
    if (m_slice_btn && m_print_btn) {
        m_slice_btn->SetLabel(pt == ptSLA ? _L("Slice") :
            (m_slice_select == eSliceAll ? _L("Slice all") : _L("Slice plate")));
        m_print_btn->SetLabel(pt == ptSLA ? (is_entropy_laser_sla_workspace()?_L("Laser analysis"):_L("Export LCD file")) : print_select_type_label(static_cast<PrintSelectType>(m_print_select)));
        if (m_slice_option_btn) m_slice_option_btn->Show(pt == ptFFF);
        if (m_print_option_btn) m_print_option_btn->Show(pt == ptFFF);
        m_slice_btn->Enable(get_enable_slice_status());
        m_print_btn->Enable(get_enable_print_status());
        Layout();
    }
}

void MainFrame::technology_changed()
{
    // update menu titles
    PrinterTechnology pt = plater()->printer_technology();
    if (m_menubar) {
        if (int id = m_menubar->FindMenu(pt == ptFFF ? _omitL("Material Settings") : _L("Filament settings")); id != wxNOT_FOUND)
            m_menubar->SetMenuLabel(id, pt == ptSLA ? _omitL("Material Settings") : _L("Filament settings"));
    }
    refresh_entropy_workspace_actions();
    // Rebind the existing parameter panels to the newly selected technology.
    if (m_param_panel)
        m_param_panel->rebuild_panels();
    if (m_param_dialog && m_param_dialog->panel())
        m_param_dialog->panel()->rebuild_panels();
}

// Opens the calibration wizard for `calib_kind`. Single source of truth for the wizard lifecycle:
// the Calibration menu handlers and the Speed Dial native commands both call it. Most wizards are
// cached members reused across launches; cornering/input-shaping build a fresh transient dialog.
// Call while the Prepare (3D) panel is shown.
void MainFrame::run_calibration(CalibKind calib_kind)
{
    switch (calib_kind) {
    case CalibKind::Temperature: {
        if (!m_temp_calib_dlg)
            m_temp_calib_dlg = new Temp_Calibration_Dlg((wxWindow*) this, wxID_ANY, m_plater);
        m_temp_calib_dlg->ShowModal();
        break;
    }
    case CalibKind::MaxVolumetric: {
        if (!m_vol_test_dlg)
            m_vol_test_dlg = new MaxVolumetricSpeed_Test_Dlg((wxWindow*) this, wxID_ANY, m_plater);
        m_vol_test_dlg->ShowModal();
        break;
    }
    case CalibKind::PressureAdvance: {
        if (!m_pa_calib_dlg)
            m_pa_calib_dlg = new PA_Calibration_Dlg((wxWindow*) this, wxID_ANY, m_plater);
        m_pa_calib_dlg->ShowModal();
        break;
    }
    case CalibKind::FlowRatio: {
        if (!m_plater)
            break;
        if (!m_flow_rate_calib_dlg)
            m_flow_rate_calib_dlg = new FlowRateCalibrationDialog((wxWindow*) this, wxID_ANY, m_plater);
        m_flow_rate_calib_dlg->ShowModal();
        break;
    }
    case CalibKind::Retraction: {
        if (!m_retraction_calib_dlg)
            m_retraction_calib_dlg = new Retraction_Test_Dlg((wxWindow*) this, wxID_ANY, m_plater);
        m_retraction_calib_dlg->ShowModal();
        break;
    }
    case CalibKind::Cornering: {
        auto dlg = new Cornering_Test_Dlg((wxWindow*) this, wxID_ANY, m_plater);
        dlg->ShowModal();
        dlg->Destroy();
        break;
    }
    case CalibKind::InputShapingFreq: {
        auto dlg = new Input_Shaping_Freq_Test_Dlg((wxWindow*) this, wxID_ANY, m_plater);
        dlg->ShowModal();
        dlg->Destroy();
        break;
    }
    case CalibKind::InputShapingDamp: {
        auto dlg = new Input_Shaping_Damp_Test_Dlg((wxWindow*) this, wxID_ANY, m_plater);
        dlg->ShowModal();
        dlg->Destroy();
        break;
    }
    case CalibKind::VFA: {
        if (!m_vfa_test_dlg)
            m_vfa_test_dlg = new VFA_Test_Dlg((wxWindow*) this, wxID_ANY, m_plater);
        m_vfa_test_dlg->ShowModal();
        break;
    }
    }
}


//
// Called after the Preferences dialog is closed and the program settings are saved.
// Update the UI based on the current preferences.
void MainFrame::update_ui_from_settings()
{
    if (m_plater)
        m_plater->update_ui_from_settings();
    for (auto tab: wxGetApp().tabs_list)
        tab->update_ui_from_settings();
}


void MainFrame::show_sync_dialog()
{
    SimpleEvent* evt = new SimpleEvent(EVT_SYNC_CLOUD_PRESET);
    wxQueueEvent(this, evt);
}

void MainFrame::update_side_preset_ui()
{
    // select last preset
    for (auto tab : wxGetApp().tabs_list) {
        tab->update_tab_ui();
    }

    //BBS: update the preset
    m_plater->sidebar().update_presets(Preset::TYPE_PRINTER);
    m_plater->sidebar().update_presets(Preset::TYPE_FILAMENT);


    //take off multi machine
    if (MultiMachinePage* multi_machine = MultiMachinePage::if_built())
        multi_machine->clear_page();
}

void MainFrame::on_select_default_preset(SimpleEvent& evt)
{
    MessageDialog dialog(this,
                    _L("Do you want to synchronize your personal data from Orca Cloud?\n"
                        "It contains the following information:\n"
                        "1. The Process presets\n"
                        "2. The Filament presets\n"
                        "3. The Printer presets"),
                    _L("Synchronization"),
                    wxCENTER |
                    wxYES_DEFAULT | wxYES_NO |
                    wxICON_INFORMATION);

    /* get setting list */
    NetworkAgent* agent = wxGetApp().getAgent();
    switch ( dialog.ShowModal() )
    {
        case wxID_YES: {
            wxGetApp().app_config->set_bool("sync_user_preset", true);
            wxGetApp().start_sync_user_preset(true);
            BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << " sync_user_preset: true";
            break;
        }
        case wxID_NO:
            wxGetApp().app_config->set_bool("sync_user_preset", false);
            wxGetApp().stop_sync_user_preset();
            BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << " sync_user_preset: false";
            break;
        default:
            break;
    }

    update_side_preset_ui();
}

std::string MainFrame::get_base_name(const wxString &full_name, const char *extension) const
{
    boost::filesystem::path filename = boost::filesystem::path(full_name.wx_str()).filename();
    if (extension != nullptr)
		filename = filename.replace_extension(extension);
    return filename.string();
}

std::string MainFrame::get_dir_name(const wxString &full_name) const
{
    return boost::filesystem::path(into_u8(full_name)).parent_path().string();
}


// ----------------------------------------------------------------------------
// SettingsDialog
// ----------------------------------------------------------------------------

SettingsDialog::SettingsDialog(MainFrame* mainframe)
:DPIDialog(NULL, wxID_ANY, wxString(SLIC3R_APP_NAME) + " - " + _L("Settings"), wxDefaultPosition, wxDefaultSize, wxDEFAULT_FRAME_STYLE, "settings_dialog")
//: DPIDialog(mainframe, wxID_ANY, wxString(SLIC3R_APP_NAME) + " - " + _L("Settings"), wxDefaultPosition, wxDefaultSize,
//        wxDEFAULT_DIALOG_STYLE | wxRESIZE_BORDER | wxMINIMIZE_BOX | wxMAXIMIZE_BOX, "settings_dialog"),
{
    if (wxGetApp().is_gcode_viewer())
        return;

#if defined(__WXMSW__)
    // ys_FIXME! temporary workaround for correct font scaling
    // Because of from wxWidgets 3.1.3 auto rescaling is implemented for the Fonts,
    // From the very beginning set dialog font to the wxSYS_DEFAULT_GUI_FONT
    this->SetFont(wxSystemSettings::GetFont(wxSYS_DEFAULT_GUI_FONT));
#else
    this->SetFont(wxGetApp().normal_font());
    this->SetBackgroundColour(wxSystemSettings::GetColour(wxSYS_COLOUR_WINDOW));
#endif // __WXMSW__

    // Load the icon either from the exe, or from the ico file.
#if _WIN32
    {
        TCHAR szExeFileName[MAX_PATH];
        GetModuleFileName(nullptr, szExeFileName, MAX_PATH);
        SetIcon(wxIcon(szExeFileName, wxBITMAP_TYPE_ICO));
    }
#else
    SetIcon(wxIcon(var("OrcaSlicer_128px.png"), wxBITMAP_TYPE_PNG));
#endif // _WIN32

    //just hide the Frame on closing
    this->Bind(wxEVT_CLOSE_WINDOW, [this](wxCloseEvent& evt) { this->Hide(); });

#ifdef _MSW_DARK_MODE
    if (wxGetApp().tabs_as_menu()) {
        // menubar
        //m_menubar = new wxMenuBar();
        //add_tabs_as_menu(m_menubar, mainframe, this);
        //this->SetMenuBar(m_menubar);
    }
#endif

    // initialize layout
    auto sizer = new wxBoxSizer(wxVERTICAL);
    sizer->SetSizeHints(this);
    SetSizer(sizer);
    Fit();

    const wxSize min_size = wxSize(85 * em_unit(), 50 * em_unit());
#ifdef __APPLE__
    // Using SetMinSize() on Mac messes up the window position in some cases
    // cf. https://groups.google.com/forum/#!topic/wx-users/yUKPBBfXWO0
    SetSize(min_size);
#else
    SetMinSize(min_size);
    SetSize(GetMinSize());
#endif
    Layout();
}

void SettingsDialog::on_dpi_changed(const wxRect& suggested_rect)
{
    if (wxGetApp().is_gcode_viewer())
        return;

    const int& em = em_unit();
    const wxSize& size = wxSize(85 * em, 50 * em);

    // BBS
    m_tabpanel->Rescale();

    // update Tabs
    for (auto tab : wxGetApp().tabs_list)
        tab->msw_rescale();

    SetMinSize(size);
    Fit();
    Refresh();
}


} // GUI
} // Slic3r
