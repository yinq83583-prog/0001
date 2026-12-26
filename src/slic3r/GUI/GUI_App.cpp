#include "CloudProvider.hpp"
#include "ExportPresetBundleDialog.hpp"
#include "ICloudServiceAgent.hpp"
#include "IPrinterAgent.hpp"
#include "OrcaCloudServiceAgent.hpp"
#include "libslic3r/Technologies.hpp"
#include "libslic3r/Platform.hpp"
#include "GUI_App.hpp"
#include "GUI_Utils.hpp"
#include "BackgroundSlicingProcess.hpp"
#include "libslic3r/SLAPrint.hpp"
#include "libslic3r/ClipperUtils.hpp"
#include "libslic3r/Format/SL1.hpp"
#include "libslic3r/Format/GOO.hpp"
#include "libslic3r/Format/CTB.hpp"
#include "libslic3r/PNGReadWrite.hpp"
#include "libslic3r/Format/PHZ.hpp"
#include "libslic3r/Format/ArcSlaJob.hpp"
#include "libslic3r/Format/ArcSlaConfig.hpp"
#include <cstring>
#include <Eigen/Geometry>
#include "libslic3r/Zipper.hpp"
#include <stdexcept>
#include <wx/choicdlg.h>
#include <wx/choice.h>
#include <wx/spinctrl.h>
#include <wx/statbmp.h>
#include <wx/checklst.h>
#include <wx/checkbox.h>
#include "BBLTopbar.hpp"
#include "Shortcuts.hpp"
#include "DeviceCore/DevConfigUtil.h"
#include "BindDialog.hpp"
#include "DeviceManager.hpp"
#include "HMS.hpp"
#include "PresetBundleDialog.hpp"
#include "WebUserLoginDialog.hpp"
#include "WebViewDialog.hpp"
#include "slic3r/Utils/BBLCloudServiceAgent.hpp"
#include "slic3r/Utils/CloudDeleteQueue.hpp"
#include "slic3r/Utils/NetworkAgent.hpp"
#include "GUI_Init.hpp"
#include "GUI_ObjectList.hpp"
#include "slic3r/GUI/UserManager.hpp"
#include "slic3r/GUI/TaskManager.hpp"
#include "format.hpp"
#include "libslic3r_version.h"
#include "BuildCommit.hpp"
#include "Downloader.hpp"
#include <boost/algorithm/string/split.hpp>
#include <boost/algorithm/string/classification.hpp>
#include <boost/algorithm/string/replace.hpp>
#include <boost/algorithm/string/case_conv.hpp>
#include <boost/assert/source_location.hpp>
#include <boost/algorithm/string/trim.hpp>
#include <atomic>
#include <boost/asio/ip/basic_endpoint.hpp>
#include <boost/chrono/duration.hpp>
#include <boost/filesystem/operations.hpp>
#include <boost/filesystem/directory.hpp>
#include <boost/format/exceptions.hpp>
#include <boost/filesystem/file_status.hpp>
#include <boost/filesystem/fstream.hpp>
#include <boost/filesystem/exception.hpp>
#include <boost/locale/encoding_utf.hpp>
#include <boost/log/detail/native_typeof.hpp>
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <cassert>
#include <filesystem>
#include <ctime>
#include "libslic3r/AppConfig.hpp"
#include <ios>
#include <chrono>
#include <functional>
#include <boost/optional/optional.hpp>
#include <fstream>
#include <boost/none.hpp>
#include <cstring>
#include <cmath>
#include <limits>
#include <climits>
#include <cctype>
#include <cstdio>
#include <libslic3r/Config.hpp>
#include "slic3r/GUI/Widgets/StateColor.hpp"
#include <ostream>
#include <new>
#include "libslic3r/Exception.hpp"
#include "slic3r/GUI/MsgDialog.hpp"
#include <memory>
#include "slic3r/GUI/Jobs/UpgradeNetworkJob.hpp"
#include "slic3r/GUI/Jobs/SendJob.hpp"
#include "slic3r/GUI/Jobs/Worker.hpp"
#include "slic3r/GUI/Printer/PrinterFileSystem.h"
#include <miniz.h>
#include "slic3r/GUI/Monitor.hpp"
#include "slic3r/GUI/OpenGLManager.hpp"
#include "slic3r/GUI/DeviceCore/DevDefs.h"
#include <optional>
#include "slic3r/GUI/UserNotification.hpp"
#include <map>
#include "libslic3r/Preset.hpp"
#include <set>
#include "libslic3r/libslic3r.h"
#include "slic3r/GUI/PrinterWebView.hpp"
#include "libslic3r/PrintConfig.hpp"
#include <slic3r/plugin/PythonPluginInterface.hpp>
#include <string>
#include <vector>
#include <sstream>
#include <wx/dcclient.h>
#include <wx/chartype.h>
#include <utility>
#include <wx/app.h>
#include <wx/treectrl.h>
#include <wx/busycursor.h>
#include <wx/debug.h>
#include <wx/anybutton.h>
#include <wx/clntdata.h>
#include <unordered_set>
#include <stdio.h>
#include <wx/arrstr.h>
#include <wx/event.h>
#include <wx/strconv.h>
#include <wx/gdicmn.h>
#include <wx/string.h>
#include <wx/frame.h>
#include <wx/filename.h>
#include <wx/translation.h>
#include <wx/msgdlg.h>
#include <wx/setup.h>
#include <wx/timer.h>
#include <wx/snglinst.h>
#include <wx/image.h>
#include <wx/settings.h>
#include <wx/font.h>
#include <wx/platinfo.h>
#include <wx/language.h>
#include <wx/localedefs.h>
#include <wx/eventfilter.h>
#include <wx/toplevel.h>

// Localization headers: include libslic3r version first so everything in this file
// uses the slic3r/GUI version (the macros will take precedence over the functions).
// Also, there is a check that the former is not included from slic3r module.
// This is the only place where we want to allow that, so define an override macro.
#define SLIC3R_ALLOW_LIBSLIC3R_I18N_IN_SLIC3R
#include "libslic3r/I18N.hpp"
#include "libslic3r/Point.hpp"
#undef SLIC3R_ALLOW_LIBSLIC3R_I18N_IN_SLIC3R
#include "slic3r/GUI/I18N.hpp"

#include <algorithm>
#include <iterator>
#include <exception>
#include <cstdlib>
#include <mutex>
#include <regex>
#include <system_error>
#include <thread>
#include <string_view>

#include <boost/algorithm/string/predicate.hpp>
#include <boost/algorithm/string.hpp>
#include <boost/format.hpp>
#include <boost/lexical_cast.hpp>
#include <boost/log/sources/record_ostream.hpp>
#include <boost/log/sources/severity_feature.hpp>
#include <boost/log/sources/severity_logger.hpp>
#include <boost/log/trivial.hpp>
#include <boost/nowide/convert.hpp>
#include <boost/nowide/cstdio.hpp>
#include <boost/property_tree/ptree.hpp>
#include <boost/property_tree/json_parser.hpp>
#include <boost/beast/core/detail/base64.hpp>

#include <wx/stdpaths.h>
#include <wx/imagpng.h>
#include <wx/display.h>
#include <wx/menu.h>
#include <wx/menuitem.h>
#include <wx/filedlg.h>
#include <wx/progdlg.h>
#include <wx/busyinfo.h>
#include <wx/dir.h>
#include <wx/wupdlock.h>
#include <wx/filefn.h>
#include <wx/sysopt.h>
#include <wx/richmsgdlg.h>
#include <wx/log.h>
#include <wx/intl.h>

#include <wx/dialog.h>
#include <wx/textctrl.h>
#include <wx/splash.h>
#include <wx/weakref.h>
#include <wx/fontutil.h>
#include <wx/glcanvas.h>
#include <wx/utils.h>
#include <openssl/hmac.h>
#include <openssl/evp.h>

#include "libslic3r/Utils.hpp"
#include "libslic3r/Geometry.hpp"
#include "libslic3r/Model.hpp"
#include "libslic3r/TriangleMesh.hpp"
#include "libslic3r/PresetBundle.hpp"
#include "libslic3r/InstanceLock.hpp"
#include "libslic3r/Thread.hpp"
#include "libslic3r/miniz_extension.hpp"
#include "slic3r/plugin/PluginManager.hpp"
#include "slic3r/plugin/host/PluginHostUi.hpp"
#include "slic3r/plugin/PythonInterpreter.hpp"

#include "GUI.hpp"
#include "GUI_Utils.hpp"
#include "3DScene.hpp"
#include "MainFrame.hpp"
#include "Plater.hpp"
#include "GLCanvas3D.hpp"
#include "EncodedFilament.hpp"
#include "GeneratedConfig.hpp"

#include "DeviceCore/DevManager.h"

#include "../Utils/PresetUpdater.hpp"
#include "../Utils/PrintHost.hpp"
#include "../Utils/Process.hpp"
#include "../Utils/wxInspectorPlugins/Registration.hpp"
#include "../Utils/Http.hpp"
#include "../Utils/InstanceID.hpp"
#include "../Utils/UndoRedo.hpp"
#include "slic3r/Config/Snapshot.hpp"
#include "Preferences.hpp"
#include "Tab.hpp"
#include "UpdateDialogs.hpp"
#include "Mouse3DController.hpp"
#include "RemovableDriveManager.hpp"
#include "InstanceCheck.hpp"
#ifdef __APPLE__
#include "../Utils/MacDarkMode.hpp"
#include "DeepLinkHandlerMac.h"
#endif
#include "NotificationManager.hpp"
#include "UnsavedChangesDialog.hpp"
#include "SavePresetDialog.hpp"
#include "PrintHostDialogs.hpp"
#include "NetworkPluginDialog.hpp"
#include "DesktopIntegrationDialog.hpp"
#include "KBShortcutsDialog.hpp"
#include "DownloadProgressDialog.hpp"
#include "TroubleshootDialog.hpp"

#include "BitmapCache.hpp"
#include "Notebook.hpp"
#include "Widgets/Label.hpp"
#include "Widgets/ProgressDialog.hpp"

//BBS: DailyTip and UserGuide Dialog
#include "WebGuideDialog.hpp"
#include "ReleaseNote.hpp"
#include "PrivacyUpdateDialog.hpp"
#include "ModelMall.hpp"
#include "HintNotification.hpp"

#include "slic3r/Utils/NetworkAgentFactory.hpp"
#include "slic3r/Utils/BBLNetworkPlugin.hpp"
#include "slic3r/Utils/bambu_networking.hpp"

#include "PluginsDialog.hpp"
#include "SpeedDialDialog.hpp"
#include "TerminalDialog.hpp"
#include "libslic3r/Format/STEP.hpp"
#include "libslic3r/Semver.hpp"
#include "slic3r/GUI/ActionRegistry.hpp"
#include "slic3r/GUI/Camera.hpp"
#include "CameraUtils.hpp"
#include "slic3r/GUI/ConfigWizard.hpp"
#include "slic3r/GUI/ConfigWizardTypes.hpp"
#include "slic3r/GUI/Gizmos/GLGizmosManager.hpp"
#include "slic3r/GUI/Gizmos/GLGizmoMeasure.hpp"
#include "slic3r/GUI/HttpServer.hpp"
#include "slic3r/GUI/ImGuiWrapper.hpp"
#include "slic3r/GUI/ParamsDialog.hpp"
#include "slic3r/GUI/ParamsPanel.hpp"
#include "slic3r/GUI/PartPlate.hpp"
#include "slic3r/GUI/TextureLibrary.hpp"
#include "slic3r/GUI/Widgets/Button.hpp"
#include "slic3r/GUI/wxExtensions.hpp"
#include "slic3r/plugin/host/PluginPages.hpp"
#include "slic3r/plugin/host/PluginResourceTextures.hpp"
#include <wx/defs.h>
#include "slic3r/GUI/Widgets/WebView.hpp"
#include <cwchar>
#include <wx/dataview.h>
#include <wx/itemattr.h>
#include <wx/version.h>

//#ifdef WIN32
//#include "BaseException.h"
//#endif


#ifdef __WXMSW__
#include <dbt.h>
#include <shlobj.h>

#ifdef __WINDOWS__
#ifdef _MSW_DARK_MODE
#include "dark_mode.hpp"
#include "wx/headerctrl.h"
#include "wx/msw/headerctrl.h"

typedef BOOL (WINAPI *LPFN_ISWOW64PROCESS2)(
    HANDLE hProcess,
    USHORT *pProcessMachine,
    USHORT *pNativeMachine
);

#endif // _MSW_DARK_MODE
#endif // __WINDOWS__

#endif
#include <nlohmann/json.hpp>
#ifdef _WIN32
#include <boost/dll/runtime_symbol_info.hpp>
#include <direct.h>
#endif

#ifdef WIN32
#include "dev-utils/BaseException.h"
#endif

#if ENABLE_THUMBNAIL_GENERATOR_DEBUG
#include <boost/beast/core/detail/base64.hpp>
#include <boost/nowide/fstream.hpp>
#endif // ENABLE_THUMBNAIL_GENERATOR_DEBUG

#ifdef __WXGTK__
#include "LinuxDisplayBackend.hpp"
#endif

// Needed for forcing menu icons back under gtk2 and gtk3
#if defined(__WXGTK20__) || defined(__WXGTK3__)
    #include <gtk/gtk.h>
#endif

namespace fs = boost::filesystem;
using namespace std::literals;
namespace pt = boost::property_tree;
using json = nlohmann::json;

struct StaticBambuLib
{
    static void reset();
    static void release();
};

namespace Slic3r {
namespace GUI {

class MainFrame;

// The OrcaCloud agent behind the shared NetworkAgent, or null when networking/OrcaCloud is not
// available (e.g. stealth mode or the network plugin still loading).
static std::shared_ptr<OrcaCloudServiceAgent> get_orca_cloud_agent(NetworkAgent* agent)
{
    return agent ? std::dynamic_pointer_cast<OrcaCloudServiceAgent>(agent->get_cloud_agent()) : nullptr;
}

// Full {web} page URL for a same-site OrcaCloud path, or empty when it cannot be built. An already
// open cloud pane is navigated straight to it, without re-running the session handoff.
static wxString cloud_page_url(NetworkAgent* agent, const std::string& path)
{
    if (path.empty())
        return {};
    auto orca = get_orca_cloud_agent(agent);
    if (!orca)
        return {};
    std::string base = orca->get_cloud_base_url();
    while (!base.empty() && base.back() == '/')
        base.pop_back();
    if (base.empty())
        return {};
    return from_u8(base + path);
}

void start_ping_test()
{
    return;
    wxArrayString output;
    wxExecute("ping www.amazon.com", output, wxEXEC_NODISABLE);

    wxString output_i;
    std::string output_temp;

    for (int i = 0; i < output.size(); i++) {
        output_i = output[i].To8BitData();
        output_temp = output_i.ToStdString(wxConvUTF8);
        BOOST_LOG_TRIVIAL(info) << "ping amazon:" << output_temp;

    }
    wxExecute("ping www.apple.com", output, wxEXEC_NODISABLE);
    for (int i = 0; i < output.size(); i++) {
        output_i = output[i].To8BitData();
        output_temp = output_i.ToStdString(wxConvUTF8);
        BOOST_LOG_TRIVIAL(info) << "ping www.apple.com:" << output_temp;
    }
    wxExecute("ping www.bambulab.com", output, wxEXEC_NODISABLE);
    for (int i = 0; i < output.size(); i++) {
        output_i = output[i].To8BitData();
        output_temp = output_i.ToStdString(wxConvUTF8);
        BOOST_LOG_TRIVIAL(info) << "ping bambulab:" << output_temp;
    }
    //Get GateWay IP
    wxExecute("ping 192.168.0.1", output, wxEXEC_NODISABLE);
    for (int i = 0; i < output.size(); i++) {
        output_i = output[i].To8BitData();
        output_temp = output_i.ToStdString(wxConvUTF8);
        BOOST_LOG_TRIVIAL(info) << "ping 192.168.0.1:" << output_temp;
    }
}

std::string VersionInfo::convert_full_version(std::string short_version)
{
    std::string result = "";
    std::vector<std::string> items;
    boost::split(items, short_version, boost::is_any_of("."));
    if (items.size() == VERSION_LEN) {
        for (int i = 0; i < VERSION_LEN; i++) {
            std::stringstream ss;
            ss << std::setw(2) << std::setfill('0') << items[i];
            result += ss.str();
            if (i != VERSION_LEN - 1)
                result += ".";
        }
        return result;
    }
    return result;
}

std::string VersionInfo::convert_short_version(std::string full_version)
{
    full_version.erase(std::remove(full_version.begin(), full_version.end(), '0'), full_version.end());
    return full_version;
}

#ifdef _WIN32
bool is_associate_files(std::wstring extend)
{
    wchar_t app_path[MAX_PATH];
    ::GetModuleFileNameW(nullptr, app_path, sizeof(app_path));

    std::wstring prog_id             = L" Orca.Slicer.1";
    std::wstring reg_base            = L"Software\\Classes";
    std::wstring reg_extension       = reg_base + L"\\." + extend;

    wchar_t szValueCurrent[1000];
    DWORD   dwType;
    DWORD   dwSize = sizeof(szValueCurrent);

    int iRC = ::RegGetValueW(HKEY_CURRENT_USER, reg_extension.c_str(), nullptr, RRF_RT_ANY, &dwType, szValueCurrent, &dwSize);

    bool bDidntExist = iRC == ERROR_FILE_NOT_FOUND;

    if (!bDidntExist && ::wcscmp(szValueCurrent, prog_id.c_str()) == 0)
        return true;

    return false;
}
#endif

class SplashScreen : public wxSplashScreen
{
public:
    SplashScreen(wxPoint pos = wxDefaultPosition)
        // No wxSPLASH_TIMEOUT — the splash is closed explicitly once MainFrame
        // is shown. The previous 1500 ms auto-timeout closed the splash long
        // before init finished, leaving the user staring at a frozen blank
        // screen during the slow load_presets / new MainFrame phases.
        : wxSplashScreen(wxBitmap(FromDIP(wxSize(480,480),nullptr)), wxSPLASH_CENTRE_ON_SCREEN, 0, nullptr, wxID_ANY, wxDefaultPosition, wxDefaultSize,
#ifdef __APPLE__
            wxBORDER_NONE | wxFRAME_NO_TASKBAR | wxSTAY_ON_TOP
#else
            wxBORDER_NONE | wxFRAME_NO_TASKBAR
#endif // !__APPLE__
        )
    {
		// Some desktop environments ignore splash screen typed window properties
		// when running the app through Wayland,resulting in the titlebar being shown 
		// on the splash screen. The code below creates a client-side window decoration
		// when running on Wayland and then removes that decoration. This ensures every 
		// environment correctly targets and removes the titlebar for this screen.
		#if defined(__WXGTK__)
	        if (Slic3r::GUI::is_running_on_wayland()) {
	            GtkWidget *empty = gtk_fixed_new();
	            gtk_widget_set_size_request(empty, 0, 0);
	            gtk_window_set_titlebar(GTK_WINDOW(GetHandle()), empty);
	            gtk_window_set_decorated(GTK_WINDOW(GetHandle()), false);
	        }
		#endif
		
        this->SetPosition(pos);
        this->CenterOnScreen();

        scale_font(m_font_version, 1.65f); // only scale this one since it hasnt a preloaded font like Label::Body_24;

        m_bg_color = StateColor::darkModeColorFor(wxColour("#FFFFFF"));
        m_fg_color = StateColor::darkModeColorFor(wxColour("#6B6A6A"));
        m_progress_bg_color = StateColor::darkModeColorFor(wxColour("#DFDFDF"));
        m_progress_fg_color = StateColor::darkModeColorFor(wxColour("#009688"));
        m_progress_h = FromDIP(6);
        bool dark_mode = m_fg_color != wxColour("#6B6A6A");
        wxSize sz  = m_window->GetClientSize();
        BitmapCache bmp_cache;
        m_logo_bmp = *bmp_cache.load_svg(dark_mode ? "splash_logo_dark" : "splash_logo", sz.GetWidth(), sz.GetHeight());

        m_window->Bind(wxEVT_PAINT, &SplashScreen::OnPaint, this);
        m_window->Refresh();
        m_window->Update();
    }

    void OnPaint(wxPaintEvent& evt)
    {
        wxPaintDC dc(m_window);
        wxSize c_sz = m_window->GetClientSize();

        dc.SetBackground(wxBrush(m_bg_color));
        dc.Clear();
        if (m_logo_bmp.IsOk())
            dc.DrawBitmap(m_logo_bmp, 0, 0, true);

        wxRect rc = wxRect(0, 0, c_sz.GetWidth(), 0);
        dc.SetTextForeground(m_fg_color);

        dc.SetFont(m_font_version);
        rc.y      = c_sz.GetHeight() * 0.72;
        rc.height = dc.GetTextExtent(m_text_version).GetHeight();
        dc.DrawLabel(m_text_version, rc, wxALIGN_CENTER);

        dc.SetFont(m_font_action);
        rc.y      = c_sz.GetHeight() * 0.85;
        rc.height = dc.GetTextExtent(m_text_action).GetHeight();
        dc.DrawLabel(m_text_action, rc, wxALIGN_CENTER);

        const wxRect progress_rc(0, c_sz.GetHeight() - m_progress_h, c_sz.GetWidth(), m_progress_h);
                
        dc.SetPen(*wxTRANSPARENT_PEN);
        dc.SetBrush(wxBrush(m_progress_bg_color));
        dc.DrawRectangle(progress_rc);

        const int fill_width = progress_rc.GetWidth() * m_progress * 0.01;
        if (fill_width > 0) {
            dc.SetBrush(wxBrush(m_progress_fg_color));
            dc.DrawRectangle(0, progress_rc.GetTop(), fill_width, m_progress_h);
        }
    }

    void SetText(const wxString& text, int progress)
    {
        int calc_progress = std::max(m_progress, std::clamp(progress, 0, 100));
        if (m_text_action != text || m_progress != calc_progress){
            m_text_action = text;
            m_progress = calc_progress;
            m_window->Refresh();
            m_window->Update();
#ifdef __WXOSX__
        // without this code splash screen wouldn't be updated under OSX
        wxYield();
#endif
        }
    }

    // Orca: keep the splash alive until it is explicitly destroyed.
    // wxSplashScreen installs an application-wide event filter that calls
    // Close() (which Destroy()s the window) on ANY key press or mouse-button
    // down. Since startup keeps the splash up across the whole load_presets()
    // and main-window-creation phase, a single stray click/keypress would
    // destroy it while on_init_inner() still holds the pointer, causing an
    // intermittent use-after-free crash. Override the filter to a no-op so the
    // splash can only be removed via the explicit Destroy() once the main frame
    // is shown.
    int FilterEvent(wxEvent& /*event*/) override { return wxEventFilter::Event_Skip; }

    void scale_font(wxFont& font, float scale)
    {
#ifdef __WXMSW__
        // Workaround for the font scaling in respect to the current active display,
        // not for the primary display, as it's implemented in Font.cpp
        // See https://github.com/wxWidgets/wxWidgets/blob/master/src/msw/font.cpp
        // void wxNativeFontInfo::SetFractionalPointSize(float pointSizeNew)
        wxNativeFontInfo nfi= *font.GetNativeFontInfo();
        float pointSizeNew  = scale * font.GetPointSize();
        nfi.lf.lfHeight     = nfi.GetLogFontHeightAtPPI(pointSizeNew, get_dpi_for_window(this));
        nfi.pointSize       = pointSizeNew;
        font = wxFont(nfi);
#else
        font.Scale(scale);
#endif //__WXMSW__
    }

private:
    wxBitmap m_logo_bmp;
    wxColour m_fg_color;
    wxColour m_bg_color;
    wxColour m_progress_bg_color;
    wxColour m_progress_fg_color;

    wxString m_text_version = GUI_App::format_display_version();
    wxString m_text_action  = _L("Loading configuration") + dots;
    int      m_progress     = 0;
    int      m_progress_h   = 6;

    wxFont m_font_version = Label::Body_16;
    wxFont m_font_action  = Label::Body_16;
};

#ifdef __linux__
static void migrate_flatpak_legacy_datadir(const boost::filesystem::path &data_dir_path)
{
    if(!boost::filesystem::exists("/.flatpak-info"))
        return; // Not running as a Flatpak, nothing to migrate.
    
    namespace fs = boost::filesystem;

    if (fs::exists(data_dir_path)){
        std::cerr << "New Flatpak data dir: " << data_dir_path << std::endl;
        return;
    }
    std::cerr << "Migrating Flatpak data dir: " << data_dir_path << std::endl;

    std::string legacy_data_dir_str = data_dir_path.string();
    boost::replace_first(legacy_data_dir_str, "com.orcaslicer.OrcaSlicer", "io.github.softfever.OrcaSlicer");
    const fs::path legacy_data_dir(legacy_data_dir_str);

    std::cerr << "Legacy Flatpak data dir: " << legacy_data_dir << std::endl;

    if ( ! fs::exists(legacy_data_dir) || ! fs::is_directory(legacy_data_dir))
        return;
    std::cerr << "Legacy Flatpak data dir exists: " << legacy_data_dir << std::endl;

    try {
        std::cerr << "Migrating Flatpak data dir from " << legacy_data_dir << " to " << data_dir_path << std::endl;
        copy_directory_recursively(legacy_data_dir, data_dir_path);
    } catch (const std::exception &ex) {
        std::cerr << "Failed to migrate Flatpak data dir from " << legacy_data_dir << " to " << data_dir_path << ": " << ex.what() << std::endl;
    }
}

bool static check_old_linux_datadir(const wxString& app_name) {
    // If we are on Linux and the datadir does not exist yet, look into the old
    // location where the datadir was before version 2.3. If we find it there,
    // tell the user that he might wanna migrate to the new location.
    // (https://github.com/prusa3d/PrusaSlicer/issues/2911)
    // To be precise, the datadir should exist, it is created when single instance
    // lock happens. Instead of checking for existence, check the contents.

    namespace fs = boost::filesystem;

    std::string new_path = Slic3r::data_dir();

    std::string default_path = xdg_config_dir(app_name.ToUTF8().data());

    if (new_path != default_path) {
        // This happens when the user specifies a custom --datadir.
        // Do not show anything in that case.
        return true;
    }

    fs::path data_dir = fs::path(new_path);
    if (! fs::is_directory(data_dir))
        return true; // This should not happen.

    int file_count = std::distance(fs::directory_iterator(data_dir), fs::directory_iterator());

    if (file_count <= 1) { // just cache dir with an instance lock
        // BBS
    } else {
        // If the new directory exists, be silent. The user likely already saw the message.
    }
    return true;
}
#endif

struct FileWildcards {
    const char*                 title_id;
    std::vector<std::string_view> file_extensions;
};

static const FileWildcards file_wildcards_by_type[FT_SIZE] = {
    /* FT_STEP */    { L("STEP files"),      { ".stp"sv, ".step"sv } },
    /* FT_STL */     { L("STL files"),       { ".stl"sv } },
    /* FT_OBJ */     { L("OBJ files"),       { ".obj"sv } },
    /* FT_AMF */     { L("AMF files"),       { ".amf"sv, ".zip.amf"sv, ".xml"sv } },
    /* FT_3MF */     { L("3MF files"),       { ".3mf"sv } },
    /* FT_GCODE_3MF */ {L("G-code 3MF files"), {".gcode.3mf"sv}},
    /* FT_GCODE */   { L("G-code files"),    { ".gcode"sv} },
#ifdef __APPLE__
    /* FT_MODEL */
    {L("Supported files"), {".3mf"sv, ".stl"sv, ".oltp"sv, ".stp"sv, ".step"sv, ".svg"sv, ".amf"sv, ".obj"sv, ".gltf"sv, ".glb"sv, ".fbx"sv, ".usd"sv, ".usda"sv, ".usdc"sv, ".usdz"sv, ".abc"sv, ".ply"sv, ".drc"sv}},
#else
    /* FT_MODEL */
    {L("Supported files"), {".3mf"sv, ".stl"sv, ".oltp"sv, ".stp"sv, ".step"sv, ".svg"sv, ".amf"sv, ".obj"sv, ".gltf"sv, ".glb"sv, ".fbx"sv, ".drc"sv}},
#endif
    /* FT_ZIP */     { L("ZIP files"),       { ".zip"sv } },
    /* FT_PROJECT */ { L("Project files"),   { ".3mf"sv} },
    /* FT_GALLERY */ { L("Known files"),     { ".stl"sv, ".obj"sv } },

    /* FT_INI */     { L("INI files"),       { ".ini"sv } },
    /* FT_SVG */     { L("SVG files"),       { ".svg"sv } },
    /* FT_TEX */     { L("Texture"),         { ".png"sv, ".svg"sv } },
    /* FT_SL1 */     { L("Masked SLA files"), { ".sl1"sv, ".sl1s"sv } },
    /* FT_DRC */     { L("Draco files"),     { ".drc"sv } },
};

// This function produces a Win32 file dialog file template mask to be consumed by wxWidgets on all platforms.
// The function accepts a custom extension parameter. If the parameter is provided, the custom extension
// will be added as a fist to the list. This is important for a "file save" dialog on OSX, which strips
// an extension from the provided initial file name and substitutes it with the default extension (the first one in the template).
wxString file_wildcards(FileType file_type, const std::string &custom_extension)
{
    const FileWildcards& data = file_wildcards_by_type[file_type];
    std::string title;
    std::string mask;
    std::string custom_ext_lower;

    if (! custom_extension.empty()) {
        // Generate an extension into the title mask and into the list of extensions.
        custom_ext_lower = boost::to_lower_copy(custom_extension);
        const std::string custom_ext_upper = boost::to_upper_copy(custom_extension);
        if (custom_ext_lower == custom_extension) {
            // Add a lower case version.
            title = std::string("*") + custom_ext_lower;
            mask = title;
            // Add an upper case version.
            mask  += ";*";
            mask  += custom_ext_upper;
        } else if (custom_ext_upper == custom_extension) {
            // Add an upper case version.
            title = std::string("*") + custom_ext_upper;
            mask = title;
            // Add a lower case version.
            mask += ";*";
            mask += custom_ext_lower;
        } else {
            // Add the mixed case version only.
            title = std::string("*") + custom_extension;
            mask = title;
        }
    }

    for (const std::string_view &ext : data.file_extensions)
        // Only add an extension if it was not added first as the custom extension.
        if (ext != custom_ext_lower) {
            if (title.empty()) {
                title = "*";
                title += ext;
                mask  = title;
            } else {
                title += ", *";
                title += ext;
                mask  += ";*";
                mask  += ext;
            }
            mask += ";*";
            mask += boost::to_upper_copy(std::string(ext));
        }
    const wxString translated_title = Slic3r::GUI::I18N::translate(data.title_id);
    return GUI::format_wxstr("%s (%s)|%s", translated_title, title, mask);
}

static std::string libslic3r_translate_callback(const char *s) { return wxGetTranslation(wxString(s, wxConvUTF8)).utf8_str().data(); }

#ifdef WIN32
static GUID GUID_DEVINTERFACE_HID = { 0x4D1E55B2, 0xF16F, 0x11CF, { 0x88, 0xCB, 0x00, 0x11, 0x11, 0x00, 0x00, 0x30 } };

static void register_win32_device_notification_event()
{
    wxWindow::MSWRegisterMessageHandler(WM_DEVICECHANGE, [](wxWindow *win, WXUINT /* nMsg */, WXWPARAM wParam, WXLPARAM lParam) {
        // Some messages are sent to top level windows by default, some messages are sent to only registered windows, and we explictely register on MainFrame only.
        auto main_frame = dynamic_cast<MainFrame*>(win);
        auto plater = (main_frame == nullptr) ? nullptr : main_frame->plater();
        if (plater == nullptr)
            // Maybe some other top level window like a dialog or maybe a pop-up menu?
            return true;
		PDEV_BROADCAST_HDR lpdb = (PDEV_BROADCAST_HDR)lParam;
        switch (wParam) {
        case DBT_DEVICEARRIVAL:
			if (lpdb->dbch_devicetype == DBT_DEVTYP_VOLUME)
		        plater->GetEventHandler()->AddPendingEvent(VolumeAttachedEvent(EVT_VOLUME_ATTACHED));
			else if (lpdb->dbch_devicetype == DBT_DEVTYP_DEVICEINTERFACE) {
				PDEV_BROADCAST_DEVICEINTERFACE lpdbi = (PDEV_BROADCAST_DEVICEINTERFACE)lpdb;
//				if (lpdbi->dbcc_classguid == GUID_DEVINTERFACE_VOLUME) {
//					printf("DBT_DEVICEARRIVAL %d - Media has arrived: %ws\n", msg_count, lpdbi->dbcc_name);
				if (lpdbi->dbcc_classguid == GUID_DEVINTERFACE_HID)
			        plater->GetEventHandler()->AddPendingEvent(HIDDeviceAttachedEvent(EVT_HID_DEVICE_ATTACHED, boost::nowide::narrow(lpdbi->dbcc_name)));
			}
            break;
		case DBT_DEVICEREMOVECOMPLETE:
			if (lpdb->dbch_devicetype == DBT_DEVTYP_VOLUME)
                plater->GetEventHandler()->AddPendingEvent(VolumeDetachedEvent(EVT_VOLUME_DETACHED));
			else if (lpdb->dbch_devicetype == DBT_DEVTYP_DEVICEINTERFACE) {
				PDEV_BROADCAST_DEVICEINTERFACE lpdbi = (PDEV_BROADCAST_DEVICEINTERFACE)lpdb;
//				if (lpdbi->dbcc_classguid == GUID_DEVINTERFACE_VOLUME)
//					printf("DBT_DEVICEARRIVAL %d - Media was removed: %ws\n", msg_count, lpdbi->dbcc_name);
				if (lpdbi->dbcc_classguid == GUID_DEVINTERFACE_HID)
        			plater->GetEventHandler()->AddPendingEvent(HIDDeviceDetachedEvent(EVT_HID_DEVICE_DETACHED, boost::nowide::narrow(lpdbi->dbcc_name)));
			}
			break;
        default:
            break;
        }
        return true;
    });

    wxWindow::MSWRegisterMessageHandler(MainFrame::WM_USER_MEDIACHANGED, [](wxWindow *win, WXUINT /* nMsg */, WXWPARAM wParam, WXLPARAM lParam) {
        // Some messages are sent to top level windows by default, some messages are sent to only registered windows, and we explictely register on MainFrame only.
        auto main_frame = dynamic_cast<MainFrame*>(win);
        auto plater = (main_frame == nullptr) ? nullptr : main_frame->plater();
        if (plater == nullptr)
            // Maybe some other top level window like a dialog or maybe a pop-up menu?
            return true;
        wchar_t sPath[MAX_PATH];
        if (lParam == SHCNE_MEDIAINSERTED || lParam == SHCNE_MEDIAREMOVED) {
            struct _ITEMIDLIST* pidl = *reinterpret_cast<struct _ITEMIDLIST**>(wParam);
            if (! SHGetPathFromIDList(pidl, sPath)) {
                BOOST_LOG_TRIVIAL(error) << "MediaInserted: SHGetPathFromIDList failed";
                return false;
            }
        }
        switch (lParam) {
        case SHCNE_MEDIAINSERTED:
        {
            //printf("SHCNE_MEDIAINSERTED %S\n", sPath);
            plater->GetEventHandler()->AddPendingEvent(VolumeAttachedEvent(EVT_VOLUME_ATTACHED));
            break;
        }
        case SHCNE_MEDIAREMOVED:
        {
            //printf("SHCNE_MEDIAREMOVED %S\n", sPath);
            plater->GetEventHandler()->AddPendingEvent(VolumeDetachedEvent(EVT_VOLUME_DETACHED));
            break;
        }
	    default:
//          printf("Unknown\n");
            break;
	    }
        return true;
    });

    wxWindow::MSWRegisterMessageHandler(WM_INPUT, [](wxWindow *win, WXUINT /* nMsg */, WXWPARAM wParam, WXLPARAM lParam) {
        auto main_frame = dynamic_cast<MainFrame*>(Slic3r::GUI::find_toplevel_parent(win));
        auto plater = (main_frame == nullptr) ? nullptr : main_frame->plater();
//        if (wParam == RIM_INPUTSINK && plater != nullptr && main_frame->IsActive()) {
        if (wParam == RIM_INPUT && plater != nullptr && main_frame->IsActive()) {
        RAWINPUT raw;
			UINT rawSize = sizeof(RAWINPUT);
			::GetRawInputData((HRAWINPUT)lParam, RID_INPUT, &raw, &rawSize, sizeof(RAWINPUTHEADER));
			if (raw.header.dwType == RIM_TYPEHID && plater->get_mouse3d_controller().handle_raw_input_win32(raw.data.hid.bRawData, raw.data.hid.dwSizeHid))
				return true;
		}
        return false;
    });

	wxWindow::MSWRegisterMessageHandler(WM_COPYDATA, [](wxWindow* win, WXUINT /* nMsg */, WXWPARAM wParam, WXLPARAM lParam) {
		COPYDATASTRUCT* copy_data_structure = { 0 };
		copy_data_structure = (COPYDATASTRUCT*)lParam;
		if (copy_data_structure->dwData == 1) {
			LPCWSTR arguments = (LPCWSTR)copy_data_structure->lpData;
			Slic3r::GUI::wxGetApp().other_instance_message_handler()->handle_message(boost::nowide::narrow(arguments));
		}
		return true;
		});
}
#endif // WIN32

static void generic_exception_handle()
{
    // Note: Some wxWidgets APIs use wxLogError() to report errors, eg. wxImage
    // - see https://docs.wxwidgets.org/3.1/classwx_image.html#aa249e657259fe6518d68a5208b9043d0
    //
    // wxLogError typically goes around exception handling and display an error dialog some time
    // after an error is logged even if exception handling and OnExceptionInMainLoop() take place.
    // This is why we use wxLogError() here as well instead of a custom dialog, because it accumulates
    // errors if multiple have been collected and displays just one error message for all of them.
    // Otherwise we would get multiple error messages for one missing png, for example.
    //
    // If a custom error message window (or some other solution) were to be used, it would be necessary
    // to turn off wxLogError() usage in wx APIs, most notably in wxImage
    // - see https://docs.wxwidgets.org/trunk/classwx_image.html#aa32e5d3507cc0f8c3330135bc0befc6a
/*#ifdef WIN32
    //LPEXCEPTION_POINTERS exception_pointers = nullptr;
    __try {
        throw;
    }
    __except (CBaseException::UnhandledExceptionFilter2(GetExceptionInformation()), EXCEPTION_EXECUTE_HANDLER) {
    //__except (exception_pointers = GetExceptionInformation(), EXCEPTION_EXECUTE_HANDLER) {
    //    if (exception_pointers) {
    //        CBaseException::UnhandledExceptionFilter(exception_pointers);
    //    }
    //    else
            throw;
    }
#else*/
    try {
        throw;
    } catch (const std::bad_alloc& ex) {
        // bad_alloc in main thread is most likely fatal. Report immediately to the user (wxLogError would be delayed)
        // and terminate the app so it is at least certain to happen now.
        BOOST_LOG_TRIVIAL(error) << boost::format("std::bad_alloc exception: %1%") % ex.what();
        flush_logs();
        wxString errmsg = wxString::Format(_L("OrcaSlicer will terminate because of running out of memory. "
                                              "It may be a bug. It will be appreciated if you report the issue to our team."));
        wxMessageBox(errmsg + "\n\n" + wxString(ex.what()), _L("Fatal error"), wxOK | wxICON_ERROR);

        std::terminate();
        //throw;
     } catch (const boost::io::bad_format_string& ex) {
     	BOOST_LOG_TRIVIAL(error) << boost::format("Uncaught exception: %1%") % ex.what();
        	flush_logs();
        wxString errmsg = _L("OrcaSlicer will terminate because of a localization error. "
                             "It will be appreciated if you report the specific scenario this issue happened.");
        wxMessageBox(errmsg + "\n\n" + wxString(ex.what()), _L("Critical error"), wxOK | wxICON_ERROR);
        std::terminate();
        //throw;
    } catch (const std::exception& ex) {
        BOOST_LOG_TRIVIAL(error) << boost::format("Uncaught exception: %1%") % ex.what();
        flush_logs();
        wxLogError(format_wxstr(_L("OrcaSlicer got an unhandled exception: %1%"), ex.what()));
        throw;
    }
//#endif
}

void GUI_App::toggle_show_gcode_window()
{
    m_show_gcode_window = !m_show_gcode_window;
    app_config->set_bool("show_gcode_window", m_show_gcode_window);
}

std::vector<std::string> GUI_App::split_str(std::string src, std::string separator)
{
    std::string::size_type pos;
    std::vector<std::string> result;
    src += separator;
    int size = src.size();

    for (int i = 0; i < size; i++)
    {
        pos = src.find(separator, i);
        if (pos < size)
        {
            std::string s = src.substr(i, pos - i);
            result.push_back(s);
            i = pos + separator.size() - 1;
        }
    }
    return result;
}

void GUI_App::post_init()
{
    assert(initialized());
    if (! this->initialized())
        throw Slic3r::RuntimeError("Calling post_init() while not yet initialized");

#if wxUSE_WEBVIEW_EDGE
    // Ensure the Microsoft WebView2 runtime is installed before any WebView is
    // created. The setup wizard and several dialogs render entirely through
    // WebView2; without the runtime they come up blank. This runs here (not in the
    // constructor) so that wxWidgets is fully initialized and the event loop is
    // running, and so it precedes the first WebView creation (the setup wizard).
    init_webview_runtime();
#endif

    m_open_method = "double_click";
    bool switch_to_3d = false;

    if (!this->init_params->input_files.empty()) {

        BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << boost::format(", init with input files, size %1%, input_gcode %2%")
            %this->init_params->input_files.size() %this->init_params->input_gcode;

        switch_to_3d = true;

        const auto first_url = this->init_params->input_files.front();
        if (this->init_params->input_files.size() == 1 && is_supported_open_protocol(first_url)) {
            start_download(first_url);
            m_open_method = "url";
        } else {
            if (this->init_params->input_gcode) {
                mainframe->select_tab(TAB_ID_PREPARE);
                plater_->select_view_3D("3D");
                this->plater()->load_gcode(from_u8(this->init_params->input_files.front()));
                m_open_method = "gcode";
            } else {
                mainframe->select_tab(TAB_ID_PREPARE);
                plater_->select_view_3D("3D");
                wxArrayString input_files;
                for (auto& file : this->init_params->input_files) {
                    input_files.push_back(wxString::FromUTF8(file));
                }
                this->plater()->set_project_filename(_L("Untitled"));
                this->plater()->load_files(input_files);
                try {
                    if (!input_files.empty()) {
                        std::string           file_path = input_files.front().ToStdString();
                        std::filesystem::path path(file_path);
                        m_open_method = "file_" + path.extension().string();
                    }
                } catch (...) {
                    BOOST_LOG_TRIVIAL(error) << __FUNCTION__ << ", file path exception!";
                    m_open_method = "file";
                }
            }
        }
    }

//#if BBL_HAS_FIRST_PAGE
    bool slow_bootup = false;
    if (app_config->get("slow_bootup") == "true") {
        slow_bootup = true;
        BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << ", slow bootup, won't render gl here.";
    }
    // Starting on Home, the GL resources load at idle so Home paints first and Prepare is never
    // shown.
    const bool gl_at_idle = !starts_on_prepare() && is_editor();
    if (!switch_to_3d && gl_at_idle) {
        plater_->select_view_3D("3D");
    } else if (!switch_to_3d) {
        BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << ", begin load_gl_resources";
#ifndef __linux__
        mainframe->Freeze();
#endif
        plater_->canvas3D()->enable_render(false);
        mainframe->select_prepare_for_gl_init();
        plater_->select_view_3D("3D");
        //BBS init the opengl resource here
        if (!plater_->canvas3D()->get_wxglcanvas()->IsShownOnScreen() ||
            !plater_->canvas3D()->make_current_for_postinit()) {
            BOOST_LOG_TRIVIAL(warning) << __FUNCTION__ << ": glcontext not ready, postpone init";
            plater_->canvas3D()->enable_render(true);
            plater_->canvas3D()->set_as_dirty();
#ifdef __linux__
            // Wayland/EGL may not have committed the GL surface yet; ask the
            // idle loop to retry post_init when the canvas is actually mapped.
            // Without this, GL function pointers stay null and the first
            // Preview focus crashes in Camera::apply_viewport.
            m_post_initialized = false;
            return;
#endif
        } else {
            Size canvas_size = plater_->canvas3D()->get_canvas_size();
            wxGetApp().imgui()->set_display_size(static_cast<float>(canvas_size.get_width()), static_cast<float>(canvas_size.get_height()));
            BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << ", start to init opengl";
            wxGetApp().init_opengl();

            BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << ", finished init opengl";
            plater_->canvas3D()->init();

            BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << ", finished init canvas3D";
            wxGetApp().imgui()->new_frame();

            BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << ", finished init imgui frame";
            plater_->canvas3D()->enable_render(true);

            if (!slow_bootup) {
                BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << ", start to render a first frame for test";
                plater_->canvas3D()->render(false);
                BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << ", finished rendering a first frame for test";
            }
        }
        if (starts_on_prepare())
            mainframe->select_tab(TAB_ID_PREPARE);
#ifndef __linux__
        mainframe->Thaw();
#endif
        BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << ", end load_gl_resources";
    }

    plater_->trigger_restore_project(1);
    //#endif
    mainframe->prebuild_pages_when_idle();

    //BBS: remove GCodeViewer as seperate APP logic
    /*if (this->init_params->start_as_gcodeviewer) {
        if (! this->init_params->input_files.empty())
            this->plater()->load_gcode(wxString::FromUTF8(this->init_params->input_files[0].c_str()));
    }
    else
    {
        if (! this->init_params->preset_substitutions.empty())
            show_substitutions_info(this->init_params->preset_substitutions);

#if 0
        // Load the cummulative config over the currently active profiles.
        //FIXME if multiple configs are loaded, only the last one will have an effect.
        // We need to decide what to do about loading of separate presets (just print preset, just filament preset etc).
        // As of now only the full configs are supported here.
        if (!m_print_config.empty())
            this->gui->mainframe->load_config(m_print_config);
#endif
        if (! this->init_params->load_configs.empty())
            // Load the last config to give it a name at the UI. The name of the preset may be later
            // changed by loading an AMF or 3MF.
            //FIXME this is not strictly correct, as one may pass a print/filament/printer profile here instead of a full config.
            this->mainframe->load_config_file(this->init_params->load_configs.back());
        // If loading a 3MF file, the config is loaded from the last one.
        if (!this->init_params->input_files.empty()) {
            const std::vector<size_t> res = this->plater()->load_files(this->init_params->input_files);
            if (!res.empty() && this->init_params->input_files.size() == 1) {
                // Update application titlebar when opening a project file
                const std::string& filename = this->init_params->input_files.front();
                //BBS: remove amf logic as project
                if (boost::algorithm::iends_with(filename, ".3mf"))
                    this->plater()->set_project_filename(filename);
            }
        }
        if (! this->init_params->extra_config.empty())
            this->mainframe->load_config(this->init_params->extra_config);
    }*/

    // BBS: to be checked
#if 1
    // show "Did you know" notification
    if (app_config->get("show_hints") == "true" && !is_gcode_viewer()) {
        plater_->get_notification_manager()->push_hint_notification(false);
    }
#endif

    hms_query = new HMSQuery();

    m_show_gcode_window = app_config->get_bool("show_gcode_window");
    if (m_networking_need_update) {
        show_network_plugin_download_dialog(false);
    }

    // Start preset sync after project opened, otherwise we could have preset change during project opening which could cause crash 
    if (app_config->get("sync_user_preset") == "true") {
        // BBS loading user preset
        // Always async, not such startup step
        // BOOST_LOG_TRIVIAL(info) << "Loading user presets...";
        // scrn->SetText(_L("Loading user presets..."));
        if (m_agent) {
            start_sync_user_preset();
        }
        BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << " sync_user_preset: true";
    } else {
        BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << " sync_user_preset: false";
    }

    // The extra CallAfter() is needed because of Mac, where this is the only way
    // to popup a modal dialog on start without screwing combo boxes.
    // This is ugly but I honestly found no better way to do it.
    // Neither wxShowEvent nor wxWindowCreateEvent work reliably.
    if (this->preset_updater) { // G-Code Viewer does not initialize preset_updater.
        CallAfter([this] {
            wxString smoke;
            if (wxGetEnv("ENTROPY_WORKSPACE_GUI_SMOKE", &smoke) && smoke == "1")
                return; // isolated GUI integration fixture: no setup/cloud dialogs
            bool cw_showed = this->config_wizard_startup();

            if (!app_config->get_stealth_mode()) {
                std::string http_url = get_http_url(app_config->get_country_code());
                std::string language = GUI::into_u8(current_language_code());
                std::string network_ver = Slic3r::NetworkAgent::get_version();
                bool        sys_preset  = app_config->get("sync_system_preset") == "true";
                this->preset_updater->sync(http_url, language, network_ver, sys_preset ? preset_bundle : nullptr);
            }

            this->check_new_version_sf();
            if (!cw_showed)
                this->check_legacy_user_filament_presets(false);
            const auto cloud_provider = get_printer_cloud_provider();
            if (is_user_login(cloud_provider) && !app_config->get_stealth_mode()) {
              // this->check_privacy_version(0);
              request_user_handle(0, cloud_provider);
            }
        });
    }

    // Orca: notify users upgrading from a pre-2.4.0 version that profile syncing
    // moved from Bambu Cloud to Orca Cloud.
    if (is_editor() && m_last_config_version && m_last_config_version->valid()
        && *m_last_config_version < Semver(2, 4, 0)) {
        CallAfter([] {
            const wxString wiki_url = "https://www.orcaslicer.com/wiki/user_profiles/user_profiles.html#profiles-missing-after-updating-from-bambu-cloud";
            MessageDialog dlg(nullptr,
                _L("Since version 2.4.0, OrcaSlicer syncs user profiles through Orca Cloud instead of Bambu Cloud.\n\n"
                   "To migrate your existing profiles, log in to Orca Cloud and they will be transferred automatically. "
                   "To learn more about how OrcaSlicer stores and syncs your profiles, or to migrate your presets manually, check out our wiki.\n\n"
                   "If you did not use Bambu Cloud to sync profiles, this change does not affect you and you can safely ignore this message."),
                _L("Profile syncing change"),
                wxOK,
                "",
                _L("Learn more"),
                [wiki_url](const wxString &) { wxLaunchDefaultBrowser(wiki_url); });
            // Hack: the "Learn more" link renders the message in a wxHtmlWindow whose
            // height is underestimated for multi-paragraph text, leaving a scrollbar.
            // The html sits in a proportion-1 sizer chain, so grow the dialog (never
            // shrink it below its content width) to give the text enough room.
            const wxSize sz = dlg.GetSize();
            dlg.SetSize(std::max(sz.x, dlg.FromDIP(280)), std::max(sz.y, dlg.FromDIP(200)));
            dlg.CenterOnParent();
            dlg.ShowModal();
        });
    }

    if(!m_networking_need_update && m_agent) {
        m_agent->set_on_ssdp_msg_fn(
            [this](std::string json_str) {
                if (!is_closing() && m_device_manager)
                    m_device_manager->on_machine_alive(json_str);
            }
        );
        m_agent->set_on_http_error_fn([this](CloudEvent event, unsigned int status, std::string body) {
            this->handle_http_error(status, body, event.provider);
        });
        m_agent->start_discovery(true, false);
    }

    //update the plugin tips
    CallAfter([this] {
            mainframe->refresh_plugin_tips();
        });

    // remove old log files over LOG_FILES_MAX_NUM
    std::string log_addr = data_dir();
    if (!log_addr.empty()) {
        auto log_folder = boost::filesystem::path(log_addr) / "log";
        if (boost::filesystem::exists(log_folder)) {
           std::vector<std::pair<time_t, std::string>> files_vec;
           for (auto& it : boost::filesystem::directory_iterator(log_folder)) {
               auto temp_path = it.path();
               try {
                   if (it.status().type() == boost::filesystem::regular_file) {
                       std::time_t lw_t = boost::filesystem::last_write_time(temp_path) ;
                       files_vec.push_back({ lw_t, temp_path.filename().string() });
                   }
               } catch (const std::exception &) {
               }
           }
           std::sort(files_vec.begin(), files_vec.end(), [](
               std::pair<time_t, std::string> &a, std::pair<time_t, std::string> &b) {
               return a.first > b.first;
           });

           while (files_vec.size() > LOG_FILES_MAX_NUM) {
               auto full_path = log_folder / boost::filesystem::path(files_vec[files_vec.size() - 1].second);
               BOOST_LOG_TRIVIAL(info) << "delete log file over " << LOG_FILES_MAX_NUM << ", filename: "<< files_vec[files_vec.size() - 1].second;
               try {
                   boost::filesystem::remove(full_path);
               }
               catch (const std::exception& ex) {
                   BOOST_LOG_TRIVIAL(error) << "failed to delete log file: "<< files_vec[files_vec.size() - 1].second << ". Error: " << ex.what();
               }
               files_vec.pop_back();
           }
        }
    }
    if (m_startup_cloud_report)
        std::exchange(m_startup_cloud_report, nullptr)();

    BOOST_LOG_TRIVIAL(info) << "finished post_init";
#ifdef _WIN32
    // Opt-in Windows integration smoke test. This dispatches the SAME wx button
    // events as a real click, allowing the window and OpenGL event loop to run
    // between transitions. Never enabled during ordinary application startup.
    wxString workspace_smoke;
    if (is_editor() && wxGetEnv("ENTROPY_WORKSPACE_GUI_SMOKE", &workspace_smoke) && workspace_smoke == "1") {
        mainframe->select_prepare_for_gl_init();
        plater_->select_view_3D("3D");
        mainframe->Show(true);
        mainframe->Layout();
        BOOST_LOG_TRIVIAL(info) << "Workspace smoke: waiting for visible Prepare canvas";
        auto* timer = new wxTimer(mainframe);
        auto count = std::make_shared<int>(0);
        auto wait_count = std::make_shared<int>(0);
        auto expected = std::make_shared<PrinterTechnology>(plater_->printer_technology());
        auto two_plates = std::make_shared<bool>(false);
        auto model_wait_ticks = std::make_shared<int>(0);
        auto raster_ready_ticks = std::make_shared<int>(0);
        auto repair_stage = std::make_shared<int>(0);
        auto repair_stamp = std::make_shared<size_t>(0);
        auto repair_before = std::make_shared<size_t>(0);
        auto lattice_volume_before=std::make_shared<double>(0.);
        auto lattice_area_before=std::make_shared<double>(0.);
        auto repair_points = std::make_shared<sla::SupportPoints>();
        auto original_drain_edit = std::make_shared<sla::DrainHoles>();
        auto tilted_taper_before=std::make_shared<sla::DrainHoles>();
        // The actual STL fixture is a tetrahedron, not a box. Retain the
        // selected original facet's local normal as independent ground truth.
        auto drain_surface_outward=std::make_shared<Vec3d>(Vec3d::Zero());
        auto through_depth = std::make_shared<double>(0.);
        auto face_pose_before=std::make_shared<Transform3d>(Transform3d::Identity());
        auto individual_brace_axis=std::make_shared<std::optional<sla::CrossbraceAxisKey>>();
        auto sl1_preview_bytes=std::make_shared<std::vector<std::vector<uint8_t>>>();
        auto repair_object_id = std::make_shared<size_t>(0);
        auto dependency_original=std::make_shared<std::string>();
        auto dependency_expected=std::make_shared<std::string>();
        auto dependency_old_axis=std::make_shared<std::optional<sla::CrossbraceAxisKey>>();
        auto dependency_new_axis=std::make_shared<std::optional<sla::CrossbraceAxisKey>>();
        if (*expected != ptSLA) {
            BOOST_LOG_TRIVIAL(error) << "Workspace smoke: FAIL expected SLA at first GUI initialization";
            delete timer;
            return;
        }
        mainframe->Bind(wxEVT_TIMER, [this, timer, count, expected, wait_count, two_plates, model_wait_ticks, raster_ready_ticks, repair_stage, repair_stamp, repair_before, lattice_volume_before, lattice_area_before, repair_points, repair_object_id, original_drain_edit, tilted_taper_before, drain_surface_outward, through_depth, individual_brace_axis, sl1_preview_bytes, face_pose_before, dependency_original, dependency_expected, dependency_old_axis, dependency_new_axis](wxTimerEvent&) {
            if (!plater_ || !mainframe)
                return;
            auto* canvas = plater_->canvas3D();
            if (!canvas->is_initialized()) {
                const bool shown = canvas->get_wxglcanvas()->IsShownOnScreen();
                if ((*wait_count)++ % 5 == 0)
                    BOOST_LOG_TRIVIAL(info) << "Workspace smoke: GL wait; canvas shown=" << shown;
                if (shown) {
                    // The initial context can be created after the window maps.
                    // Use the normal render entry point, which initializes GL.
                    canvas->enable_render(true);
                    canvas->render(true);
                }
                if (!canvas->is_initialized()) return;
            }
            if (plater_->printer_technology() != *expected ||
                preset_bundle->printers.get_edited_preset().printer_technology() != *expected) {
                BOOST_LOG_TRIVIAL(error) << "Workspace smoke: FAIL technology mismatch";
                timer->Stop();
                return;
            }
            if (*count == 4) {
                if (!*two_plates) {
                    BOOST_LOG_TRIVIAL(error) << "Workspace smoke: FAIL two-plate fixture not exercised";
                    timer->Stop();
                    return;
                }
                if (*repair_stage > 0) {
                    try {
                        if (plater_->background_process().running() || plater_->is_background_process_update_scheduled()) return;
                        auto find_object = [&]() -> ModelObject* {
                            for (auto* object : plater_->model().objects)
                                if (object->id().id == *repair_object_id) return object;
                            return nullptr;
                        };
                        if (*repair_stage == 20) {
                            if (!plater_->is_view3D_shown()) return;
                            if (!plater_->can_undo()) throw std::runtime_error("Island repair is not undoable in Prepare");
                            *repair_stage = 3;
                            plater_->undo();
                            return;
                        }
                        if (*repair_stage == 3) {
                            auto* object = find_object();
                            if (!object || object->sla_support_points != *repair_points ||
                                object->sla_points_status != sla::PointsStatus::UserModified)
                                throw std::runtime_error("Undo did not restore the original SLA contacts and radii");
                            BOOST_LOG_TRIVIAL(info) << "Workspace smoke: support repair undo restored original contacts";
                            mainframe->select_tab(TAB_ID_PREPARE);
                            plater_->select_view_3D("3D");
                            plater_->select_all();
                            plater_->reslice_SLA_supports(*object);
                            *repair_stage = 4;
                            return;
                        }
                        if (*repair_stage == 4 || *repair_stage == 7 || *repair_stage == 10 || *repair_stage == 13 || *repair_stage == 35 || *repair_stage==48 || *repair_stage==260) {
                            const int mode = *repair_stage == 4 ? 1 : *repair_stage == 7 ? 3 : *repair_stage == 10 ? 4 : *repair_stage==13 ? 5 : *repair_stage==35 ? 6 : *repair_stage==48 ? 7 : 8;
                            auto* object = find_object();
                            auto* view = plater_->get_view3D_canvas3D();
                            const auto* po = object ? plater_->sla_print().get_print_object_by_model_object_id(object->id()) : nullptr;
                            if (!object || !view || !po || !po->is_step_done(slaposSupportPoints)) return;
                            const Transform3d brush_to_print=po->trafo();
                            if(mode>=7)*repair_stamp=po->step_state_with_timestamp(slaposSupportPoints).timestamp;
                            if (!plater_->is_view3D_shown()) throw std::runtime_error("Brush Prepare view not visible");
                            auto* brush = wxWindow::FindWindowByName("entropy-sla-support-brush", mainframe);
                            if (brush) brush->UpdateWindowUI();
                            if (!brush || !brush->IsEnabled()) throw std::runtime_error("Support brush control unavailable");
                            plater_->select_all();
                            view->select_view("top");
                            view->zoom_to_selection();
                            // Dismiss the previous operation's transient toast before the next
                            // simulated user gesture; it must not cover the target surface.
                            if (auto* notifications = plater_->get_notification_manager())
                                notifications->remove_notification_of_type(NotificationType::CustomNotification);
                            view->enable_render(true);
                            view->render(false);
                            const GLVolume* volume = nullptr;
                            for (const auto* v : view->get_volumes().volumes)
                                if (v && v->object_idx() == 0 && v->instance_idx() == 0 &&
                                    v->volume_idx() >= 0 && v->is_active && !v->disabled && !v->is_modifier) { volume = v; break; }
                            if (!volume) throw std::runtime_error("Brush fixture has no visible model volume");
                            Transform3d scene = volume->get_instance_transformation().get_matrix();
                            scene.translation().z() += volume->get_sla_shift_z();
                            const TriangleMesh mesh = object->raw_mesh();
                            double largest = 0.;
                            std::vector<Vec3d> samples;
                            for (const auto& face : mesh.its.indices) {
                                const Vec3d a = mesh.its.vertices[face[0]].cast<double>();
                                const Vec3d b = mesh.its.vertices[face[1]].cast<double>();
                                const Vec3d c = mesh.its.vertices[face[2]].cast<double>();
                                const double area = (b-a).cross(c-a).z();
                                if (area > largest) {
                                    largest = area;
                                    if (mode == 1)
                                        samples = {scene*(0.48*a+0.26*b+0.26*c), scene*(0.25*a+0.49*b+0.26*c)};
                                    else if (mode >= 5)
                                        samples = {scene*((a+b+c)/3.)};
                                    else
                                        samples = {scene*(0.64*a+0.18*b+0.18*c),
                                            scene*(0.18*a+0.64*b+0.18*c), scene*(0.18*a+0.18*b+0.64*c)};
                                }
                            }
                            if (samples.size() != (mode == 1 ? 2u : mode >= 5 ? 1u : 3u)) throw std::runtime_error("No top-facing surface for real viewport brush stroke");
                            const auto screen = CameraUtils::project(plater_->get_camera(), samples);
                            if (screen.size() != samples.size()) throw std::runtime_error("Could not project the brush fixture");
                            view->configure_sla_support_brush(mode, 1.0, 0.9);
                            auto send_mouse = [&](wxEventType type, const Point& position, bool down) {
                                wxMouseEvent mouse(type);
                                mouse.SetEventObject(view->get_wxglcanvas());
                                mouse.SetX(int(position.x())); mouse.SetY(int(position.y()));
                                mouse.SetControlDown(true); mouse.SetAltDown(true);
                                mouse.SetLeftDown(down);
                                view->get_wxglcanvas()->GetEventHandler()->ProcessEvent(mouse);
                            };
                            // A real pointer approaches the target before pressing; render that
                            // motion so ImGui ownership is not stale from the prior gesture.
                            send_mouse(wxEVT_MOTION, screen.front(), false);
                            view->render(false);
                            BOOST_LOG_TRIVIAL(info) << "Workspace smoke: brush gesture mode=" << mode
                                << ", start=" << screen.front().x() << "," << screen.front().y()
                                << ", points before=" << object->sla_support_points.size();
                            send_mouse(wxEVT_LEFT_DOWN, screen[0], true);
                            if (!view->get_wxglcanvas()->HasCapture())
                                throw std::runtime_error("Real SLA brush did not acquire mouse capture in mode " + std::to_string(mode));
                            for (size_t i = 1; i < screen.size(); ++i) send_mouse(wxEVT_MOTION, screen[i], true);
                            if (mode == 3 || mode == 4) send_mouse(wxEVT_MOTION, screen.front(), true);
                            if (!view->get_wxglcanvas()->HasCapture())
                                throw std::runtime_error("Real SLA brush lost mouse capture in mode " + std::to_string(mode));
                            if (object->sla_support_points != *repair_points)
                                throw std::runtime_error("Brush committed before mouse release");
                            send_mouse(wxEVT_LEFT_UP, mode == 1 ? screen.back() : screen.front(), false);
                            if (object->sla_support_points.size() < repair_points->size() + 2 ||
                                !std::equal(repair_points->begin(), repair_points->end(), object->sla_support_points.begin()) ||
                                std::abs(object->sla_support_points.back().head_front_radius - 0.45f) > 1e-5f)
                                throw std::runtime_error("Real brush stroke did not add contacts or preserve existing diameters in mode "
                                    + std::to_string(mode) + ", actual points=" + std::to_string(object->sla_support_points.size())
                                    + ", original points=" + std::to_string(repair_points->size()));
                            if (mode == 1)
                                BOOST_LOG_TRIVIAL(info) << "Workspace smoke: real SLA brush mouse stroke applied, points=" << object->sla_support_points.size();
                            else if (mode == 5)
                                BOOST_LOG_TRIVIAL(info) << "Workspace smoke: real SLA coplanar facet click added points=" << object->sla_support_points.size();
                            else if(mode==6 || mode==7 || mode==8) {
                                const sla::IndexedMesh surface(mesh);
                                bool left=false,right=false;
                                const auto mesh_box=mesh.bounding_box();
                                const double ridge_x=(mesh_box.min.x()+mesh_box.max.x())*.5;
                                for(size_t k=repair_points->size();k<object->sla_support_points.size();++k) {
                                    const auto& p=object->sla_support_points[k];
                                    if(surface.squared_distance(p.pos.cast<double>())>1e-6)
                                        throw std::runtime_error("Actual topology brush placed a point off original mesh");
                                    if(mode>=7) {
                                        const double expected_z=mesh_box.max.z()-.25*std::abs(double(p.pos.x())-ridge_x);
                                        if(std::abs(p.pos.z()-expected_z)>1.e-4)
                                            throw std::runtime_error("Curved topology brush crossed the roof crease into a wall");
                                        left|=p.pos.x()<ridge_x-1.;right|=p.pos.x()>ridge_x+1.;
                                    }
                                    for(size_t j=0;j<k;++j) {
                                        const auto& q=object->sla_support_points[j];
                                        if(((brush_to_print*p.pos.cast<double>())-(brush_to_print*q.pos.cast<double>())).norm()<.999)
                                            throw std::runtime_error("Actual topology brush violated physical spacing");
                                    }
                                }
                                if(mode>=7) {
                                    if(!left || !right)throw std::runtime_error("Real curved patch did not cross the smooth roof ridge");
                                    if(mode==7)BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: real SLA curved mesh patch click crossed ridge, points="<<object->sla_support_points.size();
                                    else BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: real SLA smooth wrap selected full connected roof without crossing sharp walls, points="<<object->sla_support_points.size();
                                } else BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: real SLA connected mesh plane click added points="<<object->sla_support_points.size();
                            }
                            else
                                BOOST_LOG_TRIVIAL(info) << "Workspace smoke: real SLA lasso mode=" << mode << " added points=" << object->sla_support_points.size();
                            view->configure_sla_support_brush(0, 1., 0.9);
                            ++*repair_stage;
                            return;
                        }
                        if (*repair_stage == 5 || *repair_stage == 8 || *repair_stage == 11 || *repair_stage == 14 || *repair_stage == 36 || *repair_stage==49 || *repair_stage==261) {
                            if(*repair_stage==49 || *repair_stage==261) {
                                auto* object=find_object();
                                const auto* printed=object?plater_->sla_print().get_print_object_by_model_object_id(object->id()):nullptr;
                                if(!object || !printed || !printed->is_step_done(slaposSupportPoints) ||
                                    printed->step_state_with_timestamp(slaposSupportPoints).timestamp==*repair_stamp)return;
                                if(printed->get_support_points().size()!=object->sla_support_points.size())
                                    throw std::runtime_error("Curved patch native support points did not regenerate");
                            }
                            if (!plater_->can_undo()) throw std::runtime_error("Support brush stroke not undoable");
                            ++*repair_stage;
                            plater_->undo();
                            return;
                        }
                        if (*repair_stage == 6 || *repair_stage == 9 || *repair_stage == 12 || *repair_stage == 15 || *repair_stage == 37 || *repair_stage==50 || *repair_stage==262) {
                            auto* object = find_object();
                            if (!object || object->sla_support_points != *repair_points)
                                throw std::runtime_error("Brush did not restore all original contacts with one undo");
                            if(*repair_stage==50) {
                                BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: one undo restored original curved patch contact set";
                                *repair_stage=260;plater_->reslice_SLA_supports(*object);return;
                            }
                            if(*repair_stage==262) {
                                BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: one undo restored original smooth wrap contact set";
                                // Real full LCD slice with a deliberately offset
                                // support and pad, not just an inspection ZIP.
                                const auto bb=object->raw_mesh().bounding_box();
                                const auto c=(bb.min+bb.max)*.5;
                                *repair_points={sla::SupportPoint(Vec3f(float(c.x()-2.),float(c.y()+1.),float(bb.min.z())),.4f,false)};
                                object->replace_sla_support_points(*repair_points);
                                object->config.set_key_value("pad_enable",new ConfigOptionBool(true));
                                object->config.set_key_value("pad_around_object",new ConfigOptionBool(false));
                                object->config.set_key_value("support_object_elevation",new ConfigOptionFloat(5.));
                                *repair_stamp=plater_->sla_print().step_state_with_timestamp(slapsRasterize).timestamp;
                                *repair_stage=51;plater_->reslice();mainframe->select_tab(TAB_ID_PREVIEW);return;
                            }
                            if (*repair_stage == 6)
                                BOOST_LOG_TRIVIAL(info) << "Workspace smoke: one undo restored original brush contact set";
                            else if (*repair_stage == 15)
                                BOOST_LOG_TRIVIAL(info) << "Workspace smoke: one undo restored original coplanar contact set";
                            else if(*repair_stage==37)
                                BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: one undo restored original mesh plane contact set";
                            else
                                BOOST_LOG_TRIVIAL(info) << "Workspace smoke: one undo restored original lasso contact set, phase=" << *repair_stage;
                            *repair_stage=*repair_stage==15?35:*repair_stage==37?16:*repair_stage+1;
                            plater_->reslice_SLA_supports(*object);
                            return;
                        }
                        if(*repair_stage==51) {
                            auto& print=plater_->sla_print();
                            if(!print.exposure_stack_ready() || print.step_state_with_timestamp(slapsRasterize).timestamp==*repair_stamp)return;
                            auto* object=find_object();
                            const auto* printed=object?print.get_print_object_by_model_object_id(object->id()):nullptr;
                            if(!object || !printed || printed->support_mesh().empty() || printed->pad_mesh().empty())
                                throw std::runtime_error("Native SL1 GUI fixture lacks actual supports or pad");
                            const size_t layers=print.print_layers().size();
                            if(!layers)throw std::runtime_error("Native SL1 exposure stack is empty");
                            if(!plater_->focus_sla_preview_layer(layers/2)) {
                                // Selecting the real Preview tab can itself
                                // schedule slicing. Wait for the new actual
                                // raster, never accept a stale preview.
                                if(plater_->background_process().running() ||
                                    plater_->is_background_process_update_scheduled() || !print.exposure_stack_ready())return;
                                throw std::runtime_error("Native SL1 preview unavailable after actual refresh");
                            }
                            if(!plater_->is_preview_shown())
                                throw std::runtime_error("Native SL1 preview panel did not activate");
                            const auto collision=print.plate_collision_report();
                            if(collision.limited||collision.unavailable_geometry||collision.invalid_components||
                               collision.instances!=1||collision.model_components!=1||collision.support_components!=1||
                               collision.pad_components!=1||collision.component_pairs||collision.checked_pairs)
                                throw std::runtime_error("Actual native print geometry component screening failed to exclude same-instance connections");
                            const auto exact_choices=print.plate_exact_components();
                            if(exact_choices.size()!=3||exact_choices[0].kind!=0||exact_choices[2].kind!=2)
                                throw std::runtime_error("Actual exact overlap fixture components missing");
                            const auto exact=print.plate_exact_overlap(0,2);
                            const auto exact_union=print.plate_exact_overlap(0,1,true);
                            const auto exact_batch=print.plate_exact_collision_report(true);
                            if(exact_batch.components!=3||exact_batch.cross_instance_pairs||exact_batch.exact_attempts||exact_batch.unverified_pairs||exact_batch.unchecked_pairs)
                                throw std::runtime_error("Actual exact plate review incorrectly included same-instance contacts");
                            const auto internal=print.support_overlap_report();
                            size_t expected_pairs=0;
                            for(const auto& actual_layer:print.print_layers())for(const auto& wrapper:actual_layer.slices()){
                                const auto& record=wrapper.get();
                                if(!record.get_slice(soModel).empty()&&!record.get_slice(soSupport).empty())
                                    expected_pairs+=record.print_obj()->instances().size();
                            }
                            if(internal.checked_layers!=layers||internal.invalid||internal.limited||internal.instance_layer_pairs!=expected_pairs){
                                BOOST_LOG_TRIVIAL(error)<<"Actual model/support overlap report detail: checked="<<internal.checked_layers<<"/"<<layers<<", invalid="<<internal.invalid<<", limited="<<internal.limited<<", pairs="<<internal.instance_layer_pairs<<"/"<<expected_pairs;
                                throw std::runtime_error("Actual model/support overlap report unavailable");
                            }
                            const auto connections=print.layer_contact_report(1.);
                            if(connections.checked_layers!=layers||connections.weak_regions==0||!connections.worst_layer)
                                throw std::runtime_error("Actual native layer contact fixture did not expose a weak connection");
                            auto* report_button=wxWindow::FindWindowByName("entropy-sla-print-report",mainframe);
                            if(report_button)report_button->UpdateWindowUI();
                            if(!report_button||!report_button->IsEnabled())throw std::runtime_error("Plate collision review entry unavailable");
                            timer->Stop();
                            auto checked=std::make_shared<bool>(false);
                            CallAfter([checked,connections,internal,exact,exact_union,exact_batch]{
                                auto* dialog=dynamic_cast<wxDialog*>(wxWindow::FindWindowByName("entropy-sla-print-report-dialog"));
                                if(!dialog)return;
                                auto* action=wxWindow::FindWindowByName("entropy-sla-plate-collision",dialog);
                                auto* detail=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-print-report-detail",dialog));
                                if(action&&action->IsEnabled()&&detail) {
                                    wxCommandEvent press(wxEVT_BUTTON,action->GetId());press.SetEventObject(action);
                                    action->GetEventHandler()->ProcessEvent(press);
                                    const auto text=detail->GetValue();
                                    *checked=text.Contains(_L("Reviewed printable instances")+": 1")&&
                                        text.Contains(_L("Model components")+": 1")&&text.Contains(_L("Support components")+": 1")&&
                                        text.Contains(_L("Pad components")+": 1")&&text.Contains(_L("Component pairs considered")+": 0")&&
                                        text.Contains(_L("Flagged component pairs")+": 0");
                                    auto* overlap=wxWindow::FindWindowByName("entropy-sla-layer-overlap",dialog);
                                    auto* peak=wxWindow::FindWindowByName("entropy-sla-overlap-peak",dialog);
                                    if(*checked&&overlap&&overlap->IsEnabled()&&peak) {
                                        wxCommandEvent press(wxEVT_BUTTON,overlap->GetId());press.SetEventObject(overlap);
                                        overlap->GetEventHandler()->ProcessEvent(press);
                                        const auto result=detail->GetValue();
                                        *checked=result.Contains(_L("Layers with positive overlap")+": 0") &&
                                            result.Contains(_L("Layer-integrated overlap volume")+": 0.000 mm³") &&!peak->IsEnabled();
                                    }else *checked=false;
                                    auto* own=wxWindow::FindWindowByName("entropy-sla-inner-overlap",dialog);
                                    auto* own_peak=wxWindow::FindWindowByName("entropy-sla-inner-overlap-peak",dialog);
                                    if(*checked&&own&&own_peak){
                                        wxCommandEvent press(wxEVT_BUTTON,own->GetId());press.SetEventObject(own);own->GetEventHandler()->ProcessEvent(press);
                                        const auto text=detail->GetValue();
                                        *checked=text.Contains(_L("Same-instance overlap layers checked")+wxString::Format(": %llu",static_cast<unsigned long long>(internal.checked_layers)))&&
                                            text.Contains(_L("Positive model/support pairs")+wxString::Format(": %llu",static_cast<unsigned long long>(internal.positive_pairs)))&&
                                            text.Contains(_L("Model/support layer-integrated overlap")+wxString::Format(": %.3f mm³",internal.overlap_volume_mm3))&&
                                            own_peak->IsEnabled()==(internal.peak_layer>0);
                                    }else *checked=false;
                                    auto* exact_first=dynamic_cast<wxChoice*>(wxWindow::FindWindowByName("entropy-sla-exact-first",dialog));
                                    auto* exact_second=dynamic_cast<wxChoice*>(wxWindow::FindWindowByName("entropy-sla-exact-second",dialog));
                                    auto* exact_action=wxWindow::FindWindowByName("entropy-sla-exact-overlap",dialog);
                                    if(*checked&&exact_first&&exact_second&&exact_action&&exact_first->GetCount()==3&&exact_second->GetCount()==3){
                                        exact_first->SetSelection(0);exact_second->SetSelection(2);
                                        wxCommandEvent press(wxEVT_BUTTON,exact_action->GetId());press.SetEventObject(exact_action);exact_action->GetEventHandler()->ProcessEvent(press);
                                        const auto text=detail->GetValue();
                                        if(exact.limited)*checked=text.Contains(_L("Selected meshes exceed the exact overlap work limit."));
                                        else if(!exact.valid)*checked=text.Contains(_L("Exact overlap not verified. One or both meshes are invalid, open, self-intersecting, or the Boolean result was not verified."))&&
                                            !text.Contains(_L("Validated solid intersection volume"));
                                        else *checked=text.Contains(_L("Validated solid intersection volume")+wxString::Format(": %.4f mm³",exact.overlap_volume_mm3));
                                    }else *checked=false;
                                    auto* union_check=dynamic_cast<wxCheckBox*>(wxWindow::FindWindowByName("entropy-sla-exact-union",dialog));
                                    if(*checked&&union_check&&union_check->IsEnabled()&&exact_first&&exact_second&&exact_action){
                                        exact_second->SetSelection(1);union_check->SetValue(true);
                                        wxCommandEvent press(wxEVT_BUTTON,exact_action->GetId());press.SetEventObject(exact_action);exact_action->GetEventHandler()->ProcessEvent(press);
                                        const auto text=detail->GetValue();
                                        if(exact_union.shell_union_attempted){
                                            *checked=text.Contains(_L("Separate shell normalization attempted")+wxString::Format(": %llu / %llu",
                                                static_cast<unsigned long long>(exact_union.first_shells),static_cast<unsigned long long>(exact_union.second_shells)))&&
                                                text.Contains(exact_union.shell_union_applied?_L("Verified shell union used for the intersection"):_L("Shell union did not produce a verified intersection"));
                                        }
                                        if(exact_union.valid)*checked=*checked&&text.Contains(_L("Validated solid intersection volume")+wxString::Format(": %.4f mm³",exact_union.overlap_volume_mm3));
                                        else *checked=*checked&&!text.Contains(_L("Validated solid intersection volume"));
                                    }else *checked=false;
                                    auto* exact_all=wxWindow::FindWindowByName("entropy-sla-exact-all",dialog);
                                    if(*checked&&exact_all&&exact_all->IsEnabled()){
                                        wxCommandEvent press(wxEVT_BUTTON,exact_all->GetId());press.SetEventObject(exact_all);exact_all->GetEventHandler()->ProcessEvent(press);
                                        const auto text=detail->GetValue();
                                        *checked=text.Contains(_L("Cross-instance exact solid overlap review"))&&
                                            text.Contains(_L("Cross-instance component pairs")+wxString::Format(": %llu",static_cast<unsigned long long>(exact_batch.cross_instance_pairs)))&&
                                            text.Contains(_L("Exact Boolean attempts")+wxString::Format(": %llu",static_cast<unsigned long long>(exact_batch.exact_attempts)))&&
                                            text.Contains(_L("Unverified component pairs")+wxString::Format(": %llu",static_cast<unsigned long long>(exact_batch.unverified_pairs)));
                                    }else *checked=false;
                                    auto* coverage=wxWindow::FindWindowByName("entropy-sla-layer-contact-check",dialog);
                                    auto* ratio=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-contact-ratio",dialog));
                                    auto* worst=wxWindow::FindWindowByName("entropy-sla-contact-worst",dialog);
                                    if(*checked&&coverage&&ratio&&worst){
                                        ratio->SetValue("100");
                                        wxCommandEvent press(wxEVT_BUTTON,coverage->GetId());press.SetEventObject(coverage);
                                        coverage->GetEventHandler()->ProcessEvent(press);
                                        const auto result=detail->GetValue();
                                        *checked=result.Contains(_L("Contact analysis layers")+wxString::Format(": %llu",static_cast<unsigned long long>(connections.checked_layers)))&&
                                            result.Contains(_L("Weakly connected regions")+wxString::Format(": %llu",static_cast<unsigned long long>(connections.weak_regions)))&&
                                            result.Contains(_L("Fully disconnected regions")+wxString::Format(": %llu",static_cast<unsigned long long>(connections.disconnected_regions)))&&worst->IsEnabled();
                                        if(*checked){wxCommandEvent jump(wxEVT_BUTTON,worst->GetId());jump.SetEventObject(worst);worst->GetEventHandler()->ProcessEvent(jump);return;}
                                    }else *checked=false;
                                }
                                dialog->EndModal(*checked?wxID_OK:wxID_CANCEL);
                            });
                            wxCommandEvent report_click(wxEVT_BUTTON,report_button->GetId());report_click.SetEventObject(report_button);
                            report_button->GetEventHandler()->ProcessEvent(report_click);
                            if(!*checked)throw std::runtime_error("Actual plate collision review UI did not report real model/support/pad components");
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: real SLA plate geometry review presented model, support and pad, excluded own contacts";
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: actual native layer overlap dialog excluded same-instance model and supports";
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: real same-instance model support overlap review, pairs="<<internal.instance_layer_pairs<<", positive="<<internal.positive_pairs;
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: actual selected model pad exact Boolean overlap inspected, valid="<<exact.valid;
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: actual full plate exact overlap review excluded same-instance components, pairs="<<exact_batch.cross_instance_pairs;
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: actual optional closed shell overlap analysis checked, attempted="<<exact_union.shell_union_attempted<<", valid="<<exact_union.valid;
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: actual weak layer contacts classified real merged regions, weak="<<connections.weak_regions;
                            if(!plater_->render_sla_weak_contact_preview())throw std::runtime_error("Actual weak contact overlay not rendered after report jump");
                            auto* show_weak=dynamic_cast<wxCheckBox*>(wxWindow::FindWindowByName("entropy-sla-show-islands",mainframe));
                            auto* next_weak=wxWindow::FindWindowByName("entropy-sla-next-island",mainframe);
                            if(!show_weak||!show_weak->GetValue()||show_weak->GetLabel()!=_L("Show orange weak contacts")||!next_weak||!next_weak->IsEnabled())
                                throw std::runtime_error("Actual weak contact navigation controls unavailable");
                            wxCommandEvent next(wxEVT_BUTTON,next_weak->GetId());next.SetEventObject(next_weak);next_weak->GetEventHandler()->ProcessEvent(next);
                            if(!plater_->render_sla_weak_contact_preview())throw std::runtime_error("Actual weak contact layer navigation did not render");
                            show_weak->SetValue(false);wxCommandEvent hide(wxEVT_CHECKBOX,show_weak->GetId());hide.SetEventObject(show_weak);show_weak->GetEventHandler()->ProcessEvent(hide);
                            if(plater_->render_sla_weak_contact_preview())throw std::runtime_error("Hidden weak contact overlay still rendered");
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: real orange weak contact overlay rendered and navigated, hidden on request";
                            timer->Start(1800);
                            sl1_preview_bytes->clear();
                            uint64_t total_bytes=0;
                            for(size_t i=0;i<layers;++i) {
                                const auto raster=print.exposure_layer(i);
                                const auto* data=static_cast<const uint8_t*>(raster.data());
                                if(!raster.size() || !data || (total_bytes+=raster.size())>128ull*1024*1024)
                                    throw std::runtime_error("Native SL1 GUI fixture exposure bytes exceed smoke budget");
                                sl1_preview_bytes->emplace_back(data,data+raster.size());
                            }
                            auto* button=wxWindow::FindWindowByName("entropy-workspace-print",mainframe);
                            if(button)button->UpdateWindowUI();
                            if(!button || !button->IsEnabled())throw std::runtime_error("Actual SLA export button unavailable");
                            wxString model_path;
                            if(!wxGetEnv("ENTROPY_WORKSPACE_SMOKE_MODEL",&model_path))
                                throw std::runtime_error("Missing SL1 GUI fixture path");
                            const auto file=into_path(model_path).parent_path()/"workspace-native-smoke.sl1";
                            if(boost::filesystem::exists(file) || !wxSetEnv("ENTROPY_WORKSPACE_SMOKE_SL1_OUTPUT",from_path(file)))
                                throw std::runtime_error("Native SL1 GUI output path unavailable");
                            *repair_stage=52;
                            wxCommandEvent click(wxEVT_BUTTON,button->GetId());click.SetEventObject(button);
                            button->GetEventHandler()->ProcessEvent(click);
                            wxString unused;
                            if(wxGetEnv("ENTROPY_WORKSPACE_SMOKE_SL1_OUTPUT",&unused))
                                throw std::runtime_error("Actual SLA export button did not enter native file export");
                            return;
                        }
                        if(*repair_stage==52) {
                            if(plater_->is_export_gcode_scheduled())return;
                            const auto& print=plater_->sla_print();
                            wxString model_path;
                            if(!wxGetEnv("ENTROPY_WORKSPACE_SMOKE_MODEL",&model_path))
                                throw std::runtime_error("Missing SL1 GUI fixture path");
                            const auto file=into_path(model_path).parent_path()/"workspace-native-smoke.sl1";
                            if(!boost::filesystem::exists(file) || !boost::filesystem::file_size(file) || !print.exposure_stack_ready())
                                throw std::runtime_error("Actual SL1 button did not finish a native archive");
                            size_t compared=0;
                            const auto result=inspect_sl1_archive(file.string(),{},[&](size_t i,const std::vector<uint8_t>& bytes) {
                                if(i!=compared || i>=sl1_preview_bytes->size() || bytes!=(*sl1_preview_bytes)[i])
                                    throw std::runtime_error("Actual SL1 export changed original preview exposure bytes or ordering");
                                const auto current=print.exposure_layer(i);
                                if(current.size()!=bytes.size() || !std::equal(bytes.begin(),bytes.end(),static_cast<const uint8_t*>(current.data())))
                                    throw std::runtime_error("Actual SL1 export differs from completed preview");
                                ++compared;
                            });
                            const auto& cfg=print.printer_config();
                            const bool portrait=cfg.display_orientation.value==sladoPortrait;
                            auto* object=find_object();
                            const size_t expected_width=size_t(portrait?cfg.display_pixels_y.value:cfg.display_pixels_x.value);
                            const size_t expected_height=size_t(portrait?cfg.display_pixels_x.value:cfg.display_pixels_y.value);
                            const double normal=print.material_config().exposure_time.getFloat();
                            const double initial=print.material_config().initial_exposure_time.getFloat();
                            const double layer_height=print.default_object_config().layer_height.getFloat();
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: SL1 diagnostic model="<<(object!=nullptr)
                                <<", compared="<<compared<<"/"<<sl1_preview_bytes->size()
                                <<", checked="<<result.checked_layers<<", declared="<<result.expected_layers<<", canceled="<<result.canceled
                                <<", dimensions="<<result.width<<"x"<<result.height<<"/"<<expected_width<<"x"<<expected_height
                                <<", portrait="<<result.portrait<<"/"<<portrait
                                <<", mirror="<<result.mirror_x<<","<<result.mirror_y<<"/"<<cfg.display_mirror_x.value<<","<<cfg.display_mirror_y.value
                                <<", exposure="<<result.exposure_seconds<<"/"<<normal<<", initial="<<result.initial_exposure_seconds<<"/"<<initial
                                <<", layer_height="<<result.layer_height<<"/"<<layer_height
                                <<", pixels black/gray/white="<<result.black_pixels<<"/"<<result.gray_pixels<<"/"<<result.white_pixels;
                            if(!object)throw std::runtime_error("Actual SL1 export lost the selected fixture model");
                            if(compared!=sl1_preview_bytes->size() || result.checked_layers!=compared ||
                                result.canceled || result.expected_layers!=compared)
                                throw std::runtime_error("Actual SL1 export layer count differs from native slice");
                            if(result.portrait!=portrait || result.width!=expected_width || result.height!=expected_height ||
                                result.mirror_x!=cfg.display_mirror_x.value || result.mirror_y!=cfg.display_mirror_y.value)
                                throw std::runtime_error("Actual SL1 display metadata differs from native slice");
                            if(std::abs(result.exposure_seconds-normal)>1.e-6 ||
                                std::abs(result.initial_exposure_seconds-initial)>1.e-6 ||
                                std::abs(result.layer_height-layer_height)>1.e-6)
                                throw std::runtime_error("Actual SL1 exposure or layer-height metadata differs from native slice");
                            if(!result.white_pixels || !result.black_pixels)
                                throw std::runtime_error("Actual SL1 export lacks expected black or white exposure pixels");
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: actual SLA export button wrote SL1, matched preview layers="<<compared;
                            sl1_preview_bytes->clear();
                            auto* check=wxWindow::FindWindowByName("entropy-sla-archive-check",mainframe);
                            if(check)check->UpdateWindowUI();
                            if(!check || !check->IsEnabled() || !wxSetEnv("ENTROPY_WORKSPACE_SMOKE_SL1_INSPECT",from_path(file)))
                                throw std::runtime_error("Actual SL1 archive inspection button unavailable");
                            timer->Stop();
                            auto verified=std::make_shared<bool>(false);
                            CallAfter([verified,compared,result,file] {
                                auto* dialog=dynamic_cast<wxDialog*>(wxWindow::FindWindowByName("entropy-sla-archive-check-dialog"));
                                if(!dialog)return;
                                auto* detail=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-archive-check-detail",dialog));
                                if(detail)*verified=detail->GetValue().Contains(_L("Verified exposure layers")+
                                    wxString::Format(": %llu / %llu",static_cast<unsigned long long>(compared),static_cast<unsigned long long>(compared))) &&
                                    detail->GetValue().Contains(_L("Black / gray / white pixels")+
                                    wxString::Format(": %llu / %llu / %llu",static_cast<unsigned long long>(result.black_pixels),
                                        static_cast<unsigned long long>(result.gray_pixels),static_cast<unsigned long long>(result.white_pixels)));
                                try {
                                    auto* next=wxWindow::FindWindowByName("entropy-sla-archive-next-layer",dialog);
                                    auto* spin=dynamic_cast<wxSpinCtrl*>(wxWindow::FindWindowByName("entropy-sla-archive-layer-number",dialog));
                                    auto* bitmap=dynamic_cast<wxStaticBitmap*>(wxWindow::FindWindowByName("entropy-sla-archive-layer-image",dialog));
                                    auto* layer_detail=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-archive-layer-detail",dialog));
                                    auto* save=wxWindow::FindWindowByName("entropy-sla-archive-layer-save",dialog);
                                    if(!*verified || !next || !next->IsEnabled() || !spin || spin->GetValue()!=1 ||
                                        !bitmap || !layer_detail || !save)throw std::runtime_error("Actual SL1 layer controls unavailable");
                                    wxCommandEvent advance(wxEVT_BUTTON,next->GetId());advance.SetEventObject(next);
                                    next->GetEventHandler()->ProcessEvent(advance);
                                    const auto original=read_sl1_original_layer(file.string(),result,1);
                                    const auto shown=bitmap->GetBitmap().ConvertToImage();
                                    if(spin->GetValue()!=2 || !shown.IsOk() || !save->IsEnabled() ||
                                        !layer_detail->GetValue().Contains(_L("Original exposure layer")+wxString::Format(": 2 / %llu",
                                            static_cast<unsigned long long>(compared))))
                                        throw std::runtime_error("Actual SL1 layer navigation or image unavailable");
                                    const int w=shown.GetWidth(),h=shown.GetHeight();
                                    if(w<=0 || h<=0 || w>440 || h>300)
                                        throw std::runtime_error("Actual SL1 preview bounds invalid");
                                    for(int y=0;y<h;++y)for(int x=0;x<w;++x) {
                                        const size_t sx=size_t((double(x)+.5)*original.width/w);
                                        const size_t sy=size_t((double(y)+.5)*original.height/h);
                                        const auto value=original.pixels[sy*original.width+sx];
                                        if(shown.GetRed(x,y)!=value || shown.GetGreen(x,y)!=value || shown.GetBlue(x,y)!=value)
                                            throw std::runtime_error("Actual SL1 preview is not the original grayscale layer");
                                    }
                                    const auto dest=file.parent_path()/"workspace-original-layer-smoke.png";
                                    if(boost::filesystem::exists(dest) || !wxSetEnv("ENTROPY_WORKSPACE_SMOKE_SL1_LAYER_OUTPUT",from_path(dest)))
                                        throw std::runtime_error("Original SL1 layer fixture output unavailable");
                                    wxCommandEvent save_click(wxEVT_BUTTON,save->GetId());save_click.SetEventObject(save);
                                    save->GetEventHandler()->ProcessEvent(save_click);
                                    std::ifstream input(std::filesystem::u8path(dest.string()),std::ios::binary);
                                    if(!input)throw std::runtime_error("Original SL1 exposure PNG not written");
                                    const std::vector<uint8_t> saved((std::istreambuf_iterator<char>(input)),std::istreambuf_iterator<char>());
                                    if(saved!=original.encoded)throw std::runtime_error("Original SL1 exposure PNG bytes changed");
                                    BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: original SL1 layer preview and byte-identical PNG save verified, layer=2";
                                    auto* raw_save=wxWindow::FindWindowByName("entropy-sla-archive-original-save",dialog);
                                    const auto archive_copy=file.parent_path()/"workspace-original-archive-smoke.sl1";
                                    if(!raw_save || !raw_save->IsEnabled() || boost::filesystem::exists(archive_copy) ||
                                        !wxSetEnv("ENTROPY_WORKSPACE_SMOKE_SL1_ARCHIVE_OUTPUT",from_path(archive_copy)))
                                        throw std::runtime_error("Actual original SL1 archive save button unavailable");
                                    wxCommandEvent raw_click(wxEVT_BUTTON,raw_save->GetId());raw_click.SetEventObject(raw_save);
                                    raw_save->GetEventHandler()->ProcessEvent(raw_click);
                                    if(!boost::filesystem::exists(archive_copy) ||
                                        boost::filesystem::file_size(archive_copy)!=boost::filesystem::file_size(file))
                                        throw std::runtime_error("Original SL1 archive GUI copy is missing or incomplete");
                                    std::ifstream source(std::filesystem::u8path(file.string()),std::ios::binary);
                                    std::ifstream copy(std::filesystem::u8path(archive_copy.string()),std::ios::binary);
                                    if(!source || !copy)throw std::runtime_error("Original SL1 archive GUI output unavailable");
                                    std::vector<char> one(1024*1024),two(1024*1024);
                                    size_t raw_bytes=0;
                                    do {
                                        source.read(one.data(),std::streamsize(one.size()));
                                        copy.read(two.data(),std::streamsize(two.size()));
                                        if(source.bad() || copy.bad() || source.gcount()!=copy.gcount() ||
                                            !std::equal(one.begin(),one.begin()+source.gcount(),two.begin()))
                                            throw std::runtime_error("Original SL1 archive GUI output changed raw bytes");
                                        raw_bytes+=size_t(source.gcount());
                                    } while(source.gcount()>0);
                                    if(!raw_bytes || !source.eof() || !copy.eof())
                                        throw std::runtime_error("Original SL1 archive GUI copy incomplete");
                                    const auto roundtrip=inspect_sl1_archive(archive_copy.string());
                                    if(roundtrip.checked_layers!=compared || roundtrip.gray_pixels!=result.gray_pixels ||
                                        roundtrip.white_pixels!=result.white_pixels || roundtrip.black_pixels!=result.black_pixels)
                                        throw std::runtime_error("Original SL1 archive GUI copy does not preserve original grayscale layers");
                                    BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: original SL1 full archive GUI copy verified byte-identical, bytes="<<raw_bytes;
                                } catch(const std::exception& e) {
                                    BOOST_LOG_TRIVIAL(error)<<"Original SL1 layer GUI check: "<<e.what();*verified=false;
                                }
                                dialog->EndModal(wxID_OK);
                            });
                            const auto stamp=print.step_state_with_timestamp(slapsRasterize).timestamp;
                            const auto plate=plater_->get_partplate_list().get_curr_plate_index();
                            const auto old_points=object->sla_support_points;
                            wxCommandEvent click(wxEVT_BUTTON,check->GetId());click.SetEventObject(check);
                            check->GetEventHandler()->ProcessEvent(click);
                            if(!*verified || find_object()!=object || object->sla_support_points!=old_points ||
                                plater_->get_partplate_list().get_curr_plate_index()!=plate ||
                                print.step_state_with_timestamp(slapsRasterize).timestamp!=stamp || !print.exposure_stack_ready())
                                throw std::runtime_error("Actual SL1 inspection dialog failed or modified sliced model/plate");
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: actual read-only SL1 inspection dialog matched layers="<<compared;
                            // Archive acceptance is complete. Exercise the actual
                            // Lay on Face tool on a recessed surface, not a hull overlay.
                            if(object->volumes.size()!=1 || object->instances.size()!=1)
                                throw std::runtime_error("Direct SLA face fixture must have one model part and instance");
                            indexed_triangle_set cup;
                            const auto ring=[&](float lo,float hi,float z) {
                                cup.vertices.emplace_back(lo,lo,z);cup.vertices.emplace_back(hi,lo,z);
                                cup.vertices.emplace_back(hi,hi,z);cup.vertices.emplace_back(lo,hi,z);
                            };
                            ring(0,10,0);ring(0,10,10);ring(2,8,2);ring(2,8,10);
                            cup.indices.emplace_back(0,2,1);cup.indices.emplace_back(0,3,2);
                            cup.indices.emplace_back(8,9,10);cup.indices.emplace_back(8,10,11);
                            for(int a=0;a<4;++a) {
                                const int b=(a+1)%4;
                                cup.indices.emplace_back(a,b,b+4);cup.indices.emplace_back(a,b+4,a+4);
                                cup.indices.emplace_back(a+8,b+12,b+8);cup.indices.emplace_back(a+8,a+12,b+12);
                                cup.indices.emplace_back(a+4,b+4,b+12);cup.indices.emplace_back(a+4,b+12,a+12);
                            }
                            auto* v=object->volumes.front();v->set_mesh(TriangleMesh(cup));
                            v->set_new_unique_id();v->calculate_convex_hull();v->invalidate_convex_hull_2d();
                            v->set_transformation(Geometry::Transformation(Transform3d::Identity()));
                            Transform3d pose=Transform3d::Identity();
                            pose.translation()=object->instances.front()->get_matrix().translation();
                            pose.translation().z()=0.;
                            object->instances.front()->set_transformation(Geometry::Transformation(pose));
                            object->auto_drop=true;object->invalidate_bounding_box();
                            object->config.set_key_value("supports_enable",new ConfigOptionBool(false));
                            object->config.set_key_value("pad_enable",new ConfigOptionBool(false));
                            object->config.set_key_value("hollowing_enable",new ConfigOptionBool(false));
                            object->replace_sla_support_points(sla::SupportPoints{});
                            object->sla_drain_holes.clear();
                            const auto* before=print.get_print_object_by_model_object_id(object->id());
                            *repair_stamp=before?before->step_state_with_timestamp(slaposObjectSlice).timestamp:0;
                            mainframe->select_tab(TAB_ID_PREPARE);plater_->select_view_3D("3D");
                            *repair_stage=209;
                            plater_->changed_mesh(0);
                            plater_->reslice_SLA_until_step(slaposObjectSlice,*object);
                            timer->Start(1800);return;
                        }
                        if(*repair_stage==209) {
                            auto* object=find_object();
                            const auto* printed=object?plater_->sla_print().get_print_object_by_model_object_id(object->id()):nullptr;
                            if(!object || !printed || !printed->is_step_done(slaposObjectSlice) ||
                               printed->step_state_with_timestamp(slaposObjectSlice).timestamp==*repair_stamp)return;
                            auto* view=plater_->get_view3D_canvas3D();
                            if(!view)throw std::runtime_error("Actual SLA Lay on Face viewport missing");
                            plater_->select_all();view->select_view("top");view->zoom_to_selection();
                            if(auto* n=plater_->get_notification_manager())
                                n->remove_notification_of_type(NotificationType::CustomNotification);
                            view->enable_render(true);view->render(false);
                            auto& gizmos=view->get_gizmos_manager();
                            if(gizmos.get_current_type()!=GLGizmosManager::Flatten && !gizmos.open_gizmo(GLGizmosManager::Flatten))
                                throw std::runtime_error("Actual SLA Lay on Face gizmo unavailable");
                            view->render(false);
                            const GLVolume* displayed=nullptr;
                            for(const auto* vol:view->get_volumes().volumes)
                                if(vol && vol->object_idx()==0 && vol->instance_idx()==0 && vol->volume_idx()>=0 &&
                                   vol->is_active && !vol->disabled && !vol->is_modifier){displayed=vol;break;}
                            if(!displayed)throw std::runtime_error("Actual SLA recessed face fixture not displayed");
                            Transform3d scene=displayed->get_instance_transformation().get_matrix();
                            scene.translation().z()+=displayed->get_sla_shift_z();
                            // Interior floor z=2 is 8 mm below the hull's top plane.
                            const Vec3d interior(5.1,4.7,2.);
                            const auto screen=CameraUtils::project(plater_->get_camera(),std::vector<Vec3d>{scene*interior});
                            if(screen.size()!=1)throw std::runtime_error("Recessed face projection unavailable");
                            const Vec2d pixel(std::round(screen[0].x()),std::round(screen[0].y()));
                            const auto hit=view->pick_sla_visible_face(pixel);
                            if(!hit || (scene.inverse()*hit->position.cast<double>()-interior).norm()>.3 ||
                                hit->normal.cast<double>().dot(Vec3d::UnitZ())<.99)
                                throw std::runtime_error("Direct face raycast did not hit the actual interior floor");
                            *face_pose_before=object->instances.front()->get_matrix();
                            auto mouse=[&](wxEventType type,bool down) {
                                wxMouseEvent event(type);event.SetEventObject(view->get_wxglcanvas());
                                event.SetX(int(pixel.x()));event.SetY(int(pixel.y()));
                                event.SetAltDown(true);event.SetLeftDown(down);
                                view->get_wxglcanvas()->GetEventHandler()->ProcessEvent(event);
                            };
                            mouse(wxEVT_MOTION,false);view->render(false);
                            mouse(wxEVT_LEFT_DOWN,true);mouse(wxEVT_LEFT_UP,false);
                            const auto after=object->instances.front()->get_matrix();
                            if(after.matrix().isApprox(face_pose_before->matrix()) ||
                                (after.linear().inverse().transpose()*Vec3d::UnitZ()).normalized().dot(-Vec3d::UnitZ())<.999 ||
                                std::abs(object->instance_bounding_box(0).min.z())>1.e-4 ||
                                std::abs((after*interior).z()-8.)>1.e-3)
                                throw std::runtime_error("Actual Alt-click failed to orient recessed floor down and drop true lowest point");
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: real SLA recessed surface oriented down, lowest point on bed";
                            if(gizmos.get_current_type()==GLGizmosManager::Flatten)
                                gizmos.open_gizmo(GLGizmosManager::Flatten);
                            if(!plater_->can_undo())throw std::runtime_error("Actual SLA face alignment is not undoable");
                            *repair_stage=210;plater_->undo();return;
                        }
                        if(*repair_stage==210) {
                            auto* object=find_object();
                            if(!object || object->instances.size()!=1 ||
                               !object->instances.front()->get_matrix().matrix().isApprox(face_pose_before->matrix(),1.e-6))
                                throw std::runtime_error("One undo did not restore actual SLA surface orientation");
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: one undo restored actual SLA surface orientation";
                            // Elevate the actual cup on native supports. The
                            // measuring raycaster must match the rendered SLA
                            // model and never index pad/support as ModelVolume.
                            object->config.set_key_value("supports_enable",new ConfigOptionBool(true));
                            object->config.set_key_value("pad_enable",new ConfigOptionBool(true));
                            object->config.set_key_value("support_object_elevation",new ConfigOptionFloat(5.));
                            *repair_points={sla::SupportPoint(Vec3f(3,5,0),.35f,false),
                                            sla::SupportPoint(Vec3f(7,5,0),.35f,false)};
                            object->replace_sla_support_points(*repair_points);
                            const auto* before=plater_->sla_print().get_print_object_by_model_object_id(object->id());
                            *repair_stamp=before?before->step_state_with_timestamp(slaposSupportTree).timestamp:0;
                            *repair_stage=211;plater_->reslice_SLA_supports(*object);return;
                        }
                        if(*repair_stage==211) {
                            auto* object=find_object();
                            const auto* printed=object?plater_->sla_print().get_print_object_by_model_object_id(object->id()):nullptr;
                            if(!object || !printed || !printed->is_step_done(slaposSupportTree) ||
                               printed->step_state_with_timestamp(slaposSupportTree).timestamp==*repair_stamp)return;
                            if(printed->support_mesh().empty())
                                throw std::runtime_error("Actual elevated SLA measurement fixture has no generated supports");
                            auto* view=plater_->get_view3D_canvas3D();
                            if(!view)throw std::runtime_error("Actual SLA measurement viewport missing");
                            plater_->select_all();view->select_view("top");view->zoom_to_selection();
                            if(auto* n=plater_->get_notification_manager())
                                n->remove_notification_of_type(NotificationType::CustomNotification);
                            view->enable_render(true);view->render(false);
                            auto& gizmos=view->get_gizmos_manager();
                            if(gizmos.get_current_type()!=GLGizmosManager::Measure && !gizmos.open_gizmo(GLGizmosManager::Measure))
                                throw std::runtime_error("Actual SLA Measure gizmo unavailable");
                            view->render(false);
                            auto* measure=dynamic_cast<GLGizmoMeasure*>(gizmos.get_current());
                            const GLVolume* displayed=nullptr;
                            for(const auto* vol:view->get_volumes().volumes)
                                if(vol && vol->object_idx()==0 && vol->instance_idx()==0 && vol->volume_idx()>=0 &&
                                   vol->is_active && !vol->disabled && !vol->is_modifier){displayed=vol;break;}
                            if(!measure || !displayed || displayed->get_sla_shift_z()<1.)
                                throw std::runtime_error("Actual elevated model and native measurement gizmo unavailable");
                            Transform3d scene=displayed->get_instance_transformation().get_matrix();
                            scene.translation().z()+=displayed->get_sla_shift_z();
                            const std::array<Vec3d,2> local={Vec3d(3.1,4.7,2.),Vec3d(6.9,4.7,2.)};
                            const auto screen=CameraUtils::project(plater_->get_camera(),std::vector<Vec3d>{scene*local[0],scene*local[1]});
                            if(screen.size()!=2)throw std::runtime_error("Actual SLA measurement point projection unavailable");
                            std::array<Vec2d,2> pixels;
                            std::array<Vec3d,2> actual;
                            for(size_t i=0;i<2;++i) {
                                pixels[i]=Vec2d(std::round(screen[i].x()),std::round(screen[i].y()));
                                const auto hit=view->pick_sla_visible_face(pixels[i]);
                                if(!hit || (scene.inverse()*hit->position.cast<double>()-local[i]).norm()>.3)
                                    throw std::runtime_error("Actual elevated SLA measurement point does not hit model interior");
                                actual[i]=hit->position.cast<double>();
                            }
                            const double expected=(actual[1]-actual[0]).norm();
                            if(std::abs(expected-3.8)>.15)throw std::runtime_error("Unexpected physical measurement fixture distance");
                            const auto pose=object->instances.front()->get_matrix();
                            const auto tree_stamp=printed->step_state_with_timestamp(slaposSupportTree).timestamp;
                            const auto points=object->sla_support_points;
                            auto click=[&](const Vec2d& pixel,bool shift=false,bool plane=false) {
                                auto mouse=[&](wxEventType type,bool down) {
                                    wxMouseEvent event(type);event.SetEventObject(view->get_wxglcanvas());
                                    event.SetX(int(pixel.x()));event.SetY(int(pixel.y()));
                                    event.SetAltDown(true);event.SetShiftDown(shift);event.SetControlDown(plane);event.SetLeftDown(down);
                                    view->get_wxglcanvas()->GetEventHandler()->ProcessEvent(event);
                                };
                                mouse(wxEVT_MOTION,false);view->render(false);
                                mouse(wxEVT_LEFT_DOWN,true);mouse(wxEVT_LEFT_UP,false);view->render(false);
                            };
                            click(pixels[0]);
                            if(measure->sla_direct_distance_mm())throw std::runtime_error("SLA direct measure returned a distance with one point");
                            click(pixels[1]);
                            const auto distance=measure->sla_direct_distance_mm();
                            if(!distance || std::abs(*distance-expected)>1.e-5 || !measure->sla_direct_dimension_rendered())
                                throw std::runtime_error("Actual SLA two-point measurement or drawn dimension does not match real picked points");
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: real elevated SLA surface measurement distance="<<*distance;
                            click(pixels[0]); // third click starts a fresh measurement
                            if(measure->sla_direct_distance_mm())throw std::runtime_error("Third SLA measurement click retained an old distance");
                            
                            const Vec3d third_local(6.9,6.9,2.);
                            const auto third_screen=CameraUtils::project(plater_->get_camera(),std::vector<Vec3d>{scene*third_local});
                            if(third_screen.size()!=1)throw std::runtime_error("Third SLA point projection unavailable");
                            const Vec2d third_pixel(std::round(third_screen[0].x()),std::round(third_screen[0].y()));
                            const auto third_hit=view->pick_sla_visible_face(third_pixel);
                            if(!third_hit || (scene.inverse()*third_hit->position.cast<double>()-third_local).norm()>.3)
                                throw std::runtime_error("Third SLA angle point does not hit actual interior surface");
                            const Vec3d arm_a=actual[0]-actual[1],arm_c=third_hit->position.cast<double>()-actual[1];
                            const double expected_angle=std::atan2(arm_a.cross(arm_c).norm(),arm_a.dot(arm_c))*180./std::acos(-1.);
                            if(std::abs(expected_angle-90.)>5.)throw std::runtime_error("Unexpected SLA angle fixture geometry");
                            click(pixels[0],true);
                            if(measure->sla_angle_degrees())throw std::runtime_error("One angle point unexpectedly completed measurement");
                            click(pixels[1],true);
                            if(measure->sla_angle_degrees())throw std::runtime_error("Two angle points unexpectedly completed measurement");
                            click(third_pixel,true);
                            const auto measured_angle=measure->sla_angle_degrees();
                            if(!measured_angle || std::abs(*measured_angle-expected_angle)>1.e-5 || !measure->sla_angle_dimension_rendered())
                                throw std::runtime_error("Actual three-point SLA angle or rendered annotation does not match physical points");
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: real SLA three-point angle degrees="<<*measured_angle;
                            const auto circle=measure->sla_fitted_circle();
                            const Vec3d third=third_hit->position.cast<double>();
                            const double expected_radius=arm_a.norm()*arm_c.norm()*(actual[0]-third).norm()/(2.*arm_a.cross(arm_c).norm());
                            if(!circle || !measure->sla_circle_dimension_rendered() ||
                               std::abs(circle->radius-expected_radius)>1.e-5 ||
                               std::abs((circle->center-actual[0]).norm()-circle->radius)>1.e-5 ||
                               std::abs((circle->center-actual[1]).norm()-circle->radius)>1.e-5 ||
                               std::abs((circle->center-third).norm()-circle->radius)>1.e-5)
                                throw std::runtime_error("Actual SLA three-point fitted circle or viewport graphic does not match picked physical points");
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: real SLA three-point fitted circle radius="<<circle->radius;
                            click(pixels[0],true);
                            if(measure->sla_angle_degrees() || measure->sla_fitted_circle())throw std::runtime_error("Fourth SLA angle click retained stale measurement geometry");
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: SLA three-point angle restarted on fourth click";
                            // The real cup has a planar inner floor at Z=2
                            // and its raised rim at Z=10, both visible from above.
                            const Vec3d rim_local(1.,4.7,10.);
                            const auto rim_screen=CameraUtils::project(plater_->get_camera(),std::vector<Vec3d>{scene*rim_local});
                            if(rim_screen.size()!=1)throw std::runtime_error("Actual SLA rim plane screen projection unavailable");
                            const Vec2d rim_pixel(std::round(rim_screen[0].x()),std::round(rim_screen[0].y()));
                            const auto rim=view->pick_sla_visible_face(rim_pixel);
                            const auto floor=view->pick_sla_visible_face(pixels[0]);
                            if(!rim || !floor || (scene.inverse()*rim->position.cast<double>()-rim_local).norm()>.3)
                                throw std::runtime_error("Actual cup rim plane does not hit selected visible facet");
                            const Vec3d floor_normal=floor->normal.cast<double>().normalized();
                            const Vec3d rim_normal=rim->normal.cast<double>().normalized();
                            const double gap=std::abs((rim->position.cast<double>()-floor->position.cast<double>()).dot(floor_normal));
                            if(std::abs(gap-8.)>.1 || floor_normal.dot(rim_normal)<.99999)
                                throw std::runtime_error("Actual cup facet planes are not same oriented at 8 mm distance");
                            click(pixels[0],false,true);
                            if(measure->sla_plane_measurement() || measure->sla_angle_degrees())
                                throw std::runtime_error("First actual facet pick retained a stale measurement");
                            click(rim_pixel,false,true);
                            const auto pair=measure->sla_plane_measurement();
                            if(!pair || !pair->parallel_gap_mm || !measure->sla_plane_dimension_rendered() ||
                                std::abs(*pair->parallel_gap_mm-gap)>1e-4 ||
                                pair->plane_angle_degrees>1e-3 || pair->normal_angle_degrees>1e-3)
                                throw std::runtime_error("Actual picked facet planes and displayed parallel gap disagree");
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: real SLA facet plane gap mm="<<*pair->parallel_gap_mm;
                            click(pixels[0],false,true);
                            if(measure->sla_plane_measurement())throw std::runtime_error("Third plane pick retained old measurement");
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: SLA facet plane measurement restarted on third click";
                            gizmos.open_gizmo(GLGizmosManager::Measure);
                            const auto* current=plater_->sla_print().get_print_object_by_model_object_id(object->id());
                            if(!current || object->sla_support_points!=points ||
                               !object->instances.front()->get_matrix().matrix().isApprox(pose.matrix(),1.e-6) ||
                               current->step_state_with_timestamp(slaposSupportTree).timestamp!=tree_stamp)
                                throw std::runtime_error("SLA direct measurement altered actual model or support geometry");
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: SLA measurement reset and left model and support geometry unchanged";
                            // Now split the original cup with the native exact
                            // cut UI. Geometry-bound SLA support/drain edits
                            // must not be duplicated onto the changed parts.
                            object->config.set_key_value("support_crossbrace_width_overrides",new ConfigOptionString("v1 1 0 0 0 1000 0 1000 125"));
                            object->config.set_key_value("support_crossbrace_suppressions",new ConfigOptionString("v1 1 0 0 0 1000 0 1000"));
                            object->config.set_key_value("support_manual_crossbrace_links",new ConfigOptionString("v1 1 0 0 0 0 0 2000 3000 0 0 3000 0 2000 30 70 80"));
                            object->sla_drain_holes.emplace_back(Vec3f(5,5,0),Vec3f(0,0,1),.5f,1.f);
                            *original_drain_edit=object->sla_drain_holes;
                            *repair_before=plater_->model().objects.size();
                            std::set<size_t> previous;
                            for(const auto* o:plater_->model().objects)previous.insert(o->id().id);
                            auto* cut=wxWindow::FindWindowByName("entropy-sla-precise-cut",mainframe);
                            plater_->select_all();
                            if(cut)cut->UpdateWindowUI();
                            if(!cut || !cut->IsEnabled())throw std::runtime_error("Actual SLA precise cut button unavailable");
                            timer->Stop();
                            auto configured=std::make_shared<bool>(false);
                            CallAfter([configured] {
                                auto* dialog=dynamic_cast<wxDialog*>(wxWindow::FindWindowByName("entropy-sla-precise-cut-dialog"));
                                if(!dialog)return;
                                auto* height=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-precise-cut-height",dialog));
                                if(height){height->SetValue("5");*configured=true;}
                                dialog->EndModal(*configured?wxID_OK:wxID_CANCEL);
                            });
                            wxCommandEvent cut_click(wxEVT_BUTTON,cut->GetId());cut_click.SetEventObject(cut);
                            cut->GetEventHandler()->ProcessEvent(cut_click);
                            if(!*configured || find_object() || plater_->model().objects.size()!=*repair_before+1)
                                throw std::runtime_error("Actual precise SLA cut did not produce two independent model pieces");
                            std::vector<double> cut_volumes;
                            for(const auto* part:plater_->model().objects)if(!previous.count(part->id().id)) {
                                const auto mesh=part->mesh();
                                if(its_num_open_edges(mesh.its)!=0 || !part->sla_support_points.empty() ||
                                   !part->sla_drain_holes.empty() || part->sla_points_status!=sla::PointsStatus::NoPoints)
                                    throw std::runtime_error("Actual SLA cut piece is open or retains outdated manual geometry");
                                for(const char* key:{"support_crossbrace_width_overrides","support_crossbrace_suppressions","support_manual_crossbrace_links"}) {
                                    const auto* opt=part->config.get().option<ConfigOptionString>(key);
                                    if(!opt || !opt->value.empty())throw std::runtime_error("Cut piece retained stale support-member axis config");
                                }
                                cut_volumes.push_back(std::abs(its_volume(mesh.its)));
                            }
                            std::sort(cut_volumes.begin(),cut_volumes.end());
                            if(cut_volumes.size()!=2 || std::abs(cut_volumes[0]-320.)>.05 || std::abs(cut_volumes[1]-392.)>.05)
                                throw std::runtime_error("Actual cut did not conserve the original cup and internal void geometry");
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: real precise SLA horizontal cut produced two closed pieces, volume=712";
                            if(!plater_->can_undo())throw std::runtime_error("Actual precise SLA cut not undoable");
                            *repair_stage=212;plater_->undo();timer->Start(1800);return;
                        }
                        if(*repair_stage==212) {
                            auto* object=find_object();
                            if(!object || plater_->model().objects.size()!=*repair_before ||
                               object->sla_support_points!=*repair_points || object->sla_drain_holes!=*original_drain_edit ||
                               std::abs(std::abs(its_volume(object->mesh().its))-712.)>.05)
                                throw std::runtime_error("One undo did not restore the original SLA model and manual edit metadata");
                            for(const char* key:{"support_crossbrace_width_overrides","support_crossbrace_suppressions","support_manual_crossbrace_links"}) {
                                const auto* opt=object->config.get().option<ConfigOptionString>(key);
                                if(!opt || opt->value.empty())throw std::runtime_error("Cut undo lost original support-member config");
                            }
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: one undo restored original SLA cut model and manual metadata";
                            *repair_stage=215;return;
                        }
                        if(*repair_stage==215) {
                            auto* object=find_object();
                            if(!object)return;
                            plater_->select_all();
                            auto* cut=wxWindow::FindWindowByName("entropy-sla-precise-cut",mainframe);
                            if(cut)cut->UpdateWindowUI();
                            if(!cut || !cut->IsEnabled())return;
                            const auto physical=object->mesh();
                            double lo=std::numeric_limits<double>::infinity(),hi=-lo;
                            for(const auto& p:physical.its.vertices){lo=std::min(lo,double(p.x()));hi=std::max(hi,double(p.x()));}
                            const double distance=(hi-lo)*.5;
                            std::set<size_t> previous;
                            for(const auto* o:plater_->model().objects)previous.insert(o->id().id);
                            timer->Stop();
                            auto configured=std::make_shared<bool>(false);
                            CallAfter([configured,distance] {
                                auto* dialog=dynamic_cast<wxDialog*>(wxWindow::FindWindowByName("entropy-sla-precise-cut-dialog"));
                                if(!dialog)return;
                                auto* height=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-precise-cut-height",dialog));
                                auto* tilt=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-precise-cut-tilt",dialog));
                                auto* azimuth=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-precise-cut-azimuth",dialog));
                                if(height&&tilt&&azimuth){tilt->SetValue("90");azimuth->SetValue("0");height->SetValue(wxString::Format("%.6f",distance));*configured=true;}
                                dialog->EndModal(*configured?wxID_OK:wxID_CANCEL);
                            });
                            wxCommandEvent click(wxEVT_BUTTON,cut->GetId());click.SetEventObject(cut);
                            cut->GetEventHandler()->ProcessEvent(click);
                            if(!*configured || find_object() || plater_->model().objects.size()!=*repair_before+1)
                                throw std::runtime_error("Actual vertical SLA cut did not produce two pieces");
                            std::vector<double> volumes;
                            for(const auto* part:plater_->model().objects)if(!previous.count(part->id().id)) {
                                const auto mesh=part->mesh();
                                if(its_num_open_edges(mesh.its)!=0 || !part->sla_support_points.empty() || !part->sla_drain_holes.empty())
                                    throw std::runtime_error("Vertical cut produced open pieces or stale geometry");
                                volumes.push_back(std::abs(its_volume(mesh.its)));
                            }
                            if(volumes.size()!=2 || std::abs(volumes[0]-356.)>.05 || std::abs(volumes[1]-356.)>.05)
                                throw std::runtime_error("Actual 90-degree SLA plane did not split the symmetric cup evenly");
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: real SLA vertical plane cut produced two 356 mm3 pieces";
                            if(!plater_->can_undo())throw std::runtime_error("Actual vertical cut not undoable");
                            *repair_stage=216;plater_->undo();timer->Start(1800);return;
                        }
                        if(*repair_stage==216) {
                            auto* object=find_object();
                            if(!object || plater_->model().objects.size()!=*repair_before ||
                                object->sla_support_points!=*repair_points || object->sla_drain_holes!=*original_drain_edit ||
                                std::abs(std::abs(its_volume(object->mesh().its))-712.)>.05)
                                throw std::runtime_error("Vertical cut undo did not restore original SLA data");
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: one undo restored original SLA vertical cut model";
                            // Two actual overlapping raw model parts: intersection
                            // must retain the true 5 x 8 x 9 mm solid (360 mm³).
                            auto* v=object->volumes.front();v->set_mesh(make_cube(10,10,10));
                            v->set_new_unique_id();v->calculate_convex_hull();v->invalidate_convex_hull_2d();
                            auto second=make_cube(10,10,10);second.translate(5,2,1);
                            object->add_volume(std::move(second),ModelVolumeType::MODEL_PART,false);
                            object->invalidate_bounding_box();
                            object->config.set_key_value("supports_enable",new ConfigOptionBool(false));
                            object->config.set_key_value("pad_enable",new ConfigOptionBool(false));
                            object->config.set_key_value("hollowing_enable",new ConfigOptionBool(false));
                            *repair_stage=213;plater_->changed_mesh(0);return;
                        }
                        if(*repair_stage==213) {
                            auto* object=find_object();
                            if(!object || object->volumes.size()!=2)
                                throw std::runtime_error("Actual SLA Boolean input parts unavailable");
                            const auto& plates=plater_->get_partplate_list();
                            *repair_before=plates.get_plate_count();*repair_stamp=plater_->model().objects.size();
                            const auto original_plate=plates.get_curr_plate_index();
                            const auto before_pose=object->instances.front()->get_matrix();
                            // The test fixture retains explicit input metadata even
                            // if replacing its mesh invalidated a previous record.
                            if(object->sla_support_points.empty())
                                object->replace_sla_support_points({sla::SupportPoint(Vec3f(3,5,0),.35f,false)});
                            if(object->sla_drain_holes.empty())
                                object->sla_drain_holes.emplace_back(Vec3f(5,5,0),Vec3f(0,0,1),.5f,1.f);
                            *repair_points=object->sla_support_points;*original_drain_edit=object->sla_drain_holes;
                            const auto contacts=object->sla_support_points;const auto holes=object->sla_drain_holes;
                            std::set<size_t> before_ids;
                            for(const auto* o:plater_->model().objects)before_ids.insert(o->id().id);
                            auto* button=wxWindow::FindWindowByName("entropy-sla-solid-boolean",mainframe);
                            if(button)button->UpdateWindowUI();
                            if(!button || !button->IsEnabled())throw std::runtime_error("Actual SLA solid Boolean button unavailable");
                            timer->Stop();
                            auto configured=std::make_shared<bool>(false);
                            CallAfter([configured] {
                                auto* dialog=dynamic_cast<wxDialog*>(wxWindow::FindWindowByName("entropy-sla-solid-boolean-dialog"));
                                if(!dialog)return;
                                auto* a=dynamic_cast<wxChoice*>(wxWindow::FindWindowByName("entropy-sla-boolean-first",dialog));
                                auto* b=dynamic_cast<wxChoice*>(wxWindow::FindWindowByName("entropy-sla-boolean-second",dialog));
                                auto* op=dynamic_cast<wxChoice*>(wxWindow::FindWindowByName("entropy-sla-boolean-operation",dialog));
                                if(a && b && op && a->GetCount()==2 && b->GetCount()==2) {
                                    a->SetSelection(0);b->SetSelection(1);op->SetSelection(2);*configured=true;
                                }
                                dialog->EndModal(*configured?wxID_OK:wxID_CANCEL);
                            });
                            wxCommandEvent click(wxEVT_BUTTON,button->GetId());click.SetEventObject(button);
                            button->GetEventHandler()->ProcessEvent(click);
                            if(!*configured || plates.get_plate_count()!=*repair_before+1 ||
                               plates.get_curr_plate_index()==original_plate || plater_->model().objects.size()!=*repair_stamp+1)
                                throw std::runtime_error("Actual SLA Boolean did not create an independent result plate");
                            const auto* unchanged=find_object();
                            if(!unchanged || unchanged->volumes.size()!=2 || unchanged->sla_support_points!=contacts ||
                               unchanged->sla_drain_holes!=holes || !unchanged->instances.front()->get_matrix().matrix().isApprox(before_pose.matrix()) ||
                               std::abs(std::abs(its_volume(unchanged->raw_mesh().its))-2000.)>.05)
                                throw std::runtime_error("Actual SLA Boolean altered original input models or metadata");
                            const ModelObject* result=nullptr;
                            for(const auto* o:plater_->model().objects)if(!before_ids.count(o->id().id))result=o;
                            if(!result || result->volumes.size()!=1 || !result->sla_support_points.empty() || !result->sla_drain_holes.empty())
                                throw std::runtime_error("New SLA Boolean result inherited stale input edits");
                            const auto mesh=result->mesh();
                            if(its_num_open_edges(mesh.its)!=0 || std::abs(std::abs(its_volume(mesh.its))-360.)>.05)
                                throw std::runtime_error("Actual SLA Boolean intersection did not retain the true physical solid");
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: real SLA solid Boolean intersection new plate, volume=360";
                            if(!plater_->can_undo())throw std::runtime_error("SLA Boolean result plate is not undoable");
                            *repair_stage=214;plater_->undo();timer->Start(1800);return;
                        }
                        if(*repair_stage==214) {
                            auto* object=find_object();
                            if(!object || object->volumes.size()!=2 ||
                               plater_->get_partplate_list().get_plate_count()!=*repair_before ||
                               plater_->model().objects.size()!=*repair_stamp ||
                               object->sla_support_points!=*repair_points || object->sla_drain_holes!=*original_drain_edit)
                                throw std::runtime_error("One undo did not remove SLA Boolean result plate without altering inputs");
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: one undo removed SLA Boolean result plate and preserved inputs";
                            // Independent GOO V3.0 framing and RLE fixture, not
                            // an exported or certified printer-ready file.
                            auto fixture=[] {
        std::vector<uint8_t> bytes(195477,0);
        const std::array<uint8_t,8> magic={7,0,0,0,0x44,0x4c,0x50,0};
        auto put16=[](std::vector<uint8_t>& buf,size_t off,unsigned v){buf[off]=uint8_t(v>>8);buf[off+1]=uint8_t(v);};
        auto put32=[](std::vector<uint8_t>& buf,size_t off,uint32_t v){for(size_t i=0;i<4;++i)buf[off+i]=uint8_t(v>>(24-8*i));};
        auto putfloat=[&](std::vector<uint8_t>& buf,size_t off,float f){uint32_t v=0;std::memcpy(&v,&f,4);put32(buf,off,v);};
        std::memcpy(bytes.data(),"V3.0",4);std::copy(magic.begin(),magic.end(),bytes.begin()+4);
        std::memcpy(bytes.data()+92,"GOO test fixture",16);
        bytes[27106]=13;bytes[27107]=10;bytes[195308]=13;bytes[195309]=10;
        put32(bytes,195310,2);put16(bytes,195314,4);put16(bytes,195316,2);bytes[195318]=1;
        putfloat(bytes,195320,4.f);putfloat(bytes,195324,2.f);putfloat(bytes,195328,20.f);
        putfloat(bytes,195332,.05f);putfloat(bytes,195336,3.f);putfloat(bytes,195369,20.f);
        put32(bytes,195373,1);put16(bytes,195441,255);put16(bytes,195443,255);
        put32(bytes,195470,195477);bytes[195474]=1;
        auto layer=[&](float z,float exposure,const std::vector<uint8_t>& rle) {
            std::vector<uint8_t> def(70,0);putfloat(def,6,z);putfloat(def,10,exposure);put16(def,62,255);
            def[64]=13;def[65]=10;put32(def,66,uint32_t(rle.size()));
            bytes.insert(bytes.end(),def.begin(),def.end());bytes.insert(bytes.end(),rle.begin(),rle.end());
            bytes.push_back(13);bytes.push_back(10);
        };
        // Independent literal bytes: black 2, gray128 x2, +1, -1, white 2.
        layer(.05f,20.f,{0x55,0x02,0x42,0x80,0x81,0xa1,0xc2,0x57});
        layer(.10f,3.f,{0x55,0x08,0xf7});
        bytes.insert(bytes.end(),3,0);bytes.insert(bytes.end(),magic.begin(),magic.end());
        return bytes;
    };
                            const auto bytes=fixture();
                            wxString model_path;
                            if(!wxGetEnv("ENTROPY_WORKSPACE_SMOKE_MODEL",&model_path))
                                throw std::runtime_error("Missing actual GOO inspection fixture path");
                            const auto file=into_path(model_path).parent_path()/"workspace-goo-smoke.goo";
                            {
                                std::ofstream out(std::filesystem::u8path(file.string()),std::ios::binary);
                                out.write(reinterpret_cast<const char*>(bytes.data()),std::streamsize(bytes.size()));
                                if(!out)throw std::runtime_error("GOO smoke fixture could not be written");
                            }
                            const auto sl1_source=file.parent_path()/"workspace-goo-source.sl1";
                            const auto goo_output=file.parent_path()/"workspace-goo-converted.goo";
                            const std::array<std::array<uint8_t,8>,2> masks={{{255,255,32,32,32,0,0,0},{9,10,200,201,255,0,128,127}}};
                            {
                                Zipper zip(sl1_source.string(),Zipper::NO_COMPRESSION);
                                zip.add_entry("config.ini");zip<<"jobDir = goo_source\nnumFast = 1\nnumSlow = 1\nlayerHeight = 0.05\nexpTime = 3\nexpTimeFirst = 20\n";
                                zip.add_entry("prusaslicer.ini");zip<<"display_pixels_x = 4\ndisplay_pixels_y = 2\ndisplay_width = 4\ndisplay_height = 2\ndisplay_orientation = landscape\ndisplay_mirror_x = 1\ndisplay_mirror_y = 0\nlayer_height = 0.05\ninitial_layer_height = 0.05\nexposure_time = 3\ninitial_exposure_time = 20\n";
                                for(size_t i=0;i<masks.size();++i) {
                                    const auto png=sla::PNGRasterEncoder{}(masks[i].data(),4,2,1);
                                    if(!png.size())throw std::runtime_error("Actual GOO conversion source mask could not be encoded");
                                    zip.add_entry("goo_source0000"+std::to_string(i)+".png",png.data(),png.size());
                                }
                                zip.finalize();
                            }
                            std::ifstream initial_source(std::filesystem::u8path(sl1_source.string()),std::ios::binary);
                            const std::vector<uint8_t> original_sl1((std::istreambuf_iterator<char>(initial_source)),std::istreambuf_iterator<char>());
                            initial_source.close();
                            auto* button=wxWindow::FindWindowByName("entropy-sla-goo-check",mainframe);
                            if(button)button->UpdateWindowUI();
                            const auto goo_original_png=file.parent_path()/"workspace-goo-original.png";
                            const auto goo_original_zip=file.parent_path()/"workspace-goo-original.zip";
                            boost::filesystem::remove(goo_original_png);boost::filesystem::remove(goo_original_zip);
                            if(!button || !button->IsEnabled() || !wxSetEnv("ENTROPY_WORKSPACE_SMOKE_GOO_INSPECT",from_path(file)) ||
                                !wxSetEnv("ENTROPY_WORKSPACE_SMOKE_GOO_SOURCE",from_path(sl1_source)) ||
                                !wxSetEnv("ENTROPY_WORKSPACE_SMOKE_GOO_OUTPUT",from_path(goo_output)) ||
                               !wxSetEnv("ENTROPY_WORKSPACE_SMOKE_GOO_PNG",from_path(goo_original_png)) ||
                               !wxSetEnv("ENTROPY_WORKSPACE_SMOKE_GOO_ZIP",from_path(goo_original_zip)))
                                throw std::runtime_error("Actual GOO inspection button unavailable");
                            timer->Stop();
                            auto checked=std::make_shared<bool>(false);
                            CallAfter([checked] {
                                auto* dialog=dynamic_cast<wxDialog*>(wxWindow::FindWindowByName("entropy-sla-goo-dialog"));
                                if(!dialog)return;
                                auto* detail=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-goo-detail",dialog));
                                auto* preview=dynamic_cast<wxStaticBitmap*>(wxWindow::FindWindowByName("entropy-sla-goo-preview",dialog));
                                auto* spin=dynamic_cast<wxSpinCtrl*>(wxWindow::FindWindowByName("entropy-sla-goo-layer",dialog));
                                auto* show=wxWindow::FindWindowByName("entropy-sla-goo-layer-show",dialog);
                                auto image_matches=[&](const std::array<unsigned,8>& expected) {
                                    if(!preview || !preview->GetBitmap().IsOk())return false;
                                    const auto image=preview->GetBitmap().ConvertToImage();
                                    if(image.GetWidth()!=4 || image.GetHeight()!=2)return false;
                                    for(int i=0;i<8;++i)if(image.GetRed(i%4,i/4)!=expected[size_t(i)] ||
                                        image.GetGreen(i%4,i/4)!=expected[size_t(i)] || image.GetBlue(i%4,i/4)!=expected[size_t(i)])return false;
                                    return true;
                                };
                                if(detail && spin && show &&
                                    detail->GetValue().Contains(_L("Verified exposure layers")+": 2 / 2") &&
                                    detail->GetValue().Contains(_L("Exposure image dimensions")+": 4 x 2") &&
                                    image_matches({0,0,128,128,129,128,255,255})) {
                                    spin->SetValue(2);
                                    wxCommandEvent event(wxEVT_BUTTON,show->GetId());event.SetEventObject(show);
                                    show->GetEventHandler()->ProcessEvent(event);
                                    *checked=image_matches({0,0,0,0,0,0,0,0});
                                }
                                auto* convert=wxWindow::FindWindowByName("entropy-sla-goo-convert",dialog);
                                auto* status=dynamic_cast<wxStaticText*>(wxWindow::FindWindowByName("entropy-sla-goo-conversion-status",dialog));
                                if(*checked && convert && status) {
                                    wxCommandEvent action(wxEVT_BUTTON,convert->GetId());action.SetEventObject(convert);
                                    convert->GetEventHandler()->ProcessEvent(action);
                                    *checked=status->GetLabel().Contains(_L("GOO saved and verified with template settings. Verify on the intended printer before use."));
                                } else *checked=false;
                                auto* save_png=wxWindow::FindWindowByName("entropy-sla-goo-original-png",dialog);
                                auto* save_zip=wxWindow::FindWindowByName("entropy-sla-goo-original-zip",dialog);
                                if(*checked&&save_png&&save_zip&&status&&spin&&show){
                                    spin->SetValue(1);
                                    wxCommandEvent refresh(wxEVT_BUTTON,show->GetId());refresh.SetEventObject(show);show->GetEventHandler()->ProcessEvent(refresh);
                                    wxCommandEvent png_action(wxEVT_BUTTON,save_png->GetId());png_action.SetEventObject(save_png);save_png->GetEventHandler()->ProcessEvent(png_action);
                                    *checked=status->GetLabel().Contains(_L("Original exposure PNG saved and pixel-verified."));
                                    if(*checked){
                                        wxCommandEvent zip_action(wxEVT_BUTTON,save_zip->GetId());zip_action.SetEventObject(save_zip);save_zip->GetEventHandler()->ProcessEvent(zip_action);
                                        *checked=status->GetLabel().Contains(_L("Original exposure ZIP saved and all planes verified. Not a printer job."));
                                    }
                                }else *checked=false;
                                dialog->EndModal(*checked?wxID_OK:wxID_CANCEL);
                            });
                            const auto count_before=plater_->model().objects.size();
                            const auto plate_before=plater_->get_partplate_list().get_curr_plate_index();
                            wxCommandEvent click(wxEVT_BUTTON,button->GetId());click.SetEventObject(button);
                            button->GetEventHandler()->ProcessEvent(click);
                            std::ifstream source(std::filesystem::u8path(file.string()),std::ios::binary);
                            const std::vector<uint8_t> after((std::istreambuf_iterator<char>(source)),std::istreambuf_iterator<char>());
                            if(!*checked || after!=bytes || find_object()!=object ||
                               plater_->model().objects.size()!=count_before ||
                               plater_->get_partplate_list().get_curr_plate_index()!=plate_before)
                                throw std::runtime_error("Actual GOO archive preview did not match original pixels or changed the file/project");
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: real GOO V3.0 read-only archive layer preview checked, layers=2";
                            const auto converted=inspect_goo_file(goo_output.string());
                            if(converted.layers.size()!=2 || converted.machine!="GOO test fixture")
                                throw std::runtime_error("Actual GOO template export has unexpected machine or layers");
                            for(size_t i=0;i<masks.size();++i) {
                                const auto actual=read_goo_layer(goo_output.string(),converted,i);
                                if(!std::equal(masks[i].begin(),masks[i].end(),actual.pixels.begin(),actual.pixels.end()))
                                    throw std::runtime_error("Actual GOO export did not preserve the original SL1 exposure pixels");
                            }
                            std::ifstream source_after(std::filesystem::u8path(sl1_source.string()),std::ios::binary);
                            const std::vector<uint8_t> original_after((std::istreambuf_iterator<char>(source_after)),std::istreambuf_iterator<char>());
                            if(original_after!=original_sl1)throw std::runtime_error("GOO template export changed its source SL1 archive");
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: real GOO template export matched two original SL1 exposure layers";
                            {
                                std::ifstream input(std::filesystem::u8path(goo_original_png.string()),std::ios::binary);
                                const std::vector<uint8_t> bytes((std::istreambuf_iterator<char>(input)),std::istreambuf_iterator<char>());
                                png::ImageGreyscale image{};
                                if(!png::decode_png(png::ReadBuf{bytes.data(),bytes.size()},image)||image.cols!=4||image.rows!=2||
                                   image.buf!=std::vector<uint8_t>{0,0,128,128,129,128,255,255}||!boost::filesystem::exists(goo_original_zip))
                                    throw std::runtime_error("Actual GOO original grayscale export verification failed");
                            }
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: real GOO original grayscale PNG and full ZIP exported pixel-exact";
                            auto ctb_fixture=[] {
        std::vector<uint8_t> bytes(230,0);
        auto put16=[](std::vector<uint8_t>& b,size_t o,unsigned v){b[o]=uint8_t(v);b[o+1]=uint8_t(v>>8);};
        auto put32=[](std::vector<uint8_t>& b,size_t o,uint32_t v){for(size_t i=0;i<4;++i)b[o+i]=uint8_t(v>>(8*i));};
        auto putfloat=[&](std::vector<uint8_t>& b,size_t o,float f){uint32_t v=0;std::memcpy(&v,&f,4);put32(b,o,v);};
        put32(bytes,0,0x12fd0086);put32(bytes,4,2);
        putfloat(bytes,8,4.f);putfloat(bytes,12,2.f);putfloat(bytes,16,20.f);
        putfloat(bytes,28,.1f);putfloat(bytes,32,.05f);putfloat(bytes,36,3.f);putfloat(bytes,40,20.f);putfloat(bytes,44,1.f);
        put32(bytes,48,1);put32(bytes,52,4);put32(bytes,56,2);put32(bytes,64,112);put32(bytes,68,2);put32(bytes,72,184);
        put32(bytes,80,1);put32(bytes,92,1);put16(bytes,96,255);put16(bytes,98,255);
        auto layer=[&](size_t off,float z,float exp,uint32_t addr,uint32_t len){
            putfloat(bytes,off,z);putfloat(bytes,off+4,exp);putfloat(bytes,off+8,1.f);
            put32(bytes,off+12,addr);put32(bytes,off+16,len);put32(bytes,off+24,36);
        };
        layer(112,.05f,20.f,220,8);layer(148,.1f,3.f,228,2);
        // Small actual RGB565 RLE15 preview: four white pixels.
        put32(bytes,184,2);put32(bytes,188,2);put32(bytes,192,216);put32(bytes,196,4);
        put16(bytes,216,0xffff);put16(bytes,218,0x3003);
        // CTB RLE7: code2 x2, white, black, code64 x2, code1, white.
        const std::array<uint8_t,10> rle={0x82,2,0x7f,0,0xc0,2,1,0x7f,0x80,8};
        std::copy(rle.begin(),rle.end(),bytes.begin()+220);
        return bytes;
    };
                            auto ctb_bytes=ctb_fixture();ctb_bytes.resize(366);
                            auto ctb_put32=[](std::vector<uint8_t>& b,size_t o,uint32_t v){for(size_t j=0;j<4;++j)b[o+j]=uint8_t(v>>(8*j));};
                            auto ctb_putfloat=[&](std::vector<uint8_t>& b,size_t o,float f){uint32_t v=0;std::memcpy(&v,&f,4);ctb_put32(b,o,v);};
                            ctb_put32(ctb_bytes,84,230);ctb_put32(ctb_bytes,88,60);
                            ctb_put32(ctb_bytes,104,290);ctb_put32(ctb_bytes,108,76);
                            ctb_putfloat(ctb_bytes,230,5.f);ctb_putfloat(ctb_bytes,234,60.f);
                            ctb_putfloat(ctb_bytes,238,4.f);ctb_putfloat(ctb_bytes,242,80.f);ctb_putfloat(ctb_bytes,246,100.f);
                            ctb_putfloat(ctb_bytes,250,10.f);ctb_putfloat(ctb_bytes,254,11.f);ctb_putfloat(ctb_bytes,258,12.f);
                            ctb_putfloat(ctb_bytes,262,1.f);ctb_putfloat(ctb_bytes,266,1.f);ctb_put32(ctb_bytes,270,1);
                            const std::string ctb_machine="CTB test fixture";
                            ctb_put32(ctb_bytes,318,366);ctb_put32(ctb_bytes,322,uint32_t(ctb_machine.size()));ctb_bytes[326]=15;
                            ctb_bytes.insert(ctb_bytes.end(),ctb_machine.begin(),ctb_machine.end());
                            const auto ctb_file=file.parent_path()/"workspace-ctb-smoke.ctb";
                            {
                                std::ofstream out(std::filesystem::u8path(ctb_file.string()),std::ios::binary);
                                out.write(reinterpret_cast<const char*>(ctb_bytes.data()),std::streamsize(ctb_bytes.size()));
                                if(!out)throw std::runtime_error("CTB smoke fixture could not be written");
                            }
                            const auto ctb_sl1=file.parent_path()/"workspace-ctb-source.sl1";
                            const auto ctb_output=file.parent_path()/"workspace-ctb-converted.ctb";
                            const std::array<std::array<uint8_t,8>,2> ctb_masks={{{255,255,33,33,33,0,0,0},{9,11,201,201,255,0,129,127}}};
                            {
                                Zipper zip(ctb_sl1.string(),Zipper::NO_COMPRESSION);
                                zip.add_entry("config.ini");zip<<"jobDir = ctb_source\nnumFast = 1\nnumSlow = 1\nlayerHeight = 0.05\nexpTime = 3\nexpTimeFirst = 20\n";
                                zip.add_entry("prusaslicer.ini");zip<<"display_pixels_x = 4\ndisplay_pixels_y = 2\ndisplay_width = 4\ndisplay_height = 2\ndisplay_orientation = landscape\ndisplay_mirror_x = 1\ndisplay_mirror_y = 0\nlayer_height = 0.05\ninitial_layer_height = 0.05\nexposure_time = 3\ninitial_exposure_time = 20\n";
                                for(size_t i=0;i<ctb_masks.size();++i) {
                                    const auto png=sla::PNGRasterEncoder{}(ctb_masks[i].data(),4,2,1);
                                    if(!png.size())throw std::runtime_error("Actual CTB conversion source mask could not be encoded");
                                    zip.add_entry("ctb_source0000"+std::to_string(i)+".png",png.data(),png.size());
                                }
                                zip.finalize();
                            }
                            std::ifstream ctb_initial_source(std::filesystem::u8path(ctb_sl1.string()),std::ios::binary);
                            const std::vector<uint8_t> ctb_original_sl1((std::istreambuf_iterator<char>(ctb_initial_source)),std::istreambuf_iterator<char>());
                            ctb_initial_source.close();
                            auto* ctb_button=wxWindow::FindWindowByName("entropy-sla-ctb-check",mainframe);
                            if(ctb_button)ctb_button->UpdateWindowUI();
                            if(!ctb_button || !ctb_button->IsEnabled() ||
                               !wxSetEnv("ENTROPY_WORKSPACE_SMOKE_CTB_INSPECT",from_path(ctb_file)) ||
                               !wxSetEnv("ENTROPY_WORKSPACE_SMOKE_CTB_SOURCE",from_path(ctb_sl1)) ||
                               !wxSetEnv("ENTROPY_WORKSPACE_SMOKE_CTB_OUTPUT",from_path(ctb_output)))
                                throw std::runtime_error("Actual CTB inspection button unavailable");
                            auto ctb_checked=std::make_shared<bool>(false);
                            CallAfter([ctb_checked] {
                                auto* dialog=dynamic_cast<wxDialog*>(wxWindow::FindWindowByName("entropy-sla-ctb-dialog"));
                                if(!dialog)return;
                                auto* detail=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-ctb-detail",dialog));
                                auto* preview=dynamic_cast<wxStaticBitmap*>(wxWindow::FindWindowByName("entropy-sla-ctb-preview",dialog));
                                auto* spin=dynamic_cast<wxSpinCtrl*>(wxWindow::FindWindowByName("entropy-sla-ctb-layer",dialog));
                                auto* show=wxWindow::FindWindowByName("entropy-sla-ctb-layer-show",dialog);
                                auto image_matches=[&](const std::array<unsigned,8>& expected) {
                                    if(!preview || !preview->GetBitmap().IsOk())return false;
                                    const auto image=preview->GetBitmap().ConvertToImage();
                                    if(image.GetWidth()!=4 || image.GetHeight()!=2)return false;
                                    for(int i=0;i<8;++i)if(image.GetRed(i%4,i/4)!=expected[size_t(i)] ||
                                        image.GetGreen(i%4,i/4)!=expected[size_t(i)] || image.GetBlue(i%4,i/4)!=expected[size_t(i)])return false;
                                    return true;
                                };
                                if(detail && spin && show &&
                                    detail->GetValue().Contains(_L("Verified exposure layers")+": 2 / 2") &&
                                    detail->GetValue().Contains(_L("Exposure image dimensions")+": 4 x 2") &&
                                    image_matches({5,5,255,0,129,129,3,255})) {
                                    spin->SetValue(2);
                                    wxCommandEvent event(wxEVT_BUTTON,show->GetId());event.SetEventObject(show);
                                    show->GetEventHandler()->ProcessEvent(event);
                                    *ctb_checked=image_matches({0,0,0,0,0,0,0,0});
                                }
                                auto* convert=wxWindow::FindWindowByName("entropy-sla-ctb-convert",dialog);
                                auto* status=dynamic_cast<wxStaticText*>(wxWindow::FindWindowByName("entropy-sla-ctb-conversion-status",dialog));
                                if(*ctb_checked && convert && convert->IsEnabled() && status) {
                                    wxCommandEvent action(wxEVT_BUTTON,convert->GetId());action.SetEventObject(convert);
                                    convert->GetEventHandler()->ProcessEvent(action);
                                    *ctb_checked=status->GetLabel().Contains(_L("CTB saved and verified with template settings. Verify on the intended printer before use."));
                                } else *ctb_checked=false;
                                dialog->EndModal(*ctb_checked?wxID_OK:wxID_CANCEL);
                            });
                            wxCommandEvent ctb_click(wxEVT_BUTTON,ctb_button->GetId());ctb_click.SetEventObject(ctb_button);
                            ctb_button->GetEventHandler()->ProcessEvent(ctb_click);
                            std::ifstream ctb_source(std::filesystem::u8path(ctb_file.string()),std::ios::binary);
                            const std::vector<uint8_t> ctb_after((std::istreambuf_iterator<char>(ctb_source)),std::istreambuf_iterator<char>());
                            if(!*ctb_checked || ctb_after!=ctb_bytes || find_object()!=object ||
                               plater_->model().objects.size()!=count_before ||
                               plater_->get_partplate_list().get_curr_plate_index()!=plate_before)
                                throw std::runtime_error("Actual CTB archive preview did not match original pixels or changed the file/project");
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: real unencrypted CTB v2 read-only archive layer preview checked, layers=2";
                            const auto ctb_converted=inspect_ctb_v2(ctb_output.string());
                            if(ctb_converted.layers.size()!=2 || ctb_converted.machine!=ctb_machine)
                                throw std::runtime_error("Actual CTB template export metadata mismatch");
                            for(size_t i=0;i<ctb_masks.size();++i) {
                                const auto actual=read_ctb_v2_layer(ctb_output.string(),ctb_converted,i);
                                if(!std::equal(ctb_masks[i].begin(),ctb_masks[i].end(),actual.pixels.begin(),actual.pixels.end()))
                                    throw std::runtime_error("Actual CTB export changed original exposure values");
                            }
                            std::ifstream ctb_source_after(std::filesystem::u8path(ctb_sl1.string()),std::ios::binary);
                            const std::vector<uint8_t> ctb_after_sl1((std::istreambuf_iterator<char>(ctb_source_after)),std::istreambuf_iterator<char>());
                            if(ctb_after_sl1!=ctb_original_sl1)throw std::runtime_error("CTB export changed source SL1");
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: real CTB v2 template export matched two original SL1 exposure layers";
                            auto cbd_bytes=ctb_bytes;
                            ctb_put32(cbd_bytes,0,0x12fd0019);ctb_put32(cbd_bytes,128,4);
                            ctb_put32(cbd_bytes,326,0);ctb_put32(cbd_bytes,334,1);
                            cbd_bytes[220]=0x82;cbd_bytes[221]=2;cbd_bytes[222]=0x81;cbd_bytes[223]=3;
                            std::fill(cbd_bytes.begin()+224,cbd_bytes.begin()+228,0);
                            cbd_bytes[228]=4;cbd_bytes[229]=0x84;
                            const auto cbd_file=file.parent_path()/"workspace-cbddlp-smoke.cbddlp";
                            {
                                std::ofstream out(std::filesystem::u8path(cbd_file.string()),std::ios::binary);
                                out.write(reinterpret_cast<const char*>(cbd_bytes.data()),std::streamsize(cbd_bytes.size()));
                                if(!out)throw std::runtime_error("CBDDLP smoke fixture could not be written");
                            }
                            const auto cbd_sl1=file.parent_path()/"workspace-cbddlp-source.sl1",cbd_output=file.parent_path()/"workspace-cbddlp-converted.cbddlp";
                            const std::array<std::array<uint8_t,8>,2> cbd_masks={{{255,0,255,0,0,255,255,0},{0,255,0,255,255,0,0,255}}};
                            {
                                Zipper zip(cbd_sl1.string(),Zipper::NO_COMPRESSION);
                                zip.add_entry("config.ini");zip<<"jobDir = cbd_source\nnumFast = 1\nnumSlow = 1\nlayerHeight = 0.05\nexpTime = 3\nexpTimeFirst = 20\n";
                                zip.add_entry("prusaslicer.ini");zip<<"display_pixels_x = 4\ndisplay_pixels_y = 2\ndisplay_width = 4\ndisplay_height = 2\ndisplay_orientation = landscape\ndisplay_mirror_x = 1\ndisplay_mirror_y = 0\nlayer_height = 0.05\ninitial_layer_height = 0.05\nexposure_time = 3\ninitial_exposure_time = 20\n";
                                for(size_t i=0;i<cbd_masks.size();++i){
                                    const auto png=sla::PNGRasterEncoder{}(cbd_masks[i].data(),4,2,1);
                                    if(!png.size())throw std::runtime_error("Actual CBDDLP conversion source mask could not be encoded");
                                    zip.add_entry("cbd_source0000"+std::to_string(i)+".png",png.data(),png.size());
                                }
                                zip.finalize();
                            }
                            std::ifstream before_cbd_sl1(std::filesystem::u8path(cbd_sl1.string()),std::ios::binary);
                            const std::vector<uint8_t> cbd_original_sl1((std::istreambuf_iterator<char>(before_cbd_sl1)),std::istreambuf_iterator<char>());
                            before_cbd_sl1.close();
                            if(!wxSetEnv("ENTROPY_WORKSPACE_SMOKE_CTB_INSPECT",from_path(cbd_file))||
                               !wxSetEnv("ENTROPY_WORKSPACE_SMOKE_CTB_SOURCE",from_path(cbd_sl1))||
                               !wxSetEnv("ENTROPY_WORKSPACE_SMOKE_CTB_OUTPUT",from_path(cbd_output)))throw std::runtime_error("CBDDLP smoke paths unavailable");
                            auto cbd_checked=std::make_shared<bool>(false);
                            CallAfter([cbd_checked]{
                                auto* dialog=dynamic_cast<wxDialog*>(wxWindow::FindWindowByName("entropy-sla-ctb-dialog"));
                                if(!dialog)return;
                                auto* detail=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-ctb-detail",dialog));
                                auto* preview=dynamic_cast<wxStaticBitmap*>(wxWindow::FindWindowByName("entropy-sla-ctb-preview",dialog));
                                auto* spin=dynamic_cast<wxSpinCtrl*>(wxWindow::FindWindowByName("entropy-sla-ctb-layer",dialog));
                                auto* show=wxWindow::FindWindowByName("entropy-sla-ctb-layer-show",dialog);
                                auto* convert=wxWindow::FindWindowByName("entropy-sla-ctb-convert",dialog);
                                auto matches=[&](const std::array<unsigned,8>& values){
                                    if(!preview||!preview->GetBitmap().IsOk())return false;
                                    const auto image=preview->GetBitmap().ConvertToImage();
                                    if(image.GetWidth()!=4||image.GetHeight()!=2)return false;
                                    for(int i=0;i<8;++i)if(image.GetRed(i%4,i/4)!=values[size_t(i)]||
                                        image.GetGreen(i%4,i/4)!=values[size_t(i)]||image.GetBlue(i%4,i/4)!=values[size_t(i)])return false;
                                    return true;
                                };
                                if(detail&&spin&&show&&convert&&convert->IsEnabled()&&detail->GetValue().Contains(_L("Unencrypted single-level CBDDLP v2"))&&
                                   detail->GetValue().Contains(_L("Verified exposure layers")+": 2 / 2")&&matches({255,255,0,0,255,0,0,0})){
                                    spin->SetValue(2);wxCommandEvent event(wxEVT_BUTTON,show->GetId());event.SetEventObject(show);show->GetEventHandler()->ProcessEvent(event);
                                    *cbd_checked=matches({0,0,0,0,255,255,255,255});
                                }
                                auto* status=dynamic_cast<wxStaticText*>(wxWindow::FindWindowByName("entropy-sla-ctb-conversion-status",dialog));
                                if(*cbd_checked&&status&&convert){
                                    wxCommandEvent action(wxEVT_BUTTON,convert->GetId());action.SetEventObject(convert);convert->GetEventHandler()->ProcessEvent(action);
                                    *cbd_checked=status->GetLabel().Contains(_L("CBDDLP saved and verified with template settings. Verify on the intended printer before use."));
                                }else *cbd_checked=false;
                                dialog->EndModal(*cbd_checked?wxID_OK:wxID_CANCEL);
                            });
                            wxCommandEvent cbd_click(wxEVT_BUTTON,ctb_button->GetId());cbd_click.SetEventObject(ctb_button);ctb_button->GetEventHandler()->ProcessEvent(cbd_click);
                            std::ifstream cbd_source(std::filesystem::u8path(cbd_file.string()),std::ios::binary);
                            const std::vector<uint8_t> cbd_after((std::istreambuf_iterator<char>(cbd_source)),std::istreambuf_iterator<char>());
                            if(!*cbd_checked||cbd_after!=cbd_bytes||find_object()!=object||plater_->model().objects.size()!=count_before||
                               plater_->get_partplate_list().get_curr_plate_index()!=plate_before)
                                throw std::runtime_error("Actual CBDDLP preview modified source or did not match original bilevel pixels");
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: real CBDDLP v2 single-level read-only preview checked, layers=2";
                            const auto cbd_converted=inspect_ctb_family_v2(cbd_output.string());
                            if(!cbd_converted.cbddlp||cbd_converted.layers.size()!=2||cbd_converted.gray!=0)throw std::runtime_error("CBDDLP output format mismatch");
                            for(size_t i=0;i<cbd_masks.size();++i){
                                const auto actual=read_ctb_family_v2_layer(cbd_output.string(),cbd_converted,i);
                                if(!std::equal(cbd_masks[i].begin(),cbd_masks[i].end(),actual.pixels.begin(),actual.pixels.end()))
                                    throw std::runtime_error("Actual CBDDLP template export changed original exposure values");
                            }
                            std::ifstream cbd_sl1_after(std::filesystem::u8path(cbd_sl1.string()),std::ios::binary);
                            const std::vector<uint8_t> cbd_after_sl1((std::istreambuf_iterator<char>(cbd_sl1_after)),std::istreambuf_iterator<char>());
                            if(cbd_original_sl1!=cbd_after_sl1)throw std::runtime_error("CBDDLP export changed source SL1");
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: real CBDDLP v2 template export preserved two bilevel exposure layers";
                            auto multi_bytes=ctb_fixture();multi_bytes.resize(256,0);
                            std::fill(multi_bytes.begin()+112,multi_bytes.end(),0);
                            ctb_put32(multi_bytes,0,0x12fd0019);ctb_put32(multi_bytes,72,0);ctb_put32(multi_bytes,92,2);
                            const std::array<std::array<uint8_t,2>,4> multi_runs={{{0x82,6},{4,0x84},{0x84,4},{2,0x86}}};
                            for(size_t i=0;i<multi_runs.size();++i){
                                const size_t at=112+i*36;
                                ctb_putfloat(multi_bytes,at,float(i%2+1)*.05f);ctb_putfloat(multi_bytes,at+4,1.f);ctb_putfloat(multi_bytes,at+8,1.f);
                                ctb_put32(multi_bytes,at+12,uint32_t(multi_bytes.size()));ctb_put32(multi_bytes,at+16,2);ctb_put32(multi_bytes,at+24,36);
                                multi_bytes.insert(multi_bytes.end(),multi_runs[i].begin(),multi_runs[i].end());
                            }
                            const uint32_t information=uint32_t(multi_bytes.size());multi_bytes.resize(information+48,0);
                            const std::string multi_machine="CBDDLP AA synthetic";
                            ctb_put32(multi_bytes,104,information);ctb_put32(multi_bytes,108,48);
                            ctb_put32(multi_bytes,information+28,information+48);
                            ctb_put32(multi_bytes,information+32,uint32_t(multi_machine.size()));
                            ctb_put32(multi_bytes,information+44,2);multi_bytes.insert(multi_bytes.end(),multi_machine.begin(),multi_machine.end());
                            const auto multi_file=file.parent_path()/"workspace-cbddlp-aa-smoke.cbddlp";
                            {
                                std::ofstream out(std::filesystem::u8path(multi_file.string()),std::ios::binary);
                                out.write(reinterpret_cast<const char*>(multi_bytes.data()),std::streamsize(multi_bytes.size()));if(!out)throw std::runtime_error("CBDDLP multi-plane fixture could not be written");
                            }
                            const auto original_png=file.parent_path()/"workspace-cbddlp-original.png",original_zip=file.parent_path()/"workspace-cbddlp-original.zip";
                            if(!wxSetEnv("ENTROPY_WORKSPACE_SMOKE_CTB_INSPECT",from_path(multi_file))||
                               !wxSetEnv("ENTROPY_WORKSPACE_SMOKE_CBD_PNG",from_path(original_png))||
                               !wxSetEnv("ENTROPY_WORKSPACE_SMOKE_CBD_ZIP",from_path(original_zip)))throw std::runtime_error("CBDDLP multi-plane fixture paths unavailable");
                            auto multi_checked=std::make_shared<bool>(false);
                            CallAfter([multi_checked]{
                                auto* dialog=dynamic_cast<wxDialog*>(wxWindow::FindWindowByName("entropy-sla-ctb-dialog"));
                                if(!dialog)return;
                                auto* detail=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-ctb-detail",dialog));
                                auto* preview=dynamic_cast<wxStaticBitmap*>(wxWindow::FindWindowByName("entropy-sla-ctb-preview",dialog));
                                auto* spin=dynamic_cast<wxSpinCtrl*>(wxWindow::FindWindowByName("entropy-sla-ctb-layer",dialog));
                                auto* plane=dynamic_cast<wxSpinCtrl*>(wxWindow::FindWindowByName("entropy-sla-cbd-plane",dialog));
                                auto* show=wxWindow::FindWindowByName("entropy-sla-ctb-layer-show",dialog);
                                auto* convert=wxWindow::FindWindowByName("entropy-sla-ctb-convert",dialog);
                                auto matches=[&](const std::array<unsigned,8>& mask){
                                    if(!preview||!preview->GetBitmap().IsOk())return false;
                                    const auto img=preview->GetBitmap().ConvertToImage();
                                    if(img.GetWidth()!=4||img.GetHeight()!=2)return false;
                                    for(int i=0;i<8;++i)if(img.GetRed(i%4,i/4)!=mask[size_t(i)]||img.GetGreen(i%4,i/4)!=mask[size_t(i)]||img.GetBlue(i%4,i/4)!=mask[size_t(i)])return false;
                                    return true;
                                };
                                auto refresh=[&]{wxCommandEvent event(wxEVT_BUTTON,show->GetId());event.SetEventObject(show);show->GetEventHandler()->ProcessEvent(event);};
                                if(detail&&spin&&plane&&plane->IsEnabled()&&show&&convert&&!convert->IsEnabled()&&
                                   detail->GetValue().Contains(_L("Original exposure planes")+": 2 | 4")&&detail->GetValue().Contains(_L("Verified exposure layers")+": 2 / 2")&&
                                   matches({255,255,0,0,0,0,0,0})){
                                    plane->SetValue(2);refresh();
                                    if(matches({255,255,255,255,0,0,0,0})){
                                        spin->SetValue(2);refresh();*multi_checked=matches({0,0,255,255,255,255,255,255});
                                    }
                                }
                                auto* save_png=wxWindow::FindWindowByName("entropy-sla-ctb-original-png",dialog);
                                auto* save_zip=wxWindow::FindWindowByName("entropy-sla-ctb-original-zip",dialog);
                                auto* status=dynamic_cast<wxStaticText*>(wxWindow::FindWindowByName("entropy-sla-ctb-conversion-status",dialog));
                                if(*multi_checked&&save_png&&save_zip&&status){
                                    wxCommandEvent png(wxEVT_BUTTON,save_png->GetId());png.SetEventObject(save_png);save_png->GetEventHandler()->ProcessEvent(png);
                                    *multi_checked=status->GetLabel().Contains(_L("Original exposure PNG saved and pixel-verified."));
                                    if(*multi_checked){
                                        wxCommandEvent zip(wxEVT_BUTTON,save_zip->GetId());zip.SetEventObject(save_zip);save_zip->GetEventHandler()->ProcessEvent(zip);
                                        *multi_checked=status->GetLabel().Contains(_L("Original exposure ZIP saved and all planes verified. Not a printer job."));
                                    }
                                }else *multi_checked=false;
                                dialog->EndModal(*multi_checked?wxID_OK:wxID_CANCEL);
                            });
                            wxCommandEvent multi_click(wxEVT_BUTTON,ctb_button->GetId());multi_click.SetEventObject(ctb_button);ctb_button->GetEventHandler()->ProcessEvent(multi_click);
                            std::ifstream multi_source(std::filesystem::u8path(multi_file.string()),std::ios::binary);
                            const std::vector<uint8_t> multi_after((std::istreambuf_iterator<char>(multi_source)),std::istreambuf_iterator<char>());
                            if(!*multi_checked||multi_after!=multi_bytes||find_object()!=object||plater_->model().objects.size()!=count_before||
                               plater_->get_partplate_list().get_curr_plate_index()!=plate_before)throw std::runtime_error("Actual CBDDLP multi-plane read-only preview mismatch");
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: real CBDDLP v2 separate exposure planes and layers previewed, records=4";
                            std::ifstream png_in(std::filesystem::u8path(original_png.string()),std::ios::binary);
                            const std::vector<uint8_t> png_bytes((std::istreambuf_iterator<char>(png_in)),std::istreambuf_iterator<char>());
                            png::ImageGreyscale original_image{};
                            if(!png::decode_png(png::ReadBuf{png_bytes.data(),png_bytes.size()},original_image)||original_image.cols!=4||original_image.rows!=2||
                               original_image.buf!=std::vector<uint8_t>{0,0,255,255,255,255,255,255}||!boost::filesystem::exists(original_zip))
                                throw std::runtime_error("Actual original plane PNG and ZIP export verification failed");
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: real selected original exposure PNG and four-plane ZIP exported pixel-exact";
                            auto phz_fixture=[] {
        std::vector<uint8_t> bytes(341,0);
        auto put16=[](std::vector<uint8_t>& b,size_t o,unsigned v){b[o]=uint8_t(v);b[o+1]=uint8_t(v>>8);};
        auto put32=[](std::vector<uint8_t>& b,size_t o,uint32_t v){for(size_t i=0;i<4;++i)b[o+i]=uint8_t(v>>(8*i));};
        auto putfloat=[&](std::vector<uint8_t>& b,size_t o,float f){uint32_t v=0;std::memcpy(&v,&f,4);put32(b,o,v);};
        put32(bytes,0,0x9fda83ae);put32(bytes,4,2);putfloat(bytes,8,.05f);putfloat(bytes,12,3.f);putfloat(bytes,16,20.f);
        put32(bytes,20,1);put32(bytes,24,4);put32(bytes,28,2);put32(bytes,36,216);put32(bytes,40,2);put32(bytes,44,296);
        put32(bytes,52,1);put32(bytes,56,1);put16(bytes,60,255);put16(bytes,62,255);putfloat(bytes,72,.1f);
        putfloat(bytes,76,4.f);putfloat(bytes,80,2.f);putfloat(bytes,84,20.f);
        putfloat(bytes,92,1.f);putfloat(bytes,96,1.f);put32(bytes,100,1);
        put32(bytes,144,288);put32(bytes,148,8);put32(bytes,176,28);
        auto layer=[&](size_t off,float z,float exposure,uint32_t address,uint32_t size){
            putfloat(bytes,off,z);putfloat(bytes,off+4,exposure);putfloat(bytes,off+8,1.f);
            put32(bytes,off+12,address);put32(bytes,off+16,size);
        };
        layer(216,.05f,20.f,332,7);layer(252,.1f,3.f,339,2);
        const std::string machine="PHZ test";std::copy(machine.begin(),machine.end(),bytes.begin()+288);
        put32(bytes,296,2);put32(bytes,300,2);put32(bytes,304,328);put32(bytes,308,4);
        put16(bytes,328,0xffff);put16(bytes,330,0x3003);
        // PHZ literal color then low-bit repeat count; unlike CTB RLE7.
        const std::array<uint8_t,9> rle={0x80,1,0x82,0x83,0xfe,2,0xfc,0x80,7};
        std::copy(rle.begin(),rle.end(),bytes.begin()+332);
        return bytes;
    };
                            auto phz_bytes=phz_fixture();
                            auto phz_putfloat=[](std::vector<uint8_t>& b,size_t o,float f){uint32_t v=0;std::memcpy(&v,&f,4);for(size_t i=0;i<4;++i)b[o+i]=uint8_t(v>>(8*i));};
                            phz_putfloat(phz_bytes,108,5.f);phz_putfloat(phz_bytes,112,60.f);phz_putfloat(phz_bytes,116,4.f);
                            phz_putfloat(phz_bytes,120,80.f);phz_putfloat(phz_bytes,124,100.f);phz_putfloat(phz_bytes,128,10.f);
                            phz_putfloat(phz_bytes,132,11.f);phz_putfloat(phz_bytes,136,12.f);
                            const auto phz_file=file.parent_path()/"workspace-phz-smoke.phz";
                            {
                                std::ofstream out(std::filesystem::u8path(phz_file.string()),std::ios::binary);
                                out.write(reinterpret_cast<const char*>(phz_bytes.data()),std::streamsize(phz_bytes.size()));
                                if(!out)throw std::runtime_error("PHZ smoke fixture could not be written");
                            }
                            const auto phz_sl1=file.parent_path()/"workspace-phz-source.sl1";
                            const auto phz_output=file.parent_path()/"workspace-phz-converted.phz";
                            const std::array<std::array<uint8_t,8>,2> phz_masks={{{255,255,32,32,32,0,0,0},{4,7,200,203,255,0,128,127}}};
                            {
                                Zipper zip(phz_sl1.string(),Zipper::NO_COMPRESSION);
                                zip.add_entry("config.ini");zip<<"jobDir = phz_source\nnumFast = 1\nnumSlow = 1\nlayerHeight = 0.05\nexpTime = 3\nexpTimeFirst = 20\n";
                                zip.add_entry("prusaslicer.ini");zip<<"display_pixels_x = 4\ndisplay_pixels_y = 2\ndisplay_width = 4\ndisplay_height = 2\ndisplay_orientation = landscape\ndisplay_mirror_x = 1\ndisplay_mirror_y = 0\nlayer_height = 0.05\ninitial_layer_height = 0.05\nexposure_time = 3\ninitial_exposure_time = 20\n";
                                for(size_t i=0;i<phz_masks.size();++i){
                                    const auto png=sla::PNGRasterEncoder{}(phz_masks[i].data(),4,2,1);
                                    if(!png.size())throw std::runtime_error("Actual PHZ source encode failed");
                                    zip.add_entry("phz_source0000"+std::to_string(i)+".png",png.data(),png.size());
                                }zip.finalize();
                            }
                            std::ifstream phz_initial(std::filesystem::u8path(phz_sl1.string()),std::ios::binary);
                            const std::vector<uint8_t> phz_original_sl1((std::istreambuf_iterator<char>(phz_initial)),std::istreambuf_iterator<char>());
                            phz_initial.close();
                            auto* phz_button=wxWindow::FindWindowByName("entropy-sla-phz-check",mainframe);
                            if(phz_button)phz_button->UpdateWindowUI();
                            const auto phz_original_png=phz_file.parent_path()/"workspace-phz-original.png";
                            const auto phz_original_zip=phz_file.parent_path()/"workspace-phz-original.zip";
                            boost::filesystem::remove(phz_original_png);boost::filesystem::remove(phz_original_zip);
                            if(!phz_button || !phz_button->IsEnabled() ||
                               !wxSetEnv("ENTROPY_WORKSPACE_SMOKE_PHZ_INSPECT",from_path(phz_file)) ||
                               !wxSetEnv("ENTROPY_WORKSPACE_SMOKE_PHZ_SOURCE",from_path(phz_sl1)) ||
                               !wxSetEnv("ENTROPY_WORKSPACE_SMOKE_PHZ_OUTPUT",from_path(phz_output)) ||
                               !wxSetEnv("ENTROPY_WORKSPACE_SMOKE_PHZ_PNG",from_path(phz_original_png)) ||
                               !wxSetEnv("ENTROPY_WORKSPACE_SMOKE_PHZ_ZIP",from_path(phz_original_zip)))
                                throw std::runtime_error("Actual PHZ inspection button unavailable");
                            auto phz_checked=std::make_shared<bool>(false);
                            CallAfter([phz_checked] {
                                auto* dialog=dynamic_cast<wxDialog*>(wxWindow::FindWindowByName("entropy-sla-phz-dialog"));
                                if(!dialog)return;
                                auto* detail=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-phz-detail",dialog));
                                auto* preview=dynamic_cast<wxStaticBitmap*>(wxWindow::FindWindowByName("entropy-sla-phz-preview",dialog));
                                auto* spin=dynamic_cast<wxSpinCtrl*>(wxWindow::FindWindowByName("entropy-sla-phz-layer",dialog));
                                auto* show=wxWindow::FindWindowByName("entropy-sla-phz-layer-show",dialog);
                                auto matches=[&](const std::array<unsigned,8>& expected) {
                                    if(!preview||!preview->GetBitmap().IsOk())return false;
                                    const auto im=preview->GetBitmap().ConvertToImage();
                                    if(im.GetWidth()!=4||im.GetHeight()!=2)return false;
                                    for(int i=0;i<8;++i)if(im.GetRed(i%4,i/4)!=expected[size_t(i)] ||
                                        im.GetGreen(i%4,i/4)!=expected[size_t(i)] || im.GetBlue(i%4,i/4)!=expected[size_t(i)])return false;
                                    return true;
                                };
                                if(detail&&spin&&show&&detail->GetValue().Contains(_L("Verified exposure layers")+": 2 / 2")&&
                                   detail->GetValue().Contains("PHZ test")&&matches({0,0,4,7,255,255,255,248})) {
                                    spin->SetValue(2);wxCommandEvent event(wxEVT_BUTTON,show->GetId());event.SetEventObject(show);
                                    show->GetEventHandler()->ProcessEvent(event);
                                    *phz_checked=matches({0,0,0,0,0,0,0,0});
                                }
                                auto* convert=wxWindow::FindWindowByName("entropy-sla-phz-convert",dialog);
                                auto* status=dynamic_cast<wxStaticText*>(wxWindow::FindWindowByName("entropy-sla-phz-conversion-status",dialog));
                                if(*phz_checked&&convert&&convert->IsEnabled()&&status){
                                    wxCommandEvent action(wxEVT_BUTTON,convert->GetId());action.SetEventObject(convert);
                                    convert->GetEventHandler()->ProcessEvent(action);
                                    *phz_checked=status->GetLabel().Contains(_L("PHZ saved and verified with template settings. Verify on the intended printer before use."));
                                }else *phz_checked=false;
                                auto* save_png=wxWindow::FindWindowByName("entropy-sla-phz-original-png",dialog);
                                auto* save_zip=wxWindow::FindWindowByName("entropy-sla-phz-original-zip",dialog);
                                if(*phz_checked&&save_png&&save_zip&&status&&spin&&show){
                                    spin->SetValue(1);
                                    wxCommandEvent refresh(wxEVT_BUTTON,show->GetId());refresh.SetEventObject(show);show->GetEventHandler()->ProcessEvent(refresh);
                                    wxCommandEvent png_action(wxEVT_BUTTON,save_png->GetId());png_action.SetEventObject(save_png);save_png->GetEventHandler()->ProcessEvent(png_action);
                                    *phz_checked=status->GetLabel().Contains(_L("Original exposure PNG saved and pixel-verified."));
                                    if(*phz_checked){
                                        wxCommandEvent zip_action(wxEVT_BUTTON,save_zip->GetId());zip_action.SetEventObject(save_zip);save_zip->GetEventHandler()->ProcessEvent(zip_action);
                                        *phz_checked=status->GetLabel().Contains(_L("Original exposure ZIP saved and all planes verified. Not a printer job."));
                                    }
                                }else *phz_checked=false;
                                dialog->EndModal(*phz_checked?wxID_OK:wxID_CANCEL);
                            });
                            wxCommandEvent phz_click(wxEVT_BUTTON,phz_button->GetId());phz_click.SetEventObject(phz_button);
                            phz_button->GetEventHandler()->ProcessEvent(phz_click);
                            std::ifstream phz_source(std::filesystem::u8path(phz_file.string()),std::ios::binary);
                            const std::vector<uint8_t> phz_after((std::istreambuf_iterator<char>(phz_source)),std::istreambuf_iterator<char>());
                            if(!*phz_checked||phz_after!=phz_bytes||find_object()!=object||
                               plater_->model().objects.size()!=count_before||
                               plater_->get_partplate_list().get_curr_plate_index()!=plate_before)
                                throw std::runtime_error("Actual PHZ preview did not match original pixels or changed file/project");
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: real unencrypted PHZ v2 archive layer preview checked, layers=2";
                            const auto phz_converted=inspect_phz_v2(phz_output.string());
                            if(phz_converted.layers.size()!=2||phz_converted.machine!="PHZ test")throw std::runtime_error("Actual PHZ template metadata mismatch");
                            for(size_t i=0;i<phz_masks.size();++i){
                                const auto actual=read_phz_v2_layer(phz_output.string(),phz_converted,i);
                                if(!std::equal(phz_masks[i].begin(),phz_masks[i].end(),actual.pixels.begin(),actual.pixels.end()))
                                    throw std::runtime_error("Actual PHZ output did not preserve original SL1 exposures");
                            }
                            std::ifstream phz_source_after(std::filesystem::u8path(phz_sl1.string()),std::ios::binary);
                            const std::vector<uint8_t> phz_after_sl1((std::istreambuf_iterator<char>(phz_source_after)),std::istreambuf_iterator<char>());
                            if(phz_after_sl1!=phz_original_sl1)throw std::runtime_error("PHZ conversion changed original SL1");
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: real PHZ v2 template export matched two original SL1 exposure layers";
                            {
                                std::ifstream input(std::filesystem::u8path(phz_original_png.string()),std::ios::binary);
                                const std::vector<uint8_t> bytes((std::istreambuf_iterator<char>(input)),std::istreambuf_iterator<char>());
                                png::ImageGreyscale image{};
                                if(!png::decode_png(png::ReadBuf{bytes.data(),bytes.size()},image)||image.cols!=4||image.rows!=2||
                                   image.buf!=std::vector<uint8_t>{0,0,4,7,255,255,255,248}||!boost::filesystem::exists(phz_original_zip))
                                    throw std::runtime_error("Actual PHZ original grayscale export verification failed");
                            }
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: real PHZ original grayscale PNG and full ZIP exported pixel-exact";
                            const auto arc_file=file.parent_path()/"workspace-arc-smoke.gcode";
                            const std::string legacy="G5 L2\nG21\n;LAYER:1\nG29 F1\n"
                                ";TYPE:WALL-INNER\nG0 X1 Y2\nG1 X3 Y4\n;TYPE:FILL\nG0 X5 Y6\nG1 X7 Y8\n"
                                ";TYPE:WALL-INNER\nG0 X1 Y2\nG1 X3 Y4\n;TYPE:FILL\nG0 X5 Y6\nG1 X7 Y9\n"
                                ";LAYER:2\n;TYPE:WALL-OUTER\nG0 X0 Y1\nG1 X10 Y11\nG1 X12\nG100\n";
                            {
                                std::ofstream out(std::filesystem::u8path(arc_file.string()),std::ios::binary);
                                out.write(legacy.data(),std::streamsize(legacy.size()));
                                if(!out)throw std::runtime_error("Legacy laser job smoke fixture could not be written");
                            }
                            const auto arc_csv=arc_file.parent_path()/"workspace-arc-statistics.csv";boost::filesystem::remove(arc_csv);
                            const auto arc_summary=inspect_arc_sla_job(arc_file.string());
                            if(arc_summary.total_connected_segments!=8||arc_summary.longest_trace_layer!=1)
                                throw std::runtime_error("Actual ARC raw trace summary mismatch");
                            auto* arc=wxWindow::FindWindowByName("entropy-sla-arc-inspect",mainframe);
                            if(arc)arc->UpdateWindowUI();
                            if(!arc||!arc->IsEnabled()||!wxSetEnv("ENTROPY_WORKSPACE_SMOKE_ARC_INSPECT",from_path(arc_file))||
                               !wxSetEnv("ENTROPY_WORKSPACE_SMOKE_ARC_STATISTICS",from_path(arc_csv)))
                                throw std::runtime_error("Actual legacy laser job inspection unavailable");
                            auto arc_checked=std::make_shared<bool>(false);
                            CallAfter([arc_checked] {
                                auto* dialog=dynamic_cast<wxDialog*>(wxWindow::FindWindowByName("entropy-sla-arc-dialog"));
                                if(!dialog)return;
                                auto* detail=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-arc-detail",dialog));
                                if(detail){
                                    const auto text=detail->GetValue();
                                    *arc_checked=text.Contains(_L("Declared / observed legacy layers")+": 2 / 2")&&
                                        text.Contains(_L("Explicit XY records")+": 10")&&text.Contains(_L("Partial XY records (not reconstructed)")+": 1")&&
                                        text.Contains("X 0.000 .. 10.000 | Y 1.000 .. 11.000")&&
                                        text.Contains(_L("First-layer type groups")+": 4")&&
                                        text.Contains(_L("Same ordered XY and record type"))&&text.Contains(_L("Different ordered XY or record type"));
                                }
                                auto* bitmap=dynamic_cast<wxStaticBitmap*>(wxWindow::FindWindowByName("entropy-sla-arc-preview",dialog));
                                auto* layer=dynamic_cast<wxSpinCtrl*>(wxWindow::FindWindowByName("entropy-sla-arc-layer",dialog));
                                auto* group=dynamic_cast<wxChoice*>(wxWindow::FindWindowByName("entropy-sla-arc-group",dialog));
                                auto* next=wxWindow::FindWindowByName("entropy-sla-arc-next",dialog);
                                auto* layer_detail=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-arc-layer-detail",dialog));
                                auto visible_colors=[&]{
                                    if(!bitmap||!bitmap->GetBitmap().IsOk())return false;
                                    const auto im=bitmap->GetBitmap().ConvertToImage();if(!im.IsOk())return false;
                                    size_t cyan=0,orange=0;
                                    for(int y=0;y<im.GetHeight();++y)for(int x=0;x<im.GetWidth();++x){
                                        if(im.GetRed(x,y)==56&&im.GetGreen(x,y)==216&&im.GetBlue(x,y)==237)++cyan;
                                        if(im.GetRed(x,y)==255&&im.GetGreen(x,y)==165&&im.GetBlue(x,y)==65)++orange;
                                    }
                                    return cyan>0&&orange>0;
                                };
                                if(*arc_checked&&layer&&layer->GetValue()==1&&group&&group->GetCount()==5&&next&&layer_detail&&visible_colors()&&
                                   layer_detail->GetValue().Contains(_L("Visible explicit XY records")+": 8 / 8")){
                                    group->SetSelection(1);wxCommandEvent select(wxEVT_CHOICE,group->GetId());select.SetEventObject(group);
                                    group->GetEventHandler()->ProcessEvent(select);
                                    *arc_checked=layer_detail->GetValue().Contains(_L("Visible explicit XY records")+": 2 / 8")&&visible_colors();
                                    wxCommandEvent advance(wxEVT_BUTTON,next->GetId());advance.SetEventObject(next);
                                    next->GetEventHandler()->ProcessEvent(advance);
                                    *arc_checked=*arc_checked&&layer->GetValue()==2&&group->GetCount()==2&&visible_colors()&&
                                        layer_detail->GetValue().Contains(_L("Visible explicit XY records")+": 2 / 2")&&
                                        layer_detail->GetValue().Contains(_L("Partial XY records (not reconstructed)")+": 1")&&
                                        layer_detail->GetValue().Contains(_L("Connected XY trace segments")+": 1");
                                }else *arc_checked=false;
                                auto* chart=dynamic_cast<wxStaticBitmap*>(wxWindow::FindWindowByName("entropy-sla-arc-statistics-chart",dialog));
                                auto* longest=wxWindow::FindWindowByName("entropy-sla-arc-longest",dialog);
                                auto* export_stats=wxWindow::FindWindowByName("entropy-sla-arc-statistics-save",dialog);
                                if(*arc_checked&&chart&&chart->GetBitmap().IsOk()&&longest&&longest->IsEnabled()&&export_stats&&layer_detail){
                                    const auto image=chart->GetBitmap().ConvertToImage();size_t cyan=0;
                                    for(int y=0;y<image.GetHeight();++y)for(int x=0;x<image.GetWidth();++x)
                                        if(image.GetRed(x,y)==56&&image.GetGreen(x,y)==216&&image.GetBlue(x,y)==237)++cyan;
                                    *arc_checked=cyan>0&&layer_detail->GetValue().Contains(_L("Whole layer raw trace length / longest step")+": 14.142 / 14.142");
                                    wxCommandEvent jump(wxEVT_BUTTON,longest->GetId());jump.SetEventObject(longest);longest->GetEventHandler()->ProcessEvent(jump);
                                    *arc_checked=*arc_checked&&layer->GetValue()==1&&layer_detail->GetValue().Contains(_L("Whole layer raw trace length / longest step")+wxString::Format(": %.3f / %.3f",5.*std::sqrt(8.)+std::sqrt(72.)+std::sqrt(13.),std::sqrt(72.)));
                                    wxCommandEvent save(wxEVT_BUTTON,export_stats->GetId());save.SetEventObject(export_stats);export_stats->GetEventHandler()->ProcessEvent(save);
                                    *arc_checked=*arc_checked&&layer_detail->GetValue().Contains(_L("Original layer statistics CSV saved. Raw XY units, not a printer job."));
                                }else *arc_checked=false;
                                dialog->EndModal(*arc_checked?wxID_OK:wxID_CANCEL);
                            });
                            wxCommandEvent arc_click(wxEVT_BUTTON,arc->GetId());arc_click.SetEventObject(arc);
                            arc->GetEventHandler()->ProcessEvent(arc_click);
                            std::ifstream arc_source(std::filesystem::u8path(arc_file.string()),std::ios::binary);
                            const std::string arc_after((std::istreambuf_iterator<char>(arc_source)),std::istreambuf_iterator<char>());
                            if(!*arc_checked||arc_after!=legacy||find_object()!=object||
                               plater_->model().objects.size()!=count_before||plater_->get_partplate_list().get_curr_plate_index()!=plate_before)
                                throw std::runtime_error("Actual legacy laser inspection did not preserve source/project or compare first-layer path groups");
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: real legacy ARC SLA job inspection checked layer order and distinct first-layer repeats";
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: real original ARC SLA layer preview drew two record colors and switched layers and groups";
                            std::ifstream stats_file(std::filesystem::u8path(arc_csv.string()),std::ios::binary);
                            const std::string stats_csv((std::istreambuf_iterator<char>(stats_file)),std::istreambuf_iterator<char>());
                            if(stats_csv!=arc_sla_layer_statistics_csv(arc_summary)||stats_csv.find("\n1,8,4,4,0,4,1,7,")==std::string::npos||
                                stats_csv.find("\n2,2,1,1,1,1,1,1,")==std::string::npos)
                                throw std::runtime_error("Actual ARC original layer CSV statistics mismatch");
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: real ARC whole-job raw trace chart, longest layer and verified CSV exported";
                            const auto factory_file=file.parent_path()/"workspace-arc-factory.cfg";
                            const auto controller_file=file.parent_path()/"workspace-arc-controller.gcode";
                            const std::string factory="[default]\nbuildareax=100\nbuildareay=101\nbuildareaz=200\nPumpingenable=2\nresintemperature=17\n";
                            const std::string controller="; offline fixture\nM606 X100 Y99 Z200\nM699 R7\nM1000\n";
                            auto write_fixture=[](const auto& path,const std::string& content){
                                std::ofstream out(std::filesystem::u8path(path.string()),std::ios::binary);
                                out.write(content.data(),std::streamsize(content.size()));if(!out)throw std::runtime_error("ARC config fixture write failed");
                            };
                            write_fixture(factory_file,factory);write_fixture(controller_file,controller);
                            auto* configs=wxWindow::FindWindowByName("entropy-sla-arc-config",mainframe);
                            if(configs)configs->UpdateWindowUI();
                            if(!configs||!configs->IsEnabled()||!wxSetEnv("ENTROPY_WORKSPACE_SMOKE_ARC_CFG",from_path(factory_file))||
                               !wxSetEnv("ENTROPY_WORKSPACE_SMOKE_ARC_CONTROLLER",from_path(controller_file)))
                                throw std::runtime_error("Actual ARC configuration source inspection unavailable");
                            auto config_checked=std::make_shared<bool>(false);
                            CallAfter([config_checked]{
                                auto* dialog=dynamic_cast<wxDialog*>(wxWindow::FindWindowByName("entropy-sla-arc-config-dialog"));
                                if(!dialog)return;
                                auto* detail=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-arc-config-detail",dialog));
                                if(detail){
                                    const auto t=detail->GetValue();
                                    *config_checked=t.Contains(_L("Factory CFG settings")+": 5")&&t.Contains(_L("Controller records")+": 3")&&
                                        t.Contains("Pumpingenable=2")&&t.Contains("M699 R7")&&
                                        t.Contains("buildareax = 100 | M606 X = 100 | "+_L("Same numeric value"))&&
                                        t.Contains("buildareay = 101 | M606 Y = 99 | "+_L("Different numeric values"));
                                }
                                dialog->EndModal(*config_checked?wxID_OK:wxID_CANCEL);
                            });
                            wxCommandEvent config_click(wxEVT_BUTTON,configs->GetId());config_click.SetEventObject(configs);
                            configs->GetEventHandler()->ProcessEvent(config_click);
                            auto read_fixture=[](const auto& path){
                                std::ifstream in(std::filesystem::u8path(path.string()),std::ios::binary);
                                return std::string(std::istreambuf_iterator<char>(in),std::istreambuf_iterator<char>());
                            };
                            if(!*config_checked||read_fixture(factory_file)!=factory||read_fixture(controller_file)!=controller||
                               find_object()!=object||plater_->model().objects.size()!=count_before||
                               plater_->get_partplate_list().get_curr_plate_index()!=plate_before)
                                throw std::runtime_error("Actual ARC source inspection did not preserve raw values, mismatches and source/project");
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: real ARC raw configuration inspection preserved enum and distinct source mismatch";
                            auto* hub=wxWindow::FindWindowByName("entropy-sla-laser-workspace",mainframe);
                            auto* vectors_hidden=wxWindow::FindWindowByName("entropy-sla-laser-vectors",mainframe);
                            if(hub)hub->UpdateWindowUI();
                            if(!hub||!hub->IsEnabled()||!hub->IsShown()||!vectors_hidden||vectors_hidden->IsShown()||
                               arc->IsShown()||configs->IsShown()||
                               !wxSetEnv("ENTROPY_WORKSPACE_SMOKE_ARC_CFG",from_path(factory_file))||
                               !wxSetEnv("ENTROPY_WORKSPACE_SMOKE_ARC_CONTROLLER",from_path(controller_file)))
                                throw std::runtime_error("Consolidated laser SLA analysis workspace unavailable");
                            const bool vectors_ready=!plater_->background_process().running()&&!plater_->is_export_gcode_scheduled()&&
                                !plater_->is_background_process_update_scheduled()&&plater_->get_ui_job_worker().is_idle()&&
                                plater_->sla_print().exposure_stack_ready();
                            auto hub_checked=std::make_shared<bool>(false);
                            auto routed=std::make_shared<bool>(false);
                            // The selector ends its modal loop before the next
                            // dialog opens. A queued CallAfter can run in that
                            // transition, before the destination exists. Drive
                            // both real dialogs with a bounded independent timer.
                            wxTimer route_timer;
                            bool selected_route=false;
                            int route_ticks=0;
                            route_timer.Bind(wxEVT_TIMER,[hub_checked,routed,vectors_ready,&route_timer,&selected_route,&route_ticks](wxTimerEvent&){
                                ++route_ticks;
                                auto* selector=dynamic_cast<wxDialog*>(wxWindow::FindWindowByName("entropy-sla-laser-workspace-dialog"));
                                auto* result=dynamic_cast<wxDialog*>(wxWindow::FindWindowByName("entropy-sla-arc-config-dialog"));
                                if(!selected_route&&selector&&selector->IsModal()){
                                    auto* native=wxWindow::FindWindowByName("entropy-sla-laser-workspace-native",selector);
                                    auto* legacy=wxWindow::FindWindowByName("entropy-sla-laser-workspace-arc",selector);
                                    auto* config=wxWindow::FindWindowByName("entropy-sla-laser-workspace-config",selector);
                                    auto* state=dynamic_cast<wxStaticText*>(wxWindow::FindWindowByName("entropy-sla-laser-workspace-status",selector));
                                    *hub_checked=native&&native->IsEnabled()==vectors_ready&&legacy&&legacy->IsEnabled()&&config&&config->IsEnabled()&&state&&
                                        state->GetLabel().Contains(vectors_ready?_L("Native slice geometry ready"):_L("Slice the active resin plate first to enable native geometry analysis."));
                                    if(!*hub_checked){route_timer.Stop();selector->EndModal(wxID_CANCEL);return;}
                                    selected_route=true;
                                    BOOST_LOG_TRIVIAL(info)<<"Workspace smoke diagnostic: dedicated laser selector validated, opening configuration";
                                    wxCommandEvent click(wxEVT_BUTTON,config->GetId());click.SetEventObject(config);
                                    config->GetEventHandler()->ProcessEvent(click);
                                }else if(selected_route&&result&&result->IsModal()){
                                    auto* detail=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-arc-config-detail",result));
                                    *routed=detail&&detail->GetValue().Contains("Pumpingenable=2")&&detail->GetValue().Contains("M699 R7");
                                    route_timer.Stop();
                                    result->EndModal(*routed?wxID_OK:wxID_CANCEL);
                                }else if(route_ticks>200){
                                    route_timer.Stop();
                                    BOOST_LOG_TRIVIAL(error)<<"Dedicated laser workspace route timed out, selected="<<selected_route;
                                    if(selector&&selector->IsModal())selector->EndModal(wxID_CANCEL);
                                    if(result&&result->IsModal())result->EndModal(wxID_CANCEL);
                                }
                            });
                            if(!route_timer.Start(50))throw std::runtime_error("Could not start dedicated laser workspace regression timer");
                            wxCommandEvent hub_click(wxEVT_BUTTON,hub->GetId());hub_click.SetEventObject(hub);
                            hub->GetEventHandler()->ProcessEvent(hub_click);
                            route_timer.Stop();
                            if(!*hub_checked||!*routed||read_fixture(factory_file)!=factory||read_fixture(controller_file)!=controller||
                               find_object()!=object||plater_->model().objects.size()!=count_before||
                               plater_->get_partplate_list().get_curr_plate_index()!=plate_before)
                                throw std::runtime_error("Laser SLA workspace did not route read-only source evidence safely");
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: real dedicated laser SLA workspace gated native geometry and routed ARC source evidence";

                            // All preceding project checks are complete. Install
                            // a real closed, tessellated cylinder on the first
                            // volume, away from the other existing model part.
                            indexed_triangle_set cylinder;
                            constexpr int facets=64;
                            for(double z:{0.,10.})for(int i=0;i<facets;++i) {
                                const double theta=2.*std::acos(-1.)*i/facets;
                                cylinder.vertices.emplace_back(float(30.+5.*std::cos(theta)),float(5.+5.*std::sin(theta)),float(z));
                            }
                            cylinder.vertices.emplace_back(30.f,5.f,0.f);cylinder.vertices.emplace_back(30.f,5.f,10.f);
                            for(int i=0;i<facets;++i) {
                                const int j=(i+1)%facets;
                                cylinder.indices.emplace_back(i,j,facets+j);cylinder.indices.emplace_back(i,facets+j,facets+i);
                                cylinder.indices.emplace_back(2*facets,j,i);cylinder.indices.emplace_back(2*facets+1,facets+i,facets+j);
                            }
                            auto* volume=object->volumes.front();volume->set_mesh(TriangleMesh(cylinder));
                            volume->set_new_unique_id();volume->calculate_convex_hull();volume->invalidate_convex_hull_2d();
                            object->invalidate_bounding_box();object->sla_support_points.clear();object->sla_points_status=sla::PointsStatus::NoPoints;
                            object->sla_drain_holes.clear();
                            object->config.set_key_value("supports_enable",new ConfigOptionBool(false));
                            object->config.set_key_value("pad_enable",new ConfigOptionBool(false));
                            object->config.set_key_value("hollowing_enable",new ConfigOptionBool(false));
                            plater_->changed_mesh(0);mainframe->select_tab(TAB_ID_PREPARE);plater_->select_view_3D("3D");
                            plater_->select_all();*repair_stage=228;timer->Start(1800);return;
                        }
                        if(*repair_stage==228) {
                            auto* object=find_object();auto* view=plater_->get_view3D_canvas3D();
                            if(!object||!view||!plater_->is_view3D_shown())return;
                            if(object->volumes.size()!=2||object->volumes.front()->mesh().its.vertices.size()!=130)
                                throw std::runtime_error("Real circular edge fixture geometry missing");
                            plater_->select_all();view->select_view("top");view->zoom_to_selection();
                            view->enable_render(true);view->render(false);
                            auto& gizmos=view->get_gizmos_manager();
                            if(gizmos.get_current_type()!=GLGizmosManager::Measure&&!gizmos.open_gizmo(GLGizmosManager::Measure))
                                throw std::runtime_error("Actual circular edge measure gizmo unavailable");
                            view->render(false);
                            auto* measure=dynamic_cast<GLGizmoMeasure*>(gizmos.get_current());
                            const GLVolume* displayed=nullptr;
                            for(const auto* vol:view->get_volumes().volumes)
                                if(vol&&vol->object_idx()==0&&vol->instance_idx()==0&&vol->volume_idx()==0&&vol->is_active&&!vol->disabled&&!vol->is_modifier){displayed=vol;break;}
                            if(!measure||!displayed)throw std::runtime_error("Actual circular edge viewport mesh unavailable");
                            Transform3d scene=(displayed->get_instance_transformation()*displayed->get_volume_transformation()).get_matrix();
                            scene.translation().z()+=displayed->get_sla_shift_z();
                            const Vec3d expected_center=scene*Vec3d(30.,5.,10.);
                            const double expected_radius=(scene.linear()*Vec3d(5.,0.,0.)).norm();
                            const std::array<Vec3d,2> positions={Vec3d(34.8,5.1,10.),Vec3d(30.,5.,10.)};
                            const auto projection=CameraUtils::project(plater_->get_camera(),std::vector<Vec3d>{scene*positions[0],scene*positions[1]});
                            if(projection.size()!=2)throw std::runtime_error("Actual ring projection unavailable");
                            std::array<Vec2d,2> pixels;
                            for(size_t i=0;i<2;++i) {
                                pixels[i]=Vec2d(std::round(projection[i].x()),std::round(projection[i].y()));
                                const auto hit=view->pick_sla_visible_face(pixels[i]);
                                if(!hit||(scene.inverse()*hit->position.cast<double>()-positions[i]).norm()>.3)
                                    throw std::runtime_error("Actual circular edge click did not hit real cylinder planar cap");
                            }
                            const auto mesh_before=object->volumes.front()->mesh().its;
                            const auto pose=object->instances.front()->get_matrix();
                            auto click=[&](const Vec2d& pixel) {
                                auto mouse=[&](wxEventType type,bool down) {
                                    wxMouseEvent event(type);event.SetEventObject(view->get_wxglcanvas());
                                    event.SetX(int(pixel.x()));event.SetY(int(pixel.y()));
                                    event.SetAltDown(true);event.SetControlDown(true);event.SetShiftDown(true);event.SetLeftDown(down);
                                    view->get_wxglcanvas()->GetEventHandler()->ProcessEvent(event);
                                };
                                mouse(wxEVT_MOTION,false);view->render(false);
                                mouse(wxEVT_LEFT_DOWN,true);mouse(wxEVT_LEFT_UP,false);view->render(false);
                            };
                            click(pixels[0]);const auto edge=measure->sla_circular_edge();
                            if(!edge||!measure->sla_edge_dimension_rendered()||edge->boundary.size()!=64||
                                (edge->center-expected_center).norm()>.001||std::abs(edge->radius-expected_radius)>.001||edge->max_radial_error>.001)
                                throw std::runtime_error("Actual circular edge did not match all 64 mesh boundary vertices and physical radius");
                            for(const auto& p:edge->boundary)if(std::abs((p-expected_center).norm()-expected_radius)>.001)
                                throw std::runtime_error("Actual ring overlay included non-circular mesh vertex");
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: real SLA circular mesh edge radius="<<edge->radius<<", vertices=64";
                            click(pixels[1]);
                            if(measure->sla_circular_edge()||measure->sla_edge_dimension_rendered())
                                throw std::runtime_error("Actual circular edge retained stale geometry when picked away from edge");
                            gizmos.open_gizmo(GLGizmosManager::Measure);
                            if(!object->instances.front()->get_matrix().matrix().isApprox(pose.matrix(),1e-6)||
                               object->volumes.front()->mesh().its.vertices!=mesh_before.vertices||
                               object->volumes.front()->mesh().its.indices!=mesh_before.indices)
                                throw std::runtime_error("Circular mesh measurement changed source geometry");
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: actual circular edge miss cleared result and preserved geometry";
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: PASS four GUI transitions with two plates and SLA STL import and LCD export";
                            timer->Stop();return;
                        }
                        if (*repair_stage == 16) {
                            auto* object = find_object();
                            const auto* printed = object ? plater_->sla_print().get_print_object_by_model_object_id(object->id()) : nullptr;
                            if (!object || !printed || !printed->is_step_done(slaposSupportTree)) return;
                            if (printed->support_mesh().empty())
                                throw std::runtime_error("Support intersection fixture has no generated support triangles");
                            plater_->select_all();
                            auto* quality = wxWindow::FindWindowByName("entropy-sla-support-quality",mainframe);
                            if (quality) quality->UpdateWindowUI();
                            if (!quality || !quality->IsEnabled()) throw std::runtime_error("Support quality button unavailable");
                            const auto expected_faces = printed->support_mesh().its.indices.size();
                            const auto quality_report = printed->support_quality();
                            const auto& expected = quality_report.mesh_intersections;
                            if (!expected.evaluated || expected.limited || expected.reviewed_faces != expected_faces)
                                throw std::runtime_error("Real generated support mesh was not completely surface-scanned");
                            const auto& containment = quality_report.containment;
                            const auto expected_support_vertices = printed->support_mesh().its.vertices.size();
                            if (containment.reverse_unavailable || !containment.support_in_model.evaluated ||
                                containment.support_in_model.limited || !containment.model_in_support.evaluated ||
                                containment.model_in_support.limited ||
                                containment.support_in_model.reviewed != expected_support_vertices ||
                                containment.model_in_support.reviewed != containment.model_in_support.vertices ||
                                containment.model_in_support.vertices == 0)
                                throw std::runtime_error("Real generated support mesh was not reviewed in both containment directions");
                            const auto expected_model_vertices = containment.model_in_support.vertices;
                            const auto& member_report = quality_report.member_clearance;
                            if (!member_report.evaluated || member_report.limited ||
                                member_report.members == 0 || member_report.valid_members == 0 ||
                                member_report.valid_members + member_report.invalid_members != member_report.members ||
                                member_report.pillars == 0)
                                throw std::runtime_error("Generated support tree metadata was not clearance-scanned");
                            const auto expected_members = member_report.members;
                            const auto& actual_mesh_review=member_report.mesh_review;
                            if(!actual_mesh_review.evaluated || actual_mesh_review.limited || actual_mesh_review.members!=expected_members ||
                               actual_mesh_review.valid_members+actual_mesh_review.invalid_members!=expected_members ||
                               actual_mesh_review.valid_members==0)
                                throw std::runtime_error("Actual straight-member mesh review unavailable or incomplete");
                            const auto expected_mesh_members=actual_mesh_review.valid_members,expected_mesh_pairs=actual_mesh_review.reviewed_pairs;
                            const auto& aux=member_report.auxiliary_mesh_review;
                            if(!aux.pairs.evaluated || aux.pairs.limited || aux.heads==0 || aux.pedestals==0 ||
                               aux.pairs.reviewed_pairs==0 || aux.pairs.surface_pairs==0 || aux.mesh_triangles==0 ||
                               aux.meshed_components==0 || aux.meshed_components>aux.pairs.members ||
                               aux.pairs.sweep_pairs==0 ||
                               aux.pairs.members!=aux.straight+aux.heads+aux.junctions+aux.pedestals+aux.anchors ||
                               aux.pairs.valid_members+aux.pairs.invalid_members!=aux.pairs.members)
                                throw std::runtime_error("Actual native support auxiliary component review unavailable or incomplete");
                            const auto expected_aux_heads=aux.heads,expected_aux_bases=aux.pedestals,
                                expected_aux_pairs=aux.pairs.reviewed_pairs,expected_aux_contacts=aux.pairs.surface_pairs,
                                expected_aux_meshed=aux.meshed_components,expected_aux_sweep=aux.pairs.sweep_pairs;
                            if(member_report.inspections.empty())throw std::runtime_error("Actual generated member metadata missing");
                            const auto inspected=member_report.inspections.front();
                            const auto member_lines=sla::support_member_outline(inspected.member);
                            if(member_lines.size()!=74)throw std::runtime_error("Actual generated member has no valid physical outline");
                            const size_t expected_markers=quality_report.unflagged_contact_markers.size()+quality_report.flagged_contact_markers.size()+
                                expected.outside_tip_face_markers.size()+containment.support_in_model.outside_tip_vertex_markers.size()+
                                containment.model_in_support.outside_tip_vertex_markers.size();
                            if(!expected_markers)throw std::runtime_error("No actual support quality sample markers for fixture");
                            timer->Stop();
                            auto checked = std::make_shared<bool>(false);
                            auto member_checked=std::make_shared<bool>(false);
                            CallAfter([checked, member_checked, inspected, expected_faces, expected_support_vertices, expected_model_vertices, expected_members, expected_markers, expected_mesh_members, expected_mesh_pairs,
                                expected_aux_heads, expected_aux_bases, expected_aux_pairs, expected_aux_contacts,
                                expected_aux_meshed,expected_aux_sweep] {
                                auto* dialog = dynamic_cast<wxDialog*>(wxWindow::FindWindowByName("entropy-sla-support-quality-dialog"));
                                if (!dialog) return;
                                auto* details = dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-support-quality-report",dialog));
                                if (details) {
                                    const wxString marker = _L("Support triangles reviewed") +
                                        wxString::Format(": %llu", static_cast<unsigned long long>(expected_faces));
                                    const wxString support_marker = _L("Support vertices reviewed") +
                                        wxString::Format(": %llu", static_cast<unsigned long long>(expected_support_vertices));
                                    const wxString model_marker = _L("Model vertices reviewed") +
                                        wxString::Format(": %llu", static_cast<unsigned long long>(expected_model_vertices));
                                    const wxString member_marker = _L("Generated straight support members") +
                                        wxString::Format(": %llu", static_cast<unsigned long long>(expected_members));
                                    auto* overlay=dynamic_cast<wxCheckBox*>(wxWindow::FindWindowByName("entropy-sla-support-quality-markers",dialog));
                                    const wxString overlay_marker=_L("3D support quality markers")+
                                        wxString::Format(": %llu",static_cast<unsigned long long>(expected_markers));
                                    if(overlay && overlay->IsEnabled())overlay->SetValue(true);
                                    *checked = overlay && overlay->IsEnabled() && overlay->GetValue() &&
                                        details->GetValue().Contains(overlay_marker) && details->GetValue().Contains(member_marker) &&
                                        details->GetValue().Contains(_L("Suspected body proximity pairs")) &&
                                        details->GetValue().Contains(_L("Actual polygonal members reviewed")+
                                            wxString::Format(": %llu",static_cast<unsigned long long>(expected_mesh_members))) &&
                                        details->GetValue().Contains(_L("Actual member mesh pairs checked")+
                                            wxString::Format(": %llu",static_cast<unsigned long long>(expected_mesh_pairs))) &&
                                        details->GetValue().Contains(_L("Generated support tip heads")+
                                            wxString::Format(": %llu",static_cast<unsigned long long>(expected_aux_heads))) &&
                                        details->GetValue().Contains(_L("Generated individual bases")+
                                            wxString::Format(": %llu",static_cast<unsigned long long>(expected_aux_bases))) &&
                                        details->GetValue().Contains(_L("Actual auxiliary mesh pairs checked")+
                                            wxString::Format(": %llu",static_cast<unsigned long long>(expected_aux_pairs))) &&
                                        details->GetValue().Contains(_L("Auxiliary surface contact pairs")+
                                            wxString::Format(": %llu",static_cast<unsigned long long>(expected_aux_contacts))) &&
                                        details->GetValue().Contains(_L("Auxiliary components actually meshed")+
                                            wxString::Format(": %llu",static_cast<unsigned long long>(expected_aux_meshed))) &&
                                        details->GetValue().Contains(_L("Auxiliary review swept pairs")+
                                            wxString::Format(": %llu",static_cast<unsigned long long>(expected_aux_sweep))) &&
                                        details->GetValue().Contains(_L("Review actual component pairs (first 100)")) &&
                                        details->GetValue().Contains(marker) &&
                                        details->GetValue().Contains(_L("Pairs outside the tip contact envelope")) &&
                                        details->GetValue().Contains(support_marker) && details->GetValue().Contains(model_marker);
                                    auto* choice=dynamic_cast<wxChoice*>(wxWindow::FindWindowByName("entropy-sla-support-member-choice",dialog));
                                    auto* member_details=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-support-member-detail",dialog));
                                    if(choice && choice->IsEnabled() && choice->GetCount()>1 && member_details) {
                                        choice->SetSelection(1);
                                        wxCommandEvent event(wxEVT_CHOICE,choice->GetId());
                                        event.SetEventObject(choice);event.SetInt(1);
                                        choice->GetEventHandler()->ProcessEvent(event);
                                        const auto value=member_details->GetValue();
                                        *member_checked=value.Contains(wxString::Format("#%llu",static_cast<unsigned long long>(inspected.index+1))) &&
                                            value.Contains(_L("Member axis length (mm)")+wxString::Format(": %.3f",(inspected.member.end-inspected.member.start).norm())) &&
                                            value.Contains(_L("Endpoint diameters (mm)")+wxString::Format(": %.3f / %.3f",2.*inspected.member.start_radius,2.*inspected.member.end_radius)) &&
                                            value.Contains(_L("Print-frame start / end (mm)")+wxString::Format(": (%.3f, %.3f, %.3f) / (%.3f, %.3f, %.3f)",inspected.member.start.x(),inspected.member.start.y(),inspected.member.start.z(),inspected.member.end.x(),inspected.member.end.y(),inspected.member.end.z()));
                                    }
                                }
                                dialog->EndModal(wxID_OK);
                            });
                            wxCommandEvent click(wxEVT_BUTTON, quality->GetId());
                            click.SetEventObject(quality);
                            quality->GetEventHandler()->ProcessEvent(click);
                            if (!*checked) throw std::runtime_error("Real support quality dialog did not present triangle scan results");
                            BOOST_LOG_TRIVIAL(info) << "Workspace smoke: real SLA support triangle quality dialog reviewed faces=" << expected_faces;
                            BOOST_LOG_TRIVIAL(info) << "Workspace smoke: real SLA dual containment dialog reviewed support vertices="
                                << expected_support_vertices << ", model vertices=" << expected_model_vertices;
                            BOOST_LOG_TRIVIAL(info) << "Workspace smoke: real SLA member clearance dialog reviewed members=" << expected_members;
                            BOOST_LOG_TRIVIAL(info) << "Workspace smoke: actual SLA member mesh dialog reviewed members=" << expected_mesh_members
                                << ", mesh pairs=" << expected_mesh_pairs;
                            BOOST_LOG_TRIVIAL(info) << "Workspace smoke: actual SLA auxiliary component review heads="
                                << expected_aux_heads << ", bases=" << expected_aux_bases << ", pairs=" << expected_aux_pairs;
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: actual SLA auxiliary lazy meshes="<<expected_aux_meshed
                                <<", swept pairs="<<expected_aux_sweep;
                            auto* quality_view=plater_->get_view3D_canvas3D();
                            if(!quality_view)throw std::runtime_error("Actual support quality marker view unavailable");
                            // render(true) only initializes the canvas. Force the actual scene pass
                            // after the modal closes, when the newly chosen overlay is first installed.
                            quality_view->enable_render(true);quality_view->render(false);
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: support quality draw expected="<<expected_markers
                                <<", rendered="<<quality_view->sla_support_quality_rendered_count()
                                <<", retained="<<quality_view->has_sla_support_quality_markers(object->id().id,object->instances.front()->id().id);
                            if(quality_view->sla_support_quality_rendered_count()!=expected_markers ||
                                !quality_view->has_sla_support_quality_markers(object->id().id,object->instances.front()->id().id))
                                throw std::runtime_error("Actual support quality markers were not rendered");
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: real SLA support quality markers presented, markers="<<expected_markers;
                            if(!*member_checked || !quality_view->has_sla_member_inspection() ||
                                quality_view->sla_member_inspection_rendered_lines()!=member_lines.size()/2)
                                throw std::runtime_error("Actual selected support member details or outline failed");
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: real SLA support member inspected and outlined, lines="<<member_lines.size()/2;
                            // Inspect real selected model wall samples and
                            // exercise the threshold control on the same native dialog.
                            const auto wall=printed->wall_thickness_report(2.);
                            if (!wall.evaluated || wall.limited || !wall.samples || !wall.measured ||
                                wall.measured+wall.uncertain!=wall.samples)
                                throw std::runtime_error("Actual SLA wall geometry could not be sampled");
                            auto* wall_button=wxWindow::FindWindowByName("entropy-sla-wall-thickness",mainframe);
                            if (wall_button) wall_button->UpdateWindowUI();
                            if (!wall_button || !wall_button->IsEnabled())
                                throw std::runtime_error("SLA wall thickness button unavailable");
                            const auto cavity=printed->cavity_report();
                            if (!cavity.evaluated || cavity.limited || cavity.layers==0 || cavity.checked_layers!=cavity.layers)
                                throw std::runtime_error("Actual model-only cavity analysis did not complete");
                            const auto wall_markers=printed->wall_thickness_report(20.);
                            if (!wall_markers.evaluated || wall_markers.risk_markers.empty())
                                throw std::runtime_error("Actual SLA model has no measurable marker fixture");
                            auto wall_checked=std::make_shared<bool>(false);
                            auto cavity_checked=std::make_shared<bool>(false);
                            auto marker_checked=std::make_shared<bool>(false);
                            CallAfter([wall_checked,cavity_checked,marker_checked,marker_count=wall_markers.risk_markers.size(),
                                       measured=wall.measured,samples=wall.samples,
                                       cavity_layers=cavity.layers,enclosed=cavity.enclosed_components] {
                                auto* dialog=dynamic_cast<wxDialog*>(wxWindow::FindWindowByName("entropy-sla-wall-dialog"));
                                if (!dialog) return;
                                auto* threshold=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-wall-threshold",dialog));
                                auto* scan=wxWindow::FindWindowByName("entropy-sla-wall-scan",dialog);
                                auto* detail=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-wall-detail",dialog));
                                if (threshold && scan && detail) {
                                    threshold->SetValue("2.0");
                                    wxCommandEvent event(wxEVT_BUTTON,scan->GetId());
                                    event.SetEventObject(scan);
                                    scan->GetEventHandler()->ProcessEvent(event);
                                    const auto value=detail->GetValue();
                                    *wall_checked=value.Contains(_L("Thin wall threshold (mm)")+": 2.000") &&
                                        value.Contains(_L("Wall samples measured")+wxString::Format(": %llu",static_cast<unsigned long long>(measured))) &&
                                        value.Contains(_L("Wall samples attempted")+wxString::Format(": %llu",static_cast<unsigned long long>(samples))) &&
                                        value.Contains(_L("Smallest measured normal chord"));
                                    auto* cavity_button=wxWindow::FindWindowByName("entropy-sla-cavity-scan",dialog);
                                    if (cavity_button) {
                                        wxCommandEvent event(wxEVT_BUTTON,cavity_button->GetId());
                                        event.SetEventObject(cavity_button);
                                        cavity_button->GetEventHandler()->ProcessEvent(event);
                                        const auto cavity_text=detail->GetValue();
                                        *cavity_checked=cavity_text.Contains(_L("Cavity layers checked")+
                                            wxString::Format(": %llu",static_cast<unsigned long long>(cavity_layers))) &&
                                            cavity_text.Contains(_L("Enclosed cavity components")+
                                            wxString::Format(": %llu",static_cast<unsigned long long>(enclosed))) &&
                                            cavity_text.Contains(_L("Estimated enclosed void volume"));
                                    }
                                    auto* show=dynamic_cast<wxCheckBox*>(wxWindow::FindWindowByName("entropy-sla-wall-markers",dialog));
                                    if (show && show->IsEnabled()) {
                                        threshold->SetValue("20.0");
                                        show->SetValue(true);
                                        wxCommandEvent event(wxEVT_CHECKBOX,show->GetId());
                                        event.SetEventObject(show);
                                        event.SetInt(1);
                                        show->GetEventHandler()->ProcessEvent(event);
                                        *marker_checked=detail->GetValue().Contains(_L("Thin wall threshold (mm)")+": 20.000") &&
                                            detail->GetValue().Contains(_L("Available 3D risk markers")+
                                                wxString::Format(": %llu",static_cast<unsigned long long>(marker_count)));
                                    }
                                }
                                dialog->EndModal(wxID_OK);
                            });
                            wxCommandEvent wall_click(wxEVT_BUTTON,wall_button->GetId());
                            wall_click.SetEventObject(wall_button);
                            wall_button->GetEventHandler()->ProcessEvent(wall_click);
                            if (!*wall_checked) throw std::runtime_error("Actual SLA wall report threshold recalculation failed");
                            if (!*cavity_checked) throw std::runtime_error("Actual SLA cavity report button did not present model-only results");
                            BOOST_LOG_TRIVIAL(info) << "Workspace smoke: real SLA cavity dialog reviewed layers=" << cavity.layers << ", enclosed=" << cavity.enclosed_components;
                            BOOST_LOG_TRIVIAL(info) << "Workspace smoke: real SLA wall thickness dialog recalculated samples=" << wall.samples
                                << ", measured=" << wall.measured;
                            // Configure the actual drain editor, then place an
                            // angled hole through the real Ctrl+Shift viewport event.
                            auto* view=plater_->get_view3D_canvas3D();
                            if (!view || !object->sla_drain_holes.empty())
                                throw std::runtime_error("Expected clean SLA drain placement fixture");
                            if (!*marker_checked)
                                throw std::runtime_error("Real SLA risk marker checkbox did not use measured sample geometry");
                            view->enable_render(true); view->render(true);
                            if (view->sla_wall_risk_rendered_count()!=wall_markers.risk_markers.size())
                                throw std::runtime_error("Actual OpenGL risk glyph pass did not render all selected samples");
                            BOOST_LOG_TRIVIAL(info) << "Workspace smoke: real SLA wall risk points presented, markers=" << view->sla_wall_risk_rendered_count();
                            auto* drain_button=wxWindow::FindWindowByName("entropy-sla-drain-holes",mainframe);
                            if (drain_button) drain_button->UpdateWindowUI();
                            if (!drain_button || !drain_button->IsEnabled())
                                throw std::runtime_error("Real SLA drain configuration button unavailable");
                            auto configured=std::make_shared<bool>(false);
                            CallAfter([configured]{
                                auto* dialog=dynamic_cast<wxDialog*>(wxWindow::FindWindowByName("entropy-sla-drain-config"));
                                if (!dialog) return;
                                auto* dia=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-drain-diameter",dialog));
                                auto* dep=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-drain-depth",dialog));
                                auto* tilt=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-drain-tilt",dialog));
                                auto* az=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-drain-azimuth",dialog));
                                if (dia && dep && tilt && az) {
                                    dia->SetValue("2.0"); dep->SetValue("5.0"); tilt->SetValue("30.0"); az->SetValue("0.0");
                                    *configured=true;
                                }
                                dialog->EndModal(*configured?wxID_OK:wxID_CANCEL);
                            });
                            wxCommandEvent drain_click(wxEVT_BUTTON,drain_button->GetId());
                            drain_click.SetEventObject(drain_button);
                            drain_button->GetEventHandler()->ProcessEvent(drain_click);
                            if (!*configured || std::abs(view->sla_drain_tilt()-30.)>1e-6 ||
                                std::abs(view->sla_drain_diameter()-2.)>1e-6 || std::abs(view->sla_drain_depth()-5.)>1e-6)
                                throw std::runtime_error("Actual SLA drain dialog did not apply configured angle and size");
                            plater_->select_all();
                            view->select_view("top");
                            view->zoom_to_selection();
                            if (auto* notifications=plater_->get_notification_manager())
                                notifications->remove_notification_of_type(NotificationType::CustomNotification);
                            view->enable_render(true); view->render(false);
                            const GLVolume* volume=nullptr;
                            for (const auto* v:view->get_volumes().volumes)
                                if (v && v->object_idx()==0 && v->instance_idx()==0 && v->volume_idx()>=0 &&
                                    v->is_active && !v->disabled && !v->is_modifier) { volume=v; break; }
                            if (!volume) throw std::runtime_error("No actual visible drain fixture model");
                            Transform3d scene=volume->get_instance_transformation().get_matrix();
                            scene.translation().z()+=volume->get_sla_shift_z();
                            const TriangleMesh mesh=object->raw_mesh();
                            double largest=0.;
                            Vec3d world_point=Vec3d::Zero(),world_outward=Vec3d::Zero();
                            for (const auto& face:mesh.its.indices) {
                                const Vec3d a=mesh.its.vertices[face[0]].cast<double>();
                                const Vec3d b=mesh.its.vertices[face[1]].cast<double>();
                                const Vec3d c=mesh.its.vertices[face[2]].cast<double>();
                                const Vec3d normal=(b-a).cross(c-a);
                                if (normal.z()>largest) {
                                    largest=normal.z();
                                    world_point=scene*((a+b+c)/3.);
                                    world_outward=(scene.linear().inverse().transpose()*normal).normalized();
                                    *drain_surface_outward=normal.normalized();
                                }
                            }
                            if (largest<=0.) throw std::runtime_error("No top-facing drain surface");
                            const auto screen=CameraUtils::project(plater_->get_camera(),std::vector<Vec3d>{world_point});
                            if (screen.size()!=1) throw std::runtime_error("Could not project drain fixture");
                            auto mouse=[&](wxEventType type,bool down) {
                                wxMouseEvent event(type); event.SetEventObject(view->get_wxglcanvas());
                                event.SetX(int(screen[0].x())); event.SetY(int(screen[0].y()));
                                event.SetControlDown(true); event.SetShiftDown(true); event.SetLeftDown(down);
                                view->get_wxglcanvas()->GetEventHandler()->ProcessEvent(event);
                            };
                            mouse(wxEVT_MOTION,false); view->render(false);
                            mouse(wxEVT_LEFT_DOWN,true); mouse(wxEVT_LEFT_UP,false);
                            if (object->sla_drain_holes.size()!=1) throw std::runtime_error("Actual Ctrl+Shift did not place angled hole");
                            const auto& hole=object->sla_drain_holes.front();
                            const Vec3d axis=(scene.linear().inverse().transpose()*hole.normal.cast<double>()).normalized();
                            if (std::abs(axis.dot(-world_outward)-std::sqrt(3.)/2.)>1e-4 ||
                                std::abs(hole.radius-1.f)>1e-5f || std::abs(hole.height-5.f)>1e-5f)
                                throw std::runtime_error("Actual drain hole angle or dimension did not match configuration");
                            BOOST_LOG_TRIVIAL(info) << "Workspace smoke: real tilted SLA drain hole placed, angle=30";
                            *repair_stage=17;
                            timer->Start(1800);
                            return;
                        }
                        if (*repair_stage==17) {
                            auto* object=find_object();
                            const auto* printed=object?plater_->sla_print().get_print_object_by_model_object_id(object->id()):nullptr;
                            if (!object || !printed || !printed->is_step_done(slaposObjectSlice)) return;
                            const auto holes=printed->transformed_drainhole_points();
                            if (holes.size()!=1 || holes.front().height<=5.f+sla::HoleStickOutLength+0.1f)
                                throw std::runtime_error("Real native tilted cutter did not extend outside entry plane");
                            BOOST_LOG_TRIVIAL(info) << "Workspace smoke: tilted SLA drain model resliced with extended cutter";
                            auto* risk_view=plater_->get_view3D_canvas3D();
                            if (!risk_view) throw std::runtime_error("No wall-risk visualization view after model edit");
                            risk_view->enable_render(true); risk_view->render(false);
                            if (risk_view->sla_wall_risk_rendered_count()!=0 ||
                                risk_view->has_sla_wall_risk_points(object->id().id,object->instances.front()->id().id))
                                throw std::runtime_error("Old wall risk markers survived regenerated drill geometry");
                            BOOST_LOG_TRIVIAL(info) << "Workspace smoke: stale SLA wall risk points cleared after drilling";
                            if(risk_view->sla_support_quality_rendered_count()!=0 ||
                                risk_view->has_sla_support_quality_markers(object->id().id,object->instances.front()->id().id))
                                throw std::runtime_error("Old support quality markers survived the actual geometry edit");
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: stale SLA support quality markers cleared after drilling";
                            if(risk_view->has_sla_member_inspection() || risk_view->sla_member_inspection_rendered_lines()!=0)
                                throw std::runtime_error("Stale inspected support member after drilling");
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: stale SLA inspected member cleared after drilling";
                            // Exercise the real combined action, check list and
                            // orientation controls in one wxDialog. Keep the
                            // original angled hole for undo verification.
                            *original_drain_edit=object->sla_drain_holes;
                            plater_->select_all();
                            auto* button=wxWindow::FindWindowByName("entropy-sla-drain-holes",mainframe);
                            if (button) button->UpdateWindowUI();
                            if (!button || !button->IsEnabled())
                                throw std::runtime_error("Existing drain hole action unavailable");
                            timer->Stop();
                            auto chosen=std::make_shared<bool>(false);
                            CallAfter([chosen] {
                                auto* dialog=dynamic_cast<wxDialog*>(wxWindow::FindWindowByName("entropy-sla-drain-action"));
                                if (!dialog) {
                                    BOOST_LOG_TRIVIAL(error) << "Workspace smoke: FAIL combined SLA drain dialog not found";
                                    return;
                                }
                                auto* operation=dynamic_cast<wxChoice*>(wxWindow::FindWindowByName("entropy-sla-drain-operation",dialog));
                                auto* select=dynamic_cast<wxCheckListBox*>(wxWindow::FindWindowByName("entropy-sla-drain-select",dialog));
                                auto* tilt=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-reorient-tilt",dialog));
                                auto* az=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-reorient-azimuth",dialog));
                                auto* ok=dialog->FindWindow(wxID_OK);
                                if (!operation || !select || !tilt || !az || !ok || select->GetCount()!=1 ||
                                    tilt->IsEnabled() || az->IsEnabled() || select->IsEnabled()) {
                                    BOOST_LOG_TRIVIAL(error) << "Workspace smoke: FAIL combined SLA drain dialog controls invalid";
                                    dialog->EndModal(wxID_CANCEL);
                                    return;
                                }
                                operation->SetSelection(3);
                                wxCommandEvent change(wxEVT_CHOICE,operation->GetId());
                                change.SetEventObject(operation);
                                change.SetInt(3);
                                operation->GetEventHandler()->ProcessEvent(change);
                                if (!tilt->IsEnabled() || !az->IsEnabled() || !select->IsEnabled() || ok->IsEnabled()) {
                                    BOOST_LOG_TRIVIAL(error) << "Workspace smoke: FAIL reorientation action did not enable expected controls";
                                    dialog->EndModal(wxID_CANCEL);
                                    return;
                                }
                                select->Check(0,true);
                                wxCommandEvent check(wxEVT_CHECKLISTBOX,select->GetId());
                                check.SetEventObject(select);
                                check.SetInt(0);
                                select->GetEventHandler()->ProcessEvent(check);
                                tilt->SetValue("0"); az->SetValue("0");
                                if (!ok->IsEnabled()) {
                                    BOOST_LOG_TRIVIAL(error) << "Workspace smoke: FAIL selecting a drain hole did not enable apply";
                                    dialog->EndModal(wxID_CANCEL);
                                    return;
                                }
                                wxCommandEvent accept(wxEVT_BUTTON,wxID_OK);
                                accept.SetEventObject(ok);
                                ok->GetEventHandler()->ProcessEvent(accept);
                                *chosen=dialog->GetReturnCode()==wxID_OK;
                                if (!*chosen) {
                                    BOOST_LOG_TRIVIAL(error) << "Workspace smoke: FAIL combined dialog did not accept real OK event";
                                    if (dialog->IsModal()) dialog->EndModal(wxID_CANCEL);
                                } else BOOST_LOG_TRIVIAL(info) << "Workspace smoke: real combined SLA drain edit dialog exercised";
                            });
                            wxCommandEvent click(wxEVT_BUTTON,button->GetId());
                            click.SetEventObject(button);
                            button->GetEventHandler()->ProcessEvent(click);
                            object=find_object();
                            if (!*chosen || !object || object->sla_drain_holes.size()!=1 ||
                                object->sla_drain_holes==*original_drain_edit)
                                throw std::runtime_error("Actual existing-hole reorientation did not change the selected hole");
                            const auto& old=original_drain_edit->front();
                            const auto& edit=object->sla_drain_holes.front();
                            if (old.pos!=edit.pos || old.radius!=edit.radius || old.height!=edit.height)
                                throw std::runtime_error("Reorientation moved the anchor or changed dimensions");
                            // Zero tilt on the sloped tetrahedron must follow
                            // the original facet's inward axis, not global -Z.
                            if (!edit.normal.cast<double>().isApprox(-*drain_surface_outward,1e-5))
                                throw std::runtime_error("Existing-hole edit did not follow the selected original facet normal");
                            BOOST_LOG_TRIVIAL(info) << "Workspace smoke: real selected SLA drain hole reoriented, angle=0";
                            *repair_stage=19;
                            timer->Start(1800);
                            return;
                        }
                        if (*repair_stage==19) {
                            auto* object=find_object();
                            const auto* printed=object?plater_->sla_print().get_print_object_by_model_object_id(object->id()):nullptr;
                            if (!object || !printed || !printed->is_step_done(slaposObjectSlice)) return;
                            const auto holes=printed->transformed_drainhole_points();
                            if (holes.size()!=1 || object->sla_drain_holes.size()!=1 ||
                                printed->model_object()->sla_drain_holes!=object->sla_drain_holes)
                                throw std::runtime_error("Reoriented drain metadata did not reach the actual native slice");
                            const Vec3d expected_axis=-(printed->trafo().linear().inverse().transpose()*(*drain_surface_outward)).normalized();
                            const Vec3d actual_axis=holes.front().normal.cast<double>();
                            const Vec3d anchor=printed->trafo()*object->sla_drain_holes.front().pos.cast<double>();
                            const Vec3d cap=holes.front().pos.cast<double>();
                            BOOST_LOG_TRIVIAL(info) << "Workspace smoke: native normal cutter height=" << holes.front().height
                                << ", axis dot=" << actual_axis.dot(expected_axis)
                                << ", anchor error=" << (cap+actual_axis-anchor).norm();
                            if (std::abs(holes.front().height-6.f)>1e-4f ||
                                !actual_axis.isApprox(expected_axis,1e-5) ||
                                (cap+actual_axis-anchor).norm()>1e-4 ||
                                (cap+double(holes.front().height)*actual_axis-anchor-5.*expected_axis).norm()>1e-4)
                                throw std::runtime_error("Reoriented normal drain hole did not reach the actual native slice");
                            BOOST_LOG_TRIVIAL(info) << "Workspace smoke: reoriented SLA drain hole resliced with normal cutter";
                            if (!plater_->can_undo()) throw std::runtime_error("Reoriented drain edit not undoable");
                            *repair_stage=21;
                            plater_->undo();
                            return;
                        }
                        if (*repair_stage==21) {
                            auto* object=find_object();
                            if (!object || object->sla_drain_holes!=*original_drain_edit)
                                throw std::runtime_error("One undo did not restore the original angled direction");
                            BOOST_LOG_TRIVIAL(info) << "Workspace smoke: one undo restored pre-reorientation drain direction";
                            if (!plater_->can_undo()) throw std::runtime_error("Tilted drain placement not undoable");
                            *repair_stage=18;
                            plater_->undo();
                            return;
                        }
                        if (*repair_stage==18) {
                            auto* object=find_object();
                            if (!object || !object->sla_drain_holes.empty())
                                throw std::runtime_error("One undo did not restore original drain holes");
                            BOOST_LOG_TRIVIAL(info) << "Workspace smoke: one undo restored original drain holes";
                            auto* view=plater_->get_view3D_canvas3D();
                            if (!view) throw std::runtime_error("No actual through-hole placement view");
                            plater_->select_all();
                            auto* button=wxWindow::FindWindowByName("entropy-sla-drain-holes",mainframe);
                            if (button) button->UpdateWindowUI();
                            if (!button || !button->IsEnabled())
                                throw std::runtime_error("Actual through-hole configuration button unavailable");
                            timer->Stop();
                            auto configured=std::make_shared<bool>(false);
                            CallAfter([configured]{
                                auto* dialog=dynamic_cast<wxDialog*>(wxWindow::FindWindowByName("entropy-sla-drain-config"));
                                if (!dialog) return;
                                auto* dia=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-drain-diameter",dialog));
                                auto* dep=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-drain-depth",dialog));
                                auto* tilt=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-drain-tilt",dialog));
                                auto* az=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-drain-azimuth",dialog));
                                auto* through=dynamic_cast<wxCheckBox*>(wxWindow::FindWindowByName("entropy-sla-drain-through",dialog));
                                auto* inner=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-drain-end-diameter",dialog));
                                if (dia && dep && tilt && az && through && inner) {
                                    dia->SetValue("2"); inner->SetValue("0");tilt->SetValue("0"); az->SetValue("0");
                                    dep->SetValue("0.5"); // deliberately ignored in automatic mode
                                    through->SetValue(true);
                                    wxCommandEvent toggle(wxEVT_CHECKBOX,through->GetId());
                                    toggle.SetEventObject(through);
                                    toggle.SetInt(1);
                                    through->GetEventHandler()->ProcessEvent(toggle);
                                    *configured=!dep->IsEnabled() && inner->IsEnabled();
                                }
                                dialog->EndModal(*configured?wxID_OK:wxID_CANCEL);
                            });
                            wxCommandEvent click(wxEVT_BUTTON,button->GetId());
                            click.SetEventObject(button);
                            button->GetEventHandler()->ProcessEvent(click);
                            if (!*configured || !view->sla_drain_through())
                                throw std::runtime_error("Actual through-hole UI mode did not activate");
                            view->select_view("top");
                            view->zoom_to_selection();
                            if (auto* notifications=plater_->get_notification_manager())
                                notifications->remove_notification_of_type(NotificationType::CustomNotification);
                            view->enable_render(true); view->render(false);
                            const GLVolume* volume=nullptr;
                            for (const auto* v:view->get_volumes().volumes)
                                if (v && v->object_idx()==0 && v->instance_idx()==0 && v->volume_idx()>=0 &&
                                    v->is_active && !v->disabled && !v->is_modifier) { volume=v; break; }
                            if (!volume) throw std::runtime_error("No visible through-hole fixture");
                            Transform3d scene=volume->get_instance_transformation().get_matrix();
                            scene.translation().z()+=volume->get_sla_shift_z();
                            const TriangleMesh mesh=object->raw_mesh();
                            double largest=0.;
                            Vec3d target=Vec3d::Zero(),world_outward=Vec3d::Zero();
                            for (const auto& face:mesh.its.indices) {
                                const Vec3d a=mesh.its.vertices[face[0]].cast<double>();
                                const Vec3d b=mesh.its.vertices[face[1]].cast<double>();
                                const Vec3d c=mesh.its.vertices[face[2]].cast<double>();
                                const Vec3d normal=(b-a).cross(c-a);
                                if (normal.z()>largest) {
                                    largest=normal.z();
                                    // Off-center barycentric point: the normal
                                    // through a tetrahedron centroid may hit a
                                    // vertex where a ray is intentionally ambiguous.
                                    target=scene*(.5*a+.3*b+.2*c);
                                    *drain_surface_outward=normal.normalized();
                                    world_outward=(scene.linear().inverse().transpose()*normal).normalized();
                                }
                            }
                            if (largest<=0.) throw std::runtime_error("No original top surface");
                            const auto screen=CameraUtils::project(plater_->get_camera(),std::vector<Vec3d>{target});
                            if (screen.size()!=1) throw std::runtime_error("Could not project through-hole fixture");
                            auto mouse=[&](wxEventType type,bool down) {
                                wxMouseEvent event(type); event.SetEventObject(view->get_wxglcanvas());
                                event.SetX(int(screen[0].x())); event.SetY(int(screen[0].y()));
                                event.SetControlDown(true); event.SetShiftDown(true); event.SetLeftDown(down);
                                view->get_wxglcanvas()->GetEventHandler()->ProcessEvent(event);
                            };
                            mouse(wxEVT_MOTION,false); view->render(false);
                            mouse(wxEVT_LEFT_DOWN,true); mouse(wxEVT_LEFT_UP,false);
                            if (object->sla_drain_holes.size()!=1)
                                throw std::runtime_error("Automatic placement did not add the actual hole");
                            const auto& hole=object->sla_drain_holes.front();
                            if (!hole.normal.cast<double>().isApprox(-*drain_surface_outward,1e-5))
                                throw std::runtime_error("Automatic hole did not follow the original sloped facet inward");
                            const Vec3d anchor=scene*hole.pos.cast<double>();
                            if ((anchor-target).norm()>.5)
                                throw std::runtime_error("Actual automatic hole anchor did not match the selected surface");
                            // The test fixture's furthest axial vertex is the
                            // origin of the base tetrahedron, on candidate
                            // triangles of the exit face. It is not a Z-depth.
                            double farthest_projection=0.;
                            for (const auto& vertex:mesh.its.vertices)
                                farthest_projection=std::max(farthest_projection,(scene*vertex.cast<double>()-anchor).dot(-world_outward));
                            *through_depth=farthest_projection+1.;
                            if (std::abs(double(hole.height)-*through_depth)>.05)
                                throw std::runtime_error("Automatic placement did not calculate cap depth across the actual tetrahedron");
                            BOOST_LOG_TRIVIAL(info) << "Workspace smoke: real automatic SLA through hole placed, depth=" << object->sla_drain_holes.front().height;
                            *repair_stage=22;
                            timer->Start(1800);
                            return;
                        }
                        if (*repair_stage==22) {
                            auto* object=find_object();
                            const auto* printed=object?plater_->sla_print().get_print_object_by_model_object_id(object->id()):nullptr;
                            if (!object || !printed || !printed->is_step_done(slaposObjectSlice)) return;
                            const auto holes=printed->transformed_drainhole_points();
                            if (holes.size()!=1 || object->sla_drain_holes.size()!=1 ||
                                printed->model_object()->sla_drain_holes!=object->sla_drain_holes)
                                throw std::runtime_error("Actual through-hole metadata absent from native slice");
                            const Vec3d expected_axis=-(printed->trafo().linear().inverse().transpose()*(*drain_surface_outward)).normalized();
                            const Vec3d actual_axis=holes.front().normal.cast<double>();
                            const Vec3d anchor=printed->trafo()*object->sla_drain_holes.front().pos.cast<double>();
                            const Vec3d cap=holes.front().pos.cast<double>();
                            BOOST_LOG_TRIVIAL(info) << "Workspace smoke: native through-cutter height=" << holes.front().height
                                << ", axis dot=" << actual_axis.dot(expected_axis);
                            if (std::abs(double(holes.front().height)-(*through_depth+1.))>.05 ||
                                !actual_axis.isApprox(expected_axis,1e-5) ||
                                (cap+actual_axis-anchor).norm()>1e-4 ||
                                (cap+double(holes.front().height)*actual_axis-anchor-*through_depth*expected_axis).norm()>.05)
                                throw std::runtime_error("Actual native through-hole cutter did not reach far cap");
                            BOOST_LOG_TRIVIAL(info) << "Workspace smoke: automatic SLA through hole resliced to far cap";
                            // Exercise the actual plug-plate button for the hole
                            // just placed and independently verified above.
                            *original_drain_edit=object->sla_drain_holes;
                            *repair_before=plater_->get_partplate_list().get_plate_count();
                            auto* button=wxWindow::FindWindowByName("entropy-sla-drain-plugs",mainframe);
                            if (button) button->UpdateWindowUI();
                            if (!button || !button->IsEnabled())
                                throw std::runtime_error("Actual SLA plug plate button unavailable");
                            timer->Stop();
                            auto configured=std::make_shared<bool>(false);
                            CallAfter([configured] {
                                auto* dialog=dynamic_cast<wxDialog*>(wxWindow::FindWindowByName("entropy-sla-drain-plugs-dialog"));
                                if (!dialog) return;
                                auto* list=dynamic_cast<wxCheckListBox*>(wxWindow::FindWindowByName("entropy-sla-drain-plug-selection",dialog));
                                auto* clear=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-drain-plug-clearance",dialog));
                                auto* length=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-drain-plug-length",dialog));
                                if (list && list->GetCount()==1 && clear && length) {
                                    list->Check(0,true); clear->SetValue("0.15"); length->SetValue("3.0");
                                    *configured=true;
                                }
                                dialog->EndModal(*configured?wxID_OK:wxID_CANCEL);
                            });
                            wxCommandEvent click(wxEVT_BUTTON,button->GetId());
                            click.SetEventObject(button);
                            button->GetEventHandler()->ProcessEvent(click);
                            if (!*configured) throw std::runtime_error("Actual plug configuration dialog not exercised");
                            *repair_stage=26;
                            timer->Start(1800);
                            return;
                        }
                        if (*repair_stage==26) {
                            auto* object=find_object();
                            auto& plates=plater_->get_partplate_list();
                            const int idx=plates.get_curr_plate_index();
                            const auto& objects=plater_->model().objects;
                            if (!object || object->sla_drain_holes!=*original_drain_edit ||
                                size_t(plates.get_plate_count())!=*repair_before+1 || idx!=int(*repair_before) || objects.size()!=2)
                                throw std::runtime_error("Native plug plate did not preserve the original model and hole");
                            const int pin_index=objects.front()==object?1:0;
                            const auto* pin=objects[size_t(pin_index)];
                            const auto* plate=plates.get_plate(idx);
                            if (!plate || !plate->contain_instance_totally(pin_index,0) ||
                                pin->volumes.size()!=1 || pin->instances.size()!=1 || !pin->sla_drain_holes.empty())
                                throw std::runtime_error("Generated plug is not independently on the new native plate");
                            const auto& mesh=pin->volumes.front()->mesh();
                            const auto box=mesh.bounding_box();
                            const auto dimensions=box.size();
                            const double radius=double(object->sla_drain_holes.front().radius)*std::cos(PI/32.)-.15;
                            if (its_num_open_edges(mesh.its)!=0 || std::abs(dimensions.x()-2.*radius)>.001 ||
                                std::abs(dimensions.y()-2.*radius)>.001 || std::abs(dimensions.z()-3.)>.001)
                                throw std::runtime_error("Native plug dimensions or closed mesh invalid");
                            BOOST_LOG_TRIVIAL(info) << "Workspace smoke: real SLA drain plug separate plate created, plugs=1, diameter=" << dimensions.x();
                            if (!plater_->can_undo()) throw std::runtime_error("Plug plate creation not undoable");
                            *repair_stage=27;
                            plater_->undo();
                            return;
                        }
                        if (*repair_stage==27) {
                            auto* object=find_object();
                            if (!object || object->sla_drain_holes!=*original_drain_edit ||
                                size_t(plater_->get_partplate_list().get_plate_count())!=*repair_before ||
                                plater_->model().objects.size()!=1)
                                throw std::runtime_error("One undo did not remove only the generated plug plate");
                            BOOST_LOG_TRIVIAL(info) << "Workspace smoke: one undo removed SLA drain plug plate and preserved original hole";
                            if (!plater_->can_undo()) throw std::runtime_error("Through-hole placement not undoable");
                            *repair_stage=23;
                            plater_->undo();
                            return;
                        }
                        if (*repair_stage==23) {
                            auto* object=find_object();
                            if (!object || !object->sla_drain_holes.empty())
                                throw std::runtime_error("One undo did not restore through-hole starting state");
                            BOOST_LOG_TRIVIAL(info) << "Workspace smoke: one undo restored original automatic drain holes";
                            // After all preceding real GUI operations, replace the
                            // test-only mesh by a closed 10 mm shell with a 6 mm void.
                            // Use real native slicing and the normal analysis dialog.
                            if (object->volumes.size()!=1 || object->instances.size()!=1)
                                throw std::runtime_error("Unexpected cavity GUI fixture model");
                            auto shell=make_cube(10,10,10);
                            auto inside=make_cube(6,6,6);
                            inside.translate(2.f,2.f,2.f);
                            for (auto& face:inside.its.indices) std::swap(face[1],face[2]);
                            its_merge(shell.its,inside.its);
                            object->sla_support_points.clear();
                            object->sla_points_status=sla::PointsStatus::NoPoints;
                            object->config.set_key_value("supports_enable",new ConfigOptionBool(false));
                            object->config.set_key_value("pad_enable",new ConfigOptionBool(false));
                            object->config.set_key_value("hollowing_enable",new ConfigOptionBool(false));
                            auto* volume=object->volumes.front();
                            volume->set_mesh(std::move(shell));
                            volume->set_new_unique_id();
                            volume->calculate_convex_hull();
                            volume->invalidate_convex_hull_2d();
                            object->invalidate_bounding_box();
                            *repair_stage=24;
                            plater_->changed_mesh(0);
                            plater_->reslice_SLA_until_step(slaposObjectSlice,*object);
                            return;
                        }
                        if (*repair_stage==24) {
                            auto* object=find_object();
                            const auto* printed=object?plater_->sla_print().get_print_object_by_model_object_id(object->id()):nullptr;
                            if (!object || !printed || !printed->is_step_done(slaposObjectSlice)) return;
                            const auto cavity=printed->cavity_report(500000,true);
                            if (!cavity.evaluated || cavity.enclosed_components!=1 || cavity.outline_sections!=1 ||
                                cavity.volume_components!=1 || !cavity.volume_triangle_count ||
                                cavity.findings.empty() || cavity.findings.front().peak_section.contour.points.size()<3 ||
                                cavity.enclosed_volume_mm3<180. || cavity.enclosed_volume_mm3>250.)
                                throw std::runtime_error("Actual cavity GUI shell did not produce the enclosed native section");
                            plater_->select_all();
                            auto* button=wxWindow::FindWindowByName("entropy-sla-wall-thickness",mainframe);
                            if (button) button->UpdateWindowUI();
                            if (!button || !button->IsEnabled())
                                throw std::runtime_error("Real cavity analysis button unavailable");
                            timer->Stop();
                            auto checked=std::make_shared<bool>(false);
                            CallAfter([checked,count=cavity.outline_sections,volumes=cavity.volume_components,triangles=cavity.volume_triangle_count] {
                                auto* dialog=dynamic_cast<wxDialog*>(wxWindow::FindWindowByName("entropy-sla-wall-dialog"));
                                if (!dialog) return;
                                auto* show=dynamic_cast<wxCheckBox*>(wxWindow::FindWindowByName("entropy-sla-cavity-outlines",dialog));
                                auto* volume=dynamic_cast<wxCheckBox*>(wxWindow::FindWindowByName("entropy-sla-cavity-volumes",dialog));
                                auto* detail=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-wall-detail",dialog));
                                if (show && show->IsEnabled() && volume && volume->IsEnabled() && detail) {
                                    show->SetValue(true);
                                    wxCommandEvent event(wxEVT_CHECKBOX,show->GetId());
                                    event.SetEventObject(show); event.SetInt(1);
                                    show->GetEventHandler()->ProcessEvent(event);
                                    const bool outline_checked=detail->GetValue().Contains(_L("Enclosed cavity components")+": 1") &&
                                        detail->GetValue().Contains(_L("Available cavity peak outlines")+
                                            wxString::Format(": %llu",static_cast<unsigned long long>(count)));
                                    volume->SetValue(true);
                                    wxCommandEvent volume_event(wxEVT_CHECKBOX,volume->GetId());
                                    volume_event.SetEventObject(volume);volume_event.SetInt(1);
                                    volume->GetEventHandler()->ProcessEvent(volume_event);
                                    *checked=outline_checked && detail->GetValue().Contains(_L("Available complete cavity volume meshes")+
                                        wxString::Format(": %llu",static_cast<unsigned long long>(volumes))) &&
                                        detail->GetValue().Contains(_L("Cavity volume display triangles")+
                                            wxString::Format(": %llu",static_cast<unsigned long long>(triangles)));
                                }
                                dialog->EndModal(wxID_OK);
                            });
                            wxCommandEvent click(wxEVT_BUTTON,button->GetId());
                            click.SetEventObject(button);
                            button->GetEventHandler()->ProcessEvent(click);
                            auto* view=plater_->get_view3D_canvas3D();
                            if (!*checked || !view) throw std::runtime_error("Real cavity outline checkbox did not receive native peak geometry");
                            view->enable_render(true); view->render(true);
                            if (view->sla_cavity_rendered_count()!=cavity.outline_sections)
                                throw std::runtime_error("Actual GL cavity outline pass did not render the enclosed section");
                            BOOST_LOG_TRIVIAL(info) << "Workspace smoke: real enclosed SLA cavity outlines presented, sections=" << view->sla_cavity_rendered_count();
                            if(view->sla_cavity_volume_rendered_count()!=cavity.volume_components)
                                throw std::runtime_error("Actual GL complete cavity volume pass did not render the enclosed component");
                            BOOST_LOG_TRIVIAL(info) << "Workspace smoke: real enclosed SLA cavity volume presented, components=" << view->sla_cavity_volume_rendered_count()
                                << ", triangles=" << cavity.volume_triangle_count;
                            *repair_stamp=printed->step_state_with_timestamp(slaposObjectSlice).timestamp;
                            // Test a real watertight open cup before returning to
                            // the original solid fixture. Native layer regions
                            // must distinguish it from the enclosed shell.
                            // Closed, consistently wound 10x10x10 cup: 6x6 void, open at top,
                            // 2mm bottom, no future exterior path until final upper opening.
                            indexed_triangle_set cup;
                            const auto add_ring=[&](float low,float high,float z) {
                                cup.vertices.emplace_back(low,low,z); cup.vertices.emplace_back(high,low,z);
                                cup.vertices.emplace_back(high,high,z); cup.vertices.emplace_back(low,high,z);
                            };
                            add_ring(0,10,0); add_ring(0,10,10); add_ring(2,8,2); add_ring(2,8,10);
                            cup.indices.emplace_back(0,2,1); cup.indices.emplace_back(0,3,2);
                            cup.indices.emplace_back(8,9,10); cup.indices.emplace_back(8,10,11);
                            for (int a=0;a<4;++a) {
                                const int b=(a+1)%4;
                                cup.indices.emplace_back(a,b,b+4); cup.indices.emplace_back(a,b+4,a+4);
                                cup.indices.emplace_back(a+8,b+12,b+8); cup.indices.emplace_back(a+8,a+12,b+12);
                                cup.indices.emplace_back(a+4,b+4,b+12); cup.indices.emplace_back(a+4,b+12,a+12);
                            }
                            auto* volume=object->volumes.front();
                            volume->set_mesh(TriangleMesh(cup));
                            volume->set_new_unique_id();
                            volume->calculate_convex_hull();
                            volume->invalidate_convex_hull_2d();
                            object->invalidate_bounding_box();
                            *repair_stage=205;
                            plater_->changed_mesh(0);
                            plater_->reslice_SLA_until_step(slaposObjectSlice,*object);
                            timer->Start(1800);
                            return;
                        }
                        if (*repair_stage==205) {
                            auto* object=find_object();
                            const auto* printed=object?plater_->sla_print().get_print_object_by_model_object_id(object->id()):nullptr;
                            if (!object || !printed || !printed->is_step_done(slaposObjectSlice) ||
                                printed->step_state_with_timestamp(slaposObjectSlice).timestamp==*repair_stamp) return;
                            const auto cup=printed->cavity_report();
                            if (!cup.evaluated || cup.limited || cup.enclosed_components || !cup.temporary_pocket_sections ||
                                cup.temporary_pocket_sections!=cup.temporary_pocket_layers ||
                                cup.temporary_pocket_sections!=cup.exterior_connected_inner_sections ||
                                std::abs(cup.temporary_pocket_peak_area_mm2-36.)>.5 ||
                                !cup.temporary_pocket_peak_layer || cup.temporary_pocket_peak_layer>cup.layers ||
                                cup.temporary_pocket_peak_outlines.size()!=1 || cup.temporary_pocket_outlines_limited ||
                                std::abs(cup.temporary_pocket_peak_outlines.front().area()*SCALING_FACTOR*SCALING_FACTOR-cup.temporary_pocket_peak_area_mm2)>.01)
                                throw std::runtime_error("Actual open cup did not produce layer-order unvented native sections");
                            const auto restricted=printed->cavity_report(500000,false,0,40.);
                            if(!restricted.evaluated||restricted.enclosed_components||!restricted.restricted_vent_sections||restricted.restricted_vent_volume_mm3<=0.)
                                throw std::runtime_error("Actual open cup vent restriction analysis did not find a smaller inter-layer opening than threshold");
                            plater_->select_all();
                            auto* button=wxWindow::FindWindowByName("entropy-sla-wall-thickness",mainframe);
                            if (button) button->UpdateWindowUI();
                            if (!button || !button->IsEnabled()) throw std::runtime_error("SLA suction screening dialog unavailable");
                            timer->Stop();
                            auto checked=std::make_shared<bool>(false);
                            CallAfter([checked,sections=cup.temporary_pocket_sections,layers=cup.temporary_pocket_layers,
                                       area=cup.temporary_pocket_peak_area_mm2,peak=cup.temporary_pocket_peak_layer,z=cup.temporary_pocket_peak_z_mm,
                                       outlines=cup.temporary_pocket_peak_outlines.size(),restricted,
                                       canvas=plater_->get_view3D_canvas3D(),oid=object->id().id,iid=object->instances.front()->id().id] {
                                auto* dialog=dynamic_cast<wxDialog*>(wxWindow::FindWindowByName("entropy-sla-wall-dialog"));
                                if (!dialog) return;
                                auto* scan=wxWindow::FindWindowByName("entropy-sla-cavity-scan",dialog);
                                auto* detail=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-wall-detail",dialog));
                                auto* vent=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-vent-threshold",dialog));
                                if (scan && detail && vent) {
                                    vent->SetValue("40");
                                    wxCommandEvent event(wxEVT_BUTTON,scan->GetId());
                                    event.SetEventObject(scan); scan->GetEventHandler()->ProcessEvent(event);
                                    const auto message=detail->GetValue();
                                    *checked=message.Contains(_L("Enclosed cavity components")+": 0") &&
                                        message.Contains(_L("Temporarily unvented interior sections")+
                                            wxString::Format(": %llu",static_cast<unsigned long long>(sections))) &&
                                        message.Contains(_L("Layers with temporarily unvented pockets")+
                                            wxString::Format(": %llu",static_cast<unsigned long long>(layers))) &&
                                        message.Contains(_L("Peak unvented cross-sectional area")+wxString::Format(": %.3f mm²",area)) &&
                                        message.Contains(_L("Peak model layer and Z")+
                                            wxString::Format(": %llu | %.3f mm",static_cast<unsigned long long>(peak),z))&&
                                        message.Contains(_L("Restricted but geometrically open sections")+wxString::Format(": %llu",static_cast<unsigned long long>(restricted.restricted_vent_sections)))&&
                                        message.Contains(_L("Restricted passage groups")+wxString::Format(": %llu",static_cast<unsigned long long>(restricted.restricted_vent_components)))&&
                                        message.Contains(_L("Restricted interior volume")+wxString::Format(": %.3f mm³",restricted.restricted_vent_volume_mm3));
                                    auto* chart=dynamic_cast<wxStaticBitmap*>(wxWindow::FindWindowByName("entropy-sla-vent-chart",dialog));
                                    *checked=*checked&&chart&&chart->IsShown()&&chart->GetBitmap().IsOk()&&
                                        message.Contains(_L("Affected restricted vent layers")+wxString::Format(": %llu",static_cast<unsigned long long>(restricted.restricted_vent_layers)))&&
                                        message.Contains(_L("Peak restricted vent layer, Z and area")+wxString::Format(": %llu | %.3f mm | %.3f mm²",
                                            static_cast<unsigned long long>(restricted.restricted_vent_peak_layer),restricted.restricted_vent_peak_z_mm,restricted.restricted_vent_peak_area_mm2));
                                    if(*checked){
                                        const wxImage pixels=chart->GetBitmap().ConvertToImage();
                                        size_t orange=0;
                                        for(int y=0;y<pixels.GetHeight();++y)for(int x=0;x<pixels.GetWidth();++x)
                                            if(pixels.GetRed(x,y)==244&&pixels.GetGreen(x,y)==123&&pixels.GetBlue(x,y)==61)++orange;
                                        *checked=orange>0;
                                    }
                                    vent->SetValue("0");
                                    *checked=*checked&&chart&&!chart->IsShown();
                                    vent->SetValue("40");
                                    scan->GetEventHandler()->ProcessEvent(event);
                                    *checked=*checked&&chart&&chart->IsShown()&&chart->GetBitmap().IsOk();

                                    auto* toggle=dynamic_cast<wxCheckBox*>(wxWindow::FindWindowByName("entropy-sla-pocket-outlines",dialog));
                                    if (!toggle || !toggle->IsEnabled()) *checked=false;
                                    else {
                                        toggle->SetValue(true);
                                        wxCommandEvent overlay(wxEVT_CHECKBOX,toggle->GetId());
                                        overlay.SetEventObject(toggle); overlay.SetInt(1);
                                        toggle->GetEventHandler()->ProcessEvent(overlay);
                                        *checked=*checked && detail->GetValue().Contains(_L("Available peak suction pocket outlines")+
                                            wxString::Format(": %llu",static_cast<unsigned long long>(outlines)));
                                    }
                                    auto* vent_toggle=dynamic_cast<wxCheckBox*>(wxWindow::FindWindowByName("entropy-sla-vent-outlines",dialog));
                                    if(!vent_toggle||!vent_toggle->IsEnabled()||!canvas)*checked=false;
                                    else{
                                        vent_toggle->SetValue(true);
                                        wxCommandEvent show_vent(wxEVT_CHECKBOX,vent_toggle->GetId());show_vent.SetEventObject(vent_toggle);show_vent.SetInt(1);
                                        vent_toggle->GetEventHandler()->ProcessEvent(show_vent);
                                        *checked=*checked&&canvas->has_sla_restricted_vent_outlines(oid,iid)&&canvas->has_sla_pocket_outlines(oid,iid)&&
                                            std::abs(canvas->sla_restricted_vent_outline_z()-restricted.restricted_vent_peak_z_mm)<1.e-5&&
                                            detail->GetValue().Contains(_L("Available restricted vent section outlines")+
                                                wxString::Format(": %llu",static_cast<unsigned long long>(restricted.restricted_vent_peak_outlines.size())));
                                        vent->SetValue("0");
                                        *checked=*checked&&!canvas->has_sla_restricted_vent_outlines(oid,iid)&&canvas->has_sla_pocket_outlines(oid,iid);
                                        vent->SetValue("40");
                                        scan->GetEventHandler()->ProcessEvent(event);
                                        *checked=*checked&&canvas->has_sla_restricted_vent_outlines(oid,iid)&&canvas->has_sla_pocket_outlines(oid,iid);
                                    }
                                }
                                dialog->EndModal(wxID_OK);
                            });
                            wxCommandEvent click(wxEVT_BUTTON,button->GetId());
                            click.SetEventObject(button); button->GetEventHandler()->ProcessEvent(click);
                            if (!*checked) throw std::runtime_error("Actual SLA suction screening report did not present native open cup data");
                            BOOST_LOG_TRIVIAL(info) << "Workspace smoke: real SLA open cup suction screening, layers=" << cup.temporary_pocket_layers
                                << ", peak area=" << cup.temporary_pocket_peak_area_mm2;
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: real SLA open cup restricted vent area analysis, sections="<<restricted.restricted_vent_sections;
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: real SLA restricted vent chart and peak layer matched native area, stale chart cleared";
                            auto* view=plater_->get_view3D_canvas3D();
                            if (!view || !view->has_sla_pocket_outlines(object->id().id,object->instances.front()->id().id))
                                throw std::runtime_error("Real SLA suction outline checkbox did not create the peak overlay");
                            view->enable_render(true);view->render(true);
                            if (view->sla_pocket_rendered_count()!=cup.temporary_pocket_peak_outlines.size())
                                throw std::runtime_error("Actual GL suction pocket peak overlay did not render");
                            if(!view->has_sla_restricted_vent_outlines(object->id().id,object->instances.front()->id().id)||
                                !restricted.restricted_vent_peak_outlines.size()||
                                view->sla_restricted_vent_rendered_count()!=restricted.restricted_vent_peak_outlines.size()||
                                std::abs(view->sla_restricted_vent_outline_z()-restricted.restricted_vent_peak_z_mm)>1.e-5)
                                throw std::runtime_error("Actual GL restricted vent outline did not render at verified peak layer");
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: real SLA cyan restricted vent 3D overlay rendered at native peak, threshold change cleared only vent";

                            BOOST_LOG_TRIVIAL(info) << "Workspace smoke: real SLA peak suction pocket outlines rendered, sections=" << view->sla_pocket_rendered_count();
                            const auto next=std::upper_bound(cup.temporary_pocket_affected_layers.begin(),cup.temporary_pocket_affected_layers.end(),
                                cup.temporary_pocket_peak_layer);
                            if (next==cup.temporary_pocket_affected_layers.end()) throw std::runtime_error("Open cup has no later actual risk layer");
                            const auto selected=printed->cavity_report(500000,false,*next);
                            if (!selected.evaluated || selected.temporary_pocket_selected_layer!=*next ||
                                selected.temporary_pocket_selected_outlines.empty() ||
                                selected.temporary_pocket_selected_z_mm<=cup.temporary_pocket_peak_z_mm)
                                throw std::runtime_error("Actual alternate suction layer unavailable");
                            auto browsed=std::make_shared<bool>(false);
                            CallAfter([browsed,layer=selected.temporary_pocket_selected_layer,z=selected.temporary_pocket_selected_z_mm,
                                       area=selected.temporary_pocket_selected_area_mm2,peak=cup.temporary_pocket_peak_layer] {
                                auto* dialog=dynamic_cast<wxDialog*>(wxWindow::FindWindowByName("entropy-sla-wall-dialog"));
                                if (!dialog) return;
                                auto* scan=wxWindow::FindWindowByName("entropy-sla-cavity-scan",dialog);
                                auto* detail=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-wall-detail",dialog));
                                auto* spin=dynamic_cast<wxSpinCtrl*>(wxWindow::FindWindowByName("entropy-sla-pocket-layer",dialog));
                                auto* next=wxWindow::FindWindowByName("entropy-sla-pocket-layer-next",dialog);
                                auto* prev=wxWindow::FindWindowByName("entropy-sla-pocket-layer-prev",dialog);
                                if (scan && detail && spin && next && prev) {
                                    wxCommandEvent initial(wxEVT_BUTTON,scan->GetId());
                                    initial.SetEventObject(scan);scan->GetEventHandler()->ProcessEvent(initial);
                                    if (next->IsEnabled()) {
                                        wxCommandEvent step(wxEVT_BUTTON,next->GetId());
                                        step.SetEventObject(next);next->GetEventHandler()->ProcessEvent(step);
                                        auto matches=[&] {
                                            return spin->GetValue()==int(layer) &&
                                                detail->GetValue().Contains(_L("Selected model layer and Z")+
                                                    wxString::Format(": %llu | %.3f mm",static_cast<unsigned long long>(layer),z)) &&
                                                detail->GetValue().Contains(_L("Selected unvented cross-sectional area")+wxString::Format(": %.3f mm²",area));
                                        };
                                        const bool advanced=matches();
                                        if (advanced && prev->IsEnabled()) {
                                            wxCommandEvent back(wxEVT_BUTTON,prev->GetId());back.SetEventObject(prev);
                                            prev->GetEventHandler()->ProcessEvent(back);
                                            const bool previous=spin->GetValue()==int(peak);
                                            if (next->IsEnabled()) {
                                                next->GetEventHandler()->ProcessEvent(step);
                                                *browsed=previous && matches();
                                            }
                                        }
                                    }
                                }
                                dialog->EndModal(wxID_OK);
                            });
                            wxCommandEvent browse_click(wxEVT_BUTTON,button->GetId());
                            browse_click.SetEventObject(button);button->GetEventHandler()->ProcessEvent(browse_click);
                            view->enable_render(true);view->render(true);
                            if (!*browsed || view->sla_pocket_rendered_count()!=selected.temporary_pocket_selected_outlines.size() ||
                                std::abs(view->sla_pocket_outline_z()-selected.temporary_pocket_selected_z_mm)>1e-6)
                                throw std::runtime_error("Actual suction layer navigation and alternate GL layer geometry failed");
                            BOOST_LOG_TRIVIAL(info) << "Workspace smoke: real SLA suction risk layer navigation rendered alternate layer=" << selected.temporary_pocket_selected_layer;
                            *repair_stamp=printed->step_state_with_timestamp(slaposObjectSlice).timestamp;
                            // Restore the original solid fixture and check all
                            // original cavity invalidation and drain tests.
                            auto* volume=object->volumes.front();
                            volume->set_mesh(make_cube(10,10,10));
                            volume->set_new_unique_id();
                            volume->calculate_convex_hull();
                            volume->invalidate_convex_hull_2d();
                            object->invalidate_bounding_box();
                            *repair_stage=25;
                            plater_->changed_mesh(0);
                            plater_->reslice_SLA_until_step(slaposObjectSlice,*object);
                            timer->Start(1800);
                            return;
                        }
                        if (*repair_stage==25) {
                            auto* object=find_object();
                            const auto* printed=object?plater_->sla_print().get_print_object_by_model_object_id(object->id()):nullptr;
                            if (!object || !printed || !printed->is_step_done(slaposObjectSlice) ||
                                printed->step_state_with_timestamp(slaposObjectSlice).timestamp==*repair_stamp) return;
                            const auto cavity=printed->cavity_report();
                            if (!cavity.evaluated || cavity.enclosed_components || cavity.outline_sections ||
                                cavity.temporary_pocket_sections || cavity.temporary_pocket_layers || cavity.temporary_pocket_peak_layer)
                                throw std::runtime_error("Real solid replacement did not remove the cavity or open cup risk");
                            auto* view=plater_->get_view3D_canvas3D();
                            if (!view) throw std::runtime_error("Cavity viewport unavailable after reslice");
                            plater_->select_all();
                            view->enable_render(true); view->render(true);
                            if (view->sla_cavity_rendered_count() || view->sla_cavity_volume_rendered_count() ||
                                view->sla_pocket_rendered_count() ||
                                view->has_sla_cavity_outlines(object->id().id,object->instances.front()->id().id) ||
                                view->has_sla_cavity_volumes(object->id().id,object->instances.front()->id().id) ||
                                view->has_sla_pocket_outlines(object->id().id,object->instances.front()->id().id))
                                throw std::runtime_error("Stale cavity outlines survived an actual geometry reslice");
                            BOOST_LOG_TRIVIAL(info) << "Workspace smoke: stale SLA cavity outlines cleared after geometry reslice";
                            BOOST_LOG_TRIVIAL(info) << "Workspace smoke: stale SLA cavity volumes cleared after geometry reslice";
                            BOOST_LOG_TRIVIAL(info) << "Workspace smoke: SLA temporary pocket risk cleared on real solid reslice";
                            BOOST_LOG_TRIVIAL(info) << "Workspace smoke: SLA peak suction pocket outlines invalidated on real solid reslice";
                            // Actual tapered placement on the 10mm solid cube,
                            // after all existing cavity and through-hole checks.
                            auto* button=wxWindow::FindWindowByName("entropy-sla-drain-holes",mainframe);
                            if (button) button->UpdateWindowUI();
                            if (!button || !button->IsEnabled() || !object->sla_drain_holes.empty())
                                throw std::runtime_error("Tapered hole fixture unavailable");
                            timer->Stop();
                            auto configured=std::make_shared<bool>(false);
                            CallAfter([configured] {
                                auto* dialog=dynamic_cast<wxDialog*>(wxWindow::FindWindowByName("entropy-sla-drain-config"));
                                if(!dialog)return;
                                auto* dia=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-drain-diameter",dialog));
                                auto* dep=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-drain-depth",dialog));
                                auto* inner=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-drain-end-diameter",dialog));
                                auto* tilt=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-drain-tilt",dialog));
                                auto* az=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-drain-azimuth",dialog));
                                auto* through=dynamic_cast<wxCheckBox*>(wxWindow::FindWindowByName("entropy-sla-drain-through",dialog));
                                if(dia && dep && inner && tilt && az && through) {
                                    through->SetValue(false);
                                    wxCommandEvent toggle(wxEVT_CHECKBOX,through->GetId());
                                    toggle.SetEventObject(through);toggle.SetInt(0);
                                    through->GetEventHandler()->ProcessEvent(toggle);
                                    dia->SetValue("4");dep->SetValue("4");inner->SetValue("2");tilt->SetValue("0");az->SetValue("0");
                                    *configured=inner->IsEnabled() && dep->IsEnabled();
                                }
                                dialog->EndModal(*configured?wxID_OK:wxID_CANCEL);
                            });
                            wxCommandEvent click(wxEVT_BUTTON,button->GetId());click.SetEventObject(button);
                            button->GetEventHandler()->ProcessEvent(click);
                            if(!*configured || view->sla_drain_through() || std::abs(view->sla_drain_end_diameter()-2.)>1e-6)
                                throw std::runtime_error("Actual tapered configuration did not activate");
                            view->select_view("top");view->zoom_to_selection();
                            if(auto* notifications=plater_->get_notification_manager())
                                notifications->remove_notification_of_type(NotificationType::CustomNotification);
                            view->enable_render(true);view->render(false);
                            const GLVolume* volume=nullptr;
                            for(const auto* v:view->get_volumes().volumes)
                                if(v && v->object_idx()==0 && v->instance_idx()==0 && v->volume_idx()>=0 &&
                                    v->is_active && !v->disabled && !v->is_modifier){volume=v;break;}
                            if(!volume)throw std::runtime_error("No visible tapered hole fixture");
                            Transform3d scene=volume->get_instance_transformation().get_matrix();
                            scene.translation().z()+=volume->get_sla_shift_z();
                            const auto box=object->raw_mesh().bounding_box();
                            Vec3d target=box.center();target.z()=box.max.z();target.x()+=.35;
                            target=scene*target;
                            const auto screen=CameraUtils::project(plater_->get_camera(),std::vector<Vec3d>{target});
                            if(screen.size()!=1)throw std::runtime_error("Could not project tapered hole fixture");
                            auto mouse=[&](wxEventType type,bool down) {
                                wxMouseEvent event(type);event.SetEventObject(view->get_wxglcanvas());
                                event.SetX(int(screen[0].x()));event.SetY(int(screen[0].y()));
                                event.SetControlDown(true);event.SetShiftDown(true);event.SetLeftDown(down);
                                view->get_wxglcanvas()->GetEventHandler()->ProcessEvent(event);
                            };
                            mouse(wxEVT_MOTION,false);view->render(false);
                            mouse(wxEVT_LEFT_DOWN,true);mouse(wxEVT_LEFT_UP,false);
                            if(object->sla_drain_holes.size()!=1)throw std::runtime_error("Actual tapered placement did not add a hole");
                            const auto& hole=object->sla_drain_holes.front();
                            if(!hole.tapered() || std::abs(hole.radius-2.f)>1e-5 || std::abs(hole.end_radius-1.f)>1e-5 ||
                                std::abs(hole.height-4.f)>1e-5 || (scene*hole.pos.cast<double>()-target).norm()>.5)
                                throw std::runtime_error("Actual tapered hole dimensions or anchor invalid");
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: real SLA tapered drain hole placed, entry=4, end=2";
                            *repair_stage=28;timer->Start(1800);return;
                        }
                        if(*repair_stage==28) {
                            auto* object=find_object();
                            const auto* printed=object?plater_->sla_print().get_print_object_by_model_object_id(object->id()):nullptr;
                            if(!object || !printed || !printed->is_step_done(slaposObjectSlice))return;
                            const auto cutters=printed->transformed_drainhole_points();
                            if(cutters.size()!=1 || object->sla_drain_holes.size()!=1 || printed->model_object()->sla_drain_holes!=object->sla_drain_holes ||
                                std::abs(cutters.front().radius-2.25f)>1e-4 || std::abs(cutters.front().end_radius-1.f)>1e-4 ||
                                std::abs(cutters.front().height-5.f)>1e-4)
                                throw std::runtime_error("Actual native frustum cutter failed to preserve entry and inner cap geometry");
                            const auto anchor=printed->trafo()*object->sla_drain_holes.front().pos.cast<double>();
                            size_t checked=0;
                            for(const auto& rec:printed->get_slice_index()) {
                                const double depth=anchor.z()-rec.slice_level();
                                if(depth<.1 || depth>.8)continue;
                                const auto& section=rec.get_slice(soModel);
                                if(section.size()!=1 || section.front().holes.size()!=1)
                                    throw std::runtime_error("Actual tapered entry slice missing the bore");
                                const double r=2.-depth*.25;
                                const double area=std::abs(section.front().holes.front().area())*SCALING_FACTOR*SCALING_FACTOR;
                                if(std::abs(area-16.*r*r*std::sin(2.*PI/32.))>.35)
                                    throw std::runtime_error("Actual tapered entry slice radius differs from the configured frustum");
                                ++checked;
                            }
                            if(!checked)throw std::runtime_error("No actual tapered entry slice was checked");
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: native SLA tapered cutter and entry slices verified, layers="<<checked;
                            *original_drain_edit=object->sla_drain_holes;
                            *repair_before=plater_->get_partplate_list().get_plate_count();
                            auto* button=wxWindow::FindWindowByName("entropy-sla-drain-plugs",mainframe);
                            if(button)button->UpdateWindowUI();
                            if(!button || !button->IsEnabled())throw std::runtime_error("Matching taper plug plate button unavailable");
                            timer->Stop();
                            auto configured=std::make_shared<bool>(false);
                            CallAfter([configured]{
                                auto* dialog=dynamic_cast<wxDialog*>(wxWindow::FindWindowByName("entropy-sla-drain-plugs-dialog"));
                                if(!dialog)return;
                                auto* list=dynamic_cast<wxCheckListBox*>(wxWindow::FindWindowByName("entropy-sla-drain-plug-selection",dialog));
                                auto* clear=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-drain-plug-clearance",dialog));
                                auto* length=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-drain-plug-length",dialog));
                                auto* taper=dynamic_cast<wxCheckBox*>(wxWindow::FindWindowByName("entropy-sla-drain-plug-match-taper",dialog));
                                if(list && list->GetCount()==1 && clear && length && taper && taper->IsEnabled()) {
                                    list->Check(0,true);clear->SetValue("0.15");length->SetValue("3.0");
                                    taper->SetValue(true);
                                    wxCommandEvent toggle(wxEVT_CHECKBOX,taper->GetId());toggle.SetEventObject(taper);toggle.SetInt(1);
                                    taper->GetEventHandler()->ProcessEvent(toggle);
                                    *configured=true;
                                }
                                dialog->EndModal(*configured?wxID_OK:wxID_CANCEL);
                            });
                            wxCommandEvent click(wxEVT_BUTTON,button->GetId());click.SetEventObject(button);button->GetEventHandler()->ProcessEvent(click);
                            if(!*configured)throw std::runtime_error("Actual matching taper plug dialog not exercised");
                            *repair_stage=30;timer->Start(1800);return;
                        }
                        if(*repair_stage==30) {
                            auto* object=find_object();
                            auto& plates=plater_->get_partplate_list();
                            const int idx=plates.get_curr_plate_index();
                            const auto& objects=plater_->model().objects;
                            if(!object || object->sla_drain_holes!=*original_drain_edit ||
                                size_t(plates.get_plate_count())!=*repair_before+1 || idx!=int(*repair_before) || objects.size()!=2)
                                throw std::runtime_error("Actual matching taper plate did not preserve source hole");
                            const int new_index=objects.front()==object?1:0;
                            const auto* pin=objects[size_t(new_index)];
                            const auto* plate=plates.get_plate(idx);
                            if(!plate || !plate->contain_instance_totally(new_index,0) || pin->volumes.size()!=1 || pin->instances.size()!=1)
                                throw std::runtime_error("Matching taper plug is not independently on the new plate");
                            const auto& mesh=pin->volumes.front()->mesh();
                            const auto bb=mesh.bounding_box();const auto center=bb.center();
                            double base_radius=0.,tip_radius=0.;
                            for(const auto& v:mesh.its.vertices) {
                                const double radius=std::hypot(double(v.x())-center.x(),double(v.y())-center.y());
                                if(std::abs(v.z()-bb.min.z())<1e-5)base_radius=std::max(base_radius,radius);
                                if(std::abs(v.z()-bb.max.z())<1e-5)tip_radius=std::max(tip_radius,radius);
                            }
                            const auto& hole=object->sla_drain_holes.front();
                            const double factor=std::cos(PI/32.);
                            const double expected_base=hole.radius*factor-.15;
                            const double expected_tip=(hole.radius+(hole.end_radius-hole.radius)*3./hole.height)*factor-.15;
                            if(its_num_open_edges(mesh.its)!=0 || std::abs(bb.size().z()-3.)>.001 ||
                                std::abs(base_radius-expected_base)>.001 || std::abs(tip_radius-expected_tip)>.001)
                                throw std::runtime_error("Actual matching tapered pin does not match the insertion-depth geometry");
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: real SLA matching tapered plug plate created, base="<<2.*base_radius<<", tip="<<2.*tip_radius;
                            if(!plater_->can_undo())throw std::runtime_error("Matching taper plug plate not undoable");
                            *repair_stage=31;plater_->undo();return;
                        }
                        if(*repair_stage==31) {
                            auto* object=find_object();
                            if(!object || object->sla_drain_holes!=*original_drain_edit ||
                                size_t(plater_->get_partplate_list().get_plate_count())!=*repair_before || plater_->model().objects.size()!=1)
                                throw std::runtime_error("One undo did not remove only matching taper plug plate");
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: one undo removed matching SLA taper plug plate and preserved tapered hole";
                            // Undo restores model annotations and invalidates the
                            // print cache. With background slicing disabled in the
                            // smoke fixture, waiting for a completed slice cannot
                            // make progress. Explicitly request the real baseline
                            // slice once, before comparing the edited geometry.
                            plater_->select_all();
                            *repair_stage=34;
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: reslicing restored source before SLA profile replacement";
                            plater_->reslice_SLA_until_step(slaposObjectSlice,*object);
                            return;
                        }
                        if(*repair_stage==34) {
                            auto* object=find_object();
                            const auto* printed=object?plater_->sla_print().get_print_object_by_model_object_id(object->id()):nullptr;
                            if(!object || object->sla_drain_holes!=*original_drain_edit)
                                throw std::runtime_error("Restored source changed before profile replacement");
                            if(!printed || !printed->is_step_done(slaposObjectSlice))return;
                            const auto baseline=printed->transformed_drainhole_points();
                            if(baseline.size()!=1 || std::abs(baseline.front().radius-2.25f)>1e-4 ||
                                std::abs(baseline.front().end_radius-1.f)>1e-4 || std::abs(baseline.front().height-5.f)>1e-4)
                                throw std::runtime_error("Restored source did not reslice its original tapered profile");
                            plater_->select_all();
                            auto* button=wxWindow::FindWindowByName("entropy-sla-drain-holes",mainframe);
                            if(button)button->UpdateWindowUI();
                            if(!button || !button->IsEnabled())return;
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: restored original SLA taper baseline sliced after undo";
                            *repair_stamp=printed->step_state_with_timestamp(slaposObjectSlice).timestamp;
                            timer->Stop();
                            auto configured=std::make_shared<bool>(false);
                            CallAfter([configured]{
                                auto* dialog=dynamic_cast<wxDialog*>(wxWindow::FindWindowByName("entropy-sla-drain-action"));
                                if(!dialog)return;
                                auto* op=dynamic_cast<wxChoice*>(wxWindow::FindWindowByName("entropy-sla-drain-operation",dialog));
                                auto* list=dynamic_cast<wxCheckListBox*>(wxWindow::FindWindowByName("entropy-sla-drain-select",dialog));
                                auto* entry=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-profile-entry",dialog));
                                auto* inner=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-profile-inner",dialog));
                                auto* depth=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-profile-depth",dialog));
                                auto* ok=dialog->FindWindow(wxID_OK);
                                if(op && list && list->GetCount()==1 && entry && inner && depth && ok &&
                                    !entry->IsEnabled() && !inner->IsEnabled() && !depth->IsEnabled()) {
                                    op->SetSelection(4);
                                    wxCommandEvent change(wxEVT_CHOICE,op->GetId());change.SetEventObject(op);change.SetInt(4);
                                    op->GetEventHandler()->ProcessEvent(change);
                                    if(entry->IsEnabled() && inner->IsEnabled() && depth->IsEnabled() && !ok->IsEnabled()) {
                                        list->Check(0,true);
                                        wxCommandEvent check(wxEVT_CHECKLISTBOX,list->GetId());check.SetEventObject(list);check.SetInt(0);
                                        list->GetEventHandler()->ProcessEvent(check);
                                        entry->SetValue("5");inner->SetValue("1.5");depth->SetValue("5");
                                        *configured=ok->IsEnabled();
                                    }
                                }
                                dialog->EndModal(*configured?wxID_OK:wxID_CANCEL);
                            });
                            wxCommandEvent click(wxEVT_BUTTON,button->GetId());click.SetEventObject(button);button->GetEventHandler()->ProcessEvent(click);
                            object=find_object();
                            if(!*configured || !object || object->sla_drain_holes.size()!=1)
                                throw std::runtime_error("Actual SLA profile replacement dialog unavailable");
                            const auto& before=original_drain_edit->front();
                            const auto& after=object->sla_drain_holes.front();
                            if(after.pos!=before.pos || after.normal!=before.normal || std::abs(after.radius-2.5f)>1e-5 ||
                                std::abs(after.end_radius-.75f)>1e-5 || std::abs(after.height-5.f)>1e-5)
                                throw std::runtime_error("Actual SLA profile replacement moved the anchor or failed dimensions");
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: real SLA hole profile replaced, entry=5, end=1.5, depth=5";
                            *repair_stage=32;timer->Start(1800);return;
                        }
                        if(*repair_stage==32) {
                            auto* object=find_object();
                            const auto* printed=object?plater_->sla_print().get_print_object_by_model_object_id(object->id()):nullptr;
                            if(!object || !printed || !printed->is_step_done(slaposObjectSlice) ||
                                printed->step_state_with_timestamp(slaposObjectSlice).timestamp==*repair_stamp)return;
                            const auto cutters=printed->transformed_drainhole_points();
                            if(cutters.size()!=1 || object->sla_drain_holes.size()!=1 ||
                                printed->model_object()->sla_drain_holes!=object->sla_drain_holes ||
                                std::abs(cutters.front().radius-2.85f)>1e-4 || std::abs(cutters.front().end_radius-.75f)>1e-4 ||
                                std::abs(cutters.front().height-6.f)>1e-4)
                                throw std::runtime_error("Actual edited SLA cutter geometry not resliced");
                            const auto anchor=printed->trafo()*object->sla_drain_holes.front().pos.cast<double>();
                            size_t checked=0;
                            for(const auto& rec:printed->get_slice_index()) {
                                const double depth=anchor.z()-rec.slice_level();
                                if(depth<.1 || depth>.8)continue;
                                const auto& section=rec.get_slice(soModel);
                                if(section.size()!=1 || section.front().holes.size()!=1)
                                    throw std::runtime_error("Actual edited SLA hole entry slice missing bore");
                                const double r=2.5-depth*.35;
                                const double area=std::abs(section.front().holes.front().area())*SCALING_FACTOR*SCALING_FACTOR;
                                if(std::abs(area-16.*r*r*std::sin(2.*PI/32.))>.4)
                                    throw std::runtime_error("Actual edited SLA entry slice radius differs from profile");
                                ++checked;
                            }
                            if(!checked)throw std::runtime_error("No actual edited SLA entry layer checked");
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: native SLA edited hole profile resliced, layers="<<checked;
                            *tilted_taper_before=object->sla_drain_holes;
                            *repair_stamp=printed->step_state_with_timestamp(slaposObjectSlice).timestamp;
                            plater_->select_all();
                            auto* button=wxWindow::FindWindowByName("entropy-sla-drain-holes",mainframe);
                            if(button)button->UpdateWindowUI();
                            if(!button || !button->IsEnabled())throw std::runtime_error("Tapered hole reorientation action unavailable");
                            timer->Stop();
                            auto chosen=std::make_shared<bool>(false);
                            CallAfter([chosen] {
                                auto* dialog=dynamic_cast<wxDialog*>(wxWindow::FindWindowByName("entropy-sla-drain-action"));
                                if(!dialog)return;
                                auto* operation=dynamic_cast<wxChoice*>(wxWindow::FindWindowByName("entropy-sla-drain-operation",dialog));
                                auto* select=dynamic_cast<wxCheckListBox*>(wxWindow::FindWindowByName("entropy-sla-drain-select",dialog));
                                auto* tilt=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-reorient-tilt",dialog));
                                auto* az=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-reorient-azimuth",dialog));
                                auto* ok=dialog->FindWindow(wxID_OK);
                                if(!operation || !select || !tilt || !az || !ok || select->GetCount()!=1){
                                    dialog->EndModal(wxID_CANCEL);return;
                                }
                                operation->SetSelection(3);
                                wxCommandEvent change(wxEVT_CHOICE,operation->GetId());change.SetEventObject(operation);change.SetInt(3);
                                operation->GetEventHandler()->ProcessEvent(change);
                                if(!tilt->IsEnabled() || !az->IsEnabled() || !select->IsEnabled() || ok->IsEnabled()){
                                    dialog->EndModal(wxID_CANCEL);return;
                                }
                                select->Check(0,true);
                                wxCommandEvent check(wxEVT_CHECKLISTBOX,select->GetId());check.SetEventObject(select);check.SetInt(0);
                                select->GetEventHandler()->ProcessEvent(check);
                                tilt->SetValue("25");az->SetValue("0");
                                if(!ok->IsEnabled()){dialog->EndModal(wxID_CANCEL);return;}
                                wxCommandEvent accept(wxEVT_BUTTON,wxID_OK);accept.SetEventObject(ok);
                                ok->GetEventHandler()->ProcessEvent(accept);
                                *chosen=dialog->GetReturnCode()==wxID_OK;
                                if(!*chosen && dialog->IsModal())dialog->EndModal(wxID_CANCEL);
                            });
                            wxCommandEvent click(wxEVT_BUTTON,button->GetId());click.SetEventObject(button);
                            button->GetEventHandler()->ProcessEvent(click);
                            object=find_object();
                            if(!*chosen || !object || object->sla_drain_holes.size()!=1)
                                throw std::runtime_error("Actual tapered reorientation GUI did not apply");
                            const auto& old=tilted_taper_before->front();
                            const auto& edited=object->sla_drain_holes.front();
                            if(edited.pos!=old.pos || edited.radius!=old.radius || edited.end_radius!=old.end_radius ||
                               edited.height!=old.height || edited.normal.isApprox(old.normal,1.e-5f))
                                throw std::runtime_error("Taper rotation altered physical dimensions or did not rotate");
                            *repair_stage=180;timer->Start(1800);return;
                        }
                        if(*repair_stage==180 || *repair_stage==182) {
                            auto* object=find_object();
                            const auto* printed=object?plater_->sla_print().get_print_object_by_model_object_id(object->id()):nullptr;
                            if(!object || !printed || !printed->is_step_done(slaposObjectSlice) ||
                               printed->step_state_with_timestamp(slaposObjectSlice).timestamp==*repair_stamp)return;
                            const auto cutters=printed->transformed_drainhole_points();
                            if(cutters.size()!=1 || object->sla_drain_holes.size()!=1 ||
                               printed->model_object()->sla_drain_holes!=object->sla_drain_holes)
                                throw std::runtime_error("Native tilted taper cutter unavailable");
                            const auto& saved=object->sla_drain_holes.front();
                            const auto& cutter=cutters.front();
                            if(*repair_stage==182) {
                                if(object->sla_drain_holes!=*tilted_taper_before ||
                                   std::abs(cutter.radius-2.85f)>1.e-4 || std::abs(cutter.end_radius-.75f)>1.e-4 ||
                                   std::abs(cutter.height-6.f)>1.e-4)
                                    throw std::runtime_error("Tilt undo did not restore actual edited normal taper");
                                BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: one undo restored normal native SLA taper after tilted edit";
                                if(!plater_->can_undo())throw std::runtime_error("SLA profile replacement is not undoable");
                                *repair_stage=33;plater_->undo();return;
                            }
                            const Vec3d anchor=printed->trafo()*saved.pos.cast<double>();
                            const Vec3d axis=cutter.normal.cast<double>();
                            const double cosine=-axis.z(),sine=std::sqrt(std::max(0.,1.-cosine*cosine));
                            const double e=double(cutter.height)-double(saved.height);
                            const double k=double(saved.radius-saved.end_radius)/double(saved.height);
                            if(std::abs(cosine-std::cos(25.*PI/180.))>1.e-5 ||
                               std::abs(cutter.radius-(saved.radius+k*e))>1.e-4 ||
                               std::abs(cutter.end_radius-saved.end_radius)>1.e-5 ||
                               e*cosine-double(cutter.radius)*sine<cosine-.005 ||
                               !(cutter.pos.cast<double>()+axis*double(cutter.height)).isApprox(anchor+axis*double(saved.height),1.e-5))
                                throw std::runtime_error("Actual oblique frustum cap clearance or depth is wrong");
                            const auto rotation=Eigen::Quaterniond::FromTwoVectors(Vec3d::UnitZ(),axis.normalized());
                            size_t checked=0;
                            for(const auto& record:printed->get_slice_index()) {
                                std::vector<Vec3d> ring;
                                for(int i=0;i<32;++i) {
                                    const double phi=2.*PI*i/32.;
                                    const Vec3d radial=rotation*Vec3d(std::cos(phi),std::sin(phi),0.);
                                    const Vec3d a=anchor+double(saved.radius)*radial,
                                        b=anchor+double(saved.height)*axis+double(saved.end_radius)*radial;
                                    const double t=(record.slice_level()-a.z())/(b.z()-a.z());
                                    if(t<=.001 || t>=.999){ring.clear();break;}
                                    ring.push_back(a+t*(b-a));
                                }
                                if(ring.size()!=32)continue;
                                double area=0.;
                                for(size_t i=0;i<ring.size();++i){const auto& a=ring[i];const auto& b=ring[(i+1)%ring.size()];area+=a.x()*b.y()-b.x()*a.y();}
                                const auto& section=record.get_slice(soModel);
                                if(section.size()!=1 || section.front().holes.size()!=1 ||
                                   std::abs(std::abs(section.front().holes.front().area())*SCALING_FACTOR*SCALING_FACTOR-std::abs(area)*.5)>.4)
                                    throw std::runtime_error("Actual tilted taper layer does not match independent side-edge intersection");
                                ++checked;
                            }
                            if(!checked)throw std::runtime_error("No complete oblique tapered section verified");
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: real tilted SLA taper edit and native frustum sections verified, layers="<<checked;
                            if(!plater_->can_undo())throw std::runtime_error("Tilted taper not undoable");
                            *repair_stamp=printed->step_state_with_timestamp(slaposObjectSlice).timestamp;
                            *repair_stage=181;plater_->undo();return;
                        }
                        if(*repair_stage==181) {
                            auto* object=find_object();
                            if(!object || object->sla_drain_holes!=*tilted_taper_before)
                                throw std::runtime_error("Tilt undo failed to restore exact saved taper");
                            *repair_stage=182;plater_->reslice_SLA_hollowing(*object);return;
                        }
                        if(*repair_stage==33) {
                            auto* object=find_object();
                            if(!object || object->sla_drain_holes!=*original_drain_edit)
                                throw std::runtime_error("One undo failed to restore exact original taper profile");
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: one undo restored original SLA hole profile";
                            if(!plater_->can_undo())throw std::runtime_error("Tapered hole not undoable");
                            *repair_stage=29;plater_->undo();return;
                        }
                        if(*repair_stage==29) {
                            auto* object=find_object();
                            if(!object || !object->sla_drain_holes.empty())
                                throw std::runtime_error("One undo did not restore original tapered hole state");
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: one undo restored original tapered drain holes";
                            auto* view=plater_->get_view3D_canvas3D();
                            plater_->select_all();
                            auto* button=wxWindow::FindWindowByName("entropy-sla-drain-holes",mainframe);
                            if(button)button->UpdateWindowUI();
                            if(!view || !button || !button->IsEnabled())throw std::runtime_error("Automatic taper configuration unavailable");
                            timer->Stop();
                            auto configured=std::make_shared<bool>(false);
                            CallAfter([configured] {
                                auto* dialog=dynamic_cast<wxDialog*>(wxWindow::FindWindowByName("entropy-sla-drain-config"));
                                if(!dialog)return;
                                auto* dia=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-drain-diameter",dialog));
                                auto* dep=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-drain-depth",dialog));
                                auto* inner=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-drain-end-diameter",dialog));
                                auto* tilt=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-drain-tilt",dialog));
                                auto* az=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-drain-azimuth",dialog));
                                auto* through=dynamic_cast<wxCheckBox*>(wxWindow::FindWindowByName("entropy-sla-drain-through",dialog));
                                if(dia && dep && inner && tilt && az && through) {
                                    dia->SetValue("3");dep->SetValue("0.5");inner->SetValue("1");tilt->SetValue("15");az->SetValue("0");
                                    through->SetValue(true);
                                    wxCommandEvent toggle(wxEVT_CHECKBOX,through->GetId());
                                    toggle.SetEventObject(through);toggle.SetInt(1);through->GetEventHandler()->ProcessEvent(toggle);
                                    *configured=!dep->IsEnabled() && inner->IsEnabled() && inner->GetValue()=="1";
                                }
                                dialog->EndModal(*configured?wxID_OK:wxID_CANCEL);
                            });
                            wxCommandEvent click(wxEVT_BUTTON,button->GetId());click.SetEventObject(button);
                            button->GetEventHandler()->ProcessEvent(click);
                            if(!*configured || !view->sla_drain_through() || std::abs(view->sla_drain_end_diameter()-1.)>1.e-6)
                                throw std::runtime_error("Actual automatic taper setting not active");
                            view->select_view("top");view->zoom_to_selection();
                            if(auto* notifications=plater_->get_notification_manager())
                                notifications->remove_notification_of_type(NotificationType::CustomNotification);
                            view->enable_render(true);view->render(false);
                            const GLVolume* displayed=nullptr;
                            for(const auto* v:view->get_volumes().volumes)
                                if(v && v->object_idx()==0 && v->instance_idx()==0 && v->volume_idx()>=0 &&
                                    v->is_active && !v->disabled && !v->is_modifier){displayed=v;break;}
                            if(!displayed)throw std::runtime_error("Automatic taper fixture unavailable");
                            Transform3d scene=displayed->get_instance_transformation().get_matrix();
                            scene.translation().z()+=displayed->get_sla_shift_z();
                            const auto box=object->raw_mesh().bounding_box();
                            Vec3d target=box.center();target.z()=box.max.z();target.x()+=.35;target=scene*target;
                            const auto screen=CameraUtils::project(plater_->get_camera(),std::vector<Vec3d>{target});
                            if(screen.size()!=1)throw std::runtime_error("Could not project automatic taper fixture");
                            auto mouse=[&](wxEventType type,bool down) {
                                wxMouseEvent event(type);event.SetEventObject(view->get_wxglcanvas());
                                event.SetX(int(screen[0].x()));event.SetY(int(screen[0].y()));
                                event.SetControlDown(true);event.SetShiftDown(true);event.SetLeftDown(down);
                                view->get_wxglcanvas()->GetEventHandler()->ProcessEvent(event);
                            };
                            mouse(wxEVT_MOTION,false);view->render(false);
                            mouse(wxEVT_LEFT_DOWN,true);mouse(wxEVT_LEFT_UP,false);
                            if(object->sla_drain_holes.size()!=1)throw std::runtime_error("Automatic tapered placement did not add a hole");
                            const auto& hole=object->sla_drain_holes.front();
                            if(!hole.tapered() || std::abs(hole.radius-1.5f)>1.e-5 || std::abs(hole.end_radius-.5f)>1.e-5 ||
                               hole.height<=10.f || hole.height>100.f || (scene*hole.pos.cast<double>()-target).norm()>.5)
                                throw std::runtime_error("Actual auto taper physical dimensions or depth invalid");
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: real SLA automatic tapered drain placement, depth="<<hole.height;
                            *repair_stage=190;timer->Start(1800);return;
                        }
                        if(*repair_stage==190) {
                            auto* object=find_object();
                            const auto* printed=object?plater_->sla_print().get_print_object_by_model_object_id(object->id()):nullptr;
                            if(!object || !printed || !printed->is_step_done(slaposObjectSlice))return;
                            const auto cutters=printed->transformed_drainhole_points();
                            if(cutters.size()!=1 || object->sla_drain_holes.size()!=1 ||
                               printed->model_object()->sla_drain_holes!=object->sla_drain_holes)
                                throw std::runtime_error("Native automatic tapered cutter not available");
                            const auto& saved=object->sla_drain_holes.front();const auto& cutter=cutters.front();
                            const Vec3d anchor=printed->trafo()*saved.pos.cast<double>(),axis=cutter.normal.cast<double>();
                            const double cosine=-axis.z(),sine=std::sqrt(std::max(0.,1.-cosine*cosine));
                            const double e=double(cutter.height)-double(saved.height);
                            const double k=double(saved.radius-saved.end_radius)/double(saved.height);
                            if(std::abs(cosine-std::cos(15.*PI/180.))>1.e-5 ||
                               std::abs(cutter.radius-(saved.radius+k*e))>1.e-4 ||
                               std::abs(cutter.end_radius-saved.end_radius)>1.e-5 ||
                               e*cosine-double(cutter.radius)*sine<cosine-.005 ||
                               !(cutter.pos.cast<double>()+axis*double(cutter.height)).isApprox(anchor+axis*double(saved.height),1.e-5))
                                throw std::runtime_error("Automatic native tapered outer or inner cap geometry invalid");
                            // Independently verify that every original triangle
                            // overlapping the entry-radius square lies before the cap.
                            const auto raw=object->raw_mesh();
                            const Vec3d u=axis.unitOrthogonal(),v=axis.cross(u);
                            double bound=0.;
                            for(const auto& face:raw.its.indices) {
                                double min_u=1.e100,max_u=-1.e100,min_v=1.e100,max_v=-1.e100,ax=-1.e100;
                                for(int i=0;i<3;++i) {
                                    const Vec3d delta=printed->trafo()*raw.its.vertices[face[i]].cast<double>()-anchor;
                                    const double uu=delta.dot(u),vv=delta.dot(v);
                                    min_u=std::min(min_u,uu);max_u=std::max(max_u,uu);
                                    min_v=std::min(min_v,vv);max_v=std::max(max_v,vv);ax=std::max(ax,delta.dot(axis));
                                }
                                if(min_u<=saved.radius && max_u>=-saved.radius && min_v<=saved.radius && max_v>=-saved.radius)
                                    bound=std::max(bound,ax);
                            }
                            if(double(saved.height)<bound+.95)throw std::runtime_error("Automatic taper cap not beyond full conservative far bore");
                            const auto rotation=Eigen::Quaterniond::FromTwoVectors(Vec3d::UnitZ(),axis.normalized());
                            size_t checked=0;bool entry=false,exit=false;
                            for(const auto& record:printed->get_slice_index()) {
                                const double down=anchor.z()-record.slice_level();
                                const bool near_entry=down>.1 && down<.8,near_exit=down>9.2 && down<9.99;
                                if(!near_entry && !near_exit)continue;
                                std::vector<Vec3d> ring;
                                for(int i=0;i<32;++i) {
                                    const double phi=2.*PI*i/32.;
                                    const Vec3d radial=rotation*Vec3d(std::cos(phi),std::sin(phi),0.);
                                    const Vec3d a=anchor-e*axis+(double(saved.radius)+k*e)*radial,
                                        b=anchor+double(saved.height)*axis+double(saved.end_radius)*radial;
                                    const double t=(record.slice_level()-a.z())/(b.z()-a.z());
                                    if(t<0. || t>1.){ring.clear();break;}
                                    ring.push_back(a+t*(b-a));
                                }
                                if(ring.size()!=32)continue;
                                double area=0.;
                                for(size_t i=0;i<ring.size();++i){const auto& a=ring[i];const auto& b=ring[(i+1)%ring.size()];area+=a.x()*b.y()-b.x()*a.y();}
                                const auto& section=record.get_slice(soModel);
                                if(section.size()!=1 || section.front().holes.size()!=1 ||
                                   std::abs(std::abs(section.front().holes.front().area())*SCALING_FACTOR*SCALING_FACTOR-std::abs(area)*.5)>.35)
                                    throw std::runtime_error("Actual automatic tapered bore missing physical entry or far exit section");
                                entry|=near_entry;exit|=near_exit;++checked;
                            }
                            if(!entry || !exit || checked<2)throw std::runtime_error("Automatic taper did not verify both real end sections");
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: automatic tilted SLA taper verified entry and far exit layers="<<checked;
                            if(!plater_->can_undo())throw std::runtime_error("Automatic taper placement not undoable");
                            *repair_stage=191;plater_->undo();return;
                        }
                        if(*repair_stage==191) {
                            auto* object=find_object();
                            if(!object || !object->sla_drain_holes.empty())throw std::runtime_error("Automatic tapered placement survived undo");
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: one undo restored original automatic tapered hole state";
                            // New real two-contact fixture on the underside of the
                            // existing solid cube. Exercise tree generation, not
                            // merely the configuration field.
                            const auto bb=object->raw_mesh().bounding_box();
                            const auto center=(bb.min+bb.max)*.5;
                            const float z=float(bb.min.z());
                            *repair_points={sla::SupportPoint(Vec3f(float(center.x()-2.5),float(center.y()),z),.4f,false),
                                sla::SupportPoint(Vec3f(float(center.x()+2.5),float(center.y()),z),.4f,false)};
                            object->replace_sla_support_points(*repair_points);
                            object->config.set_key_value("supports_enable",new ConfigOptionBool(true));
                            object->config.set_key_value("hollowing_enable",new ConfigOptionBool(false));
                            object->config.set_key_value("pad_enable",new ConfigOptionBool(false));
                            object->config.set_key_value("support_buildplate_only",new ConfigOptionBool(true));
                            object->config.set_key_value("support_object_elevation",new ConfigOptionFloat(18.));
                            object->config.set_key_value("support_pillar_diameter",new ConfigOptionFloat(1.));
                            object->config.set_key_value("support_head_front_diameter",new ConfigOptionFloat(.8));
                            object->config.set_key_value("support_pillar_connection_mode",new ConfigOptionEnum<SLAPillarConnectionMode>(slapcmCross));
                            object->config.set_key_value("support_max_pillar_link_distance",new ConfigOptionFloat(10.));
                            object->config.set_key_value("support_crossbrace_diameter_percent",new ConfigOptionInt(100));
                            const auto* printed=plater_->sla_print().get_print_object_by_model_object_id(object->id());
                            *repair_stamp=printed?printed->step_state_with_timestamp(slaposSupportTree).timestamp:0;
                            *repair_stage=38;
                            plater_->select_all();plater_->reslice_SLA_supports(*object);
                            return;
                        }
                        if(*repair_stage==38) {
                            auto* object=find_object();
                            const auto* printed=object?plater_->sla_print().get_print_object_by_model_object_id(object->id()):nullptr;
                            if(!object || !printed || !printed->is_step_done(slaposSupportTree) ||
                                printed->step_state_with_timestamp(slaposSupportTree).timestamp==*repair_stamp)return;
                            const auto report=printed->support_quality().member_clearance;
                            if(report.pillars<2 || report.crossbridges==0 || report.inspections.empty())
                                throw std::runtime_error("Real brace baseline tree has no crossbraces");
                            *repair_before=report.crossbridges;
                            *repair_stamp=printed->step_state_with_timestamp(slaposSupportTree).timestamp;
                            auto* quality=wxWindow::FindWindowByName("entropy-sla-support-quality",mainframe);
                            plater_->select_all();
                            if(quality)quality->UpdateWindowUI();
                            if(!quality || !quality->IsEnabled())throw std::runtime_error("Brace configuration quality dialog unavailable");
                            timer->Stop();
                            auto checked=std::make_shared<bool>(false);
                            CallAfter([checked] {
                                auto* dialog=dynamic_cast<wxDialog*>(wxWindow::FindWindowByName("entropy-sla-support-quality-dialog"));
                                if(!dialog)return;
                                auto* apply=dynamic_cast<wxCheckBox*>(wxWindow::FindWindowByName("entropy-sla-brace-apply",dialog));
                                auto* percent=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-brace-percent",dialog));
                                if(apply && apply->IsEnabled() && percent && percent->GetValue()=="100") {
                                    apply->SetValue(true);
                                    wxCommandEvent event(wxEVT_CHECKBOX,apply->GetId());
                                    event.SetEventObject(apply);event.SetInt(1);
                                    apply->GetEventHandler()->ProcessEvent(event);
                                    if(percent->IsEnabled()) {
                                        percent->SetValue("150");*checked=true;
                                    }
                                }
                                dialog->EndModal(wxID_OK);
                            });
                            wxCommandEvent click(wxEVT_BUTTON,quality->GetId());click.SetEventObject(quality);
                            quality->GetEventHandler()->ProcessEvent(click);
                            if(!*checked)throw std::runtime_error("Actual crossbrace percentage dialog not exercised");
                            const auto* local=object->config.get().option<ConfigOptionInt>("support_crossbrace_diameter_percent");
                            if(!local || local->getInt()!=150 || object->sla_support_points!=*repair_points)
                                throw std::runtime_error("Crossbrace change lost original points or did not set local config");
                            *repair_stage=39;timer->Start(1800);return;
                        }
                        if(*repair_stage==39) {
                            auto* object=find_object();
                            const auto* printed=object?plater_->sla_print().get_print_object_by_model_object_id(object->id()):nullptr;
                            if(!object || !printed || !printed->is_step_done(slaposSupportTree) ||
                                printed->step_state_with_timestamp(slaposSupportTree).timestamp==*repair_stamp)return;
                            const auto report=printed->support_quality().member_clearance;
                            size_t widened=0;
                            individual_brace_axis->reset();
                            for(const auto& row:report.inspections)if(row.member.kind==sla::SupportMemberKind::Crossbridge &&
                                std::abs(row.member.start_radius-.75)<1.e-5 && std::abs(row.member.end_radius-.75)<1.e-5) {
                                ++widened;
                                if(!individual_brace_axis->has_value())*individual_brace_axis=sla::crossbrace_axis_key(row.member.start,row.member.end);
                            }
                            if(!widened || report.crossbridges!=*repair_before || printed->support_mesh().empty() ||
                                printed->config().support_crossbrace_diameter_percent.getInt()!=150)
                                throw std::runtime_error("Native tree did not regenerate with actual increased crossbrace diameter");
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: real SLA crossbrace diameter regenerated, widened="<<widened;
                            if(!plater_->can_undo())throw std::runtime_error("Crossbrace setting is not undoable");
                            *repair_stamp=printed->step_state_with_timestamp(slaposSupportTree).timestamp;
                            *repair_stage=40;plater_->undo();return;
                        }
                        if(*repair_stage==40) {
                            auto* object=find_object();
                            if(!object || object->sla_support_points!=*repair_points)
                                throw std::runtime_error("Crossbrace undo changed original support contacts");
                            const auto* local=object->config.get().option<ConfigOptionInt>("support_crossbrace_diameter_percent");
                            if(!local || local->getInt()!=100)throw std::runtime_error("Crossbrace undo did not restore nominal width");
                            *repair_stage=41;plater_->reslice_SLA_supports(*object);return;
                        }
                        if(*repair_stage==41) {
                            auto* object=find_object();
                            const auto* printed=object?plater_->sla_print().get_print_object_by_model_object_id(object->id()):nullptr;
                            if(!object || !printed || !printed->is_step_done(slaposSupportTree) ||
                                printed->step_state_with_timestamp(slaposSupportTree).timestamp==*repair_stamp)return;
                            const auto report=printed->support_quality().member_clearance;
                            if(!report.crossbridges || report.crossbridges!=*repair_before ||
                                printed->config().support_crossbrace_diameter_percent.getInt()!=100)
                                throw std::runtime_error("Nominal support tree not restored after crossbrace undo");
                            for(const auto& row:report.inspections)
                                if(row.member.kind==sla::SupportMemberKind::Crossbridge && row.member.start_radius>.5+1.e-5)
                                    throw std::runtime_error("Widened brace survived undo regeneration");
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: one undo restored nominal SLA crossbrace tree";
                            if(!individual_brace_axis->has_value())throw std::runtime_error("No actual widenable crossbrace axis retained");
                            int selection=-1;
                            for(size_t i=0;i<report.inspections.size();++i) {
                                const auto& row=report.inspections[i];
                                if(row.member.kind==sla::SupportMemberKind::Crossbridge &&
                                    sla::crossbrace_axis_key(row.member.start,row.member.end)==*individual_brace_axis) {
                                    selection=int(i+1);break;
                                }
                            }
                            if(selection<1)throw std::runtime_error("Actual original crossbrace axis did not survive undo");
                            *repair_stamp=printed->step_state_with_timestamp(slaposSupportTree).timestamp;
                            plater_->select_all();
                            auto* quality=wxWindow::FindWindowByName("entropy-sla-support-quality",mainframe);
                            if(quality)quality->UpdateWindowUI();
                            if(!quality || !quality->IsEnabled())throw std::runtime_error("Individual brace quality dialog unavailable");
                            timer->Stop();
                            auto checked=std::make_shared<bool>(false);
                            CallAfter([checked,selection]{
                                auto* dialog=dynamic_cast<wxDialog*>(wxWindow::FindWindowByName("entropy-sla-support-quality-dialog"));
                                if(!dialog)return;
                                auto* members=dynamic_cast<wxChoice*>(wxWindow::FindWindowByName("entropy-sla-support-member-choice",dialog));
                                auto* apply=dynamic_cast<wxCheckBox*>(wxWindow::FindWindowByName("entropy-sla-one-brace-apply",dialog));
                                auto* percent=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-one-brace-percent",dialog));
                                if(members && members->IsEnabled() && size_t(selection)<members->GetCount() && apply && percent) {
                                    members->SetSelection(selection);
                                    wxCommandEvent choice(wxEVT_CHOICE,members->GetId());
                                    choice.SetEventObject(members);choice.SetInt(selection);
                                    members->GetEventHandler()->ProcessEvent(choice);
                                    if(apply->IsEnabled() && percent->GetValue()=="0") {
                                        apply->SetValue(true);
                                        wxCommandEvent event(wxEVT_CHECKBOX,apply->GetId());
                                        event.SetEventObject(apply);event.SetInt(1);
                                        apply->GetEventHandler()->ProcessEvent(event);
                                        if(percent->IsEnabled()){percent->SetValue("150");*checked=true;}
                                    }
                                }
                                dialog->EndModal(wxID_OK);
                            });
                            wxCommandEvent click(wxEVT_BUTTON,quality->GetId());click.SetEventObject(quality);
                            quality->GetEventHandler()->ProcessEvent(click);
                            if(!*checked)throw std::runtime_error("Actual selected crossbrace override dialog failed");
                            const auto* local=object->config.get().option<ConfigOptionString>("support_crossbrace_width_overrides");
                            std::vector<sla::CrossbraceWidthOverride> parsed;
                            if(!local || !sla::parse_crossbrace_width_overrides(local->value,parsed) || parsed.size()!=1 ||
                                parsed.front().axis!=**individual_brace_axis || parsed.front().percent!=150 ||
                                object->sla_support_points!=*repair_points)
                                throw std::runtime_error("Individual brace persisted config did not match actual selected axis");
                            *repair_stage=42;timer->Start(1800);return;
                        }
                        if(*repair_stage==42) {
                            auto* object=find_object();
                            const auto* printed=object?plater_->sla_print().get_print_object_by_model_object_id(object->id()):nullptr;
                            if(!object || !printed || !printed->is_step_done(slaposSupportTree) ||
                                printed->step_state_with_timestamp(slaposSupportTree).timestamp==*repair_stamp)return;
                            const auto report=printed->support_quality().member_clearance;
                            size_t widened=0;
                            for(const auto& row:report.inspections)if(row.member.kind==sla::SupportMemberKind::Crossbridge &&
                                row.member.start_radius>.5+1.e-5) {
                                ++widened;
                                if(sla::crossbrace_axis_key(row.member.start,row.member.end)!=*individual_brace_axis ||
                                    std::abs(row.member.start_radius-.75)>1.e-5 || std::abs(row.member.end_radius-.75)>1.e-5)
                                    throw std::runtime_error("Individual override widened another axis or wrong physical radius");
                            }
                            if(widened!=1 || report.crossbridges!=*repair_before ||
                                printed->config().support_crossbrace_diameter_percent.getInt()!=100 || printed->support_mesh().empty())
                                throw std::runtime_error("Individual crossbrace override did not affect exactly one actual member");
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: real SLA individual crossbrace override regenerated, widened=1";
                            if(!plater_->can_undo())throw std::runtime_error("Individual brace override not undoable");
                            *repair_stamp=printed->step_state_with_timestamp(slaposSupportTree).timestamp;
                            *repair_stage=43;plater_->undo();return;
                        }
                        if(*repair_stage==43) {
                            auto* object=find_object();
                            if(!object || object->sla_support_points!=*repair_points)
                                throw std::runtime_error("Individual crossbrace undo changed original support points");
                            const auto* local=object->config.get().option<ConfigOptionString>("support_crossbrace_width_overrides");
                            if(local && !local->value.empty())throw std::runtime_error("Individual crossbrace undo kept override metadata");
                            *repair_stage=44;plater_->reslice_SLA_supports(*object);return;
                        }
                        if(*repair_stage==44) {
                            auto* object=find_object();
                            const auto* printed=object?plater_->sla_print().get_print_object_by_model_object_id(object->id()):nullptr;
                            if(!object || !printed || !printed->is_step_done(slaposSupportTree) ||
                                printed->step_state_with_timestamp(slaposSupportTree).timestamp==*repair_stamp)return;
                            const auto report=printed->support_quality().member_clearance;
                            if(report.crossbridges!=*repair_before || !printed->config().support_crossbrace_width_overrides.value.empty())
                                throw std::runtime_error("Individual brace undo did not restore native tree metadata");
                            for(const auto& row:report.inspections)if(row.member.kind==sla::SupportMemberKind::Crossbridge &&
                                row.member.start_radius>.5+1.e-5)throw std::runtime_error("Individual widened member survived undo regeneration");
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: one undo restored individual SLA brace diameter and metadata";
                            std::vector<sla::SupportMember> members;
                            for(const auto& row:report.inspections)members.push_back(row.member);
                            int selection=-1;
                            individual_brace_axis->reset();
                            for(size_t i=0;i<members.size();++i) if(members[i].kind==sla::SupportMemberKind::Crossbridge) {
                                const auto key=sla::crossbrace_axis_key(members[i].start,members[i].end);
                                if(key && !sla::plan_crossbrace_suppressions(members,{*key}).empty()) {
                                    *individual_brace_axis=key;selection=int(i+1);break;
                                }
                            }
                            if(selection<1 || !individual_brace_axis->has_value())
                                throw std::runtime_error("Actual redundant automatic crossbrace fixture unavailable");
                            *lattice_volume_before=std::abs(double(its_volume(printed->support_mesh().its)));
                            if(*lattice_volume_before<=0.)throw std::runtime_error("Actual baseline support volume unavailable");
                            *repair_stamp=printed->step_state_with_timestamp(slaposSupportTree).timestamp;
                            plater_->select_all();
                            auto* quality=wxWindow::FindWindowByName("entropy-sla-support-quality",mainframe);
                            if(quality)quality->UpdateWindowUI();
                            if(!quality || !quality->IsEnabled())throw std::runtime_error("Redundant brace editor unavailable");
                            timer->Stop();
                            auto checked=std::make_shared<bool>(false);
                            CallAfter([checked,selection] {
                                auto* dialog=dynamic_cast<wxDialog*>(wxWindow::FindWindowByName("entropy-sla-support-quality-dialog"));
                                if(!dialog)return;
                                auto* choice=dynamic_cast<wxChoice*>(wxWindow::FindWindowByName("entropy-sla-support-member-choice",dialog));
                                auto* remove=dynamic_cast<wxCheckBox*>(wxWindow::FindWindowByName("entropy-sla-brace-remove",dialog));
                                if(choice && remove && size_t(selection)<choice->GetCount()) {
                                    choice->SetSelection(selection);
                                    wxCommandEvent event(wxEVT_CHOICE,choice->GetId());event.SetInt(selection);
                                    event.SetEventObject(choice);choice->GetEventHandler()->ProcessEvent(event);
                                    if(remove->IsEnabled()) {remove->SetValue(true);*checked=true;}
                                }
                                dialog->EndModal(wxID_OK);
                            });
                            wxCommandEvent click(wxEVT_BUTTON,quality->GetId());click.SetEventObject(quality);
                            quality->GetEventHandler()->ProcessEvent(click);
                            if(!*checked)throw std::runtime_error("Real redundant crossbrace checkbox unavailable");
                            const auto* local=object->config.get().option<ConfigOptionString>("support_crossbrace_suppressions");
                            std::vector<sla::CrossbraceAxisKey> parsed;
                            if(!local || !sla::parse_crossbrace_suppressions(local->value,parsed) ||
                                parsed.size()!=1 || parsed.front()!=**individual_brace_axis || object->sla_support_points!=*repair_points)
                                throw std::runtime_error("Selected redundant brace was not saved with its actual axis");
                            *repair_stage=206;timer->Start(1800);return;
                        }
                        if(*repair_stage==206) {
                            auto* object=find_object();
                            const auto* printed=object?plater_->sla_print().get_print_object_by_model_object_id(object->id()):nullptr;
                            if(!object || !printed || !printed->is_step_done(slaposSupportTree) ||
                                printed->step_state_with_timestamp(slaposSupportTree).timestamp==*repair_stamp)return;
                            const auto report=printed->support_quality().member_clearance;
                            if(report.crossbrace_suppressions_requested!=1 || report.crossbrace_suppressions_applied!=1 ||
                                report.crossbridges+1!=*repair_before || report.pillars<2 || printed->support_mesh().empty() ||
                                std::abs(double(its_volume(printed->support_mesh().its)))>=*lattice_volume_before-.01 ||
                                object->sla_support_points!=*repair_points)
                                throw std::runtime_error("Actual native redundant crossbrace was not removed from support geometry");
                            for(const auto& row:report.inspections)
                                if(row.member.kind==sla::SupportMemberKind::Crossbridge &&
                                    sla::crossbrace_axis_key(row.member.start,row.member.end)==*individual_brace_axis)
                                    throw std::runtime_error("Selected redundant brace survived actual mesh regeneration");
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: real SLA redundant automatic crossbrace removed, count=1";
                            if(!plater_->can_undo())throw std::runtime_error("Redundant brace removal not undoable");
                            *repair_stamp=printed->step_state_with_timestamp(slaposSupportTree).timestamp;
                            *repair_stage=207;plater_->undo();return;
                        }
                        if(*repair_stage==207) {
                            auto* object=find_object();
                            if(!object || object->sla_support_points!=*repair_points)
                                throw std::runtime_error("Redundant brace undo changed contact points");
                            const auto* local=object->config.get().option<ConfigOptionString>("support_crossbrace_suppressions");
                            if(local && !local->value.empty())throw std::runtime_error("Redundant brace undo retained removal metadata");
                            *repair_stage=208;plater_->reslice_SLA_supports(*object);return;
                        }
                        if(*repair_stage==208) {
                            auto* object=find_object();
                            const auto* printed=object?plater_->sla_print().get_print_object_by_model_object_id(object->id()):nullptr;
                            if(!object || !printed || !printed->is_step_done(slaposSupportTree) ||
                                printed->step_state_with_timestamp(slaposSupportTree).timestamp==*repair_stamp)return;
                            const auto report=printed->support_quality().member_clearance;
                            bool restored=false;
                            for(const auto& row:report.inspections)
                                if(row.member.kind==sla::SupportMemberKind::Crossbridge &&
                                    sla::crossbrace_axis_key(row.member.start,row.member.end)==*individual_brace_axis)restored=true;
                            if(!restored || report.crossbrace_suppressions_requested || report.crossbrace_suppressions_applied ||
                                report.crossbridges!=*repair_before || !printed->config().support_crossbrace_suppressions.value.empty() ||
                                std::abs(std::abs(double(its_volume(printed->support_mesh().its)))-*lattice_volume_before)>.01)
                                throw std::runtime_error("Real redundant brace undo failed to restore baseline support mesh");
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: one undo restored removed SLA crossbrace and native geometry";
                            // Select two actual uniquely keyed pillars from the
                            // current regenerated tree, exactly as the editor lists them.
                            std::vector<const sla::SupportMemberInspection*> pillars;
                            for(const auto& row:report.inspections)if(row.member.kind==sla::SupportMemberKind::Pillar) {
                                const auto key=sla::crossbrace_axis_key(row.member.start,row.member.end);
                                if(!key || (*key)[0]!=(*key)[3] || (*key)[1]!=(*key)[4])continue;
                                size_t matches=0;
                                for(const auto& item:report.inspections)if(item.member.kind==sla::SupportMemberKind::Pillar &&
                                    sla::crossbrace_axis_key(item.member.start,item.member.end)==key)++matches;
                                if(matches==1)pillars.push_back(&row);
                            }
                            int first_index=-1,second_index=-1;
                            const double slope=printed->config().support_critical_angle.getFloat()*PI/180.;
                            const double max_length=printed->config().support_max_bridge_length.getFloat();
                            for(size_t a=0;a<pillars.size() && first_index<0;++a)for(size_t b=0;b<pillars.size();++b) {
                                if(a==b)continue;
                                const auto& x=pillars[a]->member;const auto& y=pillars[b]->member;
                                const auto ka=sla::crossbrace_axis_key(x.start,x.end),kb=sla::crossbrace_axis_key(y.start,y.end);
                                if(ka && kb && sla::make_manual_crossbrace({*ka,*kb,23,79,80},x,y,slope,max_length,-1.e6)) {
                                    first_index=int(a);second_index=int(b);break;
                                }
                            }
                            if(first_index<0)throw std::runtime_error("Actual regenerated tree has no geometrically valid manual pillar pair");
                            *repair_stamp=printed->step_state_with_timestamp(slaposSupportTree).timestamp;
                            plater_->select_all();
                            auto* quality=wxWindow::FindWindowByName("entropy-sla-support-quality",mainframe);
                            if(quality)quality->UpdateWindowUI();
                            if(!quality || !quality->IsEnabled())throw std::runtime_error("Manual pillar editor quality dialog unavailable");
                            timer->Stop();
                            auto checked=std::make_shared<bool>(false);
                            CallAfter([checked,first_index,second_index] {
                                auto* quality_dialog=dynamic_cast<wxDialog*>(wxWindow::FindWindowByName("entropy-sla-support-quality-dialog"));
                                if(!quality_dialog)return;
                                auto* button=wxWindow::FindWindowByName("entropy-sla-manual-brace-editor",quality_dialog);
                                if(!button || !button->IsEnabled()){quality_dialog->EndModal(wxID_CANCEL);return;}
                                wxGetApp().CallAfter([checked,first_index,second_index] {
                                    auto* edit=dynamic_cast<wxDialog*>(wxWindow::FindWindowByName("entropy-sla-manual-brace-dialog"));
                                    if(!edit)return;
                                    auto* operation=dynamic_cast<wxChoice*>(wxWindow::FindWindowByName("entropy-sla-manual-operation",edit));
                                    auto* first=dynamic_cast<wxChoice*>(wxWindow::FindWindowByName("entropy-sla-manual-first",edit));
                                    auto* second=dynamic_cast<wxChoice*>(wxWindow::FindWindowByName("entropy-sla-manual-second",edit));
                                    auto* ha=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-manual-first-height",edit));
                                    auto* hb=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-manual-second-height",edit));
                                    auto* diameter=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-manual-diameter",edit));
                                    if(operation && operation->GetSelection()==0 && first && second && ha && hb && diameter &&
                                        first->IsEnabled() && second->IsEnabled() && size_t(first_index)<first->GetCount() &&
                                        size_t(second_index)<second->GetCount()) {
                                        first->SetSelection(first_index);second->SetSelection(second_index);
                                        ha->SetValue("23");hb->SetValue("79");diameter->SetValue("80");
                                        *checked=true;
                                    }
                                    edit->EndModal(*checked?wxID_OK:wxID_CANCEL);
                                });
                                wxCommandEvent open(wxEVT_BUTTON,button->GetId());open.SetEventObject(button);
                                button->GetEventHandler()->ProcessEvent(open);
                                if(!*checked && quality_dialog->IsModal())quality_dialog->EndModal(wxID_CANCEL);
                            });
                            wxCommandEvent click(wxEVT_BUTTON,quality->GetId());click.SetEventObject(quality);
                            quality->GetEventHandler()->ProcessEvent(click);
                            if(!*checked)throw std::runtime_error("Actual manual pillar connection form not exercised");
                            const auto* local=object->config.get().option<ConfigOptionString>("support_manual_crossbrace_links");
                            std::vector<sla::ManualCrossbraceLink> parsed;
                            if(!local || !sla::parse_manual_crossbrace_links(local->value,parsed) || parsed.size()!=1 ||
                                parsed.front().diameter_percent!=80 || object->sla_support_points!=*repair_points)
                                throw std::runtime_error("Manual link metadata was not stored on the actual object");
                            *repair_stage=45;timer->Start(1800);return;
                        }
                        if(*repair_stage==45) {
                            auto* object=find_object();
                            const auto* printed=object?plater_->sla_print().get_print_object_by_model_object_id(object->id()):nullptr;
                            if(!object || !printed || !printed->is_step_done(slaposSupportTree) ||
                                printed->step_state_with_timestamp(slaposSupportTree).timestamp==*repair_stamp)return;
                            const auto report=printed->support_quality().member_clearance;
                            if(report.manual_links_requested!=1 || report.manual_links_applied!=1 || report.manual_crossbridges!=1 ||
                                report.crossbridges!=*repair_before || printed->support_mesh().empty())
                                throw std::runtime_error("Native manual pillar connection did not regenerate one real support link");
                            std::vector<sla::ManualCrossbraceLink> parsed;
                            if(!sla::parse_manual_crossbrace_links(printed->config().support_manual_crossbrace_links.value,parsed) || parsed.size()!=1)
                                throw std::runtime_error("Manual connection was not associated with real print object");
                            const sla::SupportMember* first=nullptr;const sla::SupportMember* second=nullptr;const sla::SupportMember* manual=nullptr;
                            for(const auto& row:report.inspections) {
                                const auto& member=row.member;
                                if(member.kind==sla::SupportMemberKind::Pillar) {
                                    const auto key=sla::crossbrace_axis_key(member.start,member.end);
                                    if(key==std::optional<sla::CrossbraceAxisKey>{parsed.front().first})first=&member;
                                    if(key==std::optional<sla::CrossbraceAxisKey>{parsed.front().second})second=&member;
                                }
                                if(member.kind==sla::SupportMemberKind::ManualCrossbridge)manual=&member;
                            }
                            if(!first || !second || !manual)throw std::runtime_error("Actual generated manual pillar endpoints unavailable");
                            const auto expected=sla::make_manual_crossbrace(parsed.front(),*first,*second,
                                printed->config().support_critical_angle.getFloat()*PI/180.,printed->config().support_max_bridge_length.getFloat(),-1.e6);
                            if(!expected || (expected->start-manual->start).norm()>1.e-6 ||
                                (expected->end-manual->end).norm()>1.e-6 || std::abs(expected->start_radius-manual->start_radius)>1.e-6)
                                throw std::runtime_error("Actual manual link dimensions differ from selected pillar endpoints");
                            const auto manual_row=std::find_if(report.inspections.begin(),report.inspections.end(),[](const auto& row) {
                                return row.member.kind==sla::SupportMemberKind::ManualCrossbridge;
                            });
                            if(manual_row==report.inspections.end() || !report.mesh_review.evaluated || report.mesh_review.limited ||
                                std::none_of(report.mesh_review.findings.begin(),report.mesh_review.findings.end(),[&](const auto& pair) {
                                    return (pair.first==manual_row->index || pair.second==manual_row->index) && pair.triangle_pairs>0;
                                }))
                                throw std::runtime_error("Actual manual rod and pillar mesh contact was not detected");
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: native manual rod surface contact found in actual support mesh pairs";
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: real SLA manual pillar connection regenerated, links=1";
                            const auto previous=parsed.front();
                            auto revised=previous;
                            if(revised.first_height<revised.second_height)--revised.first_height;else --revised.second_height;
                            revised.diameter_percent=70;
                            if(!sla::make_manual_crossbrace(revised,*first,*second,
                                printed->config().support_critical_angle.getFloat()*PI/180.,
                                printed->config().support_max_bridge_length.getFloat(),-1.e6))
                                throw std::runtime_error("No valid shifted endpoint in actual manual link fixture");
                            *repair_stamp=printed->step_state_with_timestamp(slaposSupportTree).timestamp;
                            plater_->select_all();
                            auto* quality=wxWindow::FindWindowByName("entropy-sla-support-quality",mainframe);
                            if(quality)quality->UpdateWindowUI();
                            if(!quality || !quality->IsEnabled())throw std::runtime_error("Manual edit quality dialog unavailable");
                            timer->Stop();
                            auto checked=std::make_shared<bool>(false);
                            CallAfter([checked,previous,revised] {
                                auto* quality_dialog=dynamic_cast<wxDialog*>(wxWindow::FindWindowByName("entropy-sla-support-quality-dialog"));
                                if(!quality_dialog)return;
                                auto* button=wxWindow::FindWindowByName("entropy-sla-manual-brace-editor",quality_dialog);
                                if(!button || !button->IsEnabled()){quality_dialog->EndModal(wxID_CANCEL);return;}
                                wxGetApp().CallAfter([checked,previous,revised] {
                                    auto* edit=dynamic_cast<wxDialog*>(wxWindow::FindWindowByName("entropy-sla-manual-brace-dialog"));
                                    if(!edit)return;
                                    auto* operation=dynamic_cast<wxChoice*>(wxWindow::FindWindowByName("entropy-sla-manual-operation",edit));
                                    auto* first=dynamic_cast<wxChoice*>(wxWindow::FindWindowByName("entropy-sla-manual-first",edit));
                                    auto* second=dynamic_cast<wxChoice*>(wxWindow::FindWindowByName("entropy-sla-manual-second",edit));
                                    auto* ha=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-manual-first-height",edit));
                                    auto* hb=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-manual-second-height",edit));
                                    auto* diameter=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-manual-diameter",edit));
                                    if(operation && operation->GetCount()==3 && first && second && ha && hb && diameter) {
                                        operation->SetSelection(2);
                                        wxCommandEvent select(wxEVT_CHOICE,operation->GetId());select.SetEventObject(operation);select.SetInt(2);
                                        operation->GetEventHandler()->ProcessEvent(select);
                                        long x=0,y=0,d=0;
                                        if(first->IsEnabled() && second->IsEnabled() && first->GetSelection()>=0 &&
                                           second->GetSelection()>=0 && first->GetSelection()!=second->GetSelection() &&
                                           ha->GetValue().ToLong(&x) && hb->GetValue().ToLong(&y) && diameter->GetValue().ToLong(&d) &&
                                           x==previous.first_height && y==previous.second_height && d==80) {
                                            ha->SetValue(wxString::Format("%d",revised.first_height));
                                            hb->SetValue(wxString::Format("%d",revised.second_height));diameter->SetValue("70");
                                            *checked=true;
                                        }
                                    }
                                    edit->EndModal(*checked?wxID_OK:wxID_CANCEL);
                                });
                                wxCommandEvent open(wxEVT_BUTTON,button->GetId());open.SetEventObject(button);
                                button->GetEventHandler()->ProcessEvent(open);
                                if(!*checked && quality_dialog->IsModal())quality_dialog->EndModal(wxID_CANCEL);
                            });
                            wxCommandEvent click(wxEVT_BUTTON,quality->GetId());click.SetEventObject(quality);
                            quality->GetEventHandler()->ProcessEvent(click);
                            if(!*checked)throw std::runtime_error("Actual stored pillar link edit form did not prefill");
                            const auto* local=object->config.get().option<ConfigOptionString>("support_manual_crossbrace_links");
                            if(!local || local->value!=sla::serialize_manual_crossbrace_links({revised}) ||
                                object->sla_support_points!=*repair_points)
                                throw std::runtime_error("GUI link replacement changed unrelated metadata or contacts");
                            *repair_stage=145;timer->Start(1800);return;
                        }
                        if(*repair_stage==145 || *repair_stage==147) {
                            auto* object=find_object();
                            const auto* printed=object?plater_->sla_print().get_print_object_by_model_object_id(object->id()):nullptr;
                            if(!object || !printed || !printed->is_step_done(slaposSupportTree) ||
                                printed->step_state_with_timestamp(slaposSupportTree).timestamp==*repair_stamp)return;
                            const bool restored=*repair_stage==147;
                            const auto report=printed->support_quality().member_clearance;
                            std::vector<sla::ManualCrossbraceLink> parsed;
                            if(!sla::parse_manual_crossbrace_links(printed->config().support_manual_crossbrace_links.value,parsed) ||
                                parsed.size()!=1 || parsed[0].diameter_percent!=(restored?80:70) ||
                                std::min(parsed[0].first_height,parsed[0].second_height)!=(restored?23:22) ||
                                std::max(parsed[0].first_height,parsed[0].second_height)!=79 ||
                                report.manual_links_requested!=1 || report.manual_links_applied!=1 || report.manual_crossbridges!=1 ||
                                report.crossbridges!=*repair_before || object->sla_support_points!=*repair_points ||
                                printed->support_mesh().empty())
                                throw std::runtime_error("Edited or restored native manual link metadata/mesh differs");
                            const sla::SupportMember *first=nullptr,*second=nullptr,*link=nullptr;
                            for(const auto& row:report.inspections) {
                                const auto& member=row.member;
                                if(member.kind==sla::SupportMemberKind::Pillar) {
                                    const auto key=sla::crossbrace_axis_key(member.start,member.end);
                                    if(key==std::optional<sla::CrossbraceAxisKey>{parsed[0].first})first=&member;
                                    if(key==std::optional<sla::CrossbraceAxisKey>{parsed[0].second})second=&member;
                                } else if(member.kind==sla::SupportMemberKind::ManualCrossbridge)link=&member;
                            }
                            if(!first || !second || !link)throw std::runtime_error("Edited manual link member unavailable");
                            const auto expected=sla::make_manual_crossbrace(parsed[0],*first,*second,
                                printed->config().support_critical_angle.getFloat()*PI/180.,
                                printed->config().support_max_bridge_length.getFloat(),-1.e6);
                            if(!expected || (link->start-expected->start).norm()>1.e-6 ||
                                (link->end-expected->end).norm()>1.e-6 || std::abs(link->start_radius-expected->start_radius)>1.e-6)
                                throw std::runtime_error("Edited manual link did not physically regenerate");
                            if(restored) {
                                BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: one undo restored edited SLA manual pillar link endpoints and diameter";
                            } else {
                                BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: actual SLA stored pillar link edited and physically regenerated";
                            }
                            if(!plater_->can_undo())throw std::runtime_error("Manual pillar link edit is not undoable");
                            *repair_stamp=printed->step_state_with_timestamp(slaposSupportTree).timestamp;
                            *repair_stage=restored?46:146;plater_->undo();return;
                        }
                        if(*repair_stage==146) {
                            auto* object=find_object();
                            if(!object || object->sla_support_points!=*repair_points)
                                throw std::runtime_error("Editing undo changed original support contacts");
                            const auto* local=object->config.get().option<ConfigOptionString>("support_manual_crossbrace_links");
                            std::vector<sla::ManualCrossbraceLink> parsed;
                            if(!local || !sla::parse_manual_crossbrace_links(local->value,parsed) ||
                                parsed.size()!=1 || parsed[0].diameter_percent!=80)
                                throw std::runtime_error("Editing undo did not preserve original manual link");
                            *repair_stage=147;plater_->reslice_SLA_supports(*object);return;
                        }
                        if(*repair_stage==46) {
                            auto* object=find_object();
                            if(!object || object->sla_support_points!=*repair_points)
                                throw std::runtime_error("Manual pillar link undo changed original contact set");
                            const auto* local=object->config.get().option<ConfigOptionString>("support_manual_crossbrace_links");
                            if(local && !local->value.empty())throw std::runtime_error("Manual link metadata survived undo");
                            *repair_stage=47;plater_->reslice_SLA_supports(*object);return;
                        }
                        if(*repair_stage==47) {
                            auto* object=find_object();
                            const auto* printed=object?plater_->sla_print().get_print_object_by_model_object_id(object->id()):nullptr;
                            if(!object || !printed || !printed->is_step_done(slaposSupportTree) ||
                                printed->step_state_with_timestamp(slaposSupportTree).timestamp==*repair_stamp)return;
                            const auto report=printed->support_quality().member_clearance;
                            if(report.manual_links_requested || report.manual_links_applied || report.manual_crossbridges ||
                                report.crossbridges!=*repair_before || !printed->config().support_manual_crossbrace_links.value.empty())
                                throw std::runtime_error("Manual pillar link survived native undo regeneration");
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: one undo removed manual SLA pillar connection";
                            // Use a longer head so the real enlarged shaft has
                            // a genuine model clearance margin at its top.
                            *lattice_area_before=printed->config().support_head_width.getFloat();
                            object->config.set_key_value("support_head_width",new ConfigOptionFloat(2.5));
                            *repair_stamp=printed->step_state_with_timestamp(slaposSupportTree).timestamp;
                            *repair_stage=217;plater_->reslice_SLA_supports(*object);return;
                        }
                        if(*repair_stage==217) {
                            auto* object=find_object();
                            const auto* printed=object?plater_->sla_print().get_print_object_by_model_object_id(object->id()):nullptr;
                            if(!object || !printed || !printed->is_step_done(slaposSupportTree) ||
                                printed->step_state_with_timestamp(slaposSupportTree).timestamp==*repair_stamp)return;
                            const auto report=printed->support_quality().member_clearance;
                            std::vector<sla::SupportMember> actual;
                            for(const auto& row:report.inspections)actual.push_back(row.member);
                            sla::IndexedMesh indexed(printed->get_mesh_to_print().its);
                            int selection=-1;
                            individual_brace_axis->reset();
                            for(size_t i=0;i<actual.size();++i)if(actual[i].kind==sla::SupportMemberKind::Pillar &&
                                std::abs(actual[i].start_radius-.5)<1.e-5 &&
                                sla::clear_pillar_override_radius(indexed,actual,i,125,.5)>actual[i].start_radius+1.e-5) {
                                *individual_brace_axis=sla::crossbrace_axis_key(actual[i].start,actual[i].end);
                                if(individual_brace_axis->has_value()){selection=int(i+1);break;}
                            }
                            if(selection<1)throw std::runtime_error("No actually clear generated SLA pillar fixture");
                            *repair_before=report.pillars;
                            *lattice_volume_before=std::abs(double(its_volume(printed->support_mesh().its)));
                            *repair_stamp=printed->step_state_with_timestamp(slaposSupportTree).timestamp;
                            plater_->select_all();
                            auto* quality=wxWindow::FindWindowByName("entropy-sla-support-quality",mainframe);
                            if(quality)quality->UpdateWindowUI();
                            if(!quality || !quality->IsEnabled())throw std::runtime_error("Individual pillar editor unavailable");
                            timer->Stop();
                            auto checked=std::make_shared<bool>(false);
                            CallAfter([checked,selection]{
                                auto* dialog=dynamic_cast<wxDialog*>(wxWindow::FindWindowByName("entropy-sla-support-quality-dialog"));
                                if(!dialog)return;
                                auto* members=dynamic_cast<wxChoice*>(wxWindow::FindWindowByName("entropy-sla-support-member-choice",dialog));
                                auto* apply=dynamic_cast<wxCheckBox*>(wxWindow::FindWindowByName("entropy-sla-one-brace-apply",dialog));
                                auto* percent=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-one-brace-percent",dialog));
                                if(members && members->IsEnabled() && size_t(selection)<members->GetCount() && apply && percent){
                                    members->SetSelection(selection);
                                    wxCommandEvent choice(wxEVT_CHOICE,members->GetId());choice.SetEventObject(members);choice.SetInt(selection);
                                    members->GetEventHandler()->ProcessEvent(choice);
                                    if(apply->IsEnabled() && percent->GetValue()=="0") {
                                        apply->SetValue(true);wxCommandEvent event(wxEVT_CHECKBOX,apply->GetId());
                                        event.SetEventObject(apply);event.SetInt(1);apply->GetEventHandler()->ProcessEvent(event);
                                        if(percent->IsEnabled()){percent->SetValue("125");*checked=true;}
                                    }
                                }
                                dialog->EndModal(*checked?wxID_OK:wxID_CANCEL);
                            });
                            wxCommandEvent click(wxEVT_BUTTON,quality->GetId());click.SetEventObject(quality);
                            quality->GetEventHandler()->ProcessEvent(click);
                            if(!*checked)throw std::runtime_error("Actual selected pillar diameter override dialog failed");
                            *repair_stage=218;timer->Start(1800);return;
                        }
                        if(*repair_stage==218) {
                            auto* object=find_object();
                            const auto* printed=object?plater_->sla_print().get_print_object_by_model_object_id(object->id()):nullptr;
                            if(!object || !printed || !printed->is_step_done(slaposSupportTree) ||
                                printed->step_state_with_timestamp(slaposSupportTree).timestamp==*repair_stamp)return;
                            const auto report=printed->support_quality().member_clearance;
                            size_t widened=0;
                            for(const auto& row:report.inspections)if(row.member.kind==sla::SupportMemberKind::Pillar && row.member.start_radius>.5+1.e-5) {
                                ++widened;
                                if(sla::crossbrace_axis_key(row.member.start,row.member.end)!=*individual_brace_axis ||
                                    std::abs(row.member.start_radius-.625)>1.e-5 || std::abs(row.member.end_radius-.625)>1.e-5)
                                    throw std::runtime_error("Wrong generated pillar radius or axis");
                            }
                            if(widened!=1 || report.pillar_width_overrides_requested!=1 || report.pillar_width_overrides_applied!=1 ||
                                report.pillars!=*repair_before || object->sla_support_points!=*repair_points ||
                                std::abs(double(its_volume(printed->support_mesh().its)))<=*lattice_volume_before+.01)
                                throw std::runtime_error("Selected pillar override did not affect exactly one true shaft mesh");
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: real SLA individual pillar diameter regenerated, widened=1";
                            if(!plater_->can_undo())throw std::runtime_error("Pillar override is not undoable");
                            *repair_stamp=printed->step_state_with_timestamp(slaposSupportTree).timestamp;
                            *repair_stage=219;plater_->undo();return;
                        }
                        if(*repair_stage==219) {
                            auto* object=find_object();
                            if(!object || object->sla_support_points!=*repair_points)
                                throw std::runtime_error("Pillar override undo changed contacts");
                            const auto* local=object->config.get().option<ConfigOptionString>("support_crossbrace_width_overrides");
                            if(local && !local->value.empty())throw std::runtime_error("Pillar override metadata survived undo");
                            *repair_stage=220;plater_->reslice_SLA_supports(*object);return;
                        }
                        if(*repair_stage==220) {
                            auto* object=find_object();
                            const auto* printed=object?plater_->sla_print().get_print_object_by_model_object_id(object->id()):nullptr;
                            if(!object || !printed || !printed->is_step_done(slaposSupportTree) ||
                                printed->step_state_with_timestamp(slaposSupportTree).timestamp==*repair_stamp)return;
                            const auto report=printed->support_quality().member_clearance;
                            if(report.pillar_width_overrides_requested || report.pillar_width_overrides_applied ||
                                report.pillars!=*repair_before || std::abs(std::abs(double(its_volume(printed->support_mesh().its)))-*lattice_volume_before)>.01)
                                throw std::runtime_error("Pillar override survived actual undo regeneration");
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: one undo restored original SLA pillar diameter";
                            *repair_before=report.crossbridges;
                            *repair_stage=221;return;
                        }
                        if(*repair_stage==221) {
                            auto* object=find_object();
                            const auto* printed=object?plater_->sla_print().get_print_object_by_model_object_id(object->id()):nullptr;
                            if(!object || !printed || !printed->is_step_done(slaposSupportTree))return;
                            const auto report=printed->support_quality().member_clearance;
                            std::vector<sla::SupportMember> pillars;
                            for(const auto& row:report.inspections)if(row.member.kind==sla::SupportMemberKind::Pillar) {
                                const auto key=sla::crossbrace_axis_key(row.member.start,row.member.end);
                                if(!key || (*key)[0]!=(*key)[3] || (*key)[1]!=(*key)[4])continue;
                                size_t matches=0;
                                for(const auto& item:report.inspections)if(item.member.kind==sla::SupportMemberKind::Pillar &&
                                    sla::crossbrace_axis_key(item.member.start,item.member.end)==key)++matches;
                                if(matches==1)pillars.push_back(row.member);
                            }
                            const auto cfg=make_support_cfg(printed->config());
                            sla::IndexedMesh indexed(printed->get_mesh_to_print().its);
                            double ground=std::numeric_limits<double>::infinity();
                            for(const auto& p:pillars)ground=std::min({ground,p.start.z(),p.end.z()});
                            int fi=-1,si=-1,ha=0,hb=0,delta=0;
                            for(size_t i=0;i<pillars.size() && fi<0;++i)for(size_t j=0;j<pillars.size() && fi<0;++j){
                                const auto k1=sla::crossbrace_axis_key(pillars[i].start,pillars[i].end),k2=sla::crossbrace_axis_key(pillars[j].start,pillars[j].end);
                                if(!k1 || !k2 || !(*k1<*k2))continue;
                                for(int a:{24,26,28})for(int b:{68,70,72,74})for(int step:{12,14,16}) {
                                    if(fi>=0)continue;
                                    std::vector<sla::ManualCrossbraceLink> links;
                                    if(!sla::add_manual_crossbrace_series(links,{*k1,*k2,a,b,70},pillars[i],pillars[j],indexed,
                                        2,step,cfg.bridge_slope,cfg.max_bridge_length_mm,ground+cfg.base_height_mm,cfg.safety_distance_mm))continue;
                                    bool duplicate=false;
                                    for(const auto& link:links) {
                                        const auto rod=sla::make_manual_crossbrace(link,pillars[i],pillars[j],cfg.bridge_slope,
                                            cfg.max_bridge_length_mm,ground+cfg.base_height_mm);
                                        if(!rod){duplicate=true;break;}
                                        const auto axis=sla::crossbrace_axis_key(rod->start,rod->end);
                                        for(const auto& row:report.inspections)if(sla::crossbrace_axis_key(row.member.start,row.member.end)==axis)duplicate=true;
                                    }
                                    if(!duplicate){fi=int(i);si=int(j);ha=a;hb=b;delta=step;}
                                }
                            }
                            if(fi<0)throw std::runtime_error("Actual two-link SLA series fixture unavailable");
                            *repair_stamp=printed->step_state_with_timestamp(slaposSupportTree).timestamp;
                            *lattice_volume_before=std::abs(double(its_volume(printed->support_mesh().its)));
                            plater_->select_all();
                            auto* quality=wxWindow::FindWindowByName("entropy-sla-support-quality",mainframe);
                            if(quality)quality->UpdateWindowUI();
                            if(!quality || !quality->IsEnabled())return;
                            timer->Stop();auto checked=std::make_shared<bool>(false);
                            CallAfter([checked,fi,si,ha,hb,delta] {
                                auto* quality_dialog=dynamic_cast<wxDialog*>(wxWindow::FindWindowByName("entropy-sla-support-quality-dialog"));
                                if(!quality_dialog)return;
                                auto* button=wxWindow::FindWindowByName("entropy-sla-manual-brace-editor",quality_dialog);
                                if(!button||!button->IsEnabled()){quality_dialog->EndModal(wxID_CANCEL);return;}
                                wxGetApp().CallAfter([checked,fi,si,ha,hb,delta] {
                                    auto* edit=dynamic_cast<wxDialog*>(wxWindow::FindWindowByName("entropy-sla-manual-brace-dialog"));
                                    if(!edit)return;
                                    auto* first=dynamic_cast<wxChoice*>(wxWindow::FindWindowByName("entropy-sla-manual-first",edit));
                                    auto* second=dynamic_cast<wxChoice*>(wxWindow::FindWindowByName("entropy-sla-manual-second",edit));
                                    auto* h1=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-manual-first-height",edit));
                                    auto* h2=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-manual-second-height",edit));
                                    auto* d=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-manual-diameter",edit));
                                    auto* repeat=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-manual-repeat",edit));
                                    auto* step=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-manual-repeat-step",edit));
                                    if(first&&second&&h1&&h2&&d&&repeat&&step&&repeat->IsEnabled()&&step->IsEnabled()&&
                                       size_t(fi)<first->GetCount()&&size_t(si)<second->GetCount()){
                                        first->SetSelection(fi);second->SetSelection(si);
                                        h1->SetValue(wxString::Format("%d",ha));h2->SetValue(wxString::Format("%d",hb));
                                        d->SetValue("70");repeat->SetValue("2");step->SetValue(wxString::Format("%d",delta));*checked=true;
                                    }
                                    edit->EndModal(*checked?wxID_OK:wxID_CANCEL);
                                });
                                wxCommandEvent open(wxEVT_BUTTON,button->GetId());open.SetEventObject(button);
                                button->GetEventHandler()->ProcessEvent(open);
                                if(!*checked&&quality_dialog->IsModal())quality_dialog->EndModal(wxID_CANCEL);
                            });
                            wxCommandEvent click(wxEVT_BUTTON,quality->GetId());click.SetEventObject(quality);
                            quality->GetEventHandler()->ProcessEvent(click);
                            if(!*checked)throw std::runtime_error("Actual manual support series dialog not exercised");
                            *repair_stage=222;timer->Start(1800);return;
                        }
                        if(*repair_stage==222) {
                            auto* object=find_object();
                            const auto* printed=object?plater_->sla_print().get_print_object_by_model_object_id(object->id()):nullptr;
                            if(!object || !printed || !printed->is_step_done(slaposSupportTree) ||
                                printed->step_state_with_timestamp(slaposSupportTree).timestamp==*repair_stamp)return;
                            const auto report=printed->support_quality().member_clearance;
                            if(report.manual_links_requested!=2||report.manual_links_applied!=2||report.manual_crossbridges!=2||
                                report.crossbridges!=*repair_before||object->sla_support_points!=*repair_points||
                                std::abs(double(its_volume(printed->support_mesh().its)))<=*lattice_volume_before+.01)
                                throw std::runtime_error("Actual native manual series did not generate two real separate links");
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: real SLA manual pillar link series regenerated, links=2";
                            if(!plater_->can_undo())throw std::runtime_error("Manual series not undoable");
                            *repair_stamp=printed->step_state_with_timestamp(slaposSupportTree).timestamp;
                            *repair_stage=223;plater_->undo();return;
                        }
                        if(*repair_stage==223) {
                            auto* object=find_object();
                            if(!object || object->sla_support_points!=*repair_points)throw std::runtime_error("Series undo changed original support points");
                            const auto* local=object->config.get().option<ConfigOptionString>("support_manual_crossbrace_links");
                            if(local && !local->value.empty())throw std::runtime_error("Manual series metadata survived undo");
                            *repair_stage=224;plater_->reslice_SLA_supports(*object);return;
                        }
                        if(*repair_stage==224) {
                            auto* object=find_object();
                            const auto* printed=object?plater_->sla_print().get_print_object_by_model_object_id(object->id()):nullptr;
                            if(!object || !printed || !printed->is_step_done(slaposSupportTree) ||
                                printed->step_state_with_timestamp(slaposSupportTree).timestamp==*repair_stamp)return;
                            const auto report=printed->support_quality().member_clearance;
                            if(report.manual_links_requested||report.manual_links_applied||report.manual_crossbridges||
                               std::abs(std::abs(double(its_volume(printed->support_mesh().its)))-*lattice_volume_before)>.01)
                                throw std::runtime_error("Actual manual series survived undo");
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: one undo removed complete SLA manual link series";
                            // True branch between a generated pillar and one
                            // actual diagonal automatic brace, not two pillars.
                            std::vector<sla::SupportMember> all,choices;
                            for(const auto& row:report.inspections)all.push_back(row.member);
                            for(const auto& m:all)if(m.kind==sla::SupportMemberKind::Pillar){
                                const auto key=sla::crossbrace_axis_key(m.start,m.end);
                                if(key&&(*key)[0]==(*key)[3]&&(*key)[1]==(*key)[4]&&std::count_if(all.begin(),all.end(),[&](const auto& n){return n.kind==m.kind&&sla::crossbrace_axis_key(n.start,n.end)==key;})==1)choices.push_back(m);
                            }
                            for(const auto& m:all)if(m.kind==sla::SupportMemberKind::Crossbridge){
                                const auto key=sla::crossbrace_axis_key(m.start,m.end);
                                if(key&&((*key)[0]!=(*key)[3]||(*key)[1]!=(*key)[4])&&std::count_if(all.begin(),all.end(),[&](const auto& n){return sla::crossbrace_axis_key(n.start,n.end)==key;})==1)choices.push_back(m);
                            }
                            const auto config=make_support_cfg(printed->config());
                            double ground=std::numeric_limits<double>::infinity();
                            for(const auto& m:choices)ground=std::min({ground,m.start.z(),m.end.z()});
                            const sla::IndexedMesh indexed(printed->get_mesh_to_print().its);
                            int fi=-1,si=-1,ha=0,hb=0;
                            for(size_t a=0;a<choices.size()&&fi<0;++a)for(size_t b=0;b<choices.size()&&fi<0;++b){
                                if(choices[a].kind!=sla::SupportMemberKind::Pillar||choices[b].kind!=sla::SupportMemberKind::Crossbridge)continue;
                                const auto first=sla::crossbrace_axis_key(choices[a].start,choices[a].end),second=sla::crossbrace_axis_key(choices[b].start,choices[b].end);
                                if(!first||!second)continue;
                                for(int x=10;x<=90&&fi<0;x+=5)for(int y=10;y<=90&&fi<0;y+=5){
                                    const auto link=sla::make_manual_crossbrace({*first,*second,x,y,50},choices[a],choices[b],config.bridge_slope,config.max_bridge_length_mm,ground+config.base_height_mm);
                                    if(link&&sla::manual_branch_clear(*link,all,*first,*second)&&sla::crossbrace_envelope_clear(indexed,link->start,link->end,link->start_radius,config.safety_distance_mm)){
                                        fi=int(a);si=int(b);ha=x;hb=y;
                                    }
                                }
                            }
                            if(fi<0)throw std::runtime_error("Actual tree fixture has no clear manual pillar-to-brace branch");
                            *repair_stamp=printed->step_state_with_timestamp(slaposSupportTree).timestamp;
                            plater_->select_all();
                            auto* quality=wxWindow::FindWindowByName("entropy-sla-support-quality",mainframe);
                            if(quality)quality->UpdateWindowUI();
                            if(!quality||!quality->IsEnabled())throw std::runtime_error("Manual branch quality action unavailable");
                            timer->Stop();auto checked=std::make_shared<bool>(false);
                            CallAfter([checked,fi,si,ha,hb]{
                                auto* quality_dialog=dynamic_cast<wxDialog*>(wxWindow::FindWindowByName("entropy-sla-support-quality-dialog"));
                                if(!quality_dialog)return;
                                auto* button=wxWindow::FindWindowByName("entropy-sla-manual-brace-editor",quality_dialog);
                                if(!button||!button->IsEnabled()){quality_dialog->EndModal(wxID_CANCEL);return;}
                                wxGetApp().CallAfter([checked,fi,si,ha,hb]{
                                    auto* edit=dynamic_cast<wxDialog*>(wxWindow::FindWindowByName("entropy-sla-manual-brace-dialog"));
                                    if(!edit)return;
                                    auto* first=dynamic_cast<wxChoice*>(wxWindow::FindWindowByName("entropy-sla-manual-first",edit));
                                    auto* second=dynamic_cast<wxChoice*>(wxWindow::FindWindowByName("entropy-sla-manual-second",edit));
                                    auto* h1=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-manual-first-height",edit));
                                    auto* h2=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-manual-second-height",edit));
                                    auto* d=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-manual-diameter",edit));
                                    if(first&&second&&h1&&h2&&d&&size_t(fi)<first->GetCount()&&size_t(si)<second->GetCount()&&second->GetString(si).Contains(_L("Automatic crossbrace"))){
                                        first->SetSelection(fi);second->SetSelection(si);h1->SetValue(wxString::Format("%d",ha));h2->SetValue(wxString::Format("%d",hb));d->SetValue("50");*checked=true;
                                    }
                                    edit->EndModal(*checked?wxID_OK:wxID_CANCEL);
                                });
                                wxCommandEvent open(wxEVT_BUTTON,button->GetId());open.SetEventObject(button);button->GetEventHandler()->ProcessEvent(open);
                                if(!*checked&&quality_dialog->IsModal())quality_dialog->EndModal(wxID_CANCEL);
                            });
                            wxCommandEvent click(wxEVT_BUTTON,quality->GetId());click.SetEventObject(quality);quality->GetEventHandler()->ProcessEvent(click);
                            if(!*checked)throw std::runtime_error("Actual branch editor was not exercised");
                            *repair_stage=250;timer->Start(1800);return;
                        }
                        if(*repair_stage==250) {
                            auto* object=find_object();const auto* printed=object?plater_->sla_print().get_print_object_by_model_object_id(object->id()):nullptr;
                            if(!object||!printed||!printed->is_step_done(slaposSupportTree)||printed->step_state_with_timestamp(slaposSupportTree).timestamp==*repair_stamp)return;
                            const auto report=printed->support_quality().member_clearance;
                            const auto* local=object->config.get().option<ConfigOptionString>("support_manual_crossbrace_links");
                            std::vector<sla::ManualCrossbraceLink> parsed;
                            if(!local||local->value.rfind("v2 ",0)!=0||!sla::parse_manual_crossbrace_links(local->value,parsed)||parsed.size()!=1||
                               report.manual_links_requested!=1||report.manual_links_applied!=1||report.manual_crossbridges!=1||
                               report.crossbridges!=*repair_before||object->sla_support_points!=*repair_points||
                               std::abs(double(its_volume(printed->support_mesh().its)))<=*lattice_volume_before+.01)
                                throw std::runtime_error("Actual manual branch did not regenerate real connected geometry");
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: real pillar to automatic crossbrace branch regenerated";
                            if(!plater_->can_undo())throw std::runtime_error("Manual branch not undoable");
                            *repair_stamp=printed->step_state_with_timestamp(slaposSupportTree).timestamp;*repair_stage=251;plater_->undo();return;
                        }
                        if(*repair_stage==251) {
                            auto* object=find_object();if(!object||object->sla_support_points!=*repair_points)throw std::runtime_error("Branch undo changed original contacts");
                            const auto* local=object->config.get().option<ConfigOptionString>("support_manual_crossbrace_links");
                            if(local&&!local->value.empty())throw std::runtime_error("Manual branch metadata survived undo");
                            *repair_stage=252;plater_->reslice_SLA_supports(*object);return;
                        }
                        if(*repair_stage==252) {
                            auto* object=find_object();const auto* printed=object?plater_->sla_print().get_print_object_by_model_object_id(object->id()):nullptr;
                            if(!object||!printed||!printed->is_step_done(slaposSupportTree)||printed->step_state_with_timestamp(slaposSupportTree).timestamp==*repair_stamp)return;
                            const auto report=printed->support_quality().member_clearance;
                            if(report.manual_links_requested||report.manual_links_applied||report.manual_crossbridges||
                               std::abs(std::abs(double(its_volume(printed->support_mesh().its)))-*lattice_volume_before)>.01)
                                throw std::runtime_error("Actual manual branch survived undo");
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: one undo restored actual manual support branch";
                            *repair_stage=270;return;
                        }
                        if(*repair_stage==270) {
                            auto* object=find_object();const auto* printed=object?plater_->sla_print().get_print_object_by_model_object_id(object->id()):nullptr;
                            if(!object||!printed||!printed->is_step_done(slaposSupportTree))return;
                            const auto report=printed->support_quality().member_clearance;
                            // New branch joins two real original automatic crossbraces.
                            std::vector<sla::SupportMember> all,choices;
                            for(const auto& row:report.inspections)all.push_back(row.member);
                            for(const auto& m:all)if(m.kind==sla::SupportMemberKind::Pillar){
                                const auto key=sla::crossbrace_axis_key(m.start,m.end);
                                if(key&&(*key)[0]==(*key)[3]&&(*key)[1]==(*key)[4]&&std::count_if(all.begin(),all.end(),[&](const auto& n){return n.kind==m.kind&&sla::crossbrace_axis_key(n.start,n.end)==key;})==1)choices.push_back(m);
                            }
                            for(const auto& m:all)if(m.kind==sla::SupportMemberKind::Crossbridge){
                                const auto key=sla::crossbrace_axis_key(m.start,m.end);
                                if(key&&((*key)[0]!=(*key)[3]||(*key)[1]!=(*key)[4])&&std::count_if(all.begin(),all.end(),[&](const auto& n){return sla::crossbrace_axis_key(n.start,n.end)==key;})==1)choices.push_back(m);
                            }
                            const auto config=make_support_cfg(printed->config());
                            double ground=std::numeric_limits<double>::infinity();
                            for(const auto& m:choices)ground=std::min({ground,m.start.z(),m.end.z()});
                            const sla::IndexedMesh indexed(printed->get_mesh_to_print().its);
                            int fi=-1,si=-1,ha=0,hb=0;
                            for(size_t a=0;a<choices.size()&&fi<0;++a)for(size_t b=0;b<choices.size()&&fi<0;++b){
                                if(a==b||choices[a].kind!=sla::SupportMemberKind::Crossbridge||choices[b].kind!=sla::SupportMemberKind::Crossbridge)continue;
                                const auto first=sla::crossbrace_axis_key(choices[a].start,choices[a].end),second=sla::crossbrace_axis_key(choices[b].start,choices[b].end);
                                if(!first||!second)continue;
                                for(int x=10;x<=90&&fi<0;x+=5)for(int y=10;y<=90&&fi<0;y+=5){
                                    const auto link=sla::make_manual_crossbrace({*first,*second,x,y,50},choices[a],choices[b],config.bridge_slope,config.max_bridge_length_mm,ground+config.base_height_mm);
                                    if(link&&sla::manual_branch_clear(*link,all,*first,*second)&&sla::crossbrace_envelope_clear(indexed,link->start,link->end,link->start_radius,config.safety_distance_mm)){
                                        fi=int(a);si=int(b);ha=x;hb=y;
                                    }
                                }
                            }
                            if(fi<0)throw std::runtime_error("Actual tree fixture has no clear dual automatic crossbrace branch");
                            *repair_stamp=printed->step_state_with_timestamp(slaposSupportTree).timestamp;
                            plater_->select_all();
                            auto* quality=wxWindow::FindWindowByName("entropy-sla-support-quality",mainframe);
                            if(quality)quality->UpdateWindowUI();
                            if(!quality||!quality->IsEnabled())throw std::runtime_error("Manual branch quality action unavailable");
                            if(report.inspections.size()<2||report.mesh_steps<3)throw std::runtime_error("Actual native support member mesh provenance unavailable");
                            const auto expected_member=sla::exact_support_member_overlap(report.inspections[0].member,report.inspections[1].member,report.mesh_steps);
                            const auto mesh_steps=report.mesh_steps;
                            const auto& aux=report.auxiliary_mesh_review;
                            const size_t aux_id=aux.straight;
                            if(!aux_id||!(aux.heads+aux.junctions+aux.pedestals+aux.anchors))
                                throw std::runtime_error("Actual native tree has no auxiliary component for exact review");
                            const auto expected_aux=printed->exact_support_component_overlap(0,aux_id);
                            timer->Stop();auto checked=std::make_shared<bool>(false);
                            CallAfter([checked,fi,si,ha,hb,expected_member,mesh_steps,expected_aux,aux_id]{
                                auto* quality_dialog=dynamic_cast<wxDialog*>(wxWindow::FindWindowByName("entropy-sla-support-quality-dialog"));
                                if(!quality_dialog)return;
                                auto* first_member=dynamic_cast<wxChoice*>(wxWindow::FindWindowByName("entropy-sla-support-member-choice",quality_dialog));
                                auto* second_member=dynamic_cast<wxChoice*>(wxWindow::FindWindowByName("entropy-sla-member-exact-second",quality_dialog));
                                auto* action=wxWindow::FindWindowByName("entropy-sla-member-exact",quality_dialog);
                                auto* result=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-support-member-detail",quality_dialog));
                                if(!first_member||!second_member||!action||!result||!action->IsEnabled()||first_member->GetCount()<3||second_member->GetCount()<3){
                                    quality_dialog->EndModal(wxID_CANCEL);return;
                                }
                                first_member->SetSelection(1);second_member->SetSelection(2);
                                wxCommandEvent exact_action(wxEVT_BUTTON,action->GetId());exact_action.SetEventObject(action);action->GetEventHandler()->ProcessEvent(exact_action);
                                const auto text=result->GetValue();
                                bool matches=text.Contains(_L("Exact intersection of selected native straight members"))&&text.Contains(wxString::Format("%llu ",static_cast<unsigned long long>(mesh_steps))+_L("Actual mesh facet resolution"));
                                if(expected_member.limited)matches=matches&&text.Contains(_L("Selected meshes exceed the exact overlap work limit."));
                                else if(expected_member.valid)matches=matches&&text.Contains(_L("Validated solid intersection volume")+wxString::Format(": %.4f mm³",expected_member.overlap_volume_mm3));
                                else matches=matches&&text.Contains(_L("Exact overlap not verified. One or both meshes are invalid, open, self-intersecting, or the Boolean result was not verified."))&&!text.Contains(_L("Validated solid intersection volume"));
                                if(!matches){quality_dialog->EndModal(wxID_CANCEL);return;}
                                BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: real support member closed-mesh exact overlap inspected, valid="<<static_cast<int>(expected_member.valid);
                                auto* comp_first=dynamic_cast<wxSpinCtrl*>(wxWindow::FindWindowByName("entropy-sla-component-exact-first",quality_dialog));
                                auto* comp_second=dynamic_cast<wxSpinCtrl*>(wxWindow::FindWindowByName("entropy-sla-component-exact-second",quality_dialog));
                                auto* comp_action=wxWindow::FindWindowByName("entropy-sla-component-exact",quality_dialog);
                                if(!comp_first||!comp_second||!comp_action||!comp_action->IsEnabled()){
                                    quality_dialog->EndModal(wxID_CANCEL);return;
                                }
                                comp_first->SetValue(1);comp_second->SetValue(int(aux_id+1));
                                wxCommandEvent aux_action(wxEVT_BUTTON,comp_action->GetId());aux_action.SetEventObject(comp_action);comp_action->GetEventHandler()->ProcessEvent(aux_action);
                                const auto aux_text=result->GetValue();
                                bool aux_matches=aux_text.Contains(_L("Exact intersection of selected native support components"))&&
                                    aux_text.Contains(wxString::Format("#1 / #%llu",static_cast<unsigned long long>(aux_id+1)));
                                if(expected_aux.limited)aux_matches=aux_matches&&aux_text.Contains(_L("Selected meshes exceed the exact overlap work limit."));
                                else if(expected_aux.valid)aux_matches=aux_matches&&aux_text.Contains(_L("Validated solid intersection volume")+wxString::Format(": %.4f mm³",expected_aux.overlap_volume_mm3));
                                else aux_matches=aux_matches&&aux_text.Contains(_L("Exact overlap not verified. One or both meshes are invalid, open, self-intersecting, or the Boolean result was not verified."))&&!aux_text.Contains(_L("Validated solid intersection volume"));
                                if(!aux_matches){quality_dialog->EndModal(wxID_CANCEL);return;}
                                BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: real native auxiliary component exact overlap inspected, valid="<<static_cast<int>(expected_aux.valid);
                                auto* button=wxWindow::FindWindowByName("entropy-sla-manual-brace-editor",quality_dialog);
                                if(!button||!button->IsEnabled()){quality_dialog->EndModal(wxID_CANCEL);return;}
                                wxGetApp().CallAfter([checked,fi,si,ha,hb]{
                                    auto* edit=dynamic_cast<wxDialog*>(wxWindow::FindWindowByName("entropy-sla-manual-brace-dialog"));
                                    if(!edit)return;
                                    auto* first=dynamic_cast<wxChoice*>(wxWindow::FindWindowByName("entropy-sla-manual-first",edit));
                                    auto* second=dynamic_cast<wxChoice*>(wxWindow::FindWindowByName("entropy-sla-manual-second",edit));
                                    auto* h1=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-manual-first-height",edit));
                                    auto* h2=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-manual-second-height",edit));
                                    auto* d=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-manual-diameter",edit));
                                    if(first&&second&&h1&&h2&&d&&size_t(fi)<first->GetCount()&&size_t(si)<second->GetCount()&&first->GetString(fi).Contains(_L("Automatic crossbrace"))&&second->GetString(si).Contains(_L("Automatic crossbrace"))){
                                        first->SetSelection(fi);second->SetSelection(si);h1->SetValue(wxString::Format("%d",ha));h2->SetValue(wxString::Format("%d",hb));d->SetValue("50");*checked=true;
                                    }
                                    edit->EndModal(*checked?wxID_OK:wxID_CANCEL);
                                });
                                wxCommandEvent open(wxEVT_BUTTON,button->GetId());open.SetEventObject(button);button->GetEventHandler()->ProcessEvent(open);
                                if(!*checked&&quality_dialog->IsModal())quality_dialog->EndModal(wxID_CANCEL);
                            });
                            wxCommandEvent click(wxEVT_BUTTON,quality->GetId());click.SetEventObject(quality);quality->GetEventHandler()->ProcessEvent(click);
                            if(!*checked)throw std::runtime_error("Actual branch editor was not exercised");
                            *repair_stage=271;timer->Start(1800);return;
                        }
                        if(*repair_stage==271) {
                            auto* object=find_object();const auto* printed=object?plater_->sla_print().get_print_object_by_model_object_id(object->id()):nullptr;
                            if(!object||!printed||!printed->is_step_done(slaposSupportTree)||printed->step_state_with_timestamp(slaposSupportTree).timestamp==*repair_stamp)return;
                            const auto report=printed->support_quality().member_clearance;
                            const auto* local=object->config.get().option<ConfigOptionString>("support_manual_crossbrace_links");
                            std::vector<sla::ManualCrossbraceLink> parsed;
                            if(!local||local->value.rfind("v3 ",0)!=0||!sla::parse_manual_crossbrace_links(local->value,parsed)||parsed.size()!=1||
                               report.manual_links_requested!=1||report.manual_links_applied!=1||report.manual_crossbridges!=1||
                               report.crossbridges!=*repair_before||object->sla_support_points!=*repair_points||
                               std::abs(double(its_volume(printed->support_mesh().its)))<=*lattice_volume_before+.01)
                                throw std::runtime_error("Actual manual branch did not regenerate real connected geometry");
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: real connection between two original automatic crossbraces regenerated";
                            if(!plater_->can_undo())throw std::runtime_error("Manual branch not undoable");
                            *repair_stamp=printed->step_state_with_timestamp(slaposSupportTree).timestamp;*repair_stage=272;plater_->undo();return;
                        }
                        if(*repair_stage==272) {
                            auto* object=find_object();if(!object||object->sla_support_points!=*repair_points)throw std::runtime_error("Branch undo changed original contacts");
                            const auto* local=object->config.get().option<ConfigOptionString>("support_manual_crossbrace_links");
                            if(local&&!local->value.empty())throw std::runtime_error("Manual branch metadata survived undo");
                            *repair_stage=273;plater_->reslice_SLA_supports(*object);return;
                        }
                        if(*repair_stage==273) {
                            auto* object=find_object();const auto* printed=object?plater_->sla_print().get_print_object_by_model_object_id(object->id()):nullptr;
                            if(!object||!printed||!printed->is_step_done(slaposSupportTree)||printed->step_state_with_timestamp(slaposSupportTree).timestamp==*repair_stamp)return;
                            const auto report=printed->support_quality().member_clearance;
                            if(report.manual_links_requested||report.manual_links_applied||report.manual_crossbridges||
                               std::abs(std::abs(double(its_volume(printed->support_mesh().its)))-*lattice_volume_before)>.01)
                                throw std::runtime_error("Actual manual branch survived undo");
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: one undo restored dual crossbrace connection";
                            *repair_stage=280;return;
                        }
                        if(*repair_stage==280) {
                            auto* object=find_object();const auto* printed=object?plater_->sla_print().get_print_object_by_model_object_id(object->id()):nullptr;
                            if(!object||!printed||!printed->is_step_done(slaposSupportTree))return;
                            const auto report=printed->support_quality().member_clearance;
                            // Split a real connection between two generated pillars with a physical free joint.
                            std::vector<sla::SupportMember> all,choices;
                            for(const auto& row:report.inspections)all.push_back(row.member);
                            for(const auto& m:all)if(m.kind==sla::SupportMemberKind::Pillar){
                                const auto key=sla::crossbrace_axis_key(m.start,m.end);
                                if(key&&(*key)[0]==(*key)[3]&&(*key)[1]==(*key)[4]&&std::count_if(all.begin(),all.end(),[&](const auto& n){return n.kind==m.kind&&sla::crossbrace_axis_key(n.start,n.end)==key;})==1)choices.push_back(m);
                            }
                            for(const auto& m:all)if(m.kind==sla::SupportMemberKind::Crossbridge){
                                const auto key=sla::crossbrace_axis_key(m.start,m.end);
                                if(key&&((*key)[0]!=(*key)[3]||(*key)[1]!=(*key)[4])&&std::count_if(all.begin(),all.end(),[&](const auto& n){return sla::crossbrace_axis_key(n.start,n.end)==key;})==1)choices.push_back(m);
                            }
                            const auto config=make_support_cfg(printed->config());
                            double ground=std::numeric_limits<double>::infinity();
                            for(const auto& m:choices)ground=std::min({ground,m.start.z(),m.end.z()});
                            const sla::IndexedMesh indexed(printed->get_mesh_to_print().its);
                            int fi=-1,si=-1,ha=0,hb=0;std::array<int,3> selected_offset{};
                            const std::array<std::array<int,3>,4> offsets={{{0,1500,0},{0,-1500,0},{1500,0,0},{-1500,0,0}}};
                            for(size_t a=0;a<choices.size()&&fi<0;++a)for(size_t b=0;b<choices.size()&&fi<0;++b){
                                if(a==b||choices[a].kind!=sla::SupportMemberKind::Pillar||choices[b].kind!=sla::SupportMemberKind::Pillar)continue;
                                const auto first=sla::crossbrace_axis_key(choices[a].start,choices[a].end),second=sla::crossbrace_axis_key(choices[b].start,choices[b].end);
                                if(!first||!second)continue;
                                for(int x=10;x<=90&&fi<0;x+=5)for(int y=10;y<=90&&fi<0;y+=5)for(const auto& off:offsets){
                                    sla::ManualCrossbraceLink spec{*first,*second,x,y,50};spec.joint_percent=50;spec.joint_offset_um=off;
                                    const auto path=sla::make_split_manual_crossbrace(spec,choices[a],choices[b],config.bridge_slope,config.max_bridge_length_mm,ground+config.base_height_mm);
                                    bool clear=path.has_value();
                                    if(path)for(const auto& leg:*path)clear=clear&&sla::manual_branch_clear(leg,all,*first,*second)&&
                                        sla::crossbrace_envelope_clear(indexed,leg.start,leg.end,leg.start_radius,config.safety_distance_mm);
                                    if(clear){fi=int(a);si=int(b);ha=x;hb=y;selected_offset=off;break;}
                                }
                            }
                            if(fi<0)throw std::runtime_error("Actual tree fixture has no clear two-leg split connection");
                            *repair_stamp=printed->step_state_with_timestamp(slaposSupportTree).timestamp;
                            plater_->select_all();
                            auto* quality=wxWindow::FindWindowByName("entropy-sla-support-quality",mainframe);
                            if(quality)quality->UpdateWindowUI();
                            if(!quality||!quality->IsEnabled())throw std::runtime_error("Manual branch quality action unavailable");
                            const auto expected_repair=sla::propose_crossbrace_model_repairs(printed->get_mesh_to_print(),all,report.mesh_steps,
                                config.manual_crossbrace_links,config.crossbrace_suppressions);
                            timer->Stop();auto checked=std::make_shared<bool>(false);
                            CallAfter([checked,fi,si,ha,hb,selected_offset,expected_repair]{
                                auto* quality_dialog=dynamic_cast<wxDialog*>(wxWindow::FindWindowByName("entropy-sla-support-quality-dialog"));
                                if(!quality_dialog)return;
                                auto* plan=wxWindow::FindWindowByName("entropy-sla-model-brace-repair-plan",quality_dialog);
                                auto* apply=dynamic_cast<wxCheckBox*>(wxWindow::FindWindowByName("entropy-sla-model-brace-repair-apply",quality_dialog));
                                auto* details=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-support-quality-report",quality_dialog));
                                if(!plan||!plan->IsEnabled()||!apply||!details){quality_dialog->EndModal(wxID_CANCEL);return;}
                                wxCommandEvent plan_action(wxEVT_BUTTON,plan->GetId());plan_action.SetEventObject(plan);plan->GetEventHandler()->ProcessEvent(plan_action);
                                const auto text=details->GetValue();
                                if(!text.Contains(_L("Redundant crossbrace model collision repair plan"))||
                                   !text.Contains(_L("Redundant candidates checked")+wxString::Format(": %llu",static_cast<unsigned long long>(expected_repair.eligible)))||
                                   !text.Contains(_L("Recommended redundant brace removals")+wxString::Format(": %llu",static_cast<unsigned long long>(expected_repair.recommended.size())))||
                                   apply->IsEnabled()!=(!expected_repair.recommended.empty())||apply->GetValue()){
                                    quality_dialog->EndModal(wxID_CANCEL);return;
                                }
                                BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: actual redundant model collision repair plan reviewed, recommended="<<expected_repair.recommended.size();
                                auto* button=wxWindow::FindWindowByName("entropy-sla-manual-brace-editor",quality_dialog);
                                if(!button||!button->IsEnabled()){quality_dialog->EndModal(wxID_CANCEL);return;}
                                wxGetApp().CallAfter([checked,fi,si,ha,hb,selected_offset]{
                                    auto* edit=dynamic_cast<wxDialog*>(wxWindow::FindWindowByName("entropy-sla-manual-brace-dialog"));
                                    if(!edit)return;
                                    auto* first=dynamic_cast<wxChoice*>(wxWindow::FindWindowByName("entropy-sla-manual-first",edit));
                                    auto* second=dynamic_cast<wxChoice*>(wxWindow::FindWindowByName("entropy-sla-manual-second",edit));
                                    auto* h1=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-manual-first-height",edit));
                                    auto* h2=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-manual-second-height",edit));
                                    auto* d=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-manual-diameter",edit));
                                    auto* jp=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-manual-joint-percent",edit));
                                    auto* jx=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-manual-joint-x",edit));
                                    auto* jy=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-manual-joint-y",edit));
                                    auto* jz=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-manual-joint-z",edit));
                                    if(first&&second&&h1&&h2&&d&&jp&&jx&&jy&&jz&&size_t(fi)<first->GetCount()&&size_t(si)<second->GetCount()){
                                        first->SetSelection(fi);second->SetSelection(si);h1->SetValue(wxString::Format("%d",ha));h2->SetValue(wxString::Format("%d",hb));d->SetValue("50");
                                        jp->SetValue("50");jx->SetValue(wxString::Format("%.3f",double(selected_offset[0])*.001));
                                        jy->SetValue(wxString::Format("%.3f",double(selected_offset[1])*.001));jz->SetValue(wxString::Format("%.3f",double(selected_offset[2])*.001));
                                        auto* preview=wxWindow::FindWindowByName("entropy-sla-manual-preview",edit);
                                        auto* detail=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-manual-preview-detail",edit));
                                        auto* bitmap=dynamic_cast<wxStaticBitmap*>(wxWindow::FindWindowByName("entropy-sla-manual-preview-bitmap",edit));
                                        if(preview&&detail&&bitmap&&preview->IsEnabled()){
                                            wxCommandEvent draw(wxEVT_BUTTON,preview->GetId());draw.SetEventObject(preview);preview->GetEventHandler()->ProcessEvent(draw);
                                            *checked=detail->GetValue().Contains(_L("Proposed physical sections")+": 2")&&
                                                detail->GetValue().Contains(_L("Model envelope screening")+": "+_L("Envelope clear"))&&
                                                detail->GetValue().Contains(_L("Proposed joint XYZ"))&&bitmap->GetBitmap().IsOk();
                                            if(*checked){
                                                const wxImage img=bitmap->GetBitmap().ConvertToImage();
                                                size_t cyan=0;
                                                for(int y=0;y<img.GetHeight();++y)for(int x=0;x<img.GetWidth();++x)
                                                    if(img.GetRed(x,y)==56&&img.GetGreen(x,y)==216&&img.GetBlue(x,y)==237)++cyan;
                                                *checked=cyan>0;
                                            }
                                            jx->SetValue("4");*checked=*checked&&detail->GetValue().empty()&&!bitmap->GetBitmap().IsOk();
                                            preview->GetEventHandler()->ProcessEvent(draw);
                                            *checked=*checked&&detail->GetValue().Contains(_L("Enter valid single-link parameters. Repeated links are validated when saved."))&&!bitmap->GetBitmap().IsOk();
                                            jx->SetValue(wxString::Format("%.3f",double(selected_offset[0])*.001));
                                            preview->GetEventHandler()->ProcessEvent(draw);
                                            *checked=*checked&&detail->GetValue().Contains(_L("Proposed physical sections")+": 2")&&bitmap->GetBitmap().IsOk();
                                            if(*checked)BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: actual support joint preview drew native legs, rejected invalid input and restored valid route";
                                        }

                                    }
                                    edit->EndModal(*checked?wxID_OK:wxID_CANCEL);
                                });
                                wxCommandEvent open(wxEVT_BUTTON,button->GetId());open.SetEventObject(button);button->GetEventHandler()->ProcessEvent(open);
                                if(!*checked&&quality_dialog->IsModal())quality_dialog->EndModal(wxID_CANCEL);
                            });
                            wxCommandEvent click(wxEVT_BUTTON,quality->GetId());click.SetEventObject(quality);quality->GetEventHandler()->ProcessEvent(click);
                            if(!*checked)throw std::runtime_error("Actual branch editor was not exercised");
                            *repair_stage=281;timer->Start(1800);return;
                        }
                        if(*repair_stage==281||*repair_stage==292) {
                            auto* object=find_object();const auto* printed=object?plater_->sla_print().get_print_object_by_model_object_id(object->id()):nullptr;
                            if(!object||!printed||!printed->is_step_done(slaposSupportTree)||printed->step_state_with_timestamp(slaposSupportTree).timestamp==*repair_stamp)return;
                            const auto report=printed->support_quality().member_clearance;
                            const auto* local=object->config.get().option<ConfigOptionString>("support_manual_crossbrace_links");
                            std::vector<sla::ManualCrossbraceLink> parsed;
                            if(!local||local->value.rfind("v4 ",0)!=0||!sla::parse_manual_crossbrace_links(local->value,parsed)||parsed.size()!=1||parsed[0].joint_percent!=50||
                               report.manual_links_requested!=1||report.manual_links_applied!=1||report.manual_crossbridges!=2||
                               report.crossbridges!=*repair_before||object->sla_support_points!=*repair_points||
                               std::abs(double(its_volume(printed->support_mesh().its)))<=*lattice_volume_before+.01)
                                throw std::runtime_error("Actual split connection failed to generate two physical legs");
                            std::vector<sla::SupportMember> legs;
                            for(const auto& row:report.inspections)if(row.member.kind==sla::SupportMemberKind::ManualCrossbridge)legs.push_back(row.member);
                            if(legs.size()!=2||std::min((legs[0].end-legs[1].start).norm(),(legs[1].end-legs[0].start).norm())>1.e-6)
                                throw std::runtime_error("Actual split legs do not meet at the same physical joint");
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: real split support path regenerated two native rods with a shared joint";
                            if(*repair_stage==281){
                                std::vector<sla::SupportMember> all,choices;
                                for(const auto& row:report.inspections)all.push_back(row.member);
                                const auto config=make_support_cfg(printed->config());
                                double ground=std::numeric_limits<double>::infinity();
                                for(const auto& m:all)if(m.kind==sla::SupportMemberKind::Pillar){
                                    const auto key=sla::crossbrace_axis_key(m.start,m.end);
                                    if(key&&(*key)[0]==(*key)[3]&&(*key)[1]==(*key)[4]&&std::count_if(all.begin(),all.end(),[&](const auto& n){return n.kind==m.kind&&sla::crossbrace_axis_key(n.start,n.end)==key;})==1){
                                        choices.push_back(m);ground=std::min({ground,m.start.z(),m.end.z()});
                                    }
                                }
                                for(const auto& m:all)if(m.kind==sla::SupportMemberKind::Crossbridge){
                                    const auto key=sla::crossbrace_axis_key(m.start,m.end);
                                    if(key&&((*key)[0]!=(*key)[3]||(*key)[1]!=(*key)[4])&&std::count_if(all.begin(),all.end(),[&](const auto& n){return sla::crossbrace_axis_key(n.start,n.end)==key;})==1)choices.push_back(m);
                                }
                                const auto axes=sla::actual_manual_root_axes(parsed.front(),all,config.bridge_slope,config.max_bridge_length_mm,ground+config.base_height_mm);
                                if(!axes||axes->size()!=2)throw std::runtime_error("Actual split root axes could not be identified");
                                for(const auto& m:all)if(m.kind==sla::SupportMemberKind::ManualCrossbridge){
                                    const auto key=sla::crossbrace_axis_key(m.start,m.end);
                                    if(key&&std::find(axes->begin(),axes->end(),*key)!=axes->end())choices.push_back(m);
                                }
                                const sla::IndexedMesh indexed(printed->get_mesh_to_print().its);
                                int fi=-1,si=-1,ha=0,hb=0;
                                for(size_t a=0;a<choices.size()&&fi<0;++a)for(size_t b=0;b<choices.size()&&fi<0;++b){
                                    if(choices[a].kind!=sla::SupportMemberKind::ManualCrossbridge||choices[b].kind==sla::SupportMemberKind::ManualCrossbridge)continue;
                                    const auto ak=sla::crossbrace_axis_key(choices[a].start,choices[a].end),bk=sla::crossbrace_axis_key(choices[b].start,choices[b].end);
                                    if(!ak||!bk||*ak==*bk)continue;
                                    for(int x=10;x<=90&&fi<0;x+=5)for(int y=10;y<=90&&fi<0;y+=5){
                                        sla::ManualCrossbraceLink spec{*ak,*bk,x,y,50};spec.first_manual=true;
                                        const auto path=sla::make_manual_crossbrace(spec,choices[a],choices[b],config.bridge_slope,config.max_bridge_length_mm,ground+config.base_height_mm);
                                        if(path&&sla::manual_branch_clear(*path,all,*ak,*bk)&&sla::crossbrace_envelope_clear(indexed,path->start,path->end,path->start_radius,config.safety_distance_mm)){
                                            fi=int(a);si=int(b);ha=x;hb=y;
                                        }
                                    }
                                }
                                if(fi<0)throw std::runtime_error("Actual split root fixture has no clear dependent branch route");
                                *repair_stamp=printed->step_state_with_timestamp(slaposSupportTree).timestamp;
                                plater_->select_all();auto* quality=wxWindow::FindWindowByName("entropy-sla-support-quality",mainframe);
                                if(quality)quality->UpdateWindowUI();
                                if(!quality||!quality->IsEnabled())throw std::runtime_error("Dependent branch quality action unavailable");
                                timer->Stop();auto checked=std::make_shared<bool>(false);
                                CallAfter([checked,fi,si,ha,hb]{
                                    auto* dlg=dynamic_cast<wxDialog*>(wxWindow::FindWindowByName("entropy-sla-support-quality-dialog"));
                                    if(!dlg)return;
                                    auto* button=wxWindow::FindWindowByName("entropy-sla-manual-brace-editor",dlg);
                                    if(!button||!button->IsEnabled()){dlg->EndModal(wxID_CANCEL);return;}
                                    wxGetApp().CallAfter([checked,fi,si,ha,hb]{
                                        auto* edit=dynamic_cast<wxDialog*>(wxWindow::FindWindowByName("entropy-sla-manual-brace-dialog"));
                                        if(!edit)return;
                                        auto* first=dynamic_cast<wxChoice*>(wxWindow::FindWindowByName("entropy-sla-manual-first",edit));
                                        auto* second=dynamic_cast<wxChoice*>(wxWindow::FindWindowByName("entropy-sla-manual-second",edit));
                                        auto* h1=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-manual-first-height",edit));
                                        auto* h2=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-manual-second-height",edit));
                                        auto* diameter=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-manual-diameter",edit));
                                        auto* preview=wxWindow::FindWindowByName("entropy-sla-manual-preview",edit);
                                        auto* detail=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-manual-preview-detail",edit));
                                        if(first&&second&&h1&&h2&&diameter&&preview&&detail&&size_t(fi)<first->GetCount()&&size_t(si)<second->GetCount()&&
                                           first->GetString(fi).Contains(_L("Root manual support rod"))){
                                            first->SetSelection(fi);second->SetSelection(si);h1->SetValue(wxString::Format("%d",ha));h2->SetValue(wxString::Format("%d",hb));diameter->SetValue("50");
                                            wxCommandEvent draw(wxEVT_BUTTON,preview->GetId());draw.SetEventObject(preview);preview->GetEventHandler()->ProcessEvent(draw);
                                            *checked=detail->GetValue().Contains(_L("Proposed physical sections")+": 1")&&detail->GetValue().Contains(_L("Model envelope screening")+": "+_L("Envelope clear"));
                                        }
                                        edit->EndModal(*checked?wxID_OK:wxID_CANCEL);
                                    });
                                    wxCommandEvent click(wxEVT_BUTTON,button->GetId());click.SetEventObject(button);button->GetEventHandler()->ProcessEvent(click);
                                    if(!*checked&&dlg->IsModal())dlg->EndModal(wxID_CANCEL);
                                });
                                wxCommandEvent click(wxEVT_BUTTON,quality->GetId());click.SetEventObject(quality);quality->GetEventHandler()->ProcessEvent(click);
                                if(!*checked)throw std::runtime_error("Actual dependent root rod was not selected and previewed");
                                *repair_stage=290;timer->Start(1800);return;
                            }

                            // Edit that same saved connection back to a single straight rod.
                            *repair_stamp=printed->step_state_with_timestamp(slaposSupportTree).timestamp;
                            plater_->select_all();auto* quality=wxWindow::FindWindowByName("entropy-sla-support-quality",mainframe);
                            if(quality)quality->UpdateWindowUI();
                            if(!quality||!quality->IsEnabled())throw std::runtime_error("Split merge quality action unavailable");
                            timer->Stop();auto checked=std::make_shared<bool>(false);
                            CallAfter([checked]{
                                auto* dlg=dynamic_cast<wxDialog*>(wxWindow::FindWindowByName("entropy-sla-support-quality-dialog"));
                                if(!dlg)return;
                                auto* button=wxWindow::FindWindowByName("entropy-sla-manual-brace-editor",dlg);
                                if(!button||!button->IsEnabled()){dlg->EndModal(wxID_CANCEL);return;}
                                wxGetApp().CallAfter([checked]{
                                    auto* edit=dynamic_cast<wxDialog*>(wxWindow::FindWindowByName("entropy-sla-manual-brace-dialog"));
                                    if(!edit)return;
                                    auto* op=dynamic_cast<wxChoice*>(wxWindow::FindWindowByName("entropy-sla-manual-operation",edit));
                                    auto* jp=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-manual-joint-percent",edit));
                                    auto* jx=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-manual-joint-x",edit));
                                    auto* jy=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-manual-joint-y",edit));
                                    auto* jz=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-manual-joint-z",edit));
                                    if(op&&op->GetCount()==3&&jp&&jx&&jy&&jz){
                                        op->SetSelection(2);wxCommandEvent choose(wxEVT_CHOICE,op->GetId());choose.SetEventObject(op);choose.SetInt(2);op->GetEventHandler()->ProcessEvent(choose);
                                        if(jp->GetValue()=="50"){
                                            jp->SetValue("0");jx->SetValue("0");jy->SetValue("0");jz->SetValue("0");*checked=true;
                                        }
                                    }
                                    edit->EndModal(*checked?wxID_OK:wxID_CANCEL);
                                });
                                wxCommandEvent open(wxEVT_BUTTON,button->GetId());open.SetEventObject(button);button->GetEventHandler()->ProcessEvent(open);
                                if(!*checked&&dlg->IsModal())dlg->EndModal(wxID_CANCEL);
                            });
                            wxCommandEvent click(wxEVT_BUTTON,quality->GetId());click.SetEventObject(quality);quality->GetEventHandler()->ProcessEvent(click);
                            if(!*checked)throw std::runtime_error("Actual split-to-straight edit did not restore joint settings");
                            *repair_stage=282;timer->Start(1800);return;
                        }
                        if(*repair_stage==290||*repair_stage==295||*repair_stage==298||*repair_stage==301){
                            auto* object=find_object();const auto* printed=object?plater_->sla_print().get_print_object_by_model_object_id(object->id()):nullptr;
                            if(!object||!printed||!printed->is_step_done(slaposSupportTree)||printed->step_state_with_timestamp(slaposSupportTree).timestamp==*repair_stamp)return;
                            const auto report=printed->support_quality().member_clearance;
                            const auto* saved=object->config.get().option<ConfigOptionString>("support_manual_crossbrace_links");
                            std::vector<sla::ManualCrossbraceLink> requests;
                            if(!saved||saved->value.rfind("v5 ",0)!=0||!sla::parse_manual_crossbrace_links(saved->value,requests)||requests.size()!=2||
                               !(requests[1].first_manual||requests[1].second_manual)||report.manual_links_applied!=2||report.manual_crossbridges!=3||
                               object->sla_support_points!=*repair_points)
                                throw std::runtime_error("Actual dependent branch did not rebuild on root manual rod");
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: actual v5 dependent branch attached to native root manual rod, manual rods=3";
                            if(*repair_stage==290){
                                std::vector<sla::SupportMember> all;for(const auto& row:report.inspections)all.push_back(row.member);
                                const auto config=make_support_cfg(printed->config());double ground=std::numeric_limits<double>::infinity();
                                for(const auto& m:all)if(m.kind==sla::SupportMemberKind::Pillar)ground=std::min({ground,m.start.z(),m.end.z()});
                                const sla::IndexedMesh indexed(printed->get_mesh_to_print().its);
                                int ha=0,hb=0;bool found=false;
                                auto candidate=requests[1];
                                for(int a=10;a<=90&&!found;a+=5)for(int b=10;b<=90&&!found;b+=5){
                                    if(a==requests[1].first_height&&b==requests[1].second_height)continue;
                                    candidate=requests[1];candidate.first_height=a;candidate.second_height=b;
                                    const auto preview=sla::preview_manual_dependent_relocation(requests[1],candidate,all,indexed,
                                        config.bridge_slope,config.max_bridge_length_mm,ground+config.base_height_mm,config.safety_distance_mm);
                                    if(preview.source_verified&&preview.proposed.geometry_valid&&preview.proposed.model_clear&&preview.other_members_clear&&
                                       preview.old_axis&&preview.new_axis&&preview.old_axis!=preview.new_axis){
                                        found=true;ha=a;hb=b;*dependency_old_axis=preview.old_axis;*dependency_new_axis=preview.new_axis;
                                    }
                                }
                                if(!found)throw std::runtime_error("Actual dependent branch fixture has no verified relocation");
                                auto expected=requests;if(!sla::replace_manual_crossbrace_link(expected,1,candidate))throw std::runtime_error("Dependent relocation metadata malformed");
                                *dependency_original=saved->value;*dependency_expected=sla::serialize_manual_crossbrace_links(expected);
                                *repair_stamp=printed->step_state_with_timestamp(slaposSupportTree).timestamp;
                                plater_->select_all();auto* quality=wxWindow::FindWindowByName("entropy-sla-support-quality",mainframe);
                                if(quality)quality->UpdateWindowUI();
                                if(!quality||!quality->IsEnabled())throw std::runtime_error("Dependent relocation editor unavailable");
                                timer->Stop();auto checked=std::make_shared<bool>(false);
                                CallAfter([checked,ha,hb]{
                                    auto* dlg=dynamic_cast<wxDialog*>(wxWindow::FindWindowByName("entropy-sla-support-quality-dialog"));
                                    if(!dlg)return;
                                    auto* button=wxWindow::FindWindowByName("entropy-sla-manual-brace-editor",dlg);
                                    if(!button||!button->IsEnabled()){dlg->EndModal(wxID_CANCEL);return;}
                                    wxGetApp().CallAfter([checked,ha,hb]{
                                        auto* edit=dynamic_cast<wxDialog*>(wxWindow::FindWindowByName("entropy-sla-manual-brace-dialog"));
                                        if(!edit)return;
                                        auto* op=dynamic_cast<wxChoice*>(wxWindow::FindWindowByName("entropy-sla-manual-operation",edit));
                                        auto* h1=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-manual-first-height",edit));
                                        auto* h2=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-manual-second-height",edit));
                                        auto* preview=wxWindow::FindWindowByName("entropy-sla-manual-preview",edit);
                                        auto* detail=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-manual-preview-detail",edit));
                                        if(op&&op->GetCount()==6&&h1&&h2&&preview&&detail){
                                            op->SetSelection(4);wxCommandEvent choose(wxEVT_CHOICE,op->GetId());choose.SetEventObject(op);choose.SetInt(4);op->GetEventHandler()->ProcessEvent(choose);
                                            h1->SetValue(wxString::Format("%d",ha));h2->SetValue(wxString::Format("%d",hb));
                                            wxCommandEvent draw(wxEVT_BUTTON,preview->GetId());draw.SetEventObject(preview);preview->GetEventHandler()->ProcessEvent(draw);
                                            *checked=detail->GetValue().Contains(_L("Other member clearance for relocation")+": "+_L("Other members clear"))&&
                                                detail->GetValue().Contains(_L("Model envelope screening")+": "+_L("Envelope clear"));
                                        }
                                        edit->EndModal(*checked?wxID_OK:wxID_CANCEL);
                                    });
                                    wxCommandEvent click(wxEVT_BUTTON,button->GetId());click.SetEventObject(button);button->GetEventHandler()->ProcessEvent(click);
                                    if(!*checked&&dlg->IsModal())dlg->EndModal(wxID_CANCEL);
                                });
                                wxCommandEvent click(wxEVT_BUTTON,quality->GetId());click.SetEventObject(quality);quality->GetEventHandler()->ProcessEvent(click);
                                if(!*checked)throw std::runtime_error("Actual dependent relocation preview did not verify other members");
                                *repair_stage=296;timer->Start(1800);return;
                            }
                            if(*repair_stage==298){
                                std::vector<sla::SupportMember> all,choices;for(const auto& row:report.inspections)all.push_back(row.member);
                                const auto config=make_support_cfg(printed->config());double ground=std::numeric_limits<double>::infinity();
                                for(const auto& m:all)if(m.kind==sla::SupportMemberKind::Pillar){
                                    const auto key=sla::crossbrace_axis_key(m.start,m.end);
                                    if(key&&(*key)[0]==(*key)[3]&&(*key)[1]==(*key)[4]&&std::count_if(all.begin(),all.end(),[&](const auto& n){return n.kind==m.kind&&sla::crossbrace_axis_key(n.start,n.end)==key;})==1){
                                        choices.push_back(m);ground=std::min({ground,m.start.z(),m.end.z()});
                                    }
                                }
                                for(const auto& m:all)if(m.kind==sla::SupportMemberKind::Crossbridge){
                                    const auto key=sla::crossbrace_axis_key(m.start,m.end);
                                    if(key&&((*key)[0]!=(*key)[3]||(*key)[1]!=(*key)[4])&&std::count_if(all.begin(),all.end(),[&](const auto& n){return sla::crossbrace_axis_key(n.start,n.end)==key;})==1)choices.push_back(m);
                                }
                                const auto root=sla::actual_manual_connection_axes(requests[0],all,config.bridge_slope,config.max_bridge_length_mm,ground+config.base_height_mm);
                                const auto child=sla::actual_manual_connection_axes(requests[1],all,config.bridge_slope,config.max_bridge_length_mm,ground+config.base_height_mm);
                                if(!root||root->size()!=2||!child||child->size()!=1)throw std::runtime_error("Actual v5 connection axes unavailable for a chained branch");
                                for(const auto& m:all)if(m.kind==sla::SupportMemberKind::ManualCrossbridge){
                                    const auto key=sla::crossbrace_axis_key(m.start,m.end);
                                    if(key&&((std::find(root->begin(),root->end(),*key)!=root->end())||(std::find(child->begin(),child->end(),*key)!=child->end())))choices.push_back(m);
                                }
                                const sla::IndexedMesh indexed(printed->get_mesh_to_print().its);
                                int fi=-1,si=-1,ha=0,hb=0;
                                for(size_t a=0;a<choices.size()&&fi<0;++a)for(size_t b=0;b<choices.size()&&fi<0;++b){
                                    const auto ak=sla::crossbrace_axis_key(choices[a].start,choices[a].end),bk=sla::crossbrace_axis_key(choices[b].start,choices[b].end);
                                    if(!ak||!bk||*ak!=child->front()||choices[b].kind==sla::SupportMemberKind::ManualCrossbridge)continue;
                                    for(int x=10;x<=90&&fi<0;x+=5)for(int y=10;y<=90&&fi<0;y+=5){
                                        sla::ManualCrossbraceLink spec{*ak,*bk,x,y,50};spec.first_manual=true;spec.chain_anchor=true;
                                        const auto path=sla::make_manual_crossbrace(spec,choices[a],choices[b],config.bridge_slope,config.max_bridge_length_mm,ground+config.base_height_mm);
                                        if(path&&sla::manual_branch_clear(*path,all,*ak,*bk)&&sla::crossbrace_envelope_clear(indexed,path->start,path->end,path->start_radius,config.safety_distance_mm)){
                                            fi=int(a);si=int(b);ha=x;hb=y;
                                        }
                                    }
                                }
                                if(fi<0)throw std::runtime_error("Actual v5 child has no clear chained branch in the fixture");
                                *repair_stamp=printed->step_state_with_timestamp(slaposSupportTree).timestamp;
                                plater_->select_all();auto* quality=wxWindow::FindWindowByName("entropy-sla-support-quality",mainframe);
                                if(quality)quality->UpdateWindowUI();
                                if(!quality||!quality->IsEnabled())throw std::runtime_error("Chained branch quality action unavailable");
                                timer->Stop();auto checked=std::make_shared<bool>(false);
                                CallAfter([checked,fi,si,ha,hb]{
                                    auto* dlg=dynamic_cast<wxDialog*>(wxWindow::FindWindowByName("entropy-sla-support-quality-dialog"));
                                    if(!dlg)return;
                                    auto* button=wxWindow::FindWindowByName("entropy-sla-manual-brace-editor",dlg);
                                    if(!button||!button->IsEnabled()){dlg->EndModal(wxID_CANCEL);return;}
                                    wxGetApp().CallAfter([checked,fi,si,ha,hb]{
                                        auto* edit=dynamic_cast<wxDialog*>(wxWindow::FindWindowByName("entropy-sla-manual-brace-dialog"));
                                        if(!edit)return;
                                        auto* first=dynamic_cast<wxChoice*>(wxWindow::FindWindowByName("entropy-sla-manual-first",edit));
                                        auto* second=dynamic_cast<wxChoice*>(wxWindow::FindWindowByName("entropy-sla-manual-second",edit));
                                        auto* h1=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-manual-first-height",edit));
                                        auto* h2=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-manual-second-height",edit));
                                        auto* diameter=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-manual-diameter",edit));
                                        auto* preview=wxWindow::FindWindowByName("entropy-sla-manual-preview",edit);
                                        auto* detail=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-manual-preview-detail",edit));
                                        if(first&&second&&h1&&h2&&diameter&&preview&&detail&&size_t(fi)<first->GetCount()&&size_t(si)<second->GetCount()&&
                                           first->GetString(fi).Contains(_L("Dependent manual support rod"))){
                                            first->SetSelection(fi);second->SetSelection(si);h1->SetValue(wxString::Format("%d",ha));h2->SetValue(wxString::Format("%d",hb));diameter->SetValue("50");
                                            wxCommandEvent draw(wxEVT_BUTTON,preview->GetId());draw.SetEventObject(preview);preview->GetEventHandler()->ProcessEvent(draw);
                                            *checked=detail->GetValue().Contains(_L("Proposed physical sections")+": 1")&&detail->GetValue().Contains(_L("Model envelope screening")+": "+_L("Envelope clear"));
                                        }
                                        edit->EndModal(*checked?wxID_OK:wxID_CANCEL);
                                    });
                                    wxCommandEvent click(wxEVT_BUTTON,button->GetId());click.SetEventObject(button);button->GetEventHandler()->ProcessEvent(click);
                                    if(!*checked&&dlg->IsModal())dlg->EndModal(wxID_CANCEL);
                                });
                                wxCommandEvent click(wxEVT_BUTTON,quality->GetId());click.SetEventObject(quality);quality->GetEventHandler()->ProcessEvent(click);
                                if(!*checked)throw std::runtime_error("Actual dependent rod was not selected and previewed for chaining");
                                *repair_stage=299;timer->Start(1800);return;
                            }
                            if(*repair_stage==301){
                                *repair_stamp=printed->step_state_with_timestamp(slaposSupportTree).timestamp;
                                plater_->select_all();auto* quality=wxWindow::FindWindowByName("entropy-sla-support-quality",mainframe);
                                if(quality)quality->UpdateWindowUI();
                                if(!quality||!quality->IsEnabled())throw std::runtime_error("Root cascade editor unavailable");
                                timer->Stop();auto checked=std::make_shared<bool>(false);
                                CallAfter([checked]{
                                    auto* dlg=dynamic_cast<wxDialog*>(wxWindow::FindWindowByName("entropy-sla-support-quality-dialog"));
                                    if(!dlg)return;
                                    auto* button=wxWindow::FindWindowByName("entropy-sla-manual-brace-editor",dlg);
                                    if(!button||!button->IsEnabled()){dlg->EndModal(wxID_CANCEL);return;}
                                    wxGetApp().CallAfter([checked]{
                                        auto* edit=dynamic_cast<wxDialog*>(wxWindow::FindWindowByName("entropy-sla-manual-brace-dialog"));
                                        if(!edit)return;
                                        auto* op=dynamic_cast<wxChoice*>(wxWindow::FindWindowByName("entropy-sla-manual-operation",edit));
                                        if(op&&op->GetCount()==6&&op->GetString(5).Contains(_L("Remove root and dependent branches (one undo)"))){
                                            op->SetSelection(5);wxCommandEvent choose(wxEVT_CHOICE,op->GetId());choose.SetEventObject(op);choose.SetInt(5);op->GetEventHandler()->ProcessEvent(choose);
                                            *checked=true;
                                        }
                                        edit->EndModal(*checked?wxID_OK:wxID_CANCEL);
                                    });
                                    wxCommandEvent click(wxEVT_BUTTON,button->GetId());click.SetEventObject(button);button->GetEventHandler()->ProcessEvent(click);
                                    if(!*checked&&dlg->IsModal())dlg->EndModal(wxID_CANCEL);
                                });
                                wxCommandEvent click(wxEVT_BUTTON,quality->GetId());click.SetEventObject(quality);quality->GetEventHandler()->ProcessEvent(click);
                                if(!*checked)throw std::runtime_error("Actual explicit root cascade operation unavailable");
                                *repair_stage=293;timer->Start(1800);return;
                            }

                            if(!plater_->can_undo())throw std::runtime_error("Dependent branch not undoable");
                            *repair_stamp=printed->step_state_with_timestamp(slaposSupportTree).timestamp;*repair_stage=291;plater_->undo();return;
                        }
                        if(*repair_stage==296){
                            auto* object=find_object();const auto* printed=object?plater_->sla_print().get_print_object_by_model_object_id(object->id()):nullptr;
                            if(!object||!printed||!printed->is_step_done(slaposSupportTree)||printed->step_state_with_timestamp(slaposSupportTree).timestamp==*repair_stamp)return;
                            const auto report=printed->support_quality().member_clearance;
                            const auto* saved=object->config.get().option<ConfigOptionString>("support_manual_crossbrace_links");
                            if(!saved||saved->value!=*dependency_expected||report.manual_links_applied!=2||report.manual_crossbridges!=3||
                               object->sla_support_points!=*repair_points||
                               std::count_if(report.inspections.begin(),report.inspections.end(),[&](const auto& row){
                                   return row.member.kind==sla::SupportMemberKind::ManualCrossbridge&&sla::crossbrace_axis_key(row.member.start,row.member.end)==*dependency_new_axis;})!=1||
                               std::any_of(report.inspections.begin(),report.inspections.end(),[&](const auto& row){
                                   return row.member.kind==sla::SupportMemberKind::ManualCrossbridge&&sla::crossbrace_axis_key(row.member.start,row.member.end)==*dependency_old_axis;}))
                                throw std::runtime_error("Actual dependent relocation did not replace old rod with verified axis");
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: actual dependent relocation rebuilt only the verified child axis";
                            if(!plater_->can_undo())throw std::runtime_error("Dependent relocation not undoable");
                            *repair_stamp=printed->step_state_with_timestamp(slaposSupportTree).timestamp;*repair_stage=297;plater_->undo();return;
                        }
                        if(*repair_stage==297){
                            auto* object=find_object();if(!object||object->sla_support_points!=*repair_points)throw std::runtime_error("Dependent relocation undo modified points");
                            const auto* saved=object->config.get().option<ConfigOptionString>("support_manual_crossbrace_links");
                            if(!saved||saved->value!=*dependency_original)throw std::runtime_error("Dependent relocation undo did not restore exact original v5 request");
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: one undo restored exact original dependent rod request";
                            *repair_stage=298;plater_->reslice_SLA_supports(*object);return;
                        }
                        if(*repair_stage==299||*repair_stage==304){
                            auto* object=find_object();const auto* printed=object?plater_->sla_print().get_print_object_by_model_object_id(object->id()):nullptr;
                            if(!object||!printed||!printed->is_step_done(slaposSupportTree)||printed->step_state_with_timestamp(slaposSupportTree).timestamp==*repair_stamp)return;
                            const auto report=printed->support_quality().member_clearance;
                            const auto* saved=object->config.get().option<ConfigOptionString>("support_manual_crossbrace_links");
                            std::vector<sla::ManualCrossbraceLink> requests;
                            if(!saved||saved->value.rfind("v6 ",0)!=0||!sla::parse_manual_crossbrace_links(saved->value,requests)||requests.size()!=3||
                               !requests[2].chain_anchor||report.manual_links_applied!=3||report.manual_crossbridges!=4||object->sla_support_points!=*repair_points)
                                throw std::runtime_error("Actual chained branch did not rebuild on v5 dependent rod");
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: actual v6 chained branch generated fourth manual rod on existing child";
                            if(*repair_stage==299){
                                *dependency_expected=saved->value;
                                *repair_stamp=printed->step_state_with_timestamp(slaposSupportTree).timestamp;
                                plater_->select_all();auto* quality=wxWindow::FindWindowByName("entropy-sla-support-quality",mainframe);
                                if(quality)quality->UpdateWindowUI();
                                if(!quality||!quality->IsEnabled())throw std::runtime_error("Chained subtree editor unavailable");
                                timer->Stop();auto checked=std::make_shared<bool>(false);
                                CallAfter([checked]{
                                    auto* dlg=dynamic_cast<wxDialog*>(wxWindow::FindWindowByName("entropy-sla-support-quality-dialog"));
                                    if(!dlg)return;
                                    auto* button=wxWindow::FindWindowByName("entropy-sla-manual-brace-editor",dlg);
                                    if(!button||!button->IsEnabled()){dlg->EndModal(wxID_CANCEL);return;}
                                    wxGetApp().CallAfter([checked]{
                                        auto* edit=dynamic_cast<wxDialog*>(wxWindow::FindWindowByName("entropy-sla-manual-brace-dialog"));
                                        if(!edit)return;
                                        auto* op=dynamic_cast<wxChoice*>(wxWindow::FindWindowByName("entropy-sla-manual-operation",edit));
                                        auto* summary=dynamic_cast<wxStaticText*>(wxWindow::FindWindowByName("entropy-sla-manual-dependency-summary",edit));
                                        if(op&&op->GetCount()==9&&summary&&summary->GetLabel().Contains(_L("Verified support dependencies")+": 2 | 3 / 3")&&
                                           op->GetString(8).Contains(_L("Remove branch and descendants (one undo)"))){
                                            auto* open_tree=wxWindow::FindWindowByName("entropy-sla-manual-dependency-tree-open",edit);
                                            if(open_tree&&open_tree->IsEnabled()){
                                                auto tree_checked=std::make_shared<bool>(false);
                                                wxGetApp().CallAfter([tree_checked]{
                                                    auto* graph=dynamic_cast<wxDialog*>(wxWindow::FindWindowByName("entropy-sla-manual-dependency-tree-dialog"));
                                                    if(!graph)return;
                                                    auto* tree=dynamic_cast<wxTreeCtrl*>(wxWindow::FindWindowByName("entropy-sla-manual-dependency-tree",graph));
                                                    auto* detail=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-manual-dependency-tree-detail",graph));
                                                    auto* remove=wxWindow::FindWindowByName("entropy-sla-manual-dependency-remove",graph);
                                                    auto* edit_node=wxWindow::FindWindowByName("entropy-sla-manual-dependency-edit",graph);
                                                    if(tree&&detail&&remove&&edit_node){
                                                        wxTreeItemIdValue cookie1{},cookie2{},cookie3{};
                                                        const auto root=tree->GetFirstChild(tree->GetRootItem(),cookie1);
                                                        const auto child=root.IsOk()?tree->GetFirstChild(root,cookie2):wxTreeItemId{};
                                                        const auto chain=child.IsOk()?tree->GetFirstChild(child,cookie3):wxTreeItemId{};
                                                        if(root.IsOk()&&child.IsOk()&&chain.IsOk()&&tree->GetItemText(root).StartsWith("#1 ")&&
                                                           tree->GetItemText(child).StartsWith("#2 ")&&tree->GetItemText(chain).StartsWith("#3 ")){
                                                            tree->SelectItem(child);
                                                            wxTreeEvent selected(wxEVT_TREE_SEL_CHANGED,tree,child);selected.SetEventObject(tree);
                                                            tree->GetEventHandler()->ProcessEvent(selected);
                                                            *tree_checked=detail->GetValue().Contains(_L("Actual parent request")+": #1")&&
                                                                detail->GetValue().Contains(_L("Verified output axes")+": 1")&&
                                                                detail->GetValue().Contains(_L("Requests in removable subtree")+": 2")&&
                                                                remove->IsEnabled()&&!edit_node->IsEnabled();
                                                            if(*tree_checked){
                                                                wxCommandEvent click_remove(wxEVT_BUTTON,remove->GetId());click_remove.SetEventObject(remove);
                                                                remove->GetEventHandler()->ProcessEvent(click_remove);return;
                                                            }
                                                        }
                                                    }
                                                    graph->EndModal(wxID_CANCEL);
                                                });
                                                wxCommandEvent view_graph(wxEVT_BUTTON,open_tree->GetId());view_graph.SetEventObject(open_tree);
                                                open_tree->GetEventHandler()->ProcessEvent(view_graph);
                                                *checked=*tree_checked&&op->GetSelection()==8;
                                                if(*checked)BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: actual dependency tree showed native parent axes and selected real subtree action";
                                            }

                                        }
                                        edit->EndModal(*checked?wxID_OK:wxID_CANCEL);
                                    });
                                    wxCommandEvent click(wxEVT_BUTTON,button->GetId());click.SetEventObject(button);button->GetEventHandler()->ProcessEvent(click);
                                    if(!*checked&&dlg->IsModal())dlg->EndModal(wxID_CANCEL);
                                });
                                wxCommandEvent click(wxEVT_BUTTON,quality->GetId());click.SetEventObject(quality);quality->GetEventHandler()->ProcessEvent(click);
                                if(!*checked)throw std::runtime_error("Actual multi-level dependency graph/subtree operation unavailable");
                                *repair_stage=302;timer->Start(1800);return;
                            }

                            if(!plater_->can_undo())throw std::runtime_error("Chained branch not undoable");
                            *repair_stamp=printed->step_state_with_timestamp(slaposSupportTree).timestamp;*repair_stage=300;plater_->undo();return;
                        }
                        if(*repair_stage==302){
                            auto* object=find_object();const auto* printed=object?plater_->sla_print().get_print_object_by_model_object_id(object->id()):nullptr;
                            if(!object||!printed||!printed->is_step_done(slaposSupportTree)||printed->step_state_with_timestamp(slaposSupportTree).timestamp==*repair_stamp)return;
                            const auto report=printed->support_quality().member_clearance;
                            const auto* saved=object->config.get().option<ConfigOptionString>("support_manual_crossbrace_links");
                            std::vector<sla::ManualCrossbraceLink> original;
                            if(!sla::parse_manual_crossbrace_links(*dependency_original,original)||original.size()!=2||!saved||
                               saved->value!=sla::serialize_manual_crossbrace_links({original.front()})||
                               report.manual_links_applied!=1||report.manual_crossbridges!=2||object->sla_support_points!=*repair_points)
                                throw std::runtime_error("Actual intermediate subtree removal did not preserve native two-rod root");
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: actual v6 intermediate subtree removed child and descendant but preserved root";
                            if(!plater_->can_undo())throw std::runtime_error("Chained subtree removal not undoable");
                            *repair_stamp=printed->step_state_with_timestamp(slaposSupportTree).timestamp;*repair_stage=303;plater_->undo();return;
                        }
                        if(*repair_stage==303){
                            auto* object=find_object();if(!object||object->sla_support_points!=*repair_points)throw std::runtime_error("Chained subtree undo modified points");
                            const auto* saved=object->config.get().option<ConfigOptionString>("support_manual_crossbrace_links");
                            if(!saved||saved->value!=*dependency_expected)throw std::runtime_error("Chained subtree undo did not restore exact original v6 metadata");
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: one undo restored complete v6 dependency subtree";
                            *repair_stage=304;plater_->reslice_SLA_supports(*object);return;
                        }
                        if(*repair_stage==300){
                            auto* object=find_object();if(!object||object->sla_support_points!=*repair_points)throw std::runtime_error("Chained branch undo modified points");
                            const auto* saved=object->config.get().option<ConfigOptionString>("support_manual_crossbrace_links");
                            if(!saved||saved->value!=*dependency_original)throw std::runtime_error("Chained branch undo did not restore original v5 tree");
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: one undo restored v5 after native chained branch";
                            *repair_stage=301;plater_->reslice_SLA_supports(*object);return;
                        }
                        if(*repair_stage==293){
                            auto* object=find_object();const auto* printed=object?plater_->sla_print().get_print_object_by_model_object_id(object->id()):nullptr;
                            if(!object||!printed||!printed->is_step_done(slaposSupportTree)||printed->step_state_with_timestamp(slaposSupportTree).timestamp==*repair_stamp)return;
                            const auto report=printed->support_quality().member_clearance;
                            const auto* saved=object->config.get().option<ConfigOptionString>("support_manual_crossbrace_links");
                            if((saved&&!saved->value.empty())||report.manual_links_applied||report.manual_crossbridges||report.manual_links_requested||
                               object->sla_support_points!=*repair_points||
                               std::abs(std::abs(double(its_volume(printed->support_mesh().its)))-*lattice_volume_before)>.01)
                                throw std::runtime_error("Actual root cascade did not restore original automatic geometry");
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: actual root cascade removed parent and child in one native rebuild";
                            if(!plater_->can_undo())throw std::runtime_error("Root cascade not undoable");
                            *repair_stamp=printed->step_state_with_timestamp(slaposSupportTree).timestamp;*repair_stage=294;plater_->undo();return;
                        }
                        if(*repair_stage==294){
                            auto* object=find_object();if(!object||object->sla_support_points!=*repair_points)throw std::runtime_error("Root cascade undo modified original support points");
                            const auto* saved=object->config.get().option<ConfigOptionString>("support_manual_crossbrace_links");
                            if(!saved||saved->value.rfind("v5 ",0)!=0)throw std::runtime_error("Root cascade undo did not restore v5 dependency");
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: one undo restored v5 root and dependent branch metadata";
                            *repair_stage=295;plater_->reslice_SLA_supports(*object);return;
                        }
                        if(*repair_stage==291){
                            auto* object=find_object();if(!object||object->sla_support_points!=*repair_points)throw std::runtime_error("Dependent branch undo modified original points");
                            const auto* saved=object->config.get().option<ConfigOptionString>("support_manual_crossbrace_links");
                            if(!saved||saved->value.rfind("v4 ",0)!=0)throw std::runtime_error("Dependent branch undo did not restore root v4 request");
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: dependent branch undo restored root split metadata";
                            *repair_stage=292;plater_->reslice_SLA_supports(*object);return;
                        }
                        if(*repair_stage==282) {
                            auto* object=find_object();const auto* printed=object?plater_->sla_print().get_print_object_by_model_object_id(object->id()):nullptr;
                            if(!object||!printed||!printed->is_step_done(slaposSupportTree)||printed->step_state_with_timestamp(slaposSupportTree).timestamp==*repair_stamp)return;
                            const auto report=printed->support_quality().member_clearance;
                            const auto* local=object->config.get().option<ConfigOptionString>("support_manual_crossbrace_links");
                            if(!local||local->value.rfind("v1 ",0)!=0||report.manual_links_applied!=1||report.manual_crossbridges!=1||object->sla_support_points!=*repair_points)
                                throw std::runtime_error("Actual split edit did not merge to one real straight rod");
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: real split joint merged back to a single native rod";
                            if(!plater_->can_undo())throw std::runtime_error("Split merge not undoable");
                            *repair_stamp=printed->step_state_with_timestamp(slaposSupportTree).timestamp;*repair_stage=283;plater_->undo();return;
                        }
                        if(*repair_stage==283) {
                            auto* object=find_object();if(!object||object->sla_support_points!=*repair_points)throw std::runtime_error("Split merge undo changed original contacts");
                            const auto* local=object->config.get().option<ConfigOptionString>("support_manual_crossbrace_links");
                            if(!local||local->value.rfind("v4 ",0)!=0)throw std::runtime_error("Split merge undo missed v4 metadata");
                            *repair_stage=284;plater_->reslice_SLA_supports(*object);return;
                        }
                        if(*repair_stage==284) {
                            auto* object=find_object();const auto* printed=object?plater_->sla_print().get_print_object_by_model_object_id(object->id()):nullptr;
                            if(!object||!printed||!printed->is_step_done(slaposSupportTree)||printed->step_state_with_timestamp(slaposSupportTree).timestamp==*repair_stamp)return;
                            const auto report=printed->support_quality().member_clearance;
                            if(report.manual_links_applied!=1||report.manual_crossbridges!=2)throw std::runtime_error("One undo did not restore the actual two-leg split");
                            if(!plater_->can_undo())throw std::runtime_error("Original split not undoable");
                            *repair_stamp=printed->step_state_with_timestamp(slaposSupportTree).timestamp;*repair_stage=285;plater_->undo();return;
                        }
                        if(*repair_stage==285) {
                            auto* object=find_object();if(!object||object->sla_support_points!=*repair_points)throw std::runtime_error("Split undo changed original contacts");
                            const auto* local=object->config.get().option<ConfigOptionString>("support_manual_crossbrace_links");
                            if(local&&!local->value.empty())throw std::runtime_error("Split undo retained link metadata");
                            *repair_stage=286;plater_->reslice_SLA_supports(*object);return;
                        }
                        if(*repair_stage==286) {
                            auto* object=find_object();const auto* printed=object?plater_->sla_print().get_print_object_by_model_object_id(object->id()):nullptr;
                            if(!object||!printed||!printed->is_step_done(slaposSupportTree)||printed->step_state_with_timestamp(slaposSupportTree).timestamp==*repair_stamp)return;
                            const auto report=printed->support_quality().member_clearance;
                            if(report.manual_links_requested||report.manual_links_applied||report.manual_crossbridges||
                               std::abs(std::abs(double(its_volume(printed->support_mesh().its)))-*lattice_volume_before)>.01)
                                throw std::runtime_error("Actual split/merge undo failed to restore original support geometry");
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: two distinct undos restored split then original support geometry";
                            if(!object || object->sla_support_points.size()!=2 || object->sla_support_points!=*repair_points)
                                throw std::runtime_error("Precise support edit fixture missing two real contacts");
                            const Vec3d tangent=printed->trafo().linear()*Vec3d(0.,1.,0.);
                            const Vec3d delta=tangent.normalized()*.5;
                            if(!delta.allFinite())throw std::runtime_error("Invalid support translation tangent");
                            *repair_stamp=printed->step_state_with_timestamp(slaposSupportTree).timestamp;
                            plater_->select_all();
                            auto* button=wxWindow::FindWindowByName("entropy-sla-edit-points",mainframe);
                            if(button)button->UpdateWindowUI();
                            if(!button || !button->IsEnabled())throw std::runtime_error("Precise contact editor unavailable");
                            timer->Stop();
                            auto checked=std::make_shared<bool>(false);
                            CallAfter([checked,delta]{
                                auto* dialog=dynamic_cast<wxDialog*>(wxWindow::FindWindowByName("entropy-sla-contact-editor"));
                                if(!dialog)return;
                                auto* list=dynamic_cast<wxCheckListBox*>(wxWindow::FindWindowByName("entropy-sla-contact-list",dialog));
                                auto* operation=dynamic_cast<wxChoice*>(wxWindow::FindWindowByName("entropy-sla-contact-operation",dialog));
                                bool all=list && list->GetCount()==2 && operation && operation->GetCount()==4;
                                if(all) {
                                    list->Check(0);list->Check(1);
                                    operation->SetSelection(2);
                                    wxCommandEvent change(wxEVT_CHOICE,operation->GetId());
                                    change.SetEventObject(operation);change.SetInt(2);
                                    operation->GetEventHandler()->ProcessEvent(change);
                                    const std::array<const char*,3> names={"entropy-sla-contact-dx","entropy-sla-contact-dy","entropy-sla-contact-dz"};
                                    for(size_t i=0;i<3;++i){
                                        auto* field=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName(names[i],dialog));
                                        if(!field || !field->IsEnabled()){all=false;break;}
                                        field->SetValue(wxString::Format("%.6f",delta[int(i)]));
                                    }
                                }
                                *checked=all;dialog->EndModal(all?wxID_OK:wxID_CANCEL);
                            });
                            wxCommandEvent click(wxEVT_BUTTON,button->GetId());click.SetEventObject(button);
                            button->GetEventHandler()->ProcessEvent(click);
                            if(!*checked)throw std::runtime_error("Actual precise support translation editor was not exercised");
                            *repair_stage=225;timer->Start(1800);return;
                        }
                        if(*repair_stage==225) {
                            auto* object=find_object();
                            const auto* printed=object?plater_->sla_print().get_print_object_by_model_object_id(object->id()):nullptr;
                            if(!object || !printed || !printed->is_step_done(slaposSupportTree) ||
                                printed->step_state_with_timestamp(slaposSupportTree).timestamp==*repair_stamp)return;
                            if(object->sla_points_status!=sla::PointsStatus::UserModified ||
                                object->sla_support_points.size()!=repair_points->size() ||
                                printed->get_support_points().size()!=repair_points->size() || printed->support_mesh().empty())
                                throw std::runtime_error("Actual precise contact translation did not regenerate the tree");
                            const Vec3d tangent=printed->trafo().linear()*Vec3d(0.,1.,0.);
                            const Vec3d delta=tangent.normalized()*.5;
                            const sla::IndexedMesh surface(printed->get_mesh_to_print().its);
                            for(size_t i=0;i<repair_points->size();++i) {
                                const auto& p=object->sla_support_points[i];const auto& old=(*repair_points)[i];
                                const Vec3d actual=printed->trafo()*p.pos.cast<double>();
                                const Vec3d expected=printed->trafo()*old.pos.cast<double>()+delta;
                                if((actual-expected).norm()>.002 || surface.squared_distance(actual)>1e-6 ||
                                    p.head_front_radius!=old.head_front_radius || p.is_new_island!=old.is_new_island)
                                    throw std::runtime_error("Actual translated support contact failed position or metadata check");
                                bool found=false;
                                for(const auto& backend:printed->get_support_points())
                                    found|=(backend.pos.cast<double>()-actual).norm()<.002;
                                if(!found)throw std::runtime_error("Translated contact not present in regenerated native tree input");
                            }
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: real SLA precise translation moved two surface contacts";
                            if(!plater_->can_undo())throw std::runtime_error("Precise support contact translation not undoable");
                            *repair_stamp=printed->step_state_with_timestamp(slaposSupportTree).timestamp;
                            *repair_stage=226;plater_->undo();return;
                        }
                        if(*repair_stage==226) {
                            auto* object=find_object();
                            if(!object || object->sla_support_points!=*repair_points)
                                throw std::runtime_error("Precise contact translation survived undo");
                            *repair_stage=227;plater_->reslice_SLA_supports(*object);return;
                        }
                        if(*repair_stage==227) {
                            auto* object=find_object();
                            const auto* printed=object?plater_->sla_print().get_print_object_by_model_object_id(object->id()):nullptr;
                            if(!object || !printed || !printed->is_step_done(slaposSupportTree) ||
                                printed->step_state_with_timestamp(slaposSupportTree).timestamp==*repair_stamp)return;
                            if(object->sla_support_points!=*repair_points ||
                                printed->get_support_points().size()!=repair_points->size() ||
                                std::abs(std::abs(double(its_volume(printed->support_mesh().its)))-*lattice_volume_before)>.01)
                                throw std::runtime_error("Precise contact translation undo did not restore real native support geometry");
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: one undo restored precise SLA contact translation";
                            // The same actual two contacts now rotate and scale
                            // around their physical centroid, in the real editor.
                            const Vec3d a=printed->trafo()*(*repair_points)[0].pos.cast<double>();
                            const Vec3d b=printed->trafo()*(*repair_points)[1].pos.cast<double>();
                            const sla::IndexedMesh surface(printed->get_mesh_to_print().its);
                            int face=-1;Vec3d nearest;
                            if(surface.squared_distance(a,face,nearest)>1e-6||face<0)throw std::runtime_error("Rotation fixture contact not on the mesh");
                            const Vec3d normal=surface.normal_by_face_id(face);
                            Eigen::Index axis;normal.cwiseAbs().maxCoeff(&axis);
                            const Eigen::AngleAxisd turn(5.*std::acos(-1.)/180.,Vec3d::Unit(axis));
                            for(const auto& p:{a,b}) {
                                const Vec3d target=(a+b)*.5+turn*(1.1*(p-(a+b)*.5));
                                if(surface.squared_distance(target)>.0625)throw std::runtime_error("Rotation/scale fixture leaves mesh");
                            }
                            *repair_stamp=printed->step_state_with_timestamp(slaposSupportTree).timestamp;
                            plater_->select_all();
                            auto* button=wxWindow::FindWindowByName("entropy-sla-edit-points",mainframe);
                            if(button)button->UpdateWindowUI();
                            if(!button||!button->IsEnabled())throw std::runtime_error("Contact transform editor unavailable");
                            timer->Stop();auto checked=std::make_shared<bool>(false);
                            CallAfter([checked,axis]{
                                auto* dialog=dynamic_cast<wxDialog*>(wxWindow::FindWindowByName("entropy-sla-contact-editor"));
                                if(!dialog)return;
                                auto* list=dynamic_cast<wxCheckListBox*>(wxWindow::FindWindowByName("entropy-sla-contact-list",dialog));
                                auto* op=dynamic_cast<wxChoice*>(wxWindow::FindWindowByName("entropy-sla-contact-operation",dialog));
                                auto* ax=dynamic_cast<wxChoice*>(wxWindow::FindWindowByName("entropy-sla-contact-axis",dialog));
                                auto* angle=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-contact-angle",dialog));
                                auto* scale=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-contact-scale",dialog));
                                if(list&&list->GetCount()==2&&op&&op->GetCount()==4&&ax&&angle&&scale){
                                    list->Check(0);list->Check(1);op->SetSelection(3);
                                    wxCommandEvent change(wxEVT_CHOICE,op->GetId());change.SetEventObject(op);change.SetInt(3);
                                    op->GetEventHandler()->ProcessEvent(change);
                                    if(ax->IsEnabled()&&angle->IsEnabled()&&scale->IsEnabled()){
                                        ax->SetSelection(int(axis));angle->SetValue("5");scale->SetValue("110");*checked=true;
                                    }
                                }
                                dialog->EndModal(*checked?wxID_OK:wxID_CANCEL);
                            });
                            wxCommandEvent click(wxEVT_BUTTON,button->GetId());click.SetEventObject(button);
                            button->GetEventHandler()->ProcessEvent(click);
                            if(!*checked)throw std::runtime_error("Actual contact rotate/scale editor not exercised");
                            *repair_stage=240;timer->Start(1800);return;
                        }
                        if(*repair_stage==240) {
                            auto* object=find_object();
                            const auto* printed=object?plater_->sla_print().get_print_object_by_model_object_id(object->id()):nullptr;
                            if(!object||!printed||!printed->is_step_done(slaposSupportTree)||
                                printed->step_state_with_timestamp(slaposSupportTree).timestamp==*repair_stamp)return;
                            if(object->sla_points_status!=sla::PointsStatus::UserModified||object->sla_support_points.size()!=2||
                               printed->get_support_points().size()!=2||printed->support_mesh().empty())
                                throw std::runtime_error("Contact transform did not regenerate native tree");
                            const Vec3d a=printed->trafo()*(*repair_points)[0].pos.cast<double>(), b=printed->trafo()*(*repair_points)[1].pos.cast<double>();
                            const Vec3d center=(a+b)*.5;
                            const sla::IndexedMesh surface(printed->get_mesh_to_print().its);
                            int face=-1;Vec3d nearest;
                            if(surface.squared_distance(a,face,nearest)>1e-6||face<0)throw std::runtime_error("Contact transform reference surface lost");
                            Eigen::Index axis;surface.normal_by_face_id(face).cwiseAbs().maxCoeff(&axis);
                            const Eigen::AngleAxisd turn(5.*std::acos(-1.)/180.,Vec3d::Unit(axis));
                            for(size_t i=0;i<2;++i){
                                const auto& old=(*repair_points)[i];const auto& p=object->sla_support_points[i];
                                const Vec3d target=center+turn*(1.1*(printed->trafo()*old.pos.cast<double>()-center));
                                Vec3d expected;int closest=-1;
                                if(surface.squared_distance(target,closest,expected)>.0625||closest<0||
                                   (printed->trafo()*p.pos.cast<double>()-expected).norm()>.002||
                                   p.head_front_radius!=old.head_front_radius||p.is_new_island!=old.is_new_island)
                                    throw std::runtime_error("Actual transformed contact geometry or metadata mismatch");
                                bool found=false;for(const auto& backend:printed->get_support_points())
                                    found|=(backend.pos.cast<double>()-expected).norm()<.002;
                                if(!found)throw std::runtime_error("Transformed contact not regenerated");
                            }
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: real SLA contact rotation and scale regenerated two surface contacts";
                            if(!plater_->can_undo())throw std::runtime_error("Contact transform not undoable");
                            *repair_stamp=printed->step_state_with_timestamp(slaposSupportTree).timestamp;
                            *repair_stage=241;plater_->undo();return;
                        }
                        if(*repair_stage==241) {
                            auto* object=find_object();
                            if(!object||object->sla_support_points!=*repair_points)throw std::runtime_error("Contact rotation and scale survived undo");
                            *repair_stage=242;plater_->reslice_SLA_supports(*object);return;
                        }
                        if(*repair_stage==242) {
                            auto* object=find_object();
                            const auto* printed=object?plater_->sla_print().get_print_object_by_model_object_id(object->id()):nullptr;
                            if(!object||!printed||!printed->is_step_done(slaposSupportTree)||
                               printed->step_state_with_timestamp(slaposSupportTree).timestamp==*repair_stamp)return;
                            if(object->sla_support_points!=*repair_points||printed->get_support_points().size()!=2||
                               std::abs(std::abs(double(its_volume(printed->support_mesh().its)))-*lattice_volume_before)>.01)
                                throw std::runtime_error("Contact transform undo did not restore real native geometry");
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: one undo restored SLA contact rotation and scale";
                            *repair_stage=245;plater_->reslice();return;
                        }
                        if(*repair_stage==245) {
                            auto* object=find_object();
                            auto& print=plater_->sla_print();
                            if(!object||plater_->background_process().running()||plater_->is_background_process_update_scheduled()||
                               !print.exposure_stack_ready())return;
                            if(object->sla_support_points!=*repair_points)throw std::runtime_error("Weak repair fixture changed before planning");
                            const auto actual_overlap=print.support_overlap_report();
                            size_t expected_pairs=0;double expected_volume=0.;
                            for(const auto& layer:print.print_layers())for(const auto& wrapper:layer.slices()){
                                const auto& record=wrapper.get();const auto& model=record.get_slice(soModel);const auto& supports=record.get_slice(soSupport);
                                if(model.empty()||supports.empty())continue;
                                const auto a=union_ex(model),b=union_ex(supports);double area=0.;
                                for(const auto& poly:a)area+=poly.area()*SCALING_FACTOR*SCALING_FACTOR;
                                for(const auto& poly:diff_ex(a,b))area-=poly.area()*SCALING_FACTOR*SCALING_FACTOR;
                                const auto count=record.print_obj()->instances().size();expected_pairs+=count;
                                expected_volume+=std::max(0.,area)*double(count)*record.layer_height();
                            }
                            if(actual_overlap.invalid||actual_overlap.limited||actual_overlap.instance_layer_pairs!=expected_pairs||
                               std::abs(actual_overlap.overlap_volume_mm3-expected_volume)>1e-5){
                                BOOST_LOG_TRIVIAL(error)<<"Actual two-pillar overlap detail: checked="<<actual_overlap.checked_layers<<", invalid="<<actual_overlap.invalid<<", limited="<<actual_overlap.limited<<", pairs="<<actual_overlap.instance_layer_pairs<<"/"<<expected_pairs<<", volume="<<actual_overlap.overlap_volume_mm3<<"/"<<expected_volume;
                                throw std::runtime_error("Real two pillar native fixture did not match independent model support overlap");
                            }
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: real two-pillar native model support overlap checked independently, pairs="<<actual_overlap.instance_layer_pairs<<", positive="<<actual_overlap.positive_pairs;
                            const auto report=print.layer_contact_report(1.);
                            SLAIslandSupportPlan plan;std::optional<size_t> layer;
                            for(size_t candidate:report.affected_layer_indices){
                                auto next=print.island_support_plan(.01,2,1.5,candidate,1.);
                                if(!next.limited&&next.added_points>0){plan=std::move(next);layer=candidate;break;}
                            }
                            if(!layer||plan.edits.size()!=1||plan.edits.front().object_id!=object->id())
                                throw std::runtime_error("Actual weak contact fixture did not yield true underside proposals");
                            *repair_before=plan.added_points;
                            *repair_stamp=print.step_state_with_timestamp(slapsRasterize).timestamp;
                            auto* button=wxWindow::FindWindowByName("entropy-sla-island-repair",mainframe);
                            if(button)button->UpdateWindowUI();
                            if(!button||!button->IsEnabled())throw std::runtime_error("Weak contact planner unavailable");
                            timer->Stop();auto checked=std::make_shared<bool>(false);
                            CallAfter([checked,layer=*layer,expected=plan.added_points]{
                                auto* dialog=dynamic_cast<wxDialog*>(wxWindow::FindWindowByName("entropy-sla-island-repair-confirm"));
                                if(!dialog)return;
                                auto* mode=dynamic_cast<wxCheckBox*>(wxWindow::FindWindowByName("entropy-sla-repair-weak",dialog));
                                auto* index=dynamic_cast<wxSpinCtrl*>(wxWindow::FindWindowByName("entropy-sla-repair-weak-layer",dialog));
                                auto* ratio=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-repair-weak-ratio",dialog));
                                auto* count=dynamic_cast<wxSpinCtrl*>(wxWindow::FindWindowByName("entropy-sla-island-contact-count",dialog));
                                auto* recalc=wxWindow::FindWindowByName("entropy-sla-island-recalculate",dialog);
                                auto* summary=dynamic_cast<wxStaticText*>(wxWindow::FindWindowByName("entropy-sla-island-plan-summary",dialog));
                                auto* yes=dialog->FindWindow(wxID_YES);
                                if(!mode||!index||!ratio||!count||!recalc||!summary||!yes){dialog->EndModal(wxID_NO);return;}
                                mode->SetValue(true);wxCommandEvent toggle(wxEVT_CHECKBOX,mode->GetId());toggle.SetEventObject(mode);toggle.SetInt(1);mode->GetEventHandler()->ProcessEvent(toggle);
                                if(!index->IsEnabled()||!ratio->IsEnabled()){dialog->EndModal(wxID_NO);return;}
                                index->SetValue(int(layer+1));ratio->SetValue("100");count->SetValue(2);
                                wxCommandEvent calculate(wxEVT_BUTTON,recalc->GetId());calculate.SetEventObject(recalc);recalc->GetEventHandler()->ProcessEvent(calculate);
                                if(!yes->IsEnabled()||!summary->GetLabel().Contains(_L("Uncovered weak regions"))||
                                   !summary->GetLabel().Contains(_L("New surface contacts")+wxString::Format(": %llu",static_cast<unsigned long long>(expected)))){dialog->EndModal(wxID_NO);return;}
                                wxCommandEvent confirm(wxEVT_BUTTON,wxID_YES);confirm.SetEventObject(yes);*checked=yes->GetEventHandler()->ProcessEvent(confirm);
                            });
                            wxCommandEvent click(wxEVT_BUTTON,button->GetId());click.SetEventObject(button);button->GetEventHandler()->ProcessEvent(click);
                            if(!*checked)throw std::runtime_error("Actual weak contact repair confirmation was not exercised");
                            *repair_stage=246;timer->Start(1800);return;
                        }
                        if(*repair_stage==246) {
                            auto* object=find_object();auto& print=plater_->sla_print();
                            if(!object||!print.exposure_stack_ready()||print.step_state_with_timestamp(slapsRasterize).timestamp==*repair_stamp)return;
                            const auto* printed=print.get_print_object_by_model_object_id(object->id());
                            if(!printed||!printed->is_step_done(slaposSupportTree))return;
                            if(object->sla_support_points.size()!=repair_points->size()+*repair_before||
                               !std::equal(repair_points->begin(),repair_points->end(),object->sla_support_points.begin())||
                               printed->get_support_points().size()!=object->sla_support_points.size()||printed->support_mesh().empty())
                                throw std::runtime_error("Actual weak contact repair did not preserve and regenerate real contacts");
                            const sla::IndexedMesh mesh(printed->get_mesh_to_print().its);
                            for(size_t i=repair_points->size();i<object->sla_support_points.size();++i){
                                const Vec3d pos=printed->trafo()*object->sla_support_points[i].pos.cast<double>();
                                if(mesh.squared_distance(pos)>1e-6)throw std::runtime_error("Weak repair contact not on real surface");
                            }
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: real weak contact repair added verified surface contacts, contacts="<<*repair_before;
                            if(!plater_->can_undo())throw std::runtime_error("Weak contact repair not undoable");
                            *repair_stamp=printed->step_state_with_timestamp(slaposSupportTree).timestamp;*repair_stage=247;plater_->undo();return;
                        }
                        if(*repair_stage==247) {
                            auto* object=find_object();if(!object||object->sla_support_points!=*repair_points)throw std::runtime_error("Weak contact repair survived undo");
                            *repair_stage=248;plater_->reslice_SLA_supports(*object);return;
                        }
                        if(*repair_stage==248) {
                            auto* object=find_object();const auto* printed=object?plater_->sla_print().get_print_object_by_model_object_id(object->id()):nullptr;
                            if(!object||!printed||!printed->is_step_done(slaposSupportTree)||printed->step_state_with_timestamp(slaposSupportTree).timestamp==*repair_stamp)return;
                            if(object->sla_support_points!=*repair_points||printed->get_support_points().size()!=repair_points->size()||
                               std::abs(std::abs(double(its_volume(printed->support_mesh().its)))-*lattice_volume_before)>.01)
                                throw std::runtime_error("Weak contact repair undo did not restore real support geometry");
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: one undo restored SLA weak contact repair";
                            object->config.set_key_value("support_head_width",new ConfigOptionFloat(*lattice_area_before));
                            // Two distinct closed solids in the same real selected object.
                            // Use unequal size cavities so picking by actual volume is observable.
                            if(object->volumes.size()!=1 || object->instances.size()!=1)
                                throw std::runtime_error("Unexpected main cavity fixture");
                            auto large=make_cube(20,20,20);auto minor_cube=make_cube(12,12,12);
                            minor_cube.translate(25.f,0.f,0.f);large.merge(minor_cube);
                            auto* volume=object->volumes.front();volume->set_mesh(std::move(large));
                            volume->set_new_unique_id();volume->calculate_convex_hull();volume->invalidate_convex_hull_2d();
                            object->invalidate_bounding_box();
                            object->config.set_key_value("supports_enable",new ConfigOptionBool(false));
                            object->config.set_key_value("pad_enable",new ConfigOptionBool(false));
                            object->config.set_key_value("hollowing_enable",new ConfigOptionBool(true));
                            object->config.set_key_value("hollowing_keep_largest_cavity",new ConfigOptionBool(false));
                            object->config.set_key_value("hollowing_min_thickness",new ConfigOptionFloat(1.5));
                            object->config.set_key_value("hollowing_quality",new ConfigOptionFloat(.3));
                            object->config.set_key_value("hollowing_closing_distance",new ConfigOptionFloat(.5));
                            *repair_stamp=printed->step_state_with_timestamp(slaposObjectSlice).timestamp;
                            plater_->changed_mesh(0);plater_->select_all();
                            *repair_stage=170;plater_->reslice_SLA_hollowing(*object);return;
                        }
                        if(*repair_stage==170 || *repair_stage==171 || *repair_stage==173) {
                            auto* object=find_object();
                            const auto* printed=object?plater_->sla_print().get_print_object_by_model_object_id(object->id()):nullptr;
                            if(!object || !printed || !printed->is_step_done(slaposObjectSlice) ||
                                printed->step_state_with_timestamp(slaposObjectSlice).timestamp==*repair_stamp)return;
                            const auto& interior=printed->hollowed_interior_mesh();
                            if(interior.empty())throw std::runtime_error("Main cavity native mesh missing");
                            const auto parts=its_split(interior);
                            const bool kept=*repair_stage==171;
                            size_t max_holes=0;
                            for(const auto& record:printed->get_slice_index()) {
                                size_t holes=0;
                                for(const auto& polygon:record.get_slice(soModel))holes+=polygon.holes.size();
                                max_holes=std::max(max_holes,holes);
                            }
                            if(parts.size()!=(kept?1:2) || max_holes!=(kept?1:2) ||
                               printed->config().hollowing_keep_largest_cavity.value!=kept)
                                throw std::runtime_error("Actual hollow mesh or model layer holes do not match cavity option");
                            if(*repair_stage==170) {
                                const double greatest=std::max(std::abs(double(its_volume(parts[0]))),std::abs(double(its_volume(parts[1]))));
                                if(!std::isfinite(greatest) || greatest<=0.)throw std::runtime_error("Invalid actual cavity volume");
                                *repair_before=size_t(std::llround(greatest*1000.));
                                *repair_stamp=printed->step_state_with_timestamp(slaposObjectSlice).timestamp;
                                plater_->select_all();
                                auto* button=wxWindow::FindWindowByName("entropy-sla-main-cavity",mainframe);
                                if(button)button->UpdateWindowUI();
                                if(!button || !button->IsEnabled())throw std::runtime_error("Main cavity options button unavailable");
                                timer->Stop();
                                auto checked=std::make_shared<bool>(false);
                                CallAfter([checked] {
                                    auto* dialog=dynamic_cast<wxDialog*>(wxWindow::FindWindowByName("entropy-sla-main-cavity-dialog"));
                                    if(!dialog)return;
                                    auto* keep=dynamic_cast<wxCheckBox*>(wxWindow::FindWindowByName("entropy-sla-main-cavity-keep",dialog));
                                    if(keep && !keep->GetValue()) {keep->SetValue(true);*checked=true;}
                                    dialog->EndModal(*checked?wxID_OK:wxID_CANCEL);
                                });
                                wxCommandEvent click(wxEVT_BUTTON,button->GetId());click.SetEventObject(button);
                                button->GetEventHandler()->ProcessEvent(click);
                                object=find_object();
                                const auto* option=object?object->config.get().option<ConfigOptionBool>("hollowing_keep_largest_cavity"):nullptr;
                                if(!*checked || !option || !option->value)throw std::runtime_error("Actual main cavity choice did not apply");
                                *repair_stage=171;timer->Start(1800);return;
                            }
                            if(kept) {
                                const double volume=std::abs(double(its_volume(parts.front())));
                                if(std::abs(volume-double(*repair_before)/1000.)>std::max(.01,volume*.001))
                                    throw std::runtime_error("Native main cavity did not keep largest original volume");
                                BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: actual SLA main cavity dialog retained one of two closed cavities";
                                if(!plater_->can_undo())throw std::runtime_error("Main cavity editing is not undoable");
                                *repair_stamp=printed->step_state_with_timestamp(slaposObjectSlice).timestamp;
                                *repair_stage=172;plater_->undo();return;
                            }
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: one undo restored two native SLA hollow cavities and layer sections";
                            *lattice_volume_before=std::abs(double(its_volume(interior)));
                            *lattice_area_before=0.;
                            for(const auto& record:printed->get_slice_index())
                                for(const auto& polygon:record.get_slice(soModel))*lattice_area_before+=polygon.area();
                            if(*lattice_volume_before<=0. || *lattice_area_before<=0.)
                                throw std::runtime_error("Invalid baseline hollow volume or layer material area");
                            *repair_stamp=printed->step_state_with_timestamp(slaposObjectSlice).timestamp;
                            plater_->select_all();
                            auto* button=wxWindow::FindWindowByName("entropy-sla-main-cavity",mainframe);
                            if(button)button->UpdateWindowUI();
                            if(!button || !button->IsEnabled())throw std::runtime_error("Lattice options unavailable");
                            timer->Stop();
                            auto checked=std::make_shared<bool>(false);
                            CallAfter([checked] {
                                auto* dialog=dynamic_cast<wxDialog*>(wxWindow::FindWindowByName("entropy-sla-main-cavity-dialog"));
                                if(!dialog)return;
                                auto* keep=dynamic_cast<wxCheckBox*>(wxWindow::FindWindowByName("entropy-sla-main-cavity-keep",dialog));
                                auto* enable=dynamic_cast<wxCheckBox*>(wxWindow::FindWindowByName("entropy-sla-hollow-lattice",dialog));
                                auto* pitch=dynamic_cast<wxSpinCtrlDouble*>(wxWindow::FindWindowByName("entropy-sla-hollow-lattice-pitch",dialog));
                                auto* width=dynamic_cast<wxSpinCtrlDouble*>(wxWindow::FindWindowByName("entropy-sla-hollow-lattice-width",dialog));
                                if(keep && !keep->GetValue() && enable && !enable->GetValue() && pitch && width &&
                                   !pitch->IsEnabled() && !width->IsEnabled()) {
                                    enable->SetValue(true);
                                    wxCommandEvent event(wxEVT_CHECKBOX,enable->GetId());event.SetEventObject(enable);event.SetInt(1);
                                    enable->GetEventHandler()->ProcessEvent(event);
                                    if(pitch->IsEnabled() && width->IsEnabled()) {pitch->SetValue(8.);width->SetValue(1.5);*checked=true;}
                                }
                                dialog->EndModal(*checked?wxID_OK:wxID_CANCEL);
                            });
                            wxCommandEvent click(wxEVT_BUTTON,button->GetId());click.SetEventObject(button);
                            button->GetEventHandler()->ProcessEvent(click);
                            object=find_object();
                            const auto* enable=object?object->config.get().option<ConfigOptionBool>("hollowing_lattice_enable"):nullptr;
                            if(!*checked || !enable || !enable->value)throw std::runtime_error("Actual GUI lattice selection did not apply");
                            *repair_stage=175;timer->Start(1800);return;
                        }
                        if(*repair_stage==175 || *repair_stage==177) {
                            auto* object=find_object();
                            const auto* printed=object?plater_->sla_print().get_print_object_by_model_object_id(object->id()):nullptr;
                            if(!object || !printed || !printed->is_step_done(slaposObjectSlice) ||
                                printed->step_state_with_timestamp(slaposObjectSlice).timestamp==*repair_stamp)return;
                            const bool restored=*repair_stage==177;
                            const auto& interior=printed->hollowed_interior_mesh();
                            if(interior.empty() || its_num_open_edges(interior)!=0 ||
                               printed->config().hollowing_lattice_enable.value==restored)
                                throw std::runtime_error("Lattice actual cavity mesh or configuration invalid");
                            const double volume=std::abs(double(its_volume(interior)));
                            double area=0.;
                            for(const auto& record:printed->get_slice_index())
                                for(const auto& polygon:record.get_slice(soModel))area+=polygon.area();
                            if(restored) {
                                if(its_number_of_patches(interior)!=2 ||
                                   std::abs(volume-*lattice_volume_before)>std::max(.01,*lattice_volume_before*.001) ||
                                   std::abs(area-*lattice_area_before)>std::max(1.,std::abs(*lattice_area_before)*.001))
                                    throw std::runtime_error("Lattice undo did not restore actual two-cavity geometry and slices");
                                BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: one undo restored actual SLA cavity mesh and material layers after lattice";
                                object->config.set_key_value("hollowing_enable",new ConfigOptionBool(false));
                                object->config.set_key_value("hollowing_keep_largest_cavity",new ConfigOptionBool(false));
                                object->config.set_key_value("hollowing_lattice_enable",new ConfigOptionBool(false));
                                object->config.set_key_value("supports_enable",new ConfigOptionBool(true));
                                *repair_stage=174;
                            } else {
                                if(!std::isfinite(volume) || volume<=0. || volume>=*lattice_volume_before || area<=*lattice_area_before ||
                                   std::abs(printed->config().hollowing_lattice_pitch.value-8.)>1.e-6 ||
                                   std::abs(printed->config().hollowing_lattice_width.value-1.5)>1.e-6)
                                    throw std::runtime_error("Actual lattice did not add internal material in mesh and layers");
                                BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: real SLA open lattice GUI added native internal material and layer sections";
                                if(!plater_->can_undo())throw std::runtime_error("Native lattice option not undoable");
                                *repair_stamp=printed->step_state_with_timestamp(slaposObjectSlice).timestamp;
                                *repair_stage=176;plater_->undo();return;
                            }
                        }
                        if(*repair_stage==176) {
                            auto* object=find_object();
                            const auto* enable=object?object->config.get().option<ConfigOptionBool>("hollowing_lattice_enable"):nullptr;
                            if(!object || (enable && enable->value))throw std::runtime_error("Lattice setting survived undo");
                            *repair_stage=177;plater_->reslice_SLA_hollowing(*object);return;
                        }
                        if(*repair_stage==172) {
                            auto* object=find_object();
                            const auto* option=object?object->config.get().option<ConfigOptionBool>("hollowing_keep_largest_cavity"):nullptr;
                            if(!object || !option || option->value)throw std::runtime_error("Main cavity option survived undo");
                            *repair_stage=173;plater_->reslice_SLA_hollowing(*object);return;
                        }
                        if(*repair_stage==174) {
                            auto* object=find_object();
                            if(!object)throw std::runtime_error("Main cavity fixture lost object");
                            // Closed roof prism: two real roof slopes meet at a
                            // 28-degree ridge, with sharp walls and a flat base.
                            if(object->volumes.size()!=1 || object->instances.size()!=1)
                                throw std::runtime_error("Unexpected curved mesh fixture");
                            indexed_triangle_set roof;
                            for(float y:{0.f,10.f}) {
                                roof.vertices.emplace_back(0.f,y,0.f);
                                roof.vertices.emplace_back(10.f,y,0.f);
                                roof.vertices.emplace_back(10.f,y,10.f);
                                roof.vertices.emplace_back(5.f,y,11.25f);
                                roof.vertices.emplace_back(0.f,y,10.f);
                            }
                            for(int i=1;i<4;++i) {
                                roof.indices.emplace_back(0,i,i+1);
                                roof.indices.emplace_back(5,i+6,i+5);
                            }
                            for(int i=0;i<5;++i) {
                                const int j=(i+1)%5;
                                roof.indices.emplace_back(i,i+5,j+5);
                                roof.indices.emplace_back(i,j+5,j);
                            }
                            auto* volume=object->volumes.front();
                            volume->set_mesh(TriangleMesh(roof));
                            volume->set_new_unique_id();volume->calculate_convex_hull();volume->invalidate_convex_hull_2d();
                            object->invalidate_bounding_box();
                            plater_->changed_mesh(0);
                            const auto bb=object->raw_mesh().bounding_box();
                            const auto c=(bb.min+bb.max)*.5;
                            *repair_points={sla::SupportPoint(Vec3f(float(c.x()),float(c.y()),float(bb.min.z())),.4f,false)};
                            object->replace_sla_support_points(*repair_points);
                            plater_->select_all();
                            *repair_stage=48;plater_->reslice_SLA_supports(*object);return;
                        }
                        auto& print = plater_->sla_print();
                        if (!print.exposure_stack_ready() ||
                            print.step_state_with_timestamp(slapsRasterize).timestamp == *repair_stamp) return;
                        if (*repair_stage == 1) {
                            const auto baseline = print.island_support_plan();
                            const auto plan = print.island_support_plan(.01,3,1.0);
                            if(plan.limited||plan.added_points<=baseline.added_points||plan.added_points<2)
                                throw std::runtime_error("Actual island fixture did not support multiple separated contacts");
                            auto* object = find_object();
                            if (!object || object->sla_support_points != *repair_points ||
                                plan.added_points == 0 || plan.edits.empty())
                                throw std::runtime_error("Supports-enabled GUI fixture did not produce repairable islands");
                            *repair_before = print.island_report().disconnected_regions;
                            *repair_stamp = print.step_state_with_timestamp(slapsRasterize).timestamp;
                            auto* button = wxWindow::FindWindowByName("entropy-sla-island-repair", mainframe);
                            if (button) button->UpdateWindowUI();
                            if (!button || !button->IsEnabled()) throw std::runtime_error("Positive island repair button unavailable");
                            // The real modal dialog receives a real Yes button
                            // event on the nested event loop. Stop the outer
                            // timer so the smoke step cannot recursively enter.
                            timer->Stop();
                            auto confirmed = std::make_shared<bool>(false);
                            CallAfter([confirmed,expected=plan.added_points] {
                                auto* dialog = dynamic_cast<wxDialog*>(wxWindow::FindWindowByName("entropy-sla-island-repair-confirm"));
                                if (!dialog) return;
                                auto* yes = dialog->FindWindow(wxID_YES);
                                auto* count=dynamic_cast<wxSpinCtrl*>(wxWindow::FindWindowByName("entropy-sla-island-contact-count",dialog));
                                auto* spacing=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-island-contact-spacing",dialog));
                                auto* recalc=wxWindow::FindWindowByName("entropy-sla-island-recalculate",dialog);
                                auto* summary=dynamic_cast<wxStaticText*>(wxWindow::FindWindowByName("entropy-sla-island-plan-summary",dialog));
                                if(!yes||!count||!spacing||!recalc||!summary){dialog->EndModal(wxID_NO);return;}
                                count->SetValue(3);spacing->SetValue("1.0");
                                wxCommandEvent regenerate(wxEVT_BUTTON,recalc->GetId());regenerate.SetEventObject(recalc);
                                recalc->GetEventHandler()->ProcessEvent(regenerate);
                                if(!yes->IsEnabled()||!summary->GetLabel().Contains(_L("New surface contacts")+
                                    wxString::Format(": %llu",static_cast<unsigned long long>(expected)))){dialog->EndModal(wxID_NO);return;}
                                wxCommandEvent click(wxEVT_BUTTON, wxID_YES);
                                click.SetEventObject(yes);
                                *confirmed = yes->GetEventHandler()->ProcessEvent(click);
                            });
                            wxCommandEvent click(wxEVT_BUTTON, button->GetId());
                            click.SetEventObject(button);
                            button->GetEventHandler()->ProcessEvent(click);
                            if (!*confirmed) throw std::runtime_error("Island repair confirmation was not exercised");
                            object = find_object();
                            if (!object || object->sla_support_points.size()!=repair_points->size()+plan.added_points)
                                throw std::runtime_error("Confirmed island repair did not apply actual multi-contact plan");
                            BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: actual island multi-contact plan applied, contacts="<<plan.added_points;
                            *repair_stage = 2;
                            timer->Start(1800);
                            return;
                        }
                        if (*repair_stage == 2) {
                            auto* object = find_object();
                            if (!object || object->sla_support_points.size() <= repair_points->size() ||
                                !std::equal(repair_points->begin(), repair_points->end(), object->sla_support_points.begin()) ||
                                print.island_report().disconnected_regions >= *repair_before)
                                throw std::runtime_error("Confirmed island repair did not reduce islands and preserve original tips");
                            BOOST_LOG_TRIVIAL(info) << "Workspace smoke: positive island repair clicked, confirmed and resliced";
                            // Undo is intentionally disabled in the Preview tab.
                            // Return to Prepare as a user would, and let the
                            // layout and any scheduled processing settle.
                            mainframe->select_tab(TAB_ID_PREPARE);
                            plater_->select_view_3D("3D");
                            *repair_stage = 20;
                            return;
                        }
                    } catch (const std::exception& e) {
                        BOOST_LOG_TRIVIAL(error) << "Workspace smoke: FAIL positive island repair: " << e.what();
                        timer->Stop();
                    }
                    return;
                }
                // Both recent Windows logs reach SLA successfully, then stop
                // after loading real geometry. Exercise the real import path
                // and keep the event loop alive for rendering/backup callbacks.
                if (*model_wait_ticks == 0) {
                    wxString path;
                    if (!wxGetEnv("ENTROPY_WORKSPACE_SMOKE_MODEL", &path) ||
                        !plater_->add_model(false, path.ToStdString()) ||
                        plater_->model().objects.empty()) {
                        BOOST_LOG_TRIVIAL(error) << "Workspace smoke: FAIL SLA STL import";
                        timer->Stop();
                        return;
                    }
                    // Keep the deliberate elevated component unsupported in
                    // the synthetic smoke model; normal user presets are untouched.
                    for (auto* object : plater_->model().objects) {
                        object->config.set_key_value("supports_enable", new ConfigOptionBool(false));
                        object->config.set_key_value("pad_enable", new ConfigOptionBool(false));
                    }
                    plater_->update();
                    BOOST_LOG_TRIVIAL(info) << "Workspace smoke: SLA STL imported, objects=" << plater_->model().objects.size();
                    const auto* imported=plater_->model().objects.front();
                    auto* plate=plater_->get_partplate_list().get_curr_plate();
                    if(plate && !imported->instances.empty()) {
                        const auto world=imported->instances.front()->get_offset();
                        const auto origin=plate->get_origin();
                        BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: real SLA import plate="<<plate->get_index()<<", member="<<plate->contain_instance(0,0)
                            <<", world XY="<<world.x()<<","<<world.y()<<", plate origin="<<origin.x()<<","<<origin.y();
                    }
                }
                if (*model_wait_ticks < 8) {
                    canvas->enable_render(true);
                    canvas->render(true);
                    ++*model_wait_ticks;
                    return;
                }
                if (plater_->model().objects.empty() || plater_->printer_technology() != ptSLA) {
                    BOOST_LOG_TRIVIAL(error) << "Workspace smoke: FAIL model or SLA state lost after import";
                    timer->Stop();
                    return;
                }
                if (*model_wait_ticks == 8) {
                    auto* button = wxWindow::FindWindowByName("entropy-workspace-slice", mainframe);
                    if (!button || !button->IsEnabled()) {
                        BOOST_LOG_TRIVIAL(error) << "Workspace smoke: FAIL SLA slice button unavailable after STL import";
                        timer->Stop();
                        return;
                    }
                    BOOST_LOG_TRIVIAL(info) << "Workspace smoke: click native SLA Slice";
                    ++*model_wait_ticks;
                    wxCommandEvent click(wxEVT_BUTTON, button->GetId());
                    click.SetEventObject(button);
                    button->GetEventHandler()->ProcessEvent(click);
                    return;
                }
                if (plater_->background_process().running() ||
                    plater_->is_background_process_update_scheduled() ||
                    !plater_->sla_print().exposure_stack_ready())
                    return;
                if (++*raster_ready_ticks < 4)
                    return;
                auto* exposure = wxWindow::FindWindowByName("entropy-sla-exposure-export", mainframe);
                auto* print_button = wxWindow::FindWindowByName("entropy-workspace-print", mainframe);
                if (exposure) exposure->UpdateWindowUI();
                if (!plater_->is_preview_shown() || !exposure || !exposure->IsEnabled() ||
                    !print_button || !print_button->IsEnabled()) {
                    BOOST_LOG_TRIVIAL(error) << "Workspace smoke: FAIL completed SLA preview/export actions unavailable";
                    timer->Stop();
                    return;
                }
                try {
                    auto* island_button = wxWindow::FindWindowByName("entropy-sla-island-check", mainframe);
                    if (island_button) island_button->UpdateWindowUI();
                    auto* plate=plater_->get_partplate_list().get_curr_plate();
                    if(!plate || plater_->sla_print().plate_origin()!=Point::new_scale(plate->get_origin().x(),plate->get_origin().y()))
                        throw std::runtime_error("Native LCD raster uses the wrong selected plate origin");
                    BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: native SLA selected plate origin matched, plate="<<plate->get_index();
                    const auto islands = plater_->sla_print().island_report();
                    if (!island_button || !island_button->IsEnabled() ||
                        islands.checked_layers != plater_->sla_print().print_layers().size() ||
                        islands.checked_layers == 0 || !plater_->focus_sla_preview_layer(islands.checked_layers/2))
                        throw std::runtime_error("SLA island report or layer jump unavailable");
                    BOOST_LOG_TRIVIAL(info) << "Workspace smoke: native island report and layer jump completed, layers=" << islands.checked_layers;
                    if (islands.affected_layer_indices.empty())
                        throw std::runtime_error("Smoke fixture did not produce a disconnected resin region");
                    BOOST_LOG_TRIVIAL(info) << "Workspace smoke: disconnected fixture layers=" <<
                        islands.affected_layer_indices.size() << ", regions=" << islands.disconnected_regions;
                    if (!plater_->show_sla_island_layers(islands.affected_layer_indices, 0.01,
                                                         islands.affected_layer_indices.front()))
                        throw std::runtime_error("Native island report could not focus affected layer");
                    if (!plater_->render_sla_island_preview())
                        throw std::runtime_error("Native red island geometry was not rendered");
                    auto* next_island = wxWindow::FindWindowByName("entropy-sla-next-island", mainframe);
                    auto* prev_island = wxWindow::FindWindowByName("entropy-sla-previous-island", mainframe);
                    if (!next_island || !next_island->IsEnabled() || !prev_island || !prev_island->IsEnabled())
                        throw std::runtime_error("SLA island navigation controls unavailable");
                    wxCommandEvent next_click(wxEVT_BUTTON, next_island->GetId());
                    next_click.SetEventObject(next_island);
                    next_island->GetEventHandler()->ProcessEvent(next_click);
                    if (!plater_->render_sla_island_preview())
                        throw std::runtime_error("Native red island navigation did not render");
                    wxCommandEvent prev_click(wxEVT_BUTTON, prev_island->GetId());
                    prev_click.SetEventObject(prev_island);
                    prev_island->GetEventHandler()->ProcessEvent(prev_click);
                    if (!plater_->render_sla_island_preview())
                        throw std::runtime_error("Previous-island navigation did not render");
                    if (!plater_->focus_sla_preview_layer(0) || plater_->render_sla_island_preview())
                        throw std::runtime_error("Red island marker remained on a non-island layer");
                    next_island->GetEventHandler()->ProcessEvent(next_click);
                    if (!plater_->render_sla_island_preview())
                        throw std::runtime_error("Next-island action did not restore risk geometry");
                    BOOST_LOG_TRIVIAL(info) << "Workspace smoke: red island geometry presented, regions=" << islands.disconnected_regions;
                    auto* repair_button = wxWindow::FindWindowByName("entropy-sla-island-repair", mainframe);
                    if (repair_button) repair_button->UpdateWindowUI();
                    if (!repair_button || !repair_button->IsEnabled())
                        throw std::runtime_error("Native island support repair action unavailable");
                    // This GUI fixture deliberately disables supports to ensure
                    // the red region is present. The plan must not override that.
                    const auto repair = plater_->sla_print().island_support_plan();
                    if (repair.added_points || !repair.edits.empty() ||
                        repair.unresolved_regions != islands.disconnected_regions)
                        throw std::runtime_error("Island repair did not respect disabled supports");
                    BOOST_LOG_TRIVIAL(info) << "Workspace smoke: island repair action respects disabled supports";
                    wxString model_path;
                    if (!wxGetEnv("ENTROPY_WORKSPACE_SMOKE_MODEL", &model_path))
                        throw std::runtime_error("Missing smoke model path");
                    // Exercise the SAME native backup entry that a running
                    // SLA project invokes automatically, while the real
                    // raster is ready. Do not suppress background backups.
                    const auto backup_file = into_path(model_path).parent_path() / "workspace-sliced-backup.3mf";
                    if (plater_->export_3mf(backup_file, SaveStrategy::Backup | SaveStrategy::Silence) != 0 ||
                        !boost::filesystem::exists(backup_file) || boost::filesystem::file_size(backup_file) == 0)
                        throw std::runtime_error("Actual sliced SLA project backup did not write a 3MF");
                    BOOST_LOG_TRIVIAL(info) << "Workspace smoke: actual sliced SLA project backup completed";
                    const auto file = into_path(model_path).parent_path() / "workspace-exposure-smoke.zip";
                    {
                        Zipper zip(file.string(), Zipper::NO_COMPRESSION);
                        plater_->sla_print().export_exposure_stack(zip);
                        zip.finalize();
                    }
                    if (!boost::filesystem::exists(file) || boost::filesystem::file_size(file) == 0)
                        throw std::runtime_error("Missing generated exposure ZIP");
                    auto* geometry_button = wxWindow::FindWindowByName("entropy-sla-geometry-export", mainframe);
                    if (geometry_button) geometry_button->UpdateWindowUI();
                    if (!geometry_button || !geometry_button->IsEnabled())
                        throw std::runtime_error("SLA geometry export action unavailable");
                    const auto geometry_file = into_path(model_path).parent_path() / "workspace-geometry-smoke.zip";
                    {
                        Zipper zip(geometry_file.string(), Zipper::NO_COMPRESSION);
                        plater_->sla_print().export_geometry_components(zip);
                        zip.finalize();
                    }
                    if (!boost::filesystem::exists(geometry_file) || boost::filesystem::file_size(geometry_file) == 0)
                        throw std::runtime_error("Missing generated SLA geometry ZIP");
                    BOOST_LOG_TRIVIAL(info) << "Workspace smoke: SLA geometry ZIP completed";
                    // Exercise the real report button on this completed
                    // raster (later support edits may run a partial task).
                    const auto report=plater_->sla_print().print_report();
                    if (report.layers.empty() || report.layers.size()!=plater_->sla_print().print_layers().size() ||
                        report.estimated_seconds<=0. || report.model_volume_mm3<=0. ||
                        report.disconnected_regions!=islands.disconnected_regions)
                        throw std::runtime_error("Completed SLA print report invalid");
                    auto* report_button=wxWindow::FindWindowByName("entropy-sla-print-report",mainframe);
                    if (report_button) report_button->UpdateWindowUI();
                    if (!report_button || !report_button->IsEnabled())
                        throw std::runtime_error("Actual SLA print report button unavailable");
                    timer->Stop();
                    auto report_checked=std::make_shared<bool>(false);
                    CallAfter([report_checked,layer_count=report.layers.size()] {
                        auto* dialog=dynamic_cast<wxDialog*>(wxWindow::FindWindowByName("entropy-sla-print-report-dialog"));
                        if (!dialog) return;
                        auto* detail=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-print-report-detail",dialog));
                        if (detail)
                            *report_checked=detail->GetValue().Contains(_L("Report exposure layers")+
                                wxString::Format(": %llu",static_cast<unsigned long long>(layer_count))) &&
                                detail->GetValue().Contains(_L("Total estimated resin volume")) &&
                                detail->GetValue().Contains(_L("Disconnected regions"));
                        dialog->EndModal(wxID_OK);
                    });
                    wxCommandEvent report_click(wxEVT_BUTTON,report_button->GetId());
                    report_click.SetEventObject(report_button);
                    report_button->GetEventHandler()->ProcessEvent(report_click);
                    if (!*report_checked) throw std::runtime_error("Actual SLA print report dialog did not show snapshot");
                    const auto report_path=into_path(model_path).parent_path()/"workspace-print-report.zip";
                    {
                        Zipper zip(report_path.string(),Zipper::NO_COMPRESSION);
                        report.export_zip(zip);
                        zip.finalize();
                    }
                    if (!boost::filesystem::exists(report_path) || boost::filesystem::file_size(report_path)==0)
                        throw std::runtime_error("Native print report export did not write ZIP");
                    BOOST_LOG_TRIVIAL(info) << "Workspace smoke: real SLA print report dialog and ZIP completed, layers=" << report.layers.size();
                    size_t vector_layer=0;
                    while(vector_layer<report.layers.size() && report.layers[vector_layer].area_mm2<=0.)++vector_layer;
                    if(vector_layer>=report.layers.size())throw std::runtime_error("No actual merged layer for laser vector test");
                    const auto vectors=plater_->sla_print().laser_vector_layer(vector_layer,.5,30.);
                    if(vectors.contours.empty() || vectors.hatches.empty() ||
                       std::abs(vectors.area_mm2-report.layers[vector_layer].area_mm2)>1.e-5)
                        throw std::runtime_error("Laser vector analysis does not match actual merged layer");
                    const auto vector_output=into_path(model_path).parent_path()/"workspace-laser-vector-analysis.csv";
                    const auto vector_stack_output=into_path(model_path).parent_path()/"workspace-laser-vector-stack.zip";
                    auto* vector_button=wxWindow::FindWindowByName("entropy-sla-laser-vectors",mainframe);
                    if(vector_button)vector_button->UpdateWindowUI();
                    if(!vector_button||!vector_button->IsEnabled()||
                       !wxSetEnv("ENTROPY_WORKSPACE_SMOKE_LASER_OUTPUT",from_path(vector_output)) ||
                       !wxSetEnv("ENTROPY_WORKSPACE_SMOKE_LASER_STACK_OUTPUT",from_path(vector_stack_output)))
                        throw std::runtime_error("Actual laser vector analysis button unavailable");
                    auto vector_checked=std::make_shared<bool>(false);
                    CallAfter([vector_checked,vector_layer,contours=vectors.contours.size(),hatches=vectors.hatches.size()]{
                        auto* dialog=dynamic_cast<wxDialog*>(wxWindow::FindWindowByName("entropy-sla-laser-dialog"));
                        if(!dialog)return;
                        auto* layer=dynamic_cast<wxSpinCtrl*>(wxWindow::FindWindowByName("entropy-sla-laser-layer",dialog));
                        auto* angle=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-laser-angle",dialog));
                        auto* calculate=wxWindow::FindWindowByName("entropy-sla-laser-calculate",dialog);
                        auto* preview=dynamic_cast<wxStaticBitmap*>(wxWindow::FindWindowByName("entropy-sla-laser-preview",dialog));
                        auto* detail=dynamic_cast<wxTextCtrl*>(wxWindow::FindWindowByName("entropy-sla-laser-detail",dialog));
                        auto* save=wxWindow::FindWindowByName("entropy-sla-laser-save",dialog);
                        auto* status=dynamic_cast<wxStaticText*>(wxWindow::FindWindowByName("entropy-sla-laser-status",dialog));
                        auto* alternate=dynamic_cast<wxCheckBox*>(wxWindow::FindWindowByName("entropy-sla-laser-alternate",dialog));
                        auto* stack=wxWindow::FindWindowByName("entropy-sla-laser-stack-save",dialog);
                        if(layer&&angle&&calculate&&preview&&detail&&save&&status){
                            layer->SetValue(int(vector_layer+1));angle->SetValue("30");
                            wxCommandEvent refresh(wxEVT_BUTTON,calculate->GetId());refresh.SetEventObject(calculate);
                            calculate->GetEventHandler()->ProcessEvent(refresh);
                            if(preview->GetBitmap().IsOk() && save->IsEnabled() &&
                               detail->GetValue().Contains(_L("Contour segments")+wxString::Format(": %llu",static_cast<unsigned long long>(contours))) &&
                               detail->GetValue().Contains(_L("Hatch segments")+wxString::Format(": %llu",static_cast<unsigned long long>(hatches)))) {
                                const auto img=preview->GetBitmap().ConvertToImage();
                                bool yellow=false,cyan=false;
                                for(int y=0;y<img.GetHeight() && !(yellow&&cyan);++y)for(int x=0;x<img.GetWidth();++x){
                                    const auto r=img.GetRed(x,y),g=img.GetGreen(x,y),b=img.GetBlue(x,y);
                                    yellow|=r>200&&g>150&&b<100;cyan|=r<100&&g>175&&b>175;
                                }
                                if(yellow&&cyan){
                                    wxCommandEvent click(wxEVT_BUTTON,save->GetId());click.SetEventObject(save);
                                    save->GetEventHandler()->ProcessEvent(click);
                                    *vector_checked=status->GetLabel().Contains(_L("Vector analysis CSV saved. Not a printer job."));
                                    if(*vector_checked && alternate && stack){
                                        alternate->SetValue(true);wxCommandEvent toggle(wxEVT_CHECKBOX,alternate->GetId());toggle.SetEventObject(alternate);
                                        toggle.SetInt(1);alternate->GetEventHandler()->ProcessEvent(toggle);
                                        wxCommandEvent export_stack(wxEVT_BUTTON,stack->GetId());export_stack.SetEventObject(stack);
                                        stack->GetEventHandler()->ProcessEvent(export_stack);
                                        *vector_checked=status->GetLabel().Contains(_L("Complete vector analysis ZIP saved. Not a printer job."));
                                    }else *vector_checked=false;
                                }
                            }
                        }
                        dialog->EndModal(*vector_checked?wxID_OK:wxID_CANCEL);
                    });
                    wxCommandEvent vector_click(wxEVT_BUTTON,vector_button->GetId());vector_click.SetEventObject(vector_button);
                    vector_button->GetEventHandler()->ProcessEvent(vector_click);
                    std::ifstream vector_file(std::filesystem::u8path(vector_output.string()),std::ios::binary);
                    const std::string vector_bytes((std::istreambuf_iterator<char>(vector_file)),std::istreambuf_iterator<char>());
                    if(!*vector_checked || vector_bytes!=vectors.csv())
                        throw std::runtime_error("Actual laser vector GUI preview/export did not match the merged layer analysis");
                    BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: real SLA laser vector geometry preview and CSV matched merged layer";
                    {
                        struct Reader {mz_zip_archive zip{};~Reader(){if(zip.m_pState)close_zip_reader(&zip);}} reader;
                        if(!open_zip_reader(&reader.zip,vector_stack_output.string()) ||
                            mz_zip_reader_get_num_files(&reader.zip)!=report.layers.size()+2)
                            throw std::runtime_error("Actual laser vector stack ZIP missing complete layer set");
                        auto extract=[&](const std::string& name){
                            const int idx=mz_zip_reader_locate_file(&reader.zip,name.c_str(),nullptr,0);
                            mz_zip_archive_file_stat st{};
                            if(idx<0||!mz_zip_reader_file_stat(&reader.zip,mz_uint(idx),&st)||st.m_uncomp_size>50000000)
                                throw std::runtime_error("Actual laser vector stack ZIP has invalid entry");
                            std::string out(size_t(st.m_uncomp_size),'\0');
                            if(!mz_zip_reader_extract_to_mem(&reader.zip,mz_uint(idx),out.data(),out.size(),0))
                                throw std::runtime_error("Cannot read actual laser vector stack output");
                            return out;
                        };
                        if(extract("README.txt").find("NOT A PRINTER JOB")==std::string::npos ||
                            extract("manifest.csv").find("angle_degrees")==std::string::npos)
                            throw std::runtime_error("Actual vector analysis stack labels missing");
                        for(size_t k=0;k<report.layers.size();++k){
                            const auto expected=plater_->sla_print().laser_vector_layer(k,.5,k%2?120.:30.);
                            if(extract(sla_laser_vector_entry_name(k))!=expected.csv())
                                throw std::runtime_error("Actual laser vector stack differs from true merged layer analysis");
                        }
                    }
                    BOOST_LOG_TRIVIAL(info)<<"Workspace smoke: real SLA laser vector stack ZIP matched all native layers, alternating=90";
                    timer->Start(1800);
                    BOOST_LOG_TRIVIAL(info) << "Workspace smoke: LCD exposure ZIP completed, layers=" <<
                        plater_->sla_print().print_layers().size();
                } catch (const std::exception &e) {
                    BOOST_LOG_TRIVIAL(error) << "Workspace smoke: FAIL LCD exposure export: " << e.what();
                    timer->Stop();
                    return;
                }
                // Second phase: preserve the disabled-support smoke above.
                // Turn supports on for the existing, genuinely disconnected
                // mesh and deliberately place just one real base contact.
                try {
                    auto& objects = plater_->model().objects;
                    if (objects.size() != 1) throw std::runtime_error("Expected one imported model for brush/repair fixture");
                    auto* object = objects.front();
                    const TriangleMesh mesh = object->raw_mesh();
                    const double floor_z = mesh.bounding_box().min.z();
                    std::optional<Vec3f> base_contact;
                    for (const auto& face : mesh.its.indices) {
                        const auto& a = mesh.its.vertices[face[0]];
                        const auto& b = mesh.its.vertices[face[1]];
                        const auto& c = mesh.its.vertices[face[2]];
                        if (std::abs(a.z()-floor_z) < 1e-5 && std::abs(b.z()-floor_z) < 1e-5 &&
                            std::abs(c.z()-floor_z) < 1e-5) {
                            base_contact = (a+b+c)/3.f; break;
                        }
                    }
                    if (!base_contact) throw std::runtime_error("No real base surface for manual support fixture");
                    object->config.set_key_value("supports_enable", new ConfigOptionBool(true));
                    object->config.set_key_value("support_object_elevation", new ConfigOptionFloat(5.));
                    object->config.set_key_value("support_head_front_diameter", new ConfigOptionFloat(0.8));
                    *repair_points = {sla::SupportPoint(*base_contact, 0.4f, false)};
                    object->replace_sla_support_points(*repair_points);
                    *repair_object_id = object->id().id;
                    *repair_stamp = plater_->sla_print().step_state_with_timestamp(slapsRasterize).timestamp;
                    *repair_stage = 1;
                    plater_->reslice();
                    BOOST_LOG_TRIVIAL(info) << "Workspace smoke: supports-enabled positive repair fixture";
                } catch (const std::exception& e) {
                    BOOST_LOG_TRIVIAL(error) << "Workspace smoke: FAIL prepare positive island repair: " << e.what();
                    timer->Stop();
                }
                return;
            }
            if (*count == 0)
                BOOST_LOG_TRIVIAL(info) << "Workspace smoke: START";
            // The uploaded crash logs consistently contain two plates. Create
            // the second through the normal FDM add-plate action and keep both
            // for the remaining workspace transitions.
            if (*expected == ptFFF && !*two_plates) {
                if (plater_->get_partplate_list().get_plate_count() < 2 && plater_->add_plate() < 0) {
                    BOOST_LOG_TRIVIAL(error) << "Workspace smoke: FAIL could not create second plate";
                    timer->Stop();
                    return;
                }
                *two_plates = plater_->get_partplate_list().get_plate_count() >= 2;
                BOOST_LOG_TRIVIAL(info) << "Workspace smoke: two plates=" << *two_plates;
            }
            const auto target = *expected == ptFFF ? ptSLA : ptFFF;
            auto* button = wxWindow::FindWindowByName(
                target == ptFFF ? "entropy-workspace-fdm" : "entropy-workspace-sla", mainframe);
            if (!button || !button->IsEnabled()) {
                BOOST_LOG_TRIVIAL(error) << "Workspace smoke: FAIL workspace button unavailable";
                timer->Stop();
                return;
            }
            BOOST_LOG_TRIVIAL(info) << "Workspace smoke: click " << int(target);
            wxCommandEvent click(wxEVT_BUTTON, button->GetId());
            click.SetEventObject(button);
            button->GetEventHandler()->ProcessEvent(click);
            *expected = target;
            ++*count;
            // Verify on the next tick (including the final transition) so
            // asynchronous UI rebuild/rendering is not skipped by the test.
        }, timer->GetId());
        timer->Start(1800);
    }
#endif
//BBS: remove the single instance currently
#ifdef _WIN32
    // Sets window property to mainframe so other instances can indentify it.
    OtherInstanceMessageHandler::init_windows_properties(mainframe, m_instance_hash_int);
#endif //WIN32
}

wxDEFINE_EVENT(EVT_ENTER_FORCE_UPGRADE, wxCommandEvent);
wxDEFINE_EVENT(EVT_SHOW_NO_NEW_VERSION, wxCommandEvent);
wxDEFINE_EVENT(EVT_SHOW_DIALOG, wxCommandEvent);
wxDEFINE_EVENT(EVT_CONNECT_LAN_MODE_PRINT, wxCommandEvent);
wxDEFINE_EVENT(EVT_UPDATE_PRESET_BUNDLE, wxCommandEvent);
wxDEFINE_EVENT(EVT_UPDATE_BUNDLE_COMPLETE, wxCommandEvent);

IMPLEMENT_APP(GUI_App)

//BBS: remove GCodeViewer as seperate APP logic
//GUI_App::GUI_App(EAppMode mode)
GUI_App::GUI_App()
    : wxApp()
    //, m_app_mode(mode)
    , m_app_mode(EAppMode::Editor)
    , m_em_unit(10)
    , m_opengl_mgr(std::make_unique<OpenGLManager>())
    , m_imgui(new ImGuiWrapper())
	, m_removable_drive_manager(std::make_unique<RemovableDriveManager>())
    , m_downloader(std::make_unique<Downloader>())
	, m_other_instance_message_handler(std::make_unique<OtherInstanceMessageHandler>())
    , m_http_server(std::make_unique<HttpServer>())
    , m_action_registry(std::make_unique<ActionRegistry>())
{
	//app config initializes early becasuse it is used in instance checking in OrcaSlicer.cpp
    this->init_app_config();
    m_shortcuts = std::make_unique<ShortcutRegistry>();
    m_shortcuts->load(*app_config);
    this->init_download_path();
    // Note: the WebView2 runtime check (init_webview_runtime) used to run here, but
    // the constructor executes before wxWidgets is fully initialized and before the
    // event loop starts, so its modal prompt/installer could silently fail to appear.
    // It now runs in post_init(), before the first WebView (the setup wizard) is created.

    reset_to_active();
}

GLShaderProgram* GUI_App::get_shader(const std::string& shader_name) { return m_opengl_mgr->get_shader(shader_name); }
GLShaderProgram* GUI_App::get_current_shader() { return m_opengl_mgr->get_current_shader(); }

bool GUI_App::is_gl_version_greater_or_equal_to(unsigned int major, unsigned int minor) const { return m_opengl_mgr->get_gl_info().is_version_greater_or_equal_to(major, minor); }
bool GUI_App::is_glsl_version_greater_or_equal_to(unsigned int major, unsigned int minor) const { return m_opengl_mgr->get_gl_info().is_glsl_version_greater_or_equal_to(major, minor); }

void GUI_App::shutdown()
{
    BOOST_LOG_TRIVIAL(info) << "GUI_App::shutdown enter";

	if (m_removable_drive_manager) {
		removable_drive_manager()->shutdown();
	}

    // destroy login dialog
    if (login_dlg != nullptr) {
        BOOST_LOG_TRIVIAL(info) << __FUNCTION__<< boost::format(": destroy login dialog");
        delete login_dlg;
        login_dlg = nullptr;
    }

    if (m_is_recreating_gui) return;
    stop_http_server();
    set_closing(true);
    Slic3r::PluginManager::instance().set_shutting_down();

    if (m_agent)
        m_agent->set_printer_agent(nullptr);
    NetworkAgentFactory::clear_printer_agent_cache();

    BOOST_LOG_TRIVIAL(info) << "GUI_App::shutdown exit";
}

void GUI_App::start_exit_watchdog()
{
    // Last resort for code that never returns while the app closes (plugins, vendor libraries,
    // network calls). The app config is saved on idle and again in MainFrame::shutdown, so ending
    // the process loses little; static destructors and atexit handlers are skipped too, as they may
    // be what is stuck.
    constexpr auto grace = std::chrono::seconds(30);
    try {
        // Made now: by the time the watchdog fires, static destruction may be under way. The logger
        // holds its own reference, which keeps boost::log's core and sinks alive.
        boost::log::sources::severity_logger_mt<boost::log::trivial::severity_level> logger;
        std::thread([grace, logger]() mutable {
            std::this_thread::sleep_for(grace);
            try {
                BOOST_LOG_SEV(logger, boost::log::trivial::error)
                    << "OrcaSlicer did not finish closing within " << grace.count() << " s; ending the process";
            } catch (...) {
                // A failing log sink must not stop the exit.
            }
            std::_Exit(EXIT_FAILURE);
        }).detach();
    } catch (const std::system_error& ex) {
        BOOST_LOG_TRIVIAL(warning) << "Could not start the exit watchdog: " << ex.what();
    }
}


std::string GUI_App::get_http_url(std::string country_code, std::string path)
{
    std::string url;
    if (country_code == "US") {
        url = "https://api.bambulab.com/";
    }
    else if (country_code == "CN") {
        url = "https://api.bambulab.cn/";
    }
    else if (country_code == "ENV_CN_DEV") {
        url = "https://api-dev.bambu-lab.com/";
    }
    else if (country_code == "ENV_CN_QA") {
        url = "https://api-qa.bambu-lab.com/";
    }
    else if (country_code == "ENV_CN_PRE") {
        url = "https://api-pre.bambu-lab.com/";
    }
    else {
        url = "https://api.bambulab.com/";
    }

    url += path.empty() ? "v1/iot-service/api/slicer/resource" : path;
    return url;
}

std::string GUI_App::get_model_http_url(std::string country_code)
{
    std::string url;
    if (country_code == "US") {
        url = "https://makerworld.com/";
    }
    else if (country_code == "CN") {
        url = "https://makerworld.com/";
    }
    else if (country_code == "ENV_CN_DEV") {
        url = "https://makerhub-dev.bambu-lab.com/";
    }
    else if (country_code == "ENV_CN_QA") {
        url = "https://makerhub-qa.bambu-lab.com/";
    }
    else if (country_code == "ENV_CN_PRE") {
        url = "https://makerhub-pre.bambu-lab.com/";
    }
    else {
        url = "https://makerworld.com/";
    }

    return url;
}


std::string GUI_App::get_plugin_url(std::string name, std::string country_code)
{
    std::string url = get_http_url(country_code);

    std::string curr_version;
    if (use_legacy_network_plugin()) {
        curr_version = BAMBU_NETWORK_AGENT_VERSION_LEGACY;
    } else if (name == "plugins" && app_config) {
        std::string user_version = app_config->get_network_plugin_version();
        curr_version = user_version.empty() ? get_latest_network_version() : user_version;
    } else {
        curr_version = get_latest_network_version();
    }

    // The cloud endpoint is series-keyed and serves the series' newest build: AA.BB.CC.00.
    // Build it from the series so an 8-char series string (02.08.01) works too.
    std::string using_version = use_legacy_network_plugin()
        ? curr_version.substr(0, 9) + "00"
        : network_plugin_series(curr_version) + ".00";
    if (name == "cameratools")
        using_version = curr_version.substr(0, 6) + "00.00";
    url += (boost::format("?slicer/%1%/cloud=%2%") % name % using_version).str();
    return url;
}

static std::string decode(std::string const& extra, std::string const& path = {}) {
    char const* p = extra.data();
    char const* e = p + extra.length();
    while (p + 4 < e) {
        boost::uint16_t len = ((boost::uint16_t)p[2]) | ((boost::uint16_t)p[3] << 8);
        if (p[0] == '\x75' && p[1] == '\x70' && len >= 5 && p + 4 + len < e && p[4] == '\x01') {
            return std::string(p + 9, p + 4 + len);
        }
        else {
            p += 4 + len;
        }
    }
    return Slic3r::decode_path(path.c_str());
}

int GUI_App::download_plugin(std::string name, std::string package_name, InstallProgressFn pro_fn, WasCancelledFn cancel_fn)
{
    int result = 0;
    json j;
    std::string err_msg;

    // get country_code
    AppConfig* app_config = wxGetApp().app_config;
    if (!app_config) {
        j["result"] = "failed";
        j["error_msg"] = "app_config is nullptr";
        return -1;
    }

    BOOST_LOG_TRIVIAL(info) << "[download_plugin]: enter";
    m_networking_cancel_update = false;
    // get temp path
    fs::path target_file_path = (fs::temp_directory_path() / package_name);
    fs::path tmp_path = target_file_path;
    tmp_path += format(".%1%%2%", get_current_pid(), ".tmp");

    // Determine OS type for plugin download (must be set per-request since global
    // extra headers are no longer initialised on this branch).
#if defined(__WINDOWS__)
    std::string os_type = (is_running_on_arm64() && !use_legacy_network_plugin()) ? "windows_arm" : "windows";
#elif defined(__APPLE__)
    std::string os_type = "macos";
#elif defined(__linux__)
    std::string os_type = "linux";
#else
    std::string os_type = "windows";
#endif

    // get_url
    std::string  url = get_plugin_url(name, app_config->get_country_code());
    std::string download_url;
    Slic3r::Http http_url = Slic3r::Http::get(url);
    BOOST_LOG_TRIVIAL(info) << "[download_plugin]: check the plugin from " << url;
    http_url.timeout_connect(TIMEOUT_CONNECT)
        .timeout_max(TIMEOUT_RESPONSE)
        .header("X-BBL-OS-Type", os_type)
        .on_complete(
        [&download_url](std::string body, unsigned status) {
            try {
                json j = json::parse(body);
                std::string message = j["message"].get<std::string>();

                if (message == "success") {
                    json resource = j.at("resources");
                    if (resource.is_array()) {
                        for (auto iter = resource.begin(); iter != resource.end(); iter++) {
                            Semver version;
                            std::string version_str;
                            std::string url;
                            std::string type;
                            std::string vendor;
                            std::string description;
                            for (auto sub_iter = iter.value().begin(); sub_iter != iter.value().end(); sub_iter++) {
                                if (boost::iequals(sub_iter.key(), "type")) {
                                    type = sub_iter.value();
                                    BOOST_LOG_TRIVIAL(info) << "[download_plugin]: get version of settings's type, " << sub_iter.value();
                                }
                                else if (boost::iequals(sub_iter.key(), "version")) {
                                    version_str = sub_iter.value();
                                    version = *(Semver::parse(version_str));
                                }
                                else if (boost::iequals(sub_iter.key(), "description")) {
                                    description = sub_iter.value();
                                }
                                else if (boost::iequals(sub_iter.key(), "url")) {
                                    url = sub_iter.value();
                                }
                            }
                            BOOST_LOG_TRIVIAL(info) << "[download_plugin 1]: get type " << type << ", version " << version.to_string() << ", url " << url;
                            download_url = url;
                        }
                    }
                }
                else {
                    BOOST_LOG_TRIVIAL(info) << "[download_plugin 1]: get version of plugin failed, body=" << body;
                }
            }
            catch (...) {
                BOOST_LOG_TRIVIAL(error) << "[download_plugin 1]: catch unknown exception";
                ;
            }
        }).on_error(
            [&result, &err_msg](std::string body, std::string error, unsigned int status) {
                BOOST_LOG_TRIVIAL(error) << "[download_plugin 1] on_error: " << error<<", body = " << body;
                err_msg += "[download_plugin 1] on_error: " + error + ", body = " + body;
                result = -1;
        }).perform_sync();

    bool cancel = false;
    if (result < 0) {
        j["result"] = "failed";
        j["error_msg"] = err_msg;
        if (pro_fn) pro_fn(InstallStatusDownloadFailed, 0, cancel);
        return result;
    }


    if (download_url.empty()) {
        BOOST_LOG_TRIVIAL(info) << "[download_plugin 1]: no available plugin found for this app version: " << SLIC3R_VERSION;
        if (pro_fn) pro_fn(InstallStatusDownloadFailed, 0, cancel);
        j["result"] = "failed";
        j["error_msg"] = "[download_plugin 1]: no available plugin found for this app version: " + std::string(SLIC3R_VERSION);
        return -1;
    }
    else if (pro_fn) {
        pro_fn(InstallStatusNormal, 5, cancel);
    }

    if (m_networking_cancel_update || cancel) {
        BOOST_LOG_TRIVIAL(info) << boost::format("[download_plugin 1]: %1%, cancelled by user") % __LINE__;
        j["result"] = "failed";
        j["error_msg"] = (boost::format("[download_plugin 1]: %1%, cancelled by user") % __LINE__).str();
        return -1;
    }
    BOOST_LOG_TRIVIAL(info) << "[download_plugin] get_url = " << download_url;

    // download
    Slic3r::Http http = Slic3r::Http::get(download_url);
    int reported_percent = 0;
    http.header("X-BBL-OS-Type", os_type)
        .on_progress(
        [this, &pro_fn, cancel_fn, &result, &reported_percent, &err_msg](Slic3r::Http::Progress progress, bool& cancel) {
            int percent = 0;
            if (progress.dltotal != 0)
                percent = progress.dlnow * 50 / progress.dltotal;
            bool was_cancel = false;
            if (pro_fn && ((percent - reported_percent) >= 10)) {
                pro_fn(InstallStatusNormal, percent, was_cancel);
                reported_percent = percent;
                BOOST_LOG_TRIVIAL(info) << "[download_plugin 2] progress: " << reported_percent;
            }
            cancel = m_networking_cancel_update || was_cancel;
            if (cancel_fn)
                if (cancel_fn())
                    cancel = true;

            if (cancel) {
                err_msg += "[download_plugin] cancel";
                result = -1;
            }
        })
        .on_complete([&pro_fn, tmp_path, target_file_path](std::string body, unsigned status) {
            BOOST_LOG_TRIVIAL(info) << "[download_plugin 2] completed";
            bool cancel = false;
            int percent = 0;
            fs::fstream file(tmp_path, std::ios::out | std::ios::binary | std::ios::trunc);
            file.write(body.c_str(), body.size());
            file.close();
            fs::rename(tmp_path, target_file_path);
            if (pro_fn) pro_fn(InstallStatusDownloadCompleted, 80, cancel);
            })
        .on_error([&pro_fn, &result, &err_msg](std::string body, std::string error, unsigned int status) {
            bool cancel = false;
            if (pro_fn) pro_fn(InstallStatusDownloadFailed, 0, cancel);
            BOOST_LOG_TRIVIAL(error) << "[download_plugin 2] on_error: " << error<<", body = " << body;
            err_msg += "[download_plugin 2] on_error: " + error + ", body = " + body;
            result = -1;
        });
    http.perform_sync();

    // No version adoption: the stored identity is the AA.BB.CC series, so install_plugin() names
    // the library after the configured series regardless of which build the series-keyed endpoint
    // served (02.08.01.53). The series config never diverges from the file name, so there is
    // nothing to adopt.
    j["result"] = result < 0 ? "failed" : "success";
    j["error_msg"] = err_msg;
    return result;
}

int GUI_App::install_plugin(std::string name, std::string package_name, InstallProgressFn pro_fn, WasCancelledFn cancel_fn)
{
    bool cancel = false;
    std::string target_file_path = (fs::temp_directory_path() / package_name).string();

    BOOST_LOG_TRIVIAL(info) << "[install_plugin] enter";
    // get plugin folder
    std::string data_dir_str = data_dir();
    boost::filesystem::path data_dir_path(data_dir_str);
    auto plugin_folder = data_dir_path / name;
    //auto plugin_folder = boost::filesystem::path(wxStandardPaths::Get().GetUserDataDir().ToUTF8().data()) / "plugins";
    auto backup_folder = plugin_folder/"backup";
    if (!boost::filesystem::exists(plugin_folder)) {
        BOOST_LOG_TRIVIAL(info) << "[install_plugin] will create directory "<<plugin_folder.string();
        boost::filesystem::create_directory(plugin_folder);
    }
    if (!boost::filesystem::exists(backup_folder)) {
        BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << boost::format(", will create directory %1%")%backup_folder.string();
        boost::filesystem::create_directory(backup_folder);
    }

    if (m_networking_cancel_update) {
        BOOST_LOG_TRIVIAL(info) << boost::format("[install_plugin]: %1%, cancelled by user")%__LINE__;
        return -1;
    }
    if (pro_fn) {
        pro_fn(InstallStatusNormal, 50, cancel);
    }
    // unzip
    mz_zip_archive archive;
    mz_zip_zero_struct(&archive);
    if (!open_zip_reader(&archive, target_file_path)) {
        BOOST_LOG_TRIVIAL(error) << boost::format("[install_plugin]: %1%, open zip file failed")%__LINE__;
        if (pro_fn) pro_fn(InstallStatusDownloadFailed, 0, cancel);
        return InstallStatusUnzipFailed;
    }

    boost::filesystem::path legacy_lib_path, legacy_lib_backup;
    bool had_existing_legacy = false;
    if (name == "plugins") {
#if defined(_MSC_VER) || defined(_WIN32)
        legacy_lib_path = plugin_folder / (std::string(BAMBU_NETWORK_LIBRARY) + ".dll");
#elif defined(__WXMAC__)
        legacy_lib_path = plugin_folder / (std::string("lib") + std::string(BAMBU_NETWORK_LIBRARY) + ".dylib");
#else
        legacy_lib_path = plugin_folder / (std::string("lib") + std::string(BAMBU_NETWORK_LIBRARY) + ".so");
#endif
        legacy_lib_backup = legacy_lib_path;
        legacy_lib_backup += ".backup";

        if (boost::filesystem::exists(legacy_lib_path)) {
            had_existing_legacy = true;
            boost::system::error_code ec;
            boost::filesystem::rename(legacy_lib_path, legacy_lib_backup, ec);
            if (ec) {
                BOOST_LOG_TRIVIAL(warning) << "[install_plugin] failed to backup existing legacy library: " << ec.message();
                had_existing_legacy = false;
            } else {
                BOOST_LOG_TRIVIAL(info) << "[install_plugin] backed up existing legacy library";
            }
        }
    }

    mz_uint num_entries = mz_zip_reader_get_num_files(&archive);
    mz_zip_archive_file_stat stat;
    BOOST_LOG_TRIVIAL(error) << boost::format("[install_plugin]: %1%, got %2% files")%__LINE__ %num_entries;
    for (mz_uint i = 0; i < num_entries; i++) {
        if (m_networking_cancel_update || cancel) {
            BOOST_LOG_TRIVIAL(info) << boost::format("[install_plugin]: %1%, cancelled by user")%__LINE__;
            return -1;
        }
        if (mz_zip_reader_file_stat(&archive, i, &stat)) {
            if (stat.m_uncomp_size > 0) {
                std::string dest_file;
                if (stat.m_is_utf8) {
                    dest_file = stat.m_filename;
                }
                else {
                    std::string extra(1024, 0);
                    size_t n = mz_zip_reader_get_extra(&archive, stat.m_file_index, extra.data(), extra.size());
                    dest_file = decode(extra.substr(0, n), stat.m_filename);
                }
                if (!is_path_within_root(dest_file, plugin_folder)) {
                    BOOST_LOG_TRIVIAL(error) << "[install_plugin] entry " << dest_file << " resolves outside " << plugin_folder.string();
                    close_zip_reader(&archive);
                    if (pro_fn) { pro_fn(InstallStatusUnzipFailed, 0, cancel); }
                    return InstallStatusUnzipFailed;
                }
                auto dest_path = plugin_folder / dest_file;
                std::string dest_zip_file = encode_path(dest_path.string().c_str());
#ifndef WIN32
                // Validate a symlink's target before anything at the destination is replaced.
                const bool is_link = S_ISLNK(stat.m_external_attr >> 16);
                std::string link;
                if (is_link) {
                    link.assign(stat.m_uncomp_size, 0);
                    if (!mz_zip_reader_extract_to_mem(&archive, stat.m_file_index, link.data(), stat.m_uncomp_size, 0) ||
                        !is_symlink_target_within_root(dest_file, link, plugin_folder)) {
                        BOOST_LOG_TRIVIAL(error) << "[install_plugin] link " << dest_file << " -> " << link << " is unreadable or resolves outside " << plugin_folder.string();
                        close_zip_reader(&archive);
                        if (pro_fn) { pro_fn(InstallStatusUnzipFailed, 0, cancel); }
                        return InstallStatusUnzipFailed;
                    }
                }
#endif
                try {
                    boost::filesystem::create_directories(dest_path.parent_path());
                    // symlink_status so that an existing symlink, dangling or not, is replaced rather than written through.
                    if (fs::exists(fs::symlink_status(dest_path))) {
                        boost::system::error_code ec;
                        fs::remove(dest_path, ec);
                        if (ec) {
                            // On Windows a currently-loaded DLL (e.g. BambuSource.dll, or the
                            // networking library in legacy mode) cannot be deleted or overwritten
                            // in place, which failed the whole install with "The plug-in file may
                            // be in use" (issue #14373). It CAN however be renamed aside: the
                            // running module keeps mapping the renamed file while we write the new
                            // one. The stale ".old" copy is cleared on the next install/launch.
                            boost::filesystem::path aside = dest_path;
                            aside += ".old";
                            boost::system::error_code ec2;
                            fs::remove(aside, ec2);
                            fs::rename(dest_path, aside, ec2);
                            if (ec2) {
                                close_zip_reader(&archive);
                                BOOST_LOG_TRIVIAL(error) << "[install_plugin] cannot replace in-use file "
                                                         << dest_path.string() << ": " << ec2.message();
                                if (pro_fn) { pro_fn(InstallStatusUnzipFailed, 0, cancel); }
                                return InstallStatusUnzipFailed;
                            }
                            BOOST_LOG_TRIVIAL(warning) << "[install_plugin] " << dest_path.filename().string()
                                                       << " was in use, renamed aside to .old";
                        }
                    }
                    mz_bool res = 0;
#ifndef WIN32
                    if (is_link) {
                        res = 1;
                        try {
                            boost::filesystem::create_symlink(link, dest_path);
                        } catch (const std::exception &e) {
                            BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << " create_symlink:" << e.what();
                        }
                    } else {
#endif
                        res = mz_zip_reader_extract_to_file(&archive, stat.m_file_index, dest_zip_file.c_str(), 0);
#ifndef WIN32
                    }
#endif
                    BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << boost::format(", extract  %1% from plugin zip %2%\n") % dest_file % stat.m_filename;
                    if (res == 0) {
#ifdef WIN32
                        std::wstring new_dest_zip_file = boost::locale::conv::utf_to_utf<wchar_t>(dest_path.generic_string());
                        res                            = mz_zip_reader_extract_to_file_w(&archive, stat.m_file_index, new_dest_zip_file.c_str(), 0);
#endif
                        if (res == 0) {
                            mz_zip_error zip_error = mz_zip_get_last_error(&archive);
                            BOOST_LOG_TRIVIAL(error) << "[install_plugin]Archive read error:" << mz_zip_get_error_string(zip_error) << std::endl;
                            close_zip_reader(&archive);
                            if (pro_fn) { pro_fn(InstallStatusUnzipFailed, 0, cancel); }
                            return InstallStatusUnzipFailed;
                        }
                    }
                }
                catch (const std::exception& e)
                {
                    // ensure the zip archive is closed and rethrow the exception
                    close_zip_reader(&archive);
                    BOOST_LOG_TRIVIAL(error) << "[install_plugin]Archive read exception:"<<e.what();
                    if (pro_fn) {
                        pro_fn(InstallStatusUnzipFailed, 0, cancel);
                    }
                    return InstallStatusUnzipFailed;
                }
            }
        }
        else {
            BOOST_LOG_TRIVIAL(error) << boost::format("[install_plugin]: %1%, mz_zip_reader_file_stat for file %2% failed")%__LINE__%i;
        }
    }

    close_zip_reader(&archive);

    if (name == "plugins") {
        std::string config_version = app_config->get_network_plugin_version();
        if (config_version.empty()) {
            config_version = get_latest_network_version();
            BOOST_LOG_TRIVIAL(info) << "[install_plugin] config_version was empty, using latest: " << config_version;
            app_config->set_network_plugin_version(config_version);
            GUI::wxGetApp().CallAfter([this] {
                if (app_config)
                    app_config->save();
            });
        }
        if (!config_version.empty() && boost::filesystem::exists(legacy_lib_path)) {
#if defined(_MSC_VER) || defined(_WIN32)
            auto versioned_lib = plugin_folder / (std::string(BAMBU_NETWORK_LIBRARY) + "_" + config_version + ".dll");
#elif defined(__WXMAC__)
            auto versioned_lib = plugin_folder / (std::string("lib") + std::string(BAMBU_NETWORK_LIBRARY) + "_" + config_version + ".dylib");
#else
            auto versioned_lib = plugin_folder / (std::string("lib") + std::string(BAMBU_NETWORK_LIBRARY) + "_" + config_version + ".so");
#endif
            BOOST_LOG_TRIVIAL(info) << "[install_plugin] renaming newly extracted " << legacy_lib_path.string() << " to " << versioned_lib.string();
            boost::system::error_code ec;
            if (boost::filesystem::exists(versioned_lib)) {
                boost::filesystem::remove(versioned_lib, ec);
            }
            boost::filesystem::rename(legacy_lib_path, versioned_lib, ec);
            if (ec) {
                BOOST_LOG_TRIVIAL(error) << "[install_plugin] failed to rename to versioned: " << ec.message();
            }
        }

        if (had_existing_legacy && boost::filesystem::exists(legacy_lib_backup)) {
            BOOST_LOG_TRIVIAL(info) << "[install_plugin] restoring backed up legacy library";
            boost::system::error_code ec;
            boost::filesystem::rename(legacy_lib_backup, legacy_lib_path, ec);
            if (ec) {
                BOOST_LOG_TRIVIAL(warning) << "[install_plugin] failed to restore legacy library backup: " << ec.message();
            }
        }
    }

    {
        fs::path dir_path(plugin_folder);
        if (fs::exists(dir_path) && fs::is_directory(dir_path)) {
            int file_count = 0, file_index = 0;
            for (fs::directory_iterator it(dir_path); it != fs::directory_iterator(); ++it) {
                if (fs::is_regular_file(it->status())) { ++file_count; }
            }
            for (fs::directory_iterator it(dir_path); it != fs::directory_iterator(); ++it) {
                BOOST_LOG_TRIVIAL(info) << " current path:" << it->path().string();
                if (it->path().string() == backup_folder) {
                    continue;
                }
                auto dest_path = backup_folder.string() + "/" + it->path().filename().string();
                if (fs::is_regular_file(it->status())) {
                    BOOST_LOG_TRIVIAL(info) << " copy file:" << it->path().string() << "," << it->path().filename();
                    try {
                        if (pro_fn) { pro_fn(InstallStatusNormal, 50 + file_index / file_count, cancel); }
                        file_index++;
                        if (fs::exists(dest_path)) { fs::remove(dest_path); }
                        std::string    error_message;
                        CopyFileResult cfr = copy_file(it->path().string(), dest_path, error_message, false);
                        if (cfr != CopyFileResult::SUCCESS) { BOOST_LOG_TRIVIAL(error) << "Copying to backup failed(" << cfr << "): " << error_message; }
                    } catch (const std::exception &e) {
                        BOOST_LOG_TRIVIAL(error) << "Copying to backup failed: " << e.what();
                    }
                } else {
                    BOOST_LOG_TRIVIAL(info) << " copy framework:" << it->path().string() << "," << it->path().filename();
                    copy_framework(it->path().string(), dest_path);
                }
            }
        }
    }


    if (pro_fn)
        pro_fn(InstallStatusInstallCompleted, 100, cancel);
    if (name == "plugins")
        app_config->set_bool("installed_networking", true);
    BOOST_LOG_TRIVIAL(info) << "[install_plugin] success";
    return 0;
}

void GUI_App::restart_networking()
{
    BOOST_LOG_TRIVIAL(info) << __FUNCTION__<< boost::format(" enter, mainframe %1%")%mainframe;
    on_init_network(true);
    StaticBambuLib::reset();
    if(m_agent) {
        init_networking_callbacks();
        m_agent->set_on_ssdp_msg_fn(
            [this](std::string json_str) {
                if (!is_closing() && m_device_manager)
                    m_device_manager->on_machine_alive(json_str);
            }
        );
        m_agent->set_on_http_error_fn([this](CloudEvent event, unsigned int status, std::string body) {
            this->handle_http_error(status, body, event.provider);
        });
        // on_init_network() rebuilt m_agent with a null printer agent, so calling
        // m_agent->start_discovery() directly would no-op (NetworkAgent::start_discovery
        // returns false when m_printer_agent is null). Re-establish the printer agent for the
        // active preset first - switch_printer_agent() installs it and then starts discovery,
        // mirroring startup - otherwise LAN discovery stays dead after a plugin hot reload
        // until the user next changes a preset/tab.
        switch_printer_agent();
        if (mainframe)
            mainframe->refresh_plugin_tips();
        if (plater_)
            plater_->get_notification_manager()->bbl_close_plugin_install_notification();

        if (m_agent->is_user_login()) {
            remove_user_presets();
            enable_user_preset_folder(true);
            preset_bundle->load_user_presets(m_agent->get_user_id(), ForwardCompatibilitySubstitutionRule::Enable);
            mainframe->update_side_preset_ui();
        }

        if (app_config->get("sync_user_preset") == "true") {
            start_sync_user_preset();
        }
        // if (mainframe && this->app_config->get("staff_pick_switch") == "true") {
        //     if (mainframe->m_webview) { mainframe->m_webview->SendDesignStaffpick(has_model_mall()); }
        // }
    }
    BOOST_LOG_TRIVIAL(info) << __FUNCTION__<< boost::format(" exit, m_agent=%1%")%m_agent;
}

// Network plugin hot reload timeout constants (in milliseconds)
namespace {
    constexpr int CALLBACK_DRAIN_TIMEOUT_MS   = 200;  // Time to drain pending CallAfter callbacks
    constexpr int NETWORK_IDLE_TIMEOUT_MS     = 500;  // Max wait for network operations to complete
    constexpr int FINAL_DRAIN_TIMEOUT_MS      = 100;  // Final event processing before destruction
    constexpr int POLL_INTERVAL_MS            = 50;   // Polling interval for state checks
    constexpr int MAX_YIELD_ITERATIONS        = 20;   // Maximum wxYield calls per drain cycle

    // The Orca agent's health check reports into GUI_App from a worker thread, and the agent can
    // outlive GUI_App's use of it (the plugin service keeps a reference), so stop the check before
    // the agent is deleted or replaced. The cast is null when no Orca agent is attached.
    void stop_orca_health_check(NetworkAgent* agent)
    {
        if (!agent)
            return;
        if (auto orca_agent = std::dynamic_pointer_cast<OrcaCloudServiceAgent>(agent->get_cloud_agent()))
            orca_agent->stop_health_check();
    }
}

// Process pending wx events with bounded iteration count
void GUI_App::drain_pending_events(int timeout_ms)
{
    const auto deadline = std::chrono::steady_clock::now() +
                          std::chrono::milliseconds(timeout_ms);
    int yield_count = 0;

    while (std::chrono::steady_clock::now() < deadline) {
        // Process pending events
        if (wxTheApp) {
            wxTheApp->ProcessPendingEvents();
        }

        // Bounded wxYield to prevent infinite loops
        if (yield_count < MAX_YIELD_ITERATIONS) {
            wxYield();
            ++yield_count;
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(POLL_INTERVAL_MS));
    }
}

// Wait for network operations to complete with state verification
bool GUI_App::wait_for_network_idle(int timeout_ms)
{
    const auto deadline = std::chrono::steady_clock::now() +
                          std::chrono::milliseconds(timeout_ms);

    while (std::chrono::steady_clock::now() < deadline) {
        if (!m_agent) {
            return true;  // Agent already gone
        }

        // Verify all operations completed
        bool server_disconnected = !m_agent->is_server_connected();

        if (server_disconnected) {
            BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << ": network is idle";
            return true;
        }

        // Process events while waiting
        if (wxTheApp) {
            wxTheApp->ProcessPendingEvents();
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(POLL_INTERVAL_MS));
    }

    BOOST_LOG_TRIVIAL(warning) << __FUNCTION__ << ": timeout after " << timeout_ms
                                << "ms, server_connected=" << (m_agent ? m_agent->is_server_connected() : false);
    return false;
}

void GUI_App::migrate_network_plugin_config()
{
    if (!app_config)
        return;

    const std::string cfg = app_config->get_network_plugin_version();
    if (!is_series_managed_version(cfg) || !is_supported_network_version(cfg))
        return; // empty / legacy / custom-named / unsupported old series -> nothing to migrate here
                // (an unsupported old config is handled by the fallback in on_init_network)

    const std::string series = network_plugin_series(cfg);
    if (cfg != series) {
        app_config->set_network_plugin_version(series);
        app_config->save();
        BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << ": network_plugin_version " << cfg << " -> " << series;
    }

    // Consolidate the on-disk files onto the series name. Runs at startup before the plug-in is
    // loaded, so the rename is safe even on Windows (nothing holds the file open yet). If it is
    // skipped or fails, resolve_library_path() still loads the specific build for this series.
    std::string newest;
    for (const auto& v : BBLNetworkPlugin::scan_plugin_versions())
        if (is_series_managed_version(v) && network_plugin_series(v) == series && (newest.empty() || v > newest))
            newest = v;
    if (newest.empty())
        return;

    boost::system::error_code ec;
    const boost::filesystem::path series_path(BBLNetworkPlugin::get_versioned_library_path(series));
    if (newest != series) {
        // Make the newest same-series build the series file. Safe here (pre-load); if the rename
        // fails, resolve_library_path() still loads the specific build for this series.
        boost::filesystem::remove(series_path, ec);
        boost::filesystem::rename(BBLNetworkPlugin::get_versioned_library_path(newest), series_path, ec);
        if (ec)
            BOOST_LOG_TRIVIAL(warning) << __FUNCTION__ << ": rename " << newest << " -> " << series
                                       << " failed (" << ec.message() << "), loader will resolve it";
    }

    // Tidy strictly-older same-series managed builds (best-effort; never touch custom/legacy).
    for (const auto& v : BBLNetworkPlugin::scan_plugin_versions()) {
        if (v == series || !is_series_managed_version(v) || network_plugin_series(v) != series)
            continue;
        boost::filesystem::remove(BBLNetworkPlugin::get_versioned_library_path(v), ec);
    }
}

bool GUI_App::hot_reload_network_plugin()
{
    BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << ": starting hot reload";

    wxBusyCursor busy;
    wxBusyInfo info(_L("Reloading network plug-in..."), mainframe);
    wxYield();
    wxWindowDisabler disabler;

    if (mainframe) {
        wxString current_tab = mainframe->m_tabpanel->GetSelectedPageName();
        if (current_tab == TAB_ID_MONITOR) {
            BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << ": navigating away from Monitor tab before unload";
            mainframe->m_tabpanel->SelectPageByName(TAB_ID_PREPARE);
        }
    }

    BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << ": stopping sync thread before unload";
    if (m_user_sync_token) {
        m_user_sync_token.reset();
    }
    if (m_sync_update_thread.joinable()) {
        BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << ": waiting for sync thread to finish";
        m_sync_update_thread.join();
        BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << ": sync thread finished";
    }

    if (m_agent) {
        // Stop the health check first: a result it posts after the Phase 2 drain would run while
        // m_agent is null or replaced.
        stop_orca_health_check(m_agent);

        // Phase 1: Clear all callbacks (stops new invocations)
        BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << ": Phase 1 - clearing callbacks";
        m_agent->set_on_ssdp_msg_fn(nullptr);
        m_agent->set_on_printer_connected_fn(nullptr);
        m_agent->set_on_server_connected_fn(nullptr);
        m_agent->set_on_http_error_fn(nullptr);
        m_agent->set_on_subscribe_failure_fn(nullptr);
        m_agent->set_on_message_fn(nullptr);
        m_agent->set_on_user_message_fn(nullptr);
        m_agent->set_on_local_connect_fn(nullptr);
        m_agent->set_on_local_message_fn(nullptr);
        m_agent->set_queue_on_main_fn(nullptr);

        // Phase 2: Drain pending CallAfter callbacks (bounded)
        BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << ": Phase 2 - draining callbacks";
        drain_pending_events(CALLBACK_DRAIN_TIMEOUT_MS);

        // Phase 3: Stop operations and verify return values
        BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << ": Phase 3 - stopping operations";
        bool discovery_stopped = m_agent->start_discovery(false, false);
        int disconnect_result = m_agent->disconnect_printer();
        BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << ": discovery_stopped=" << discovery_stopped
                                << ", disconnect_result=" << disconnect_result;

        // Phase 4: Wait for idle with state verification
        BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << ": Phase 4 - waiting for idle";
        bool became_idle = wait_for_network_idle(NETWORK_IDLE_TIMEOUT_MS);
        if (!became_idle) {
            BOOST_LOG_TRIVIAL(warning) << __FUNCTION__ << ": proceeding despite timeout";
        }

        // Phase 5: Final bounded drain before destruction
        drain_pending_events(FINAL_DRAIN_TIMEOUT_MS);

        // Phase 6: Destroy agent
        BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << ": Phase 6 - destroying agent";
        delete m_agent;
        m_agent = nullptr;
    }

    // Phase 7: Unload module
    if (Slic3r::NetworkAgent::is_network_module_loaded()) {
        BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << ": Phase 7 - unloading module";
        drain_pending_events(FINAL_DRAIN_TIMEOUT_MS);
        int unload_result = Slic3r::NetworkAgent::unload_network_module();
        BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << ": unload_result=" << unload_result;
    }

    BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << ": calling restart_networking";
    restart_networking();
    BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << ": restart_networking returned";

    std::string loaded_version = Slic3r::NetworkAgent::get_version();
    bool success = m_agent != nullptr && !loaded_version.empty() && loaded_version != "00.00.00.00";
    bool user_logged_in = m_agent && m_agent->is_user_login();
    BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << ": after restart_networking, is_user_login = " << user_logged_in
                            << ", m_agent = " << (m_agent ? "valid" : "null")
                            << ", version = " << loaded_version;

    if (success && m_agent && m_device_manager && !app_config->get_stealth_mode()) {
        BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << ": connecting to cloud server";
        m_agent->connect_server();
        BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << ": re-subscribing to cloud printers";
        m_device_manager->add_user_subscribe();
    }

    if (MonitorPanel* monitor = MonitorPanel::if_built()) {
        monitor->update_network_version_footer();
        monitor->set_default();
        BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << ": reset monitor panel";
    }

    BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << ": hot reload " << (success ? "successful" : "failed");
    return success;
}

std::string GUI_App::get_latest_network_version() const
{
    return Slic3r::get_latest_network_version();
}

bool GUI_App::has_network_update_available() const
{
    std::string current = Slic3r::NetworkAgent::get_version();
    std::string latest = get_latest_network_version();

    if (current.empty() || current == "00.00.00.00")
        return false;

    return current.substr(0, 8) != latest.substr(0, 8);
}

void GUI_App::show_network_plugin_download_dialog(bool is_update)
{
    auto load_error = Slic3r::NetworkAgent::get_load_error();

    NetworkPluginDownloadDialog::Mode mode;
    if (load_error.has_error) {
        mode = NetworkPluginDownloadDialog::Mode::CorruptedPlugin;
    } else if (is_update) {
        mode = NetworkPluginDownloadDialog::Mode::UpdateAvailable;
    } else {
        mode = NetworkPluginDownloadDialog::Mode::MissingPlugin;
    }

    std::string current_version = Slic3r::NetworkAgent::get_version();

    NetworkPluginDownloadDialog dlg(mainframe, mode, current_version,
        load_error.message, load_error.technical_details);

    int result = dlg.ShowModal();

    switch (result) {
    case NetworkPluginDownloadDialog::RESULT_DOWNLOAD:
        {
            std::string selected = dlg.get_selected_version();
            app_config->set_network_plugin_version(selected);
            app_config->save();

            DownloadProgressDialog download_dlg(_L("Downloading Network Plug-in"));
            download_dlg.ShowModal();
        }
        break;

    case NetworkPluginDownloadDialog::RESULT_REMIND_LATER:
        app_config->set_remind_network_update_later(true);
        app_config->save();
        break;

    case NetworkPluginDownloadDialog::RESULT_SKIP_VERSION:
        {
            std::string latest = get_latest_network_version();
            app_config->add_skipped_network_version(latest);
            app_config->save();
        }
        break;

    case NetworkPluginDownloadDialog::RESULT_DONT_ASK:
        app_config->set_network_update_prompt_disabled(true);
        app_config->save();
        break;

    case NetworkPluginDownloadDialog::RESULT_SKIP:
    default:
        break;
    }
}

void GUI_App::remove_old_networking_plugins()
{
    std::string data_dir_str = data_dir();
    boost::filesystem::path data_dir_path(data_dir_str);
    auto plugin_folder = data_dir_path / "plugins";
    //auto plugin_folder = boost::filesystem::path(wxStandardPaths::Get().GetUserDataDir().ToUTF8().data()) / "plugins";
    if (boost::filesystem::exists(plugin_folder)) {
        BOOST_LOG_TRIVIAL(info) << "[remove_old_networking_plugins] remove the directory "<<plugin_folder.string();
        try {
            fs::remove_all(plugin_folder);
        } catch (...) {
            BOOST_LOG_TRIVIAL(error) << "Failed  removing the plugins directory " << plugin_folder.string();
        }
    }
}

int GUI_App::updating_bambu_networking()
{
    DownloadProgressDialog dlg(_L("Downloading Bambu Network Plug-in"));
    dlg.ShowModal();
    return 0;
}

bool GUI_App::check_networking_version()
{
    std::string network_ver = Slic3r::NetworkAgent::get_version();
    if (!network_ver.empty()) {
        BOOST_LOG_TRIVIAL(info) << "get_network_agent_version=" << network_ver;
    }

    std::string studio_ver;
    if (use_legacy_network_plugin()) {
        studio_ver = BAMBU_NETWORK_AGENT_VERSION_LEGACY;
    } else if (app_config) {
        std::string user_version = app_config->get_network_plugin_version();
        studio_ver = user_version.empty() ? get_latest_network_version() : user_version;
    } else {
        studio_ver = get_latest_network_version();
    }

    BOOST_LOG_TRIVIAL(info) << "check_networking_version: network_ver=" << network_ver << ", expected=" << studio_ver;

    // A configured version outside the whitelisted series must never pass as compatible,
    // even if it matches the loaded library - its ABI does not match this build.
    if (!use_legacy_network_plugin() && !is_supported_network_version(studio_ver)) {
        m_networking_compatible = false;
        return false;
    }

    if (network_ver.length() >= 8 && studio_ver.length() >= 8) {
        if (network_ver.substr(0,8) == studio_ver.substr(0,8)) {
            m_networking_compatible = true;
            return true;
        }
    }

    m_networking_compatible = false;
    return false;
}

bool GUI_App::use_legacy_network_plugin() const
{
    return app_config && BBLNetworkPlugin::is_legacy_version(app_config->get_network_plugin_version());
}

bool GUI_App::is_compatibility_version()
{
    BOOST_LOG_TRIVIAL(info) << __FUNCTION__<< boost::format(": m_networking_compatible=%1%")%m_networking_compatible;
    return m_networking_compatible;
}

void GUI_App::cancel_networking_install()
{
    m_networking_cancel_update = true;
    BOOST_LOG_TRIVIAL(info) << __FUNCTION__<< boost::format(": plugin install cancelled!");
}

void GUI_App::init_networking_callbacks()
{
    BOOST_LOG_TRIVIAL(info) << __FUNCTION__<< boost::format(": enter, m_agent=%1%")%m_agent;
    if (m_agent) {
        //set callbacks
        m_agent->set_server_callback([](std::string url, int status) {
            BOOST_LOG_TRIVIAL(warning) << __FUNCTION__ << boost::format(": server_callback, url=%1%, status=%2%") % url % status;
            //CallAfter([this]() {
            //    if (!m_server_error_dialog) {
            //        /*m_server_error_dialog->EndModal(wxCLOSE);
            //        m_server_error_dialog->Destroy();
            //        m_server_error_dialog = nullptr;*/
            //        m_server_error_dialog = new NetworkErrorDialog(mainframe);
            //    }
            //
            //    if(plater()->get_select_machine_dialog() && plater()->get_select_machine_dialog()->IsShown()){
            //        return;
            //    }
            //
            //    if (m_server_error_dialog->m_show_again) {
            //        return;
            //    }
            //
            //    if (m_server_error_dialog->IsShown()) {
            //        return;
            //    }
            //
            //    m_server_error_dialog->ShowModal();
            //});
        });


        m_agent->set_on_server_connected_fn([this](CloudEvent event, int return_code, int reason_code) {
            if (is_closing()) {
                return;
            }
            if (return_code == 5) {
                GUI::wxGetApp().CallAfter([this, provider = event.provider] {
                    BOOST_LOG_TRIVIAL(info) << "logout: login expired";
                    // Involuntary: the desktop lost its session on its own. Leave the webview's
                    // own session alone (guide §8).
                    this->request_user_logout(provider, /*user_initiated=*/false);
                    MessageDialog msg_dlg(nullptr, _L("Login information expired. Please login again."), "", wxAPPLY | wxOK);
                    if (msg_dlg.ShowModal() == wxOK) {
                        return;
                    }
                });
                return;
            }
            GUI::wxGetApp().CallAfter([this, provider = event.provider] {
                if (is_closing())
                    return;
                BOOST_LOG_TRIVIAL(trace) << "static: server connected";
                if (provider != this->get_printer_cloud_provider()) {
                    return;
                }
                m_agent->set_user_selected_machine(m_agent->get_user_selected_machine());
                if (this->is_enable_multi_machine()) {
                    auto evt = new wxCommandEvent(EVT_UPDATE_MACHINE_LIST);
                    wxQueueEvent(this, evt);
                }
                m_agent->set_user_selected_machine(m_agent->get_user_selected_machine());
                if (m_agent->is_user_login(provider)) {

                    /*disconnect lan*/
                    DeviceManager* dev = this->getDeviceManager();
                    if (!dev) return;

                    MachineObject *obj = dev->get_selected_machine();
                    if (!obj) return;

                    /* resubscribe the cache dev list */
                    if (this->is_enable_multi_machine()) {

                        if (!dev->subscribe_list_cache.empty()) {
                            dev->subscribe_device_list(dev->subscribe_list_cache);
                        }
                    }
                }
            });
        });

        m_agent->set_on_printer_connected_fn([this](std::string dev_id) {
            if (is_closing()) {
                return;
            }
            GUI::wxGetApp().CallAfter([this, dev_id] {
                if (is_closing())
                    return;
                bool tunnel = boost::algorithm::starts_with(dev_id, "tunnel/");
                /* request_pushing */
                MachineObject* obj = m_device_manager->get_my_machine(tunnel ? dev_id.substr(7) : dev_id);
                if (obj) {
                    obj->is_tunnel_mqtt = tunnel;
                    obj->command_request_push_all(true);
                    obj->command_get_version();
                    obj->command_get_access_code();
                    if (m_agent)
                        m_agent->install_device_cert(obj->get_dev_id(), obj->is_lan_mode_printer());

                    obj->set_online_state(true);
                }
                });
            });

        m_agent->set_get_country_code_fn([this]() {
            if (app_config)
                return app_config->get_country_code();
            return std::string();
            }
        );

        m_agent->set_on_subscribe_failure_fn([this](std::string dev_id) {
            CallAfter([this, dev_id] {
                on_start_subscribe_again(dev_id);
            });
        });

        m_agent->set_on_local_connect_fn(
            [this](int state, std::string dev_id, std::string msg) {
                if (is_closing()) {
                    return;
                }
                CallAfter([this, state, dev_id, msg] {
                    if (is_closing()) {
                        return;
                    }
                    // Orca: ends the connect a selection started; with the selection logs this shows
                    // whether a later selection landed while that connect was in flight.
                    BOOST_LOG_TRIVIAL(info) << "local connect result: dev_id=" << dev_id << ", state=" << state
                                            << ", msg=" << msg;
                    /* request_pushing */
                    MachineObject* obj = m_device_manager->get_my_machine(dev_id);
                    wxCommandEvent event(EVT_CONNECT_LAN_MODE_PRINT);

                    if (obj) {

                        if (obj->is_lan_mode_printer()) {
                            if (state == ConnectStatus::ConnectStatusOk) {
                                obj->command_request_push_all(true);
                                obj->command_get_version();
                                event.SetInt(0);
                                event.SetString(obj->get_dev_id());

                                obj->set_online_state(true);
                            } else if (state == ConnectStatus::ConnectStatusFailed) {
                                // Orca: only update status if same device id
                                if (m_device_manager->selected_machine != dev_id) return;

                                m_device_manager->set_selected_machine("");
                                wxString text;
                                if (msg == "5") {
                                    obj->set_access_code("");
                                    text = wxString::Format(_L("Incorrect password"));
                                    wxGetApp().show_dialog(text);
                                } else if (msg == "-1") {
                                    text = wxString::Format(_L("Connect %s failed! [SN:%s, code=%s]"), from_u8(obj->get_dev_name()), obj->get_dev_id(), msg);
                                    text += L"\n\u2022 " + _L("Check that the printer is on the same network as this computer and that its IP address is correct.");
                                    text += L"\n\u2022 " + _L("If the connection still fails, try a different network plug-in version in Preferences.");
                                    text += L"\n\u2022 " + _L("A missing or damaged TLS/CA certificate in 'printer.cer' can also cause this error.");
                                    wxGetApp().show_dialog(text);
                                } else {
                                    text = wxString::Format(_L("Connect %s failed! [SN:%s, code=%s]"), from_u8(obj->get_dev_name()), obj->get_dev_id(), msg);
                                    wxGetApp().show_dialog(text);
                                }
                                event.SetInt(-1);

                                obj->set_online_state(false);
                            } else if (state == ConnectStatus::ConnectStatusLost) {
                                m_device_manager->set_selected_machine("");
                                event.SetInt(-1);
                                BOOST_LOG_TRIVIAL(info) << "set_on_local_connect_fn: state = lost";

                                obj->set_online_state(false);
                            } else {
                                event.SetInt(-1);
                                BOOST_LOG_TRIVIAL(info) << "set_on_local_connect_fn: state = " << state;
                            }

                            obj->set_lan_mode_connection_state(false);
                        }
                        else {
                            if (state == ConnectStatus::ConnectStatusOk) {
                                event.SetInt(1);
                                event.SetString(obj->get_dev_id());
                            }
                            else if(msg == "5") {
                                event.SetInt(5);
                                event.SetString(obj->get_dev_id());
                            }
                            else {
                                event.SetInt(-2);
                                event.SetString(obj->get_dev_id());
                            }
                        }
                    }
                    if (wxGetApp().plater()->get_select_machine_dialog()) {
                        wxPostEvent(wxGetApp().plater()->get_select_machine_dialog(), event);
                    }
                });
            }
        );

        auto message_arrive_fn = [this](std::string dev_id, std::string msg) {
            if (is_closing()) {
                return;
            }
            CallAfter([this, dev_id, msg] {
                if (is_closing())
                    return;

                if (process_network_msg(dev_id, msg)) {
                    return;
                }

                const std::string provider = this->get_printer_cloud_provider();
                if (MachineObject* obj = this->m_device_manager->get_user_machine(dev_id, provider)) {
                    auto sel = this->m_device_manager->get_selected_machine();
                    if (sel && sel->get_dev_id() == dev_id) {
                        obj->parse_json("cloud", msg);
                        GUI::wxGetApp().sidebar().load_ams_list(obj);
                    } else {
                        obj->parse_json("cloud", msg, true);
                    }
                }

                if (GUI::wxGetApp().plater())
                    GUI::wxGetApp().plater()->update_machine_sync_status();
            });
        };

        m_agent->set_on_message_fn(message_arrive_fn);

        auto user_message_arrive_fn = [this](std::string user_id, std::string msg) {
            if (is_closing()) {
                return;
            }
            CallAfter([this, user_id, msg] {
                if (is_closing())
                    return;

                //check user
                if (user_id == m_agent->get_user_id(get_printer_cloud_provider())) {
                    this->m_user_manager->parse_json(msg);
                }

            });
        };

        m_agent->set_on_user_message_fn(user_message_arrive_fn);


        auto lan_message_arrive_fn = [this](std::string dev_id, std::string msg) {
            if (is_closing()) {
                return;
            }
            CallAfter([this, dev_id, msg] {
                if (is_closing())
                    return;

                if (this->process_network_msg(dev_id, msg)) {
                    return;
                }

                if (MachineObject* obj = m_device_manager->get_my_machine(dev_id)) {
                    obj->parse_json("lan", msg);
                    // Orca: skip it if it doesn't support subscription based filament sync
                    if (this->m_device_manager->get_selected_machine() == obj &&
                        m_agent->get_filament_sync_mode() == FilamentSyncMode::subscription) {
                        GUI::wxGetApp().sidebar().load_ams_list(obj);
                    }
                }

                if (GUI::wxGetApp().plater())
                    GUI::wxGetApp().plater()->update_machine_sync_status();
                });
        };
        m_agent->set_on_local_message_fn(lan_message_arrive_fn);
        m_agent->set_queue_on_main_fn([this](std::function<void()> callback) {
            CallAfter(callback);
        });
    }
    BOOST_LOG_TRIVIAL(info) << __FUNCTION__<< boost::format(": exit, m_agent=%1%")%m_agent;
}

GUI_App::~GUI_App()
{
    BOOST_LOG_TRIVIAL(info) << __FUNCTION__<< boost::format(": enter");

    if (m_agent)
        m_agent->set_printer_agent(nullptr);
    NetworkAgentFactory::clear_printer_agent_cache();

    Slic3r::PluginManager::instance().shutdown();
    Slic3r::PythonInterpreter::instance().shutdown();

    if (app_config != nullptr) {
        BOOST_LOG_TRIVIAL(info) << __FUNCTION__<< boost::format(": destroy app_config");
        delete app_config;
    }

    if (preset_bundle != nullptr) {
        BOOST_LOG_TRIVIAL(info) << __FUNCTION__<< boost::format(": destroy preset_bundle");
        delete preset_bundle;
    }

    if (preset_updater != nullptr) {
        BOOST_LOG_TRIVIAL(info) << __FUNCTION__<< boost::format(": destroy preset updater");
        delete preset_updater;
    }

    StaticBambuLib::release();
    BBLNetworkPlugin::shutdown();


    BOOST_LOG_TRIVIAL(info) << __FUNCTION__<< boost::format(": exit");
    shutdown_console_logging();
}

bool GUI_App::is_blocking_printing(MachineObject *obj_)
{
    PresetBundle *preset_bundle = wxGetApp().preset_bundle;
    const std::string source_model = preset_bundle
        ? preset_bundle->printers.get_edited_preset().get_printer_type(preset_bundle)
        : std::string();
    return is_blocking_printing(obj_, source_model);
}

bool GUI_App::is_blocking_printing(MachineObject *obj_, const std::string& source_model)
{
    DeviceManager *dev = getDeviceManager();
    if (!dev) return true;
    if (obj_ == nullptr)
        obj_ = dev->get_selected_machine();
    if (!obj_)
        return false;

    return !DevPrinterConfigUtil::is_printer_model_compatible(source_model, *obj_);
}

// If formatted for github, plaintext with OpenGL extensions enclosed into <details>.
// Otherwise HTML formatted for the system info dialog.
std::string GUI_App::get_gl_info(bool for_github)
{
    return OpenGLManager::get_gl_info().to_string(for_github);
}

wxGLContext* GUI_App::init_glcontext(wxGLCanvas& canvas)
{
    return m_opengl_mgr->init_glcontext(canvas, init_params != nullptr ? init_params->opengl_version : std::make_pair(0, 0),
        init_params != nullptr ? init_params->opengl_compatibility_profile : false, init_params != nullptr ? init_params->opengl_debug : false);
}

bool GUI_App::init_opengl()
{
#ifdef __linux__
    bool status = m_opengl_mgr->init_gl();
    if (status)
        m_opengl_initialized = true;
    return status;
#else
    return m_opengl_mgr->init_gl();
#endif
}

// gets path to PrusaSlicer.ini, returns semver from first line comment
static boost::optional<Semver> parse_semver_from_ini(std::string path)
{
    std::ifstream stream(path);
    std::stringstream buffer;
    buffer << stream.rdbuf();
    std::string body = buffer.str();
    size_t start = body.find("OrcaSlicer ");
    if (start == std::string::npos) {
        start = body.find("OrcaSlicer ");
        if (start == std::string::npos)
            return boost::none;
    }
    body = body.substr(start + 12);
    size_t end = body.find_first_of(" \n");
    if (end < body.size())
        body.resize(end);
    return Semver::parse(body);
}

void GUI_App::init_download_path()
{
    std::string down_path = app_config->get("download_path");

    if (down_path.empty()) {
        std::string user_down_path = wxStandardPaths::Get().GetUserDir(wxStandardPaths::Dir_Downloads).ToUTF8().data();
        app_config->set("download_path", user_down_path);
    }
    else {
        fs::path dp(down_path);
        // ORCA: non-throwing probe; ec is deliberately unread, a download_path that cannot be
        //       probed falls back to the default like a missing one instead of failing startup.
        boost::system::error_code ec;
        if (!fs::exists(dp, ec)) {

            std::string user_down_path = wxStandardPaths::Get().GetUserDir(wxStandardPaths::Dir_Downloads).ToUTF8().data();
            app_config->set("download_path", user_down_path);
        }
    }
}

#if wxUSE_WEBVIEW_EDGE
void GUI_App::init_webview_runtime()
{
    // Check whether the Microsoft WebView2 runtime is already present.
    if (WebView::CheckWebViewRuntime()) {
        BOOST_LOG_TRIVIAL(info) << "WebView2 runtime detected.";
        return;
    }

    BOOST_LOG_TRIVIAL(warning) << "WebView2 runtime not found; prompting user to install.";
    int nRet = wxMessageBox(_L("Orca Slicer requires the Microsoft WebView2 Runtime to operate certain features.\nClick Yes to install it now."),
                            _L("WebView2 Runtime"), wxYES_NO);
    if (nRet != wxYES) {
        BOOST_LOG_TRIVIAL(warning) << "User declined WebView2 runtime installation.";
        return;
    }

    // The bootstrapper auto-detects the device architecture (x64/x86/ARM64) and
    // installs the matching runtime. The install is synchronous, and because this
    // runs before the first WebView is created, a successful install takes effect
    // in this same process without a restart.
    bool installed = WebView::DownloadAndInstallWebViewRuntime();

    // Re-check: the install can still fail (declined UAC elevation, no network,
    // etc.). Without the runtime the setup wizard and other WebView dialogs render
    // blank, so surface an explicit message rather than failing silently.
    if (installed && WebView::CheckWebViewRuntime()) {
        BOOST_LOG_TRIVIAL(info) << "WebView2 runtime installed successfully.";
    } else {
        BOOST_LOG_TRIVIAL(error) << "WebView2 runtime installation failed or still not detected.";
        wxMessageBox(format_wxstr(_L("The Microsoft WebView2 Runtime could not be installed.\n"
                                     "Some features, including the setup wizard, may appear blank until it is installed.\n"
                                     "Please install it manually from %1% and restart Orca Slicer."),
                                  "https://developer.microsoft.com/microsoft-edge/webview2/"),
                     _L("WebView2 Runtime"), wxOK | wxICON_WARNING);
    }
}
#endif

void GUI_App::init_app_config()
{
	// Profiles for the alpha are stored into the PrusaSlicer-alpha directory to not mix with the current release.
    SetAppName(SLIC3R_APP_KEY);
//	SetAppName(SLIC3R_APP_KEY "-alpha");
//  SetAppName(SLIC3R_APP_KEY "-beta");
//	SetAppDisplayName(SLIC3R_APP_NAME);

	// Set the Slic3r data directory at the Slic3r XS module.
	// Unix: ~/ .Slic3r
	// Windows : "C:\Users\username\AppData\Roaming\Slic3r" or "C:\Documents and Settings\username\Application Data\Slic3r"
	// Mac : "~/Library/Application Support/Slic3r"

    if (data_dir().empty()) {
#ifdef __linux__
        // The same lookup the start-up code performs before GUI_App exists, so both read one file.
        const boost::filesystem::path data_dir_path(default_data_dir());
        migrate_flatpak_legacy_datadir(data_dir_path);
        set_data_dir(data_dir_path.string());
        if (!boost::filesystem::exists(data_dir_path))
            boost::filesystem::create_directory(data_dir_path);
#else
        // Orca: check if data_dir folder exists in application folder use it if it exists
        // Note:wxStandardPaths::Get().GetExecutablePath() return following paths
        // Unix: /usr/local/bin/exename
        // Windows: "C:\Programs\AppFolder\exename.exe"
        // Mac: /Applications/exename.app/Contents/MacOS/exename
        // TODO: have no idea what to do with Linux bundles
        auto _app_folder = boost::filesystem::path(wxStandardPaths::Get().GetExecutablePath().ToUTF8().data()).parent_path();
#ifdef __APPLE__
        // On macOS, the executable is inside the .app bundle.
        _app_folder = _app_folder.parent_path().parent_path().parent_path();
#endif
        boost::filesystem::path app_data_dir_path = _app_folder / "data_dir";
        if (boost::filesystem::exists(app_data_dir_path)) {
            set_data_dir(app_data_dir_path.string());
        }
        else{
            std::string data_dir = wxStandardPaths::Get().GetUserDataDir().ToUTF8().data();
            //BBS create folder if not exists
            boost::filesystem::path data_dir_path(data_dir);
            set_data_dir(data_dir);
            if (!boost::filesystem::exists(data_dir_path)){
                boost::filesystem::create_directory(data_dir_path);
            }
        }
#endif

        // Change current dirtory of application

#ifdef _WIN32
    [[maybe_unused]] auto unused_result = _chdir(encode_path((Slic3r::data_dir() + "/log").c_str()).c_str());
#else
    [[maybe_unused]] auto unused_result = chdir(encode_path((Slic3r::data_dir() + "/log").c_str()).c_str());
#endif

    } else {
        m_datadir_redefined = true;
    }

    // start log here
    std::time_t       t        = std::time(0);
    std::tm *         now_time = std::localtime(&t);
    std::stringstream buf;
    buf << std::put_time(now_time, "debug_%a_%b_%d_%H_%M_%S_");
    buf << get_current_pid() << ".log";
    std::string log_filename = buf.str();
#if !BBL_RELEASE_TO_PUBLIC
    set_log_path_and_level(log_filename, 5);
#else
    set_log_path_and_level(log_filename, 3);
#endif

    BOOST_LOG_TRIVIAL(info) << boost::format("gui mode, Current OrcaSlicer Version %1% build %2%") % SoftFever_VERSION % build_commit_label;

    //BBS: remove GCodeViewer as seperate APP logic
	if (!app_config)
        app_config = new AppConfig();
        //app_config = new AppConfig(is_editor() ? AppConfig::EAppMode::Editor : AppConfig::EAppMode::GCodeViewer);

    m_config_corrupted = false;
	// load settings
	m_app_conf_exists = app_config->exists();
	if (m_app_conf_exists) {
        std::string error = app_config->load();
        if (!error.empty()) {
            // Orca: if the config file is corrupted, we will show a error dialog and create a default config file.
            m_config_corrupted = true;

        }
        // Save orig_version here, so its empty if no app_config existed before this run.
        m_last_config_version = app_config->orig_version();//parse_semver_from_ini(app_config->config_path());
    }
    else {
#ifdef _WIN32
        // update associate files from registry information
        if (is_associate_files(L"3mf")) {
            app_config->set("associate_3mf", "true");
        }
        if (is_associate_files(L"stl")) {
            app_config->set("associate_stl", "true");
        }
        if (is_associate_files(L"step") && is_associate_files(L"stp")) {
            app_config->set("associate_step", "true");
        }
#endif // _WIN32
    }
    // Speed Dial opens on a bare Space from any page by default. Seed the flag so Preferences and the
    // MainFrame shortcut read the same value; an existing config (true or false) is left untouched.
    if (app_config->get("enable_speed_dial").empty())
        app_config->set_bool("enable_speed_dial", true);
    set_logging_level(Slic3r::level_string_to_boost(app_config->get("log_severity_level")));

}

// returns true if found newer version and user agreed to use it
bool GUI_App::check_older_app_config(Semver current_version, bool backup)
{
    //BBS: current no need these logic
    return false;
}

void GUI_App::copy_older_config()
{
    preset_bundle->copy_files(m_older_data_dir_path);
}

std::string GUI_App::get_bbl_client_version()
{
    if (BBLNetworkPlugin::instance().get_get_my_token() == nullptr) {
        return "01.10.01.50";
    }
    return VersionInfo::convert_full_version(SLIC3R_VERSION);
}

void GUI_App::on_start_subscribe_again(std::string dev_id)
{
    auto start_subscribe_timer = new wxTimer(this, wxID_ANY);
    Bind(wxEVT_TIMER, [start_subscribe_timer, dev_id](auto& e) {
        start_subscribe_timer->Stop();
        Slic3r::DeviceManager* dev = Slic3r::GUI::wxGetApp().getDeviceManager();
        if (!dev) return;
        MachineObject* obj = dev->get_selected_machine();
        if (!obj) return;

        if ( (dev_id == obj->get_dev_id()) && obj->is_connecting() && obj->subscribe_counter > 0) {
            obj->subscribe_counter--;
            BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << ": dev_id=" << obj->get_dev_id();
        }
    });
    start_subscribe_timer->Start(5000, wxTIMER_ONE_SHOT);
}

std::string GUI_App::get_local_models_path()
{
    std::string local_path = "";
    if (data_dir().empty()) {
        return local_path;
    }

    auto models_folder = (boost::filesystem::path(data_dir()) / "models");
    local_path = models_folder.string();

    if (!fs::exists(models_folder)) {
        if (!fs::create_directory(models_folder)) {
            local_path = "";
        }
        BOOST_LOG_TRIVIAL(info) << "create models folder:" << models_folder.string();
    }
    return local_path;
}

void GUI_App::init_single_instance_checker(const std::string &name, const std::string &path)
{
    BOOST_LOG_TRIVIAL(debug) << "init wx instance checker " << name << " "<< path;
    m_single_instance_checker = std::make_unique<wxSingleInstanceChecker>(boost::nowide::widen(name), boost::nowide::widen(path));
}

bool GUI_App::OnInit()
{
    try {
        return on_init_inner();
    } catch (const std::exception& e) {
        BOOST_LOG_TRIVIAL(fatal) << "OnInit Got Fatal error: " << e.what();
        generic_exception_handle();
        return false;
    }
}

int GUI_App::OnExit()
{
    stop_http_server();
    stop_sync_user_preset();
    if (m_startup_cloud_plugin_fetch_thread.joinable())
        m_startup_cloud_plugin_fetch_thread.join();

    if (m_device_manager) {
        delete m_device_manager;
        m_device_manager = nullptr;
    }

    if (m_user_manager) {
        delete m_user_manager;
        m_user_manager = nullptr;
    }

    // Clear the printer agent cache before destroying the NetworkAgent.
    // This disconnects all cached agents and releases their shared_ptrs,
    // ensuring clean thread shutdown before the agent is deleted.
    NetworkAgentFactory::clear_printer_agent_cache();

    if (m_agent) {
        stop_orca_health_check(m_agent);
        // BBS avoid a crash on mac platform
#ifdef __WINDOWS__
        m_agent->start_discovery(false, false);
#endif
        delete m_agent;
        m_agent = nullptr;
    }

    // Orca: clean up encrypted bbl network log file if plugin is used
    // No point to keep them as they are encrypted and can't be used for debugging
    try {
        auto              log_folder  = boost::filesystem::path(data_dir()) / "log";
        const std::string filePattern = R"(debug_network_.*\.log\.enc)";
        std::regex        pattern(filePattern);
        if (boost::filesystem::exists(log_folder)) {
            std::vector<boost::filesystem::path> network_logs;
            for (auto& it : boost::filesystem::directory_iterator(log_folder)) {
                auto temp_path = it.path();
                if (boost::filesystem::is_regular_file(temp_path) && std::regex_match(temp_path.filename().string(), pattern)) {
                    network_logs.push_back(temp_path.filename());
                }
            }
            for (auto f : network_logs) {
                boost::filesystem::remove(f);
            }
        }
    } catch (...) {
        BOOST_LOG_TRIVIAL(error) << "Failed to clean up encrypt bbl network log file";
    }

    return wxApp::OnExit();
}

void GUI_App::CleanUp()
{
    // OnExit() does not run when OnInit() fails, and m_agent is then still set. Stop the check before
    // wxApp::CleanUp() resets wxTheApp, which a result posted from the worker would still be using.
    stop_orca_health_check(m_agent);
    if (m_startup_cloud_plugin_fetch_thread.joinable())
        m_startup_cloud_plugin_fetch_thread.join();
    wxApp::CleanUp();
}

class wxBoostLog : public wxLog
{
    void DoLogText(const wxString &msg) override {

        BOOST_LOG_TRIVIAL(warning) << msg.ToUTF8().data();
    }
    ~wxBoostLog() override
    {
        // This is a hack. Prevent thread logs from going to wxGuiLog on app quit.
        auto t = wxLog::SetActiveTarget(this);
        wxLog::FlushActive();
        wxLog::SetActiveTarget(t);
    }
};

std::string get_system_info()
{
    std::stringstream out;

    std::string b_start  = "";
    std::string b_end    = "";
    std::string line_end = "\n";

    out << b_start << "Operating System:    " << b_end << wxPlatformInfo::Get().GetOperatingSystemFamilyName() << line_end;
    out << b_start << "System Architecture: " << b_end << wxPlatformInfo::Get().GetBitnessName() << line_end;
    out << b_start <<
#if defined _WIN32
        "Windows Version:     "
#else
        // Hopefully some kind of unix / linux.
        "System Version:      "
#endif
        << b_end << wxPlatformInfo::Get().GetOperatingSystemDescription() << line_end;
    out << b_start << "Total RAM size [MB]: " << b_end << Slic3r::format_memsize_MB(Slic3r::total_physical_memory());

    return out.str();
}

// wx/app-level plugin wiring, kept in one place: subscriptions to plugin
// loader events that drive GUI policy (plugins dialog refresh, network-agent
// registration, plate revalidation). The libslic3r dispatch hooks are NOT
// wired here -- PluginManager::initialize() installs those via
// plugin_hooks::install().
void GUI_App::init_plugin_gui_wiring()
{
    PluginManager& plugin_mgr = PluginManager::instance();

    auto refresh_plugins_dialog = [] {
        if (!wxTheApp)
            return;

        GUI_App* app = &GUI::wxGetApp();
        if (app->is_closing())
            return;

        app->CallAfter([app] {
            if (!app->is_closing() && app->m_plugins_dlg)
                app->m_plugins_dlg->update_plugin_dialog_ui();
        });
    };

    // why: a newly loaded plugin only adds a selectable agent
    // refresh the dropdown and leave the live agent alone, unless it brought a printer connection
    // the selected preset may be waiting for: plugins load asynchronously and can register their
    // agent after the startup preset is applied
    auto refresh_printer_agent_after_load = [](bool provides_printer_connection)
    {
        if (!wxTheApp)
            return;

        GUI_App* app = &GUI::wxGetApp();
        if (app->is_closing())
            return;

        app->CallAfter([app, provides_printer_connection]
        {
            if (app->is_closing())
                return;

            if (provides_printer_connection)
                app->switch_printer_agent_if_pending();
            app->refresh_printer_agent_dropdown();
        });
    };

    // why: the unloaded plugin may have been the provider of the live agent
    // re-run selection, where a now-missing agent will be cleared
    // refresh dropdown after
    auto switch_printer_agent_after_unload = [](const std::string&)
    {
        if (!wxTheApp)
            return;

        GUI_App* app = &GUI::wxGetApp();
        if (app->is_closing())
            return;

        app->CallAfter([app] {
            if (app->is_closing())
                return;

            app->switch_printer_agent();
            app->refresh_printer_agent_dropdown();
        });
    };

    plugin_mgr.subscribe_on_unload_callback(PluginHostUi::close_windows_for_plugin);
    plugin_mgr.subscribe_on_load_callback([refresh_plugins_dialog](const std::string&) { refresh_plugins_dialog(); });
    plugin_mgr.subscribe_on_unload_callback([refresh_plugins_dialog](const std::string&) { refresh_plugins_dialog(); });
    plugin_mgr.subscribe_on_load_callback(NetworkAgentFactory::register_python_plugin);
    plugin_mgr.subscribe_on_unload_callback(NetworkAgentFactory::deregister_python_plugin);
    plugin_mgr.subscribe_on_load_callback([](const std::string& plugin_key) {
        if (wxTheApp == nullptr || wxGetApp().is_closing() || wxGetApp().mainframe == nullptr)
            return;
        wxGetApp().mainframe->plugin_pages().on_plugin_register(plugin_key);
    });
    plugin_mgr.subscribe_on_unload_callback([](const std::string& plugin_key) {
        if (wxTheApp == nullptr || wxGetApp().is_closing() || wxGetApp().mainframe == nullptr)
            return;
        wxGetApp().mainframe->plugin_pages().on_plugin_deregister(plugin_key);
    });
    plugin_mgr.subscribe_on_load_callback([refresh_printer_agent_after_load](const std::string& plugin_key) {
        refresh_printer_agent_after_load(!PluginManager::instance()
                                              .get_plugin_capabilities(plugin_key, PluginCapabilityType::PrinterConnection,
                                                                       /*only_enabled=*/true)
                                              .empty());
    });
    plugin_mgr.subscribe_on_unload_callback(switch_printer_agent_after_unload);
    plugin_mgr.subscribe_on_capability_load_callback(
        [refresh_plugins_dialog, refresh_printer_agent_after_load](const PluginCapabilityId& capability) {
            if (capability.type == PluginCapabilityType::PrinterConnection)
                NetworkAgentFactory::register_python_printer_agent(capability.plugin_key, capability.name);
            refresh_plugins_dialog();
            refresh_printer_agent_after_load(capability.type == PluginCapabilityType::PrinterConnection);
            // A newly loaded capability may satisfy a missing-plugin notification; re-validate the
            // current plate (on the UI thread) so the notification clears once its plugin is available.
            if (wxTheApp && !wxGetApp().is_closing())
                wxGetApp().CallAfter([]() {
                    if (Plater* plater = wxGetApp().plater())
                        plater->revalidate_current_plate_if_plugins_missing();
                });
            if (capability.type == PluginCapabilityType::Pages && wxTheApp && !wxGetApp().is_closing() && wxGetApp().mainframe)
                wxGetApp().mainframe->plugin_pages().on_cap_register(capability);
        });
    plugin_mgr.subscribe_on_capability_unload_callback(
        [refresh_plugins_dialog, switch_printer_agent_after_unload](const PluginCapabilityId& capability) {
            if (capability.type == PluginCapabilityType::PrinterConnection)
                NetworkAgentFactory::deregister_python_printer_agent(capability.plugin_key, capability.name);
            if (capability.type == PluginCapabilityType::Pages && wxTheApp && !wxGetApp().is_closing() && wxGetApp().mainframe)
                wxGetApp().mainframe->plugin_pages().on_cap_deregister(capability);
            refresh_plugins_dialog();
            switch_printer_agent_after_unload(capability.plugin_key);
        });
    // A plugin that finished loading, or went away, can resolve or raise a missing-plugin notice. A fresh
    // load fires no capability-load callback, and nothing above re-checks on unload or disable.
    const auto refresh_missing_plugin_notifications = []() {
        if (wxTheApp == nullptr || wxGetApp().is_closing())
            return;
        wxGetApp().CallAfter([]() {
            if (wxGetApp().is_closing())
                return;
            if (Plater* plater = wxGetApp().plater())
                plater->refresh_missing_plugin_notifications();
        });
    };
    plugin_mgr.subscribe_on_load_callback([refresh_missing_plugin_notifications](const std::string&) { refresh_missing_plugin_notifications(); });
    plugin_mgr.subscribe_on_unload_callback([refresh_missing_plugin_notifications](const std::string&) { refresh_missing_plugin_notifications(); });
    plugin_mgr.subscribe_on_capability_unload_callback(
        [refresh_missing_plugin_notifications](const PluginCapabilityId&) { refresh_missing_plugin_notifications(); });
    plugin_mgr.subscribe_on_load_callback([](const std::string& plugin_key) {
        if (wxTheApp == nullptr || wxGetApp().is_closing())
            return;
        PluginResourceTextures::instance().on_plugin_register(plugin_key);
        Slic3r::GUI::bump_texture_library_generation();
    });
    plugin_mgr.subscribe_on_unload_callback([](const std::string& plugin_key) {
        if (wxTheApp == nullptr || wxGetApp().is_closing())
            return;
        PluginResourceTextures::instance().on_plugin_deregister(plugin_key);
        Slic3r::GUI::bump_texture_library_generation();
    });
    plugin_mgr.subscribe_on_capability_load_callback([](const PluginCapabilityId& capability) {
        if (capability.type != PluginCapabilityType::ResourceTexture)
            return;
        if (wxTheApp == nullptr || wxGetApp().is_closing())
            return;
        PluginResourceTextures::instance().on_cap_register(capability);
        Slic3r::GUI::bump_texture_library_generation();
    });
    plugin_mgr.subscribe_on_capability_unload_callback([](const PluginCapabilityId& capability) {
        if (capability.type != PluginCapabilityType::ResourceTexture)
            return;
        if (wxTheApp == nullptr || wxGetApp().is_closing())
            return;
        PluginResourceTextures::instance().on_cap_deregister(capability);
        Slic3r::GUI::bump_texture_library_generation();
    });
    // Packs already loaded before this wiring, or in tests where no callback fires.
    PluginResourceTextures::instance().initial_sweep();
    Slic3r::GUI::bump_texture_library_generation();
}

bool GUI_App::on_init_inner()
{
    wxLog::SetActiveTarget(new wxBoostLog());

#ifdef __APPLE__
    // Override wxWidgets' kAEGetURL handler so orcaslicer:// deep links keep
    // working after the wxWidgets 3.3.2 upgrade on macOS (#13119).
    register_mac_deep_link_handler();
#endif
#if BBL_RELEASE_TO_PUBLIC
    wxLog::SetLogLevel(wxLOG_Message);
#endif

    ::Label::initSysFont();

    // Register wxInspector plugins for Orca custom controls
    RegisterOrcaInspectorPlugins();

    // Set initialization of image handlers before any UI actions - See GH issue #7469
    wxInitAllImageHandlers();
#ifdef NDEBUG
    wxImage::SetDefaultLoadFlags(0); // ignore waring in release build
#endif

#if defined(_WIN32) && ! defined(_WIN64)
    // BBS: remove 32bit build prompt
    // Win32 32bit build.
#endif // _WIN64

    // Forcing back menu icons under gtk2 and gtk3. Solution is based on:
    // https://docs.gtk.org/gtk3/class.Settings.html
    // see also https://docs.wxwidgets.org/3.0/classwx_menu_item.html#a2b5d6bcb820b992b1e4709facbf6d4fb
    // TODO: Find workaround for GTK4
#if defined(__WXGTK20__) || defined(__WXGTK3__)
    g_object_set (gtk_settings_get_default (), "gtk-menu-images", TRUE, NULL);
#endif

#if defined(__WXGTK20__) || defined(__WXGTK3__)
    // Suppress harmless GTK critical warnings from the GTK3/wxWidgets interaction.
    // These include widget allocation on hidden widgets, events on unrealized widgets,
    // and style context operations during widget construction (SetBackgroundColour
    // before GTK widget realization).
    g_log_set_handler("Gtk", G_LOG_LEVEL_CRITICAL,
        [](const gchar *log_domain, GLogLevelFlags log_level, const gchar *message, gpointer user_data) {
            if (message && (strstr(message, "gtk_widget_set_allocation") ||
                            strstr(message, "WIDGET_REALIZED_FOR_EVENT") ||
                            strstr(message, "gtk_widget_get_style_context") ||
                            strstr(message, "gtk_style_context_add_provider")))
                return;
            g_log_default_handler(log_domain, log_level, message, user_data);
        }, nullptr);
#endif

#ifdef WIN32
    //BBS set crash log folder
    CBaseException::set_log_folder(data_dir());
#endif

    wxGetApp().Bind(wxEVT_QUERY_END_SESSION, [this](auto & e) {
        BOOST_LOG_TRIVIAL(info) << __FUNCTION__<< "received wxEVT_QUERY_END_SESSION";
        if (mainframe) {
            wxCloseEvent e2(wxEVT_CLOSE_WINDOW);
            e2.SetCanVeto(true);
            mainframe->GetEventHandler()->ProcessEvent(e2);
            if (e2.GetVeto()) {
                e.Veto();
                return;
            }
        }
        for (auto d : dialogStack)
            d->EndModal(wxID_ABORT);
    });

#ifdef __APPLE__
    // A quit request from the Dock, a logout or a restart ends with AppKit calling exit() right after this event, so
    // OnExit() and ~GUI_App() never run. Shut the plugins and Python down here as ~GUI_App() does. Left to
    // PluginManager's static destructor, the shutdown locks hook state that has already been destroyed and aborts.
    // Unload the Bambu network plugin too. Its static destructors abort if its agent's threads are still running.
    // Stop the Orca Cloud health check as OnExit() does, so no request is in flight while exit() tears down.
    wxGetApp().Bind(wxEVT_END_SESSION, [this](wxCloseEvent &e) {
        BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << "received wxEVT_END_SESSION";
        stop_sync_user_preset();
        stop_orca_health_check(m_agent);
        // Before the plugin manager and network module go away.
        if (m_startup_cloud_plugin_fetch_thread.joinable())
            m_startup_cloud_plugin_fetch_thread.join();
        Slic3r::NetworkAgent::unload_network_module();
        Slic3r::PluginManager::instance().shutdown();
        Slic3r::PythonInterpreter::instance().shutdown();
        e.Skip();
    });
#endif

    // Verify resources path
    const wxString resources_dir = from_u8(Slic3r::resources_dir());
    wxCHECK_MSG(wxDirExists(resources_dir), false,
        wxString::Format(_L("Resources path does not exist or is not a directory: %s"), resources_dir));

#ifdef __linux__
    if (! check_old_linux_datadir(GetAppName())) {
        std::cerr << "Quitting, user chose to move their data to new location." << std::endl;
        return false;
    }
#endif

    BOOST_LOG_TRIVIAL(info) << get_system_info();

// initialize label colors and fonts
    init_label_colours();
    init_fonts();
    wxGetApp().Update_dark_mode_flag();
    
#if defined(__WINDOWS__)
    HMODULE hKernel32 = GetModuleHandleW(L"kernel32.dll");
    m_is_arm64 = false;
    if (hKernel32) {
        auto fnIsWow64Process2 = (LPFN_ISWOW64PROCESS2)GetProcAddress(hKernel32, "IsWow64Process2");
        if (fnIsWow64Process2) {
            USHORT processMachine = 0;
            USHORT nativeMachine = 0;
            if (fnIsWow64Process2(GetCurrentProcess(), &processMachine, &nativeMachine)) {
                if (nativeMachine == IMAGE_FILE_MACHINE_ARM64) {//IMAGE_FILE_MACHINE_ARM64
                    m_is_arm64 = true;
                }
                BOOST_LOG_TRIVIAL(info) << boost::format("processMachine architecture %1%, nativeMachine %2% m_is_arm64 %3%")%(int)(processMachine) %(int) nativeMachine %m_is_arm64;
            }
            else {
                BOOST_LOG_TRIVIAL(info) << boost::format("IsWow64Process2 failed, set m_is_arm64 to %1%") %m_is_arm64;
            }
        }
        else {
            BOOST_LOG_TRIVIAL(info) << boost::format("can not find IsWow64Process2, set m_is_arm64 to %1%") %m_is_arm64;
        }
    }
    else {
        BOOST_LOG_TRIVIAL(info) << boost::format("can not find kernel32, set m_is_arm64 to %1%") %m_is_arm64;
    }
#endif
    // Enable this to get the default Win32 COMCTRL32 behavior of static boxes.
//    wxSystemOptions::SetOption("msw.staticbox.optimized-paint", 0);
    // Enable this to disable Windows Vista themes for all wxNotebooks. The themes seem to lead to terrible
    // performance when working on high resolution multi-display setups.
//    wxSystemOptions::SetOption("msw.notebook.themed-background", 0);

//     Slic3r::debugf "wxWidgets version %s, Wx version %s\n", wxVERSION_STRING, wxVERSION;
    if (is_editor()) {
        std::string msg = Slic3r::Http::tls_global_init();
        std::string ssl_cert_store = app_config->get("tls_accepted_cert_store_location");
        bool ssl_accept = app_config->get("tls_cert_store_accepted") == "yes" && ssl_cert_store == Slic3r::Http::tls_system_cert_store();

        if (!msg.empty() && !ssl_accept) {
            RichMessageDialog
                dlg(nullptr,
                    wxString::Format(_L("%s\nDo you want to continue?"), msg),
                    "OrcaSlicer", wxICON_QUESTION | wxYES_NO);
            dlg.ShowCheckBox(_L("Remember my choice"));
            if (dlg.ShowModal() != wxID_YES) return false;

            app_config->set("tls_cert_store_accepted",
                dlg.IsCheckBoxChecked() ? "yes" : "no");
            app_config->set("tls_accepted_cert_store_location",
                dlg.IsCheckBoxChecked() ? Slic3r::Http::tls_system_cert_store() : "");
        }
    }

    // !!! Initialization of UI settings as a language, application color mode, fonts... have to be done before first UI action.
    // Like here, before the show InfoDialog in check_older_app_config()

    // If load_language() fails, the application closes.
    load_language(wxString(), true);
#ifdef _MSW_DARK_MODE

#ifndef __WINDOWS__
    // The label colours and the dark mode flag were set above from the saved mode. When the system theme
    // differs from it, refresh them, or dialogs that map their colours stay in the old mode for this session.
    const bool saved_dark_mode = dark_mode();
    wxSystemAppearance app = wxSystemSettings::GetAppearance();
    GUI::wxGetApp().app_config->set("dark_color_mode", app.IsDark() ? "1" : "0");
    GUI::wxGetApp().app_config->save();
    if (dark_mode() != saved_dark_mode) {
        init_label_colours();
        Update_dark_mode_flag();
    }
#endif // __APPLE__


    bool init_dark_color_mode = dark_mode();
    bool init_sys_menu_enabled = app_config->get("sys_menu_enabled") == "1";
#ifdef __WINDOWS__
     // Inform wxWidgets 3.3's dark mode system so it tracks NppDarkMode's state.
     // Must be called before NppDarkMode::InitDarkMode() so that NppDarkMode's
     // SetPreferredAppMode(ForceDark) overrides the AllowDark state set here.
     // Orca: todo switch to native dark mode support in wxWidgets and remove NppDarkMode
     MSWEnableDarkMode(DarkMode_Auto);
     NppDarkMode::InitDarkMode(init_dark_color_mode, init_sys_menu_enabled);
#endif // __WINDOWS__

#endif


#ifdef _MSW_DARK_MODE
    // app_config can be updated in check_older_app_config(), so check if dark_color_mode and sys_menu_enabled was changed
    if (bool new_dark_color_mode = dark_mode();
        init_dark_color_mode != new_dark_color_mode) {

#ifdef __WINDOWS__
        NppDarkMode::SetDarkMode(new_dark_color_mode);
#endif // __WINDOWS__

        init_label_colours();
        //update_label_colours_from_appconfig();
    }
    if (bool new_sys_menu_enabled = app_config->get("sys_menu_enabled") == "1";
        init_sys_menu_enabled != new_sys_menu_enabled) {
#ifdef __WINDOWS__
        NppDarkMode::SetSystemMenuForApp(new_sys_menu_enabled);
#endif
    }
#endif

    // Orca: we allow user to pin the version of plugin, so we don't need to remove old networking plugins when the app version is updated
    //
    // if (m_last_config_version) {
    //     int last_major = m_last_config_version->maj();
    //     int last_minor = m_last_config_version->min();
    //     int last_patch = m_last_config_version->patch()/100;
    //     std::string studio_ver = SLIC3R_VERSION;
    //     int cur_major = atoi(studio_ver.substr(0,2).c_str());
    //     int cur_minor = atoi(studio_ver.substr(3,2).c_str());
    //     int cur_patch = atoi(studio_ver.substr(6,2).c_str());
    //     BOOST_LOG_TRIVIAL(info) << boost::format("last app version {%1%.%2%.%3%}, current version {%4%.%5%.%6%}")
    //         %last_major%last_minor%last_patch%cur_major%cur_minor%cur_patch;
    //     if ((last_major != cur_major)
    //         ||(last_minor != cur_minor)
    //         ||(last_patch != cur_patch)) {
    //         remove_old_networking_plugins();
    //     }
    // }

    //Orca: write OrcaSlicer version
    if(app_config->get("version") != SoftFever_VERSION) {
        app_config->set("version", SoftFever_VERSION);
    }

    // Orca: use wxWeakRef to provent wild pointer.
    wxWeakRef<SplashScreen> scrn = nullptr;
    if (app_config->get("show_splash_screen") == "true") {
        // Detect position (display) to show the splash screen
        // Now this position is equal to the mainframe position
        wxPoint splashscreen_pos = wxDefaultPosition;
        if (app_config->has("window_mainframe")) {
            auto metrics = WindowMetrics::deserialize(app_config->get("window_mainframe"));
            if (metrics)
                splashscreen_pos = metrics->get_rect().GetPosition();
        }

        BOOST_LOG_TRIVIAL(info) << "begin to show the splash screen...";
        //BBS use BBL splashScreen
        scrn = new SplashScreen(splashscreen_pos);
        wxYield();
        scrn->SetText(_L("Loading configuration") + dots, 5);
    }

    BOOST_LOG_TRIVIAL(info) << "loading systen presets...";
    preset_bundle = new PresetBundle();

    // just checking for existence of Slic3r::data_dir is not enough : it may be an empty directory
    // supplied as argument to --datadir; in that case we should still run the wizard
    preset_bundle->setup_directories();


    if (m_init_app_config_from_older)
        copy_older_config();

    if (is_editor()) {
#ifdef __WXMSW__
        if (app_config->get("associate_3mf") == "true")
            associate_files(L"3mf");
        if (app_config->get("associate_stl") == "true")
            associate_files(L"stl");
        if (app_config->get("associate_step") == "true") {
            associate_files(L"step");
            associate_files(L"stp");
        }
        associate_url(L"orcaslicer");

        if (app_config->get("associate_gcode") == "true")
            associate_files(L"gcode");
#endif // __WXMSW__

        preset_updater = new PresetUpdater();
        Bind(EVT_SLIC3R_VERSION_ONLINE, [this](const wxCommandEvent& evt) {
            if (this->plater_ != nullptr) {
                // this->plater_->get_notification_manager()->push_notification(NotificationType::NewAppAvailable);
                //BBS show msg box to download new version
               /* wxString tips = wxString::Format(_L("Click to download new version in default browser: %s"), version_info.version_str);
                DownloadDialog dialog(this->mainframe,
                    tips,
                    _L("New version of Orca Slicer"),
                    false,
                    wxCENTER | wxICON_INFORMATION);


                dialog.SetExtendedMessage(extmsg);*/
                std::string skip_version_str = this->app_config->get("app", "skip_version");
                bool skip_this_version = false;
                if (!skip_version_str.empty()) {
                    BOOST_LOG_TRIVIAL(info) << "new version = " << version_info.version_str << ", skip version = " << skip_version_str;
                    if (version_info.version_str <= skip_version_str) {
                        skip_this_version = true;
                    } else {
                        app_config->set("skip_version", "");
                        skip_this_version = false;
                    }
                }
                if (!skip_this_version
                    || evt.GetInt() != 0) {
                    UpdateVersionDialog dialog(this->mainframe);
                    wxString            extmsg = wxString::FromUTF8(version_info.description);
                    dialog.update_version_info(extmsg, version_info.version_str);
                    //dialog.update_version_info(version_info.description);
                    if (evt.GetInt() != 0) {
                        dialog.m_button_skip_version->Hide();
                    }
                    switch (dialog.ShowModal())
                    {
                    case wxID_YES:
                        // Store builds get updates from the Microsoft Store, not the GitHub release page.
                        if (is_running_in_msix())
                            open_ms_store_product_page();
                        else
                            wxLaunchDefaultBrowser(version_info.url);
                        break;
                    case wxID_NO:
                        break;
                    default:
                        ;
                    }
                }
            }
            });

        Bind(EVT_ENTER_FORCE_UPGRADE, [this](const wxCommandEvent& evt) {
                wxString      version_str = wxString::FromUTF8(this->app_config->get("upgrade", "version"));
                wxString      description_text = wxString::FromUTF8(this->app_config->get("upgrade", "description"));
                std::string   download_url = this->app_config->get("upgrade", "url");
                wxString tips = wxString::Format(_L("Click to download new version in default browser: %s"), version_str);
                DownloadDialog dialog(this->mainframe,
                    tips,
                    _L("OrcaSlicer needs an update"),
                    false,
                    wxCENTER | wxICON_INFORMATION);
                dialog.SetExtendedMessage(description_text);

                int result = dialog.ShowModal();
                switch (result)
                {
                 case wxID_YES:
                     wxLaunchDefaultBrowser(download_url);
                     break;
                 case wxID_NO:
                     wxGetApp().mainframe->Close(true);
                     break;
                 default:
                     wxGetApp().mainframe->Close(true);
                }
            });

        Bind(EVT_SHOW_NO_NEW_VERSION, [](const wxCommandEvent& evt) {
            wxString msg = _L("This is the newest version.");
            InfoDialog dlg(nullptr, _L("Info"), msg);
            dlg.ShowModal();
        });

        Bind(EVT_SHOW_DIALOG, [this](const wxCommandEvent& evt) {
            wxString msg = evt.GetString();
            InfoDialog dlg(this->mainframe, _L("Info"), msg);
            dlg.Bind(wxEVT_DESTROY, [this](auto& e) {
                m_info_dialog_content = wxEmptyString;
            });
            dlg.ShowModal();
        });
    }
    else {
#ifdef __WXMSW__
        if (app_config->get("associate_gcode") == "true")
            associate_files(L"gcode");
#endif // __WXMSW__
    }

    // Suppress the '- default -' presets.
    preset_bundle->set_default_suppressed(true);

    preset_bundle->backup_user_folder();

    Bind(EVT_UPDATE_MACHINE_LIST, &GUI_App::on_update_machine_list, this);
    Bind(EVT_USER_LOGIN, &GUI_App::on_user_login, this);
    Bind(EVT_USER_LOGIN_HANDLE, &GUI_App::on_user_login_handle, this);
    Bind(EVT_CHECK_PRIVACY_VER, &GUI_App::on_check_privacy_update, this);
    Bind(EVT_CHECK_PRIVACY_SHOW, &GUI_App::show_check_privacy_dlg, this);

    Bind(EVT_SHOW_IP_DIALOG, &GUI_App::show_ip_address_enter_dialog_handler, this);



    // Orca: select network plugin version based on configured version string
    std::string configured_version = app_config->get_network_plugin_version();
    BOOST_LOG_TRIVIAL(info) << "Network plugin mode: "
        << (use_legacy_network_plugin() ? ("legacy (version: " + std::string(BAMBU_NETWORK_AGENT_VERSION_LEGACY) + ")") : ("modern (version: " + configured_version + ")"));
    // Force legacy network plugin if debugger attached
    // See https://github.com/bambulab/BambuStudio/issues/6726
    /* if (!NetworkAgent::use_legacy_network) {
        bool debugger_attached = false;
#if defined(__WINDOWS__)
        debugger_attached = IsDebuggerPresent();
#elif defined(__WXOSX__) || defined(__linux__)
        debugger_attached = is_debugger_present();
#endif
        if (debugger_attached) {
            NetworkAgent::use_legacy_network = true;
            wxMessageBox("Force using legacy bambu networking plugin because debugger is attached! If the app terminates itself immediately, please delete installed plugin and try again!");
        }
    } */


    if (scrn) {
        scrn->SetText(_L("Loading Plugins") + dots, 20);
        wxYield();
    }

    // Initialize plugins after network then register on_load callbacks so once the plugin loads finish, it gets registered automatically.
    // initialize() also installs the libslic3r hooks (capability resolver,
    // slicing-pipeline dispatcher) via plugin_hooks::install() -- no
    // per-capability wiring belongs here.
    PluginManager& plugin_mgr = PluginManager::instance();
    plugin_mgr.initialize();

    // Set cloud plugin directory from previous session so cloud-installed
    // plugins are discovered even before the network agent is ready.
    const std::string preset_folder = app_config->get("preset_folder");
    if (!preset_folder.empty()) {
        plugin_mgr.set_cloud_user(preset_folder);
    }

    plugin_mgr.discover_plugins(false, true);

    init_plugin_gui_wiring();

    // Subscribe to the plugin loader and enumerate current actions (UI thread, once).
    m_action_registry->init();

    for (const std::string& plugin_key : plugin_mgr.get_enabled_plugin_keys()) {
        if (!plugin_mgr.is_plugin_loaded(plugin_key)) {
            plugin_mgr.load_plugin(plugin_key, false);
            BOOST_LOG_TRIVIAL(info) << "Auto-loading plugin on startup: " << plugin_key;
        }
    }

    copy_network_if_available();
    on_init_network();

    if (m_agent)
        plugin_mgr.set_cloud_agent(std::dynamic_pointer_cast<OrcaCloudServiceAgent>(m_agent->get_cloud_agent()));

    if (m_agent && m_agent->is_user_login()) {
        enable_user_preset_folder(true);
        plugin_mgr.set_cloud_user(m_agent->get_user_id());
        // Sync cloud plugin metadata off the UI thread; the network round trips took ~2 s of startup.
        m_startup_cloud_plugin_fetch_thread = Slic3r::create_thread([this] {
            std::vector<std::string> not_found, unauthorized;
            try {
                PluginManager::instance().fetch_plugins_from_cloud(&not_found, &unauthorized);
            } catch (const std::exception& ex) {
                BOOST_LOG_TRIVIAL(error) << "Startup cloud plugin fetch failed: " << ex.what();
                return;
            } catch (...) {
                BOOST_LOG_TRIVIAL(error) << "Startup cloud plugin fetch failed";
                return;
            }
            auto report = [this, not_found = std::move(not_found), unauthorized = std::move(unauthorized)] {
                if (is_closing())
                    return;
                if (m_plugins_dlg)
                    m_plugins_dlg->update_plugin_dialog_ui();
                Plater* plater = this->plater();
                if (plater == nullptr || m_agent == nullptr || !m_agent->is_user_login())
                    return; // logged out meanwhile
                for (const auto& uuid : not_found) {
                    plater->get_notification_manager()->push_notification(
                        NotificationType::CustomNotification,
                        NotificationManager::NotificationLevel::RegularNotificationLevel,
                        format(_L("Plugin %s is no longer available."), uuid));
                }
                for (const auto& uuid : unauthorized) {
                    plater->get_notification_manager()->push_notification(
                        NotificationType::CustomNotification,
                        NotificationManager::NotificationLevel::RegularNotificationLevel,
                        format(_L("Plugin %s access is unauthorized."), uuid));
                }
            };
            // This can run in a splash wxYield() before the main window exists.
            CallAfter([this, report = std::move(report)]() mutable {
                if (m_post_initialized)
                    report();
                else
                    m_startup_cloud_report = std::move(report);
            });
        });
    } else {
        enable_user_preset_folder(false);
        plugin_mgr.set_cloud_user("");
    }

    // BBS if load user preset failed
    // Let the libslic3r know the callback, which will translate messages on demand.
    // Installed before the presets load so that their load errors are translated too.
    Slic3r::I18N::set_translate_callback(libslic3r_translate_callback);

    //if (loaded_preset_result != 0) {
        try {
            // Enable all substitutions (in both user and system profiles), but log the substitutions in user profiles only.
            // If there are substitutions in system profiles, then a "reconfigure" event shall be triggered, which will force
            // installation of a compatible system preset, thus nullifying the system preset substitutions.
            if (scrn) { scrn->SetText(_L("Loading printer & filament profiles") + dots, 30); wxYield(); }
            init_params->preset_substitutions = preset_bundle->load_presets(*app_config, ForwardCompatibilitySubstitutionRule::EnableSystemSilent);
        }
        catch (const std::exception& ex) {
            show_error(nullptr, ex.what());
        }
    //}

#ifdef WIN32
    register_win32_device_notification_event();
#endif // WIN32

#if defined(__WXGTK__) && wxHAS_EGL
    // Configure GL backend before any wxGLCanvas is created.
    // On X11, prefer GLX for maximum driver compatibility.
    // On Wayland, EGL is used by default (only option).
    if (Slic3r::GUI::is_running_on_x11()) {
        wxGLCanvas::PreferGLX();
        BOOST_LOG_TRIVIAL(info) << "X11 detected, using GLX for OpenGL context";
    } else if (Slic3r::GUI::is_running_on_wayland()) {
        BOOST_LOG_TRIVIAL(info) << "Wayland detected, using EGL for OpenGL context";
    } else {
        BOOST_LOG_TRIVIAL(warning) << "Unknown display backend, defaulting to EGL";
    }
#endif

    if (scrn) {
        const auto scrn_txt = _L("Creating main window") + dots;
        scrn->SetText(scrn_txt, 70);
        wxYield();
    }
    BOOST_LOG_TRIVIAL(info) << "create the main window";
    mainframe = new MainFrame();
    // The first render can happen as soon as the frame is shown, before the queued
    // new_project() sets the same view.
    plater_->get_camera().select_view("topfront");
    plater_->get_camera().requires_zoom_to_bed = true;
    if (is_editor()) {
        if (starts_on_prepare()) {
            mainframe->select_tab(TAB_ID_PREPARE);
        } else {
            mainframe->select_tab(TAB_ID_HOME);
        }
    }

    sidebar().obj_list()->init();
    //sidebar().aux_list()->init_auxiliary();

//     update_mode(); // !!! do that later
    SetTopWindow(mainframe);

    plater_->init_notification_manager();

    m_printhost_job_queue.reset(new PrintHostJobQueue(mainframe->printhost_queue_dlg()));

    if (is_gcode_viewer()) {
        mainframe->update_layout();
        if (plater_ != nullptr)
            // ensure the selected technology is ptFFF
            plater_->set_printer_technology(ptFFF);
    }
    else {
        if (scrn) { scrn->SetText(_L("Loading current preset") + dots, 85); wxYield(); }
#ifdef _WIN32
        wxString smoke_start;
        if (wxGetEnv("ENTROPY_WORKSPACE_GUI_SMOKE", &smoke_start) && smoke_start == "1") {
            // Reproduce the user's early switch: the first actual OpenGL
            // initialization sees a resin preset, with no nozzle_diameter.
            preset_bundle->printers.default_preset(1).is_visible = true;
            preset_bundle->printers.select_preset(1);
            preset_bundle->update_compatible(PresetSelectCompatibleType::Always, PresetSelectCompatibleType::Always);
            BOOST_LOG_TRIVIAL(info) << "Workspace smoke: first GUI starts with native SLA preset";
        }
#endif
        load_current_presets();
    }

    if (plater_ != nullptr) {
        plater_->reset_project_dirty_initial_presets();
        plater_->update_project_dirty_from_presets();
        plater_->get_partplate_list().set_filament_count(preset_bundle->filament_presets.size());
    }

    // BBS:
#ifdef __WINDOWS__
    mainframe->topbar()->SaveNormalRect();
#endif
    if (scrn) { scrn->SetText(_L("Showing main window") + dots, 95); wxYield(); }
    mainframe->Show(true);
    // Close the splash now that the main UI is visible.
    if (scrn) { scrn->SetText(_L("Showing main window") + dots, 100); scrn->Destroy(); scrn = nullptr; }
    BOOST_LOG_TRIVIAL(info) << "main frame firstly shown";

//#if BBL_HAS_FIRST_PAGE
    //BBS: set tp3DEditor firstly
    /*plater_->canvas3D()->enable_render(false);
    mainframe->select_tab(size_t(MainFrame::tp3DEditor));
    scrn->SetText(_L("Loading Opengl resourses..."));
    plater_->select_view_3D("3D");
    //BBS init the opengl resource here
    Size canvas_size = plater_->canvas3D()->get_canvas_size();
    wxGetApp().imgui()->set_display_size(static_cast<float>(canvas_size.get_width()), static_cast<float>(canvas_size.get_height()));
    wxGetApp().init_opengl();
    plater_->canvas3D()->init();
    wxGetApp().imgui()->new_frame();
    plater_->canvas3D()->enable_render(true);
    plater_->canvas3D()->render();
    if (is_editor())
        mainframe->select_tab(size_t(0));*/
//#else
    //plater_->trigger_restore_project(1);
//#endif

    obj_list()->set_min_height();

    update_mode(); // update view mode after fix of the object_list size

#ifdef __APPLE__
   other_instance_message_handler()->bring_instance_forward();
#endif //__APPLE__

    Bind(EVT_HTTP_ERROR, &GUI_App::on_http_error, this);


    Bind(wxEVT_IDLE, [this](wxIdleEvent& event)
    {
        bool curr_studio_active = this->is_studio_active();
        if (m_studio_active != curr_studio_active) {
            if (curr_studio_active) {
                BOOST_LOG_TRIVIAL(info) << "studio is active, start to subscribe";
                if (m_agent) {
                    json j = json::object();
                    m_agent->start_subscribe("app");
                }
            } else {
                BOOST_LOG_TRIVIAL(info) << "studio is inactive, stop to subscribe";
                if (m_agent) {
                    json j = json::object();
                    m_agent->stop_subscribe("app");
                }
            }
            m_studio_active = curr_studio_active;
        }


        if (! plater_)
            return;

        // BBS
        //this->obj_manipul()->update_if_dirty();

        //use m_post_initialized instead
        //static bool update_gui_after_init = true;

        // An ugly solution to GH #5537 in which GUI_App::init_opengl (normally called from events wxEVT_PAINT
        // and wxEVT_SET_FOCUS before GUI_App::post_init is called) wasn't called before GUI_App::post_init and OpenGL wasn't initialized.
//#ifdef __linux__
//        if (!m_post_initialized && m_opengl_initialized) {
//#else
        if (!m_post_initialized && !m_adding_script_handler) {
//#endif
            m_post_initialized = true;
#ifdef WIN32
            this->mainframe->register_win32_callbacks();
#endif
            this->post_init();

            update_publish_status();
        }

        if (m_post_initialized && app_config->dirty() && app_config->save_due())
            app_config->save();

    });

    m_initialized = true;

    flush_logs();

    BOOST_LOG_TRIVIAL(info) << "finished the gui app init";
    if (m_config_corrupted) {
        m_config_corrupted = false;
        show_error(nullptr,
                   _u8L(
                       "The OrcaSlicer configuration file may be corrupted and cannot be parsed.\nOrcaSlicer has attempted to recreate the "
                       "configuration file.\nPlease note, application settings will be lost, but printer profiles will not be affected."));
    }
    return true;
}

void GUI_App::copy_network_if_available()
{
    if (app_config->get("update_network_plugin") != "true")
        return;

    bool had_cache = false;
    bool installed = install_network_plugin_from_ota(had_cache);
    // Success consumes the cache and a missing cache leaves nothing to do; only a
    // failed copy keeps the flag so the install is retried on the next launch.
    if (installed || !had_cache)
        app_config->set("update_network_plugin", "false");
}

// Installs the OTA-downloaded plug-in files from ota/plugins into the plugins folder
// (network library under its versioned name, and the configured version updated to
// match). Returns true when everything was installed; had_cache reports whether a
// usable download was present at all.
bool GUI_App::install_network_plugin_from_ota(bool& had_cache)
{
    had_cache = false;

    std::string data_dir_str = data_dir();
    boost::filesystem::path data_dir_path(data_dir_str);
    auto plugin_folder = data_dir_path / "plugins";
    auto cache_folder = data_dir_path / "ota" / "plugins";
    std::string changelog_file = cache_folder.string() + "/network_plugins.json";

    std::string cached_version;
    if (boost::filesystem::exists(changelog_file)) {
        try {
            boost::nowide::ifstream ifs(changelog_file);
            json j;
            ifs >> j;
            if (j.contains("version"))
                cached_version = j["version"];
            BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << ": cached_version = " << cached_version;
        } catch (nlohmann::detail::parse_error& err) {
            BOOST_LOG_TRIVIAL(error) << __FUNCTION__ << ": parse " << changelog_file << " failed: " << err.what();
        }
    }

    if (cached_version.empty()) {
        BOOST_LOG_TRIVIAL(error) << __FUNCTION__ << ": no version found in changelog, nothing to install";
        return false;
    }
    had_cache = true;

    std::string network_library, player_library, live555_library, network_library_dst, player_library_dst, live555_library_dst;
#if defined(_MSC_VER) || defined(_WIN32)
    network_library = cache_folder.string() + "/bambu_networking.dll";
    player_library = cache_folder.string() + "/BambuSource.dll";
    live555_library = cache_folder.string() + "/live555.dll";
    network_library_dst = plugin_folder.string() + "/" + std::string(BAMBU_NETWORK_LIBRARY) + "_" + cached_version + ".dll";
    player_library_dst = plugin_folder.string() + "/BambuSource.dll";
    live555_library_dst = plugin_folder.string() + "/live555.dll";
#elif defined(__WXMAC__)
    network_library = cache_folder.string() + "/libbambu_networking.dylib";
    player_library = cache_folder.string() + "/libBambuSource.dylib";
    live555_library = cache_folder.string() + "/liblive555.dylib";
    network_library_dst = plugin_folder.string() + "/lib" + std::string(BAMBU_NETWORK_LIBRARY) + "_" + cached_version + ".dylib";
    player_library_dst = plugin_folder.string() + "/libBambuSource.dylib";
    live555_library_dst = plugin_folder.string() + "/liblive555.dylib";
#else
    network_library = cache_folder.string() + "/libbambu_networking.so";
    player_library = cache_folder.string() + "/libBambuSource.so";
    live555_library = cache_folder.string() + "/liblive555.so";
    network_library_dst = plugin_folder.string() + "/lib" + std::string(BAMBU_NETWORK_LIBRARY) + "_" + cached_version + ".so";
    player_library_dst = plugin_folder.string() + "/libBambuSource.so";
    live555_library_dst = plugin_folder.string() + "/liblive555.so";
#endif

    BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << ": checking network_library " << network_library << ", player_library " << player_library;
    if (!boost::filesystem::exists(plugin_folder)) {
        BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << ": create directory " << plugin_folder.string();
        boost::filesystem::create_directory(plugin_folder);
    }

    // Replace a destination even while the running process still maps it: an in-use
    // file cannot be deleted or overwritten on Windows, but it can be renamed aside;
    // the stale ".old" copy is swept on the next launch (see on_init_network).
    auto install_file = [](const std::string& src, const std::string& dst) -> bool {
        boost::system::error_code ec;
        if (boost::filesystem::exists(dst, ec)) {
            boost::filesystem::remove(dst, ec);
            if (ec) {
                boost::filesystem::path aside(dst);
                aside += ".old";
                boost::system::error_code ec2;
                boost::filesystem::remove(aside, ec2);
                boost::filesystem::rename(dst, aside, ec2);
                if (ec2) {
                    BOOST_LOG_TRIVIAL(error) << "install_network_plugin_from_ota: cannot replace in-use file " << dst << ": " << ec2.message();
                    return false;
                }
            }
        }
        std::string error_message;
        CopyFileResult cfr = copy_file(src, dst, error_message, false);
        if (cfr != CopyFileResult::SUCCESS) {
            BOOST_LOG_TRIVIAL(error) << "install_network_plugin_from_ota: copying " << src << " failed(" << cfr << "): " << error_message;
            return false;
        }
        static constexpr const auto perms = fs::owner_read | fs::owner_write | fs::group_read | fs::others_read;
        fs::permissions(dst, perms);
        boost::filesystem::remove(src, ec);
        return true;
    };

    if (boost::filesystem::exists(network_library)) {
        if (!install_file(network_library, network_library_dst))
            return false;
        BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << ": Copying network library from " << network_library << " to " << network_library_dst << " successfully.";

        app_config->set_network_plugin_version(cached_version);
        app_config->save();
    }

    if (boost::filesystem::exists(player_library)) {
        if (!install_file(player_library, player_library_dst))
            return false;
        BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << ": Copying player library from " << player_library << " to " << player_library_dst << " successfully.";
    }

    if (boost::filesystem::exists(live555_library)) {
        if (!install_file(live555_library, live555_library_dst))
            return false;
        BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << ": Copying live555 library from " << live555_library << " to " << live555_library_dst << " successfully.";
    }
    // All cached files consumed - drop the whole ota/plugins cache folder.
    try {
        if (boost::filesystem::exists(cache_folder))
            fs::remove_all(cache_folder);
    } catch (...) {
        BOOST_LOG_TRIVIAL(error) << __FUNCTION__ << ": failed to remove the plugin cache folder " << cache_folder.string();
    }
    return true;
}

bool GUI_App::on_init_network(bool try_backup)
{
    // Clean up stale ".old" files left by install_plugin() when it had to rename an in-use
    // DLL aside (see the rename-aside path in install_plugin). This runs before the plug-in
    // is (re)loaded - at startup nothing is mapped yet, and on a hot reload the previous
    // module has already been unloaded - so the previously locked files can now be removed.
    {
        boost::filesystem::path plugin_folder = boost::filesystem::path(data_dir()) / "plugins";
        boost::system::error_code ec;
        if (boost::filesystem::is_directory(plugin_folder, ec)) {
            for (boost::filesystem::directory_iterator it(plugin_folder, ec), end; !ec && it != end; it.increment(ec)) {
                if (it->path().extension() == ".old") {
                    boost::system::error_code rm_ec;
                    boost::filesystem::remove(it->path(), rm_ec);
                    if (rm_ec)
                        BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << ": could not remove stale " << it->path().filename().string()
                                                << " (" << rm_ec.message() << "), will retry next launch";
                }
            }
        }
    }

    auto should_load_networking_plugin = app_config->get_bool("installed_networking");

    // Normalize an older full-version identity to the AA.BB.CC series before it drives loading.
    migrate_network_plugin_config();

    std::string config_version = app_config->get_network_plugin_version();

    if (should_load_networking_plugin) {
        // A version outside the whitelisted series (e.g. 02.03.00.62 configured by an older
        // Orca release) must not be loaded - its ABI no longer matches this build. Fall back
        // to the latest supported build if it is already on disk; otherwise clear the
        // configured version so the normal empty-version download flow takes over (the
        // download URL and install adoption both derive from the configured version, so it
        // must not keep pointing at the unsupported build).
        if (!config_version.empty() && !is_supported_network_version(config_version)) {
            std::string latest = get_latest_network_version();
            BOOST_LOG_TRIVIAL(warning) << __FUNCTION__ << ": configured plugin version " << config_version
                                       << " is no longer supported, falling back to " << latest;
            config_version = BBLNetworkPlugin::versioned_library_exists(latest) ? latest : "";
            app_config->set_network_plugin_version(config_version);
            app_config->save();
        }

        if (config_version.empty()) {
            BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << ": no version configured, need to download";
            m_networking_need_update = true;
        } else {
            int load_agent_dll = Slic3r::NetworkAgent::initialize_network_module(false, config_version);
        __retry:
            if (!load_agent_dll) {
                BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << ": on_init_network, load dll ok";

                std::string loaded_version = Slic3r::NetworkAgent::get_version();
                if (app_config && !loaded_version.empty() && loaded_version != "00.00.00.00") {
                    // Self-heal only when a genuinely different series loaded than configured (e.g. the
                    // configured build was unavailable and a fallback loaded). Within a series the
                    // loaded build (02.08.01.53) differs from the series config (02.08.01) by design, so
                    // compare series, not the raw string, and store the managed series form - a custom
                    // config (02.08.01_custom) keeps its own name.
                    std::string config_version = app_config->get_network_plugin_version();
                    std::string loaded_series  = network_plugin_series(loaded_version);
                    if (network_plugin_series(config_version) != loaded_series) {
                        std::string synced = is_series_managed_version(loaded_version) ? loaded_series : loaded_version;
                        BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << ": syncing config version from " << config_version
                                                << " to loaded " << loaded_version << " (stored as " << synced << ")";
                        app_config->set_network_plugin_version(synced);
                        app_config->save();
                    }
                }

                if (check_networking_version()) {
                    BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << ": on_init_network, compatibility version";
                    auto bambu_source = Slic3r::NetworkAgent::get_bambu_source_entry();
                    if (!bambu_source) {
                        BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << ": can not get bambu source module!";
                        m_networking_compatible = false;
                        if (should_load_networking_plugin) {
                            m_networking_need_update = true;
                        }
                    }
                } else {
                    if (try_backup) {
                        int result = Slic3r::NetworkAgent::unload_network_module();
                        BOOST_LOG_TRIVIAL(info) << "on_init_network, version mismatch, unload_network_module, result = " << result;
                        load_agent_dll = Slic3r::NetworkAgent::initialize_network_module(true, config_version);
                        try_backup     = false;
                        goto __retry;
                    }
                    BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << ": on_init_network, version dismatch, need upload network module";
                    if (should_load_networking_plugin) {
                        m_networking_need_update = true;
                    }
                }
            } else {
                BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << ": on_init_network, load dll failed";
                // A failed install can leave the config naming a build that never made it to disk;
                // fall back to the installed latest instead of dropping the user into the re-download
                // flow. Only when the configured library is genuinely absent, though - a pinned series
                // that is on disk but failed to load once must keep its pin, not be rewritten for good.
                std::string latest = get_latest_network_version();
                if (config_version != latest && !BBLNetworkPlugin::versioned_library_exists(config_version)
                    && BBLNetworkPlugin::versioned_library_exists(latest)) {
                    BOOST_LOG_TRIVIAL(warning) << __FUNCTION__ << ": falling back to installed " << latest;
                    config_version = latest;
                    app_config->set_network_plugin_version(latest);
                    app_config->save();
                    load_agent_dll = Slic3r::NetworkAgent::initialize_network_module(false, config_version);
                    goto __retry;
                }
                if (should_load_networking_plugin) {
                    BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << ": on_init_network, need upload network module";
                    m_networking_need_update = true;
                }
            }
        }
    }

    BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << boost::format(", create network agent...");
    //std::string data_dir = wxStandardPaths::Get().GetUserDataDir().ToUTF8().data();
    std::string data_directory = data_dir();

    // Register all printer agents before creating the network agent
    Slic3r::NetworkAgentFactory::register_all_agents();

    // m_agent = new Slic3r::NetworkAgent(data_directory);
    std::unique_ptr<Slic3r::NetworkAgent> agent_ptr = Slic3r::create_agent_from_config(data_directory, app_config);
    // A direct restart_networking() replaces m_agent without deleting it, so a health check in flight
    // on the old agent would still report into the GUI.
    stop_orca_health_check(m_agent);
    m_agent = agent_ptr.release();

    if (!m_device_manager)
        m_device_manager = new Slic3r::DeviceManager(m_agent);
    else
        m_device_manager->set_agent(m_agent);

    if (!m_user_manager)
        m_user_manager = new Slic3r::UserManager(m_agent);
    else
        m_user_manager->set_agent(m_agent);

    // A hot reload deletes the agent the task manager was built with. It lives until restart, so repoint it
    // even if multi-device has since been turned off.
    if (m_task_manager)
        m_task_manager->set_agent(m_agent);

    if (this->is_enable_multi_machine()) {
        if (!m_task_manager) {
            m_task_manager = new Slic3r::TaskManager(m_agent);
            m_task_manager->start();
        }

        m_device_manager->EnableMultiMachine(true);
    } else {
        m_device_manager->EnableMultiMachine(false);
    }

    //BBS set config dir
    if (m_agent) {
        m_agent->set_config_dir(data_directory);
    }
    //BBS start http log
    if (m_agent) {
        m_agent->init_log();
    }

    //BBS set cert dir
    if (m_agent)
        m_agent->set_cert_file(resources_dir() + "/cert", "slicer_base64.cer");

    if (m_agent) {
        init_networking_callbacks();
        std::string country_code = app_config->get_country_code();
        m_agent->set_country_code(country_code);
        m_agent->start();
        // Orca: disable Bambu telemetry up-front (before any login) so it never starts.
        check_track_enable();
    }

    // When using Orca cloud alongside the BBL network plugin, the BBL DLL agent still
    // needs to be created and configured (config dir, certs, country, start) so that
    // BBLPrinterAgent can use it for LAN discovery and printer communication.
    if (should_load_networking_plugin && !m_networking_need_update) {
        auto& plugin = BBLNetworkPlugin::instance();
        if (plugin.is_loaded() && !plugin.has_agent()) {
            plugin.create_agent(data_directory);
        }
        if (plugin.has_agent()) {
            BBLCloudServiceAgent bbl;
            bbl.set_config_dir(data_directory);
            bbl.init_log();
            bbl.set_cert_file(resources_dir() + "/cert", "slicer_base64.cer");
            bbl.set_country_code(app_config->get_country_code());
            // Orca: disable Bambu telemetry before start() so the DLL never spins up tracking
            // workers. This covers the case where the BBL plugin is loaded for LAN discovery
            // but the user has not registered BBL_CLOUD_PROVIDER (so m_agent->track_enable
            // would not reach this DLL instance).
            bbl.track_enable(false);
            bbl.track_remove_files();
            bbl.start();
        }
    }

    if (!should_load_networking_plugin) {
        int result = Slic3r::NetworkAgent::unload_network_module();
        BOOST_LOG_TRIVIAL(info) << "on_init_network, unload_network_module, result = " << result;

        if (!m_device_manager)
            m_device_manager = new Slic3r::DeviceManager();

        if (!m_user_manager)
            m_user_manager = new Slic3r::UserManager();
    }

    // A version pinned to something other than the latest series is a deliberate choice, so it
    // is exempt from the upgrade prompt the same way the legacy pin already is - otherwise the
    // dialog reappears on every launch for as long as the pin is held.
    const std::string pinned_version = app_config->get_network_plugin_version();
    const bool pinned_to_older_series = !pinned_version.empty() &&
        network_plugin_series(pinned_version) != network_plugin_series(get_latest_network_version());

    if (should_load_networking_plugin && m_networking_compatible && !pinned_to_older_series) {
        app_config->clear_remind_network_update_later();

        if (has_network_update_available()) {
            std::string latest = get_latest_network_version();

            bool should_prompt = !app_config->is_network_update_prompt_disabled()
                && !app_config->is_network_version_skipped(latest)
                && !app_config->should_remind_network_update_later();

            if (should_prompt) {
                CallAfter([this]() {
                    show_network_plugin_download_dialog(true);
                });
            }
        }
    }

    return true;
}

unsigned GUI_App::get_colour_approx_luma(const wxColour &colour)
{
    double r = colour.Red();
    double g = colour.Green();
    double b = colour.Blue();

    return std::round(std::sqrt(
        r * r * .241 +
        g * g * .691 +
        b * b * .068
        ));
}

void GUI_App::refresh_printer_agent_dropdown()
{
    if (Tab* tab = get_tab(Preset::TYPE_PRINTER))
    {
        if (auto* printer_tab = dynamic_cast<TabPrinter*>(tab))
            printer_tab->refresh_printer_agent_dropdown();
    }
}

void GUI_App::set_live_printer_agent(std::shared_ptr<IPrinterAgent> agent)
{
    if (!m_agent)
        return;

    // why: tearing down the old machine selection is only ever the prefix of setting the live
    // agent (to a new one, or to null when the selection is missing) - so it lives here, not as
    // a standalone helper. Pass nullptr to clear the selection.
    if (DeviceManager* dev = getDeviceManager())
    {
        // why: the swap tears the connection down, it is not the user leaving that printer, so it
        // stays remembered under the outgoing agent and reconnects when that agent is live again
        const std::string last_machine = dev->get_user_last_machine();
        dev->set_selected_machine(""); // why: empty id disconnects and deselects the current machine
        dev->record_user_last_machine(last_machine);
        m_agent->set_user_selected_machine("");
        // note: belt-and-suspenders (precedent: DeviceManagerRefresher::on_timer)
        dev->OnSelectedMachineLost(); // why: clear stale sidebar sync-status / AMS
        // why: retain agent-owned LAN discoveries so agents without automatic discovery (for
        // example the Moonraker-based Qidi/Snapmaker agents) can reuse them after a switch.
        dev->clear_other_devices();
    }

    m_agent->set_printer_agent(agent);
    sidebar().update_all_preset_comboboxes();
}

std::string GUI_App::resolve_printer_agent_id(const std::string& stored_id) const
{
    if (!stored_id.empty())
        return stored_id;
    return (preset_bundle && preset_bundle->is_bbl_vendor()) ? BBL_PRINTER_AGENT_ID : ORCA_PRINTER_AGENT_ID;
}

std::string GUI_App::canonical_printer_agent_id(const std::string& picked_id)
{
    return picked_id == resolve_printer_agent_id("") ? std::string() : picked_id;
}

void GUI_App::switch_printer_agent()
{
    if (!m_agent) {
        BOOST_LOG_TRIVIAL(warning) << __FUNCTION__ << ": no agent exists";
        return;
    }

    // why: installing an agent updates the sidebar and the main frame's print button; until the
    // main window exists, load_current_presets() has not run Tab::on_presets_changed(), which
    // installs the selected preset's agent once the window is up
    if (!mainframe || !plater_ || !preset_bundle)
        return;

    const auto &printer = preset_bundle->printers.get_edited_preset();
    // The native resin workspace does not have FDM printer-agent settings.
    // Leave the remembered FDM connection alone while working on resin files.
    if (printer.printer_technology() != ptFFF) {
        BOOST_LOG_TRIVIAL(info) << "Workspace switch: skip FDM printer-agent refresh for SLA";
        return;
    }
    const DynamicPrintConfig& config = printer.config;
    const auto *agent_option = config.option<ConfigOptionString>("printer_agent");
    const std::string effective_agent_id = resolve_printer_agent_id(agent_option ? agent_option->value : std::string());

    // Check if agent is registered
    const PrinterAgentInfo* agent_info_ptr = NetworkAgentFactory::get_printer_agent_info(effective_agent_id);
    if (!agent_info_ptr) {
        // why: the selected agent's provider is gone (e.g. plugin unloaded); leaving the old
        // live agent up would keep talking to a machine the user can no longer select.
        BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << ": agent ID '" << effective_agent_id
                                << "' is unregistered; clearing live printer agent";
        set_live_printer_agent(nullptr);
        return;
    }
    const PrinterAgentInfo agent_info = *agent_info_ptr;

    std::string log_dir        = data_dir();
    std::string cloud_agent_id = agent_info.id == BBL_PRINTER_AGENT_ID ? BBL_CLOUD_PROVIDER : ORCA_CLOUD_PROVIDER;
    BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << " " << agent_info.id;
    std::shared_ptr<ICloudServiceAgent> cloud_agent = m_agent->get_cloud_agent(cloud_agent_id);

    // Create new printer agent via registry
    std::shared_ptr<IPrinterAgent> new_printer_agent =
        NetworkAgentFactory::create_printer_agent_by_id(effective_agent_id, cloud_agent, log_dir);

    if (!new_printer_agent) {
        BOOST_LOG_TRIVIAL(warning) << __FUNCTION__ << ": failed to create agent '" << effective_agent_id
                                   << "'; clearing live printer agent";
        set_live_printer_agent(nullptr);
        return;
    }

    // Compare the registered IDs, not only the implementation pointer. Different registry IDs
    // may intentionally be backed by the same implementation object (especially for plugins).
    const auto current_printer_agent = m_agent->get_printer_agent();
    if (current_printer_agent && current_printer_agent->get_agent_info().id == effective_agent_id) {
        // Orca: the agent type is unchanged (e.g. switching between two Moonraker/Klipper
        // printer presets), so the selected machine and the agent's cached device_info still
        // point at the previously active printer preset. Re-select the machine when the new
        // preset targets a different host, otherwise filament sync keeps hitting the old
        // printer. (#12506)
        if (effective_agent_id != BBL_PRINTER_AGENT_ID && m_device_manager && preset_bundle) {
            const std::string print_host = config.opt_string("print_host");
            if (!print_host.empty()) {
                const std::string dev_id = MachineObject::dev_id_from_address(print_host, config.opt_string("printhost_port"));
                MachineObject* sel = m_device_manager->get_selected_machine();
                const bool access_code_changed = effective_agent_id == MOONRAKER_PRINTER_AGENT_ID && sel &&
                                                 sel->get_access_code() != config.opt_string("printhost_apikey");
                if (!sel || sel->get_dev_id() != dev_id || access_code_changed)
                    select_machine(effective_agent_id);
            }
        }
        return;
    }

    // Swap the agent; set_live_printer_agent resets the device selection so the new
    // agent starts clean (#124).
    set_live_printer_agent(new_printer_agent);

    BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << ": printer agent switched to " << effective_agent_id;

    // Start discovery so Python agents can populate the device list via SSDP callback
    m_agent->start_discovery(true, false);

    // Auto-switch MachineObject (new agent has empty device_info, so always re-select)
    select_machine(effective_agent_id);
}

void GUI_App::switch_printer_agent_if_pending()
{
    if (!m_agent || !preset_bundle)
        return;

    const auto &printer = preset_bundle->printers.get_edited_preset();
    if (printer.printer_technology() != ptFFF)
        return;
    const auto *agent_option = printer.config.option<ConfigOptionString>("printer_agent");
    const std::string wanted_agent_id = resolve_printer_agent_id(agent_option ? agent_option->value : std::string());
    const auto        live_agent      = m_agent->get_printer_agent();
    if (live_agent && live_agent->get_agent_info().id == wanted_agent_id)
        return;
    if (!NetworkAgentFactory::get_printer_agent_info(wanted_agent_id))
        return;

    switch_printer_agent();
}

void GUI_App::select_machine(const std::string& agent_id)
{
    if (!m_device_manager || !preset_bundle) {
        BOOST_LOG_TRIVIAL(warning) << __FUNCTION__ << ": no device manager or preset bundle";
        return;
    }

    if (preset_bundle->printers.get_edited_preset().printer_technology() != ptFFF)
        return;

    // Orca: Bambu printers are not tied to the preset's print_host. Reconnect the one the user last
    // selected, as BambuStudio does at startup: a saved LAN printer now, a cloud printer once the
    // account's machine list arrives. Directly, not through the Device tab's selection flow, which
    // would also queue a nozzle sync for the next visit to Prepare.
    if (agent_id == BBL_PRINTER_AGENT_ID) {
        m_device_manager->restore_last_machine();
        return;
    }

    // Get config source (preset or physical printer)
    const auto& preset = preset_bundle->printers.get_edited_preset();
    const DynamicPrintConfig* host_cfg = &preset.config;

    // Hands the machine to the Device tab's full selection flow (UI updates, callbacks, etc.).
    auto select_dev = [this](const std::string& dev_id) {
        if (MonitorPanel* monitor = MonitorPanel::if_built()) {
            monitor->select_machine(dev_id);
            BOOST_LOG_TRIVIAL(info) << "GUI_App::select_machine" << ": triggered select_machine for dev_id=" << dev_id;
        } else if (m_device_manager->set_selected_machine(dev_id)) {
            // The Device tab's own state is set when the tab is built.
            MonitorPanel::on_machine_selected(m_device_manager->get_selected_machine());
            BOOST_LOG_TRIVIAL(info) << "GUI_App::select_machine" << ": set_selected_machine dev_id=" << dev_id;
        }
    };

    std::string print_host = host_cfg->opt_string("print_host");
    if (print_host.empty()) {
        // Orca: a printer bound from the Device tab is kept as a device of the agent rather than in
        // the preset's print_host. Select it when it is the agent's only one, as
        // MainFrame::load_printer_url() does; otherwise nothing is selected until the print dialog
        // picks it, and filament sync has no printer to read from.
        const auto machines = m_device_manager->get_my_machine_list(agent_id);
        if (machines.size() == 1 && machines.begin()->second)
            select_dev(machines.begin()->second->get_dev_id());
        return;
    }
    std::string port = host_cfg->opt_string("printhost_port");
    std::string access_code = host_cfg->opt_string("printhost_apikey");
    if (access_code.empty() && agent_id != MOONRAKER_PRINTER_AGENT_ID)
        access_code = "88888888";

    // Generate dev_id from host and port
    std::string dev_id = MachineObject::dev_id_from_address(print_host, port);

    // Check if already exists by dev_id
    MachineObject* existing = m_device_manager->get_local_machine(dev_id);

    // If not found by dev_id, search by full_addr
    if (!existing) {
        auto local_machines = m_device_manager->get_local_machinelist();
        for (auto& [id, machine] : local_machines) {
            if (machine && machine->get_dev_ip() == dev_id) {
                existing = machine;
                break;
            }
        }
    }

    // If machine doesn't exist, create it first. The Orca agent never connects, so an entry saved
    // under it holds no binding; re-insert it for the active agent, whose machine list can't see
    // it otherwise. Entries bound by any other agent stay with that agent.
    if (!existing || (existing->printer_agent_id == ORCA_PRINTER_AGENT_ID && agent_id != ORCA_PRINTER_AGENT_ID)) {
        BBLocalMachine machine;
        machine.dev_id = dev_id;
        // We use dev_id as dev_ip to store the address (host:port)
        machine.dev_ip = dev_id;
        machine.dev_name = dev_id;
        machine.printer_type = preset.config.opt_string("printer_model");

        existing = m_device_manager->insert_local_device(
            machine, "lan", "free", "", access_code);

        if (!existing) {
            BOOST_LOG_TRIVIAL(error) << __FUNCTION__ << ": failed to create machine dev_id=" << dev_id;
            return;
        }
        BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << ": created or adopted machine dev_id=" << dev_id;
    } else if (agent_id == MOONRAKER_PRINTER_AGENT_ID && existing->printer_agent_id == agent_id &&
               (!existing->has_access_right() || existing->get_access_code() != access_code)) {
        existing->set_access_code(access_code);
    }
    existing->local_use_ssl = boost::istarts_with(print_host, "https://");
    select_dev(dev_id);
}

bool GUI_App::dark_mode()
{
#ifdef SUPPORT_DARK_MODE
#if __APPLE__
    // The check for dark mode returns false positive on 10.12 and 10.13,
    // which allowed setting dark menu bar and dock area, which is
    // is detected as dark mode. We must run on at least 10.14 where the
    // proper dark mode was first introduced.
    return wxPlatformInfo::Get().CheckOSVersion(10, 14) && mac_dark_mode();
#else
    // When the user has explicitly chosen a mode, honour it directly.
    // Falling through to check_dark_mode() for an explicit "0" would query
    // wxSystemSettings::GetAppearance().IsDark(), which is contaminated by
    // wxWidgets 3.3's MSWEnableDarkMode(DarkMode_Auto) and can return true
    // even though the user asked for light mode.
    const auto &val = wxGetApp().app_config->get("dark_color_mode");
    if (val == "1") return true;
    if (val == "0") return false;
    return check_dark_mode();
#endif
#else
    //BBS disable DarkUI mode
    return false;
#endif
}

const wxColour GUI_App::get_label_default_clr_system()
{
    return dark_mode() ? wxColour(115, 220, 103) : wxColour(26, 132, 57);
}

const wxColour GUI_App::get_label_default_clr_modified()
{
    return dark_mode() ? wxColour(253, 111, 40) : wxColour(252, 77, 1);
}

void GUI_App::init_label_colours()
{
    bool is_dark_mode = dark_mode();
    m_color_label_modified = is_dark_mode ? wxColour("#F1754E") : wxColour("#F1754E");
    m_color_label_sys      = is_dark_mode ? wxColour("#B2B3B5") : wxColour("#363636");

#if defined(_WIN32) || defined(__linux__) || defined(__APPLE__)
    m_color_label_default           = is_dark_mode ? wxColour(250, 250, 250) : m_color_label_sys; // wxSystemSettings::GetColour(wxSYS_COLOUR_WINDOWTEXT);
    m_color_highlight_label_default = is_dark_mode ? wxColour(230, 230, 230): wxSystemSettings::GetColour(/*wxSYS_COLOUR_HIGHLIGHTTEXT*/wxSYS_COLOUR_WINDOWTEXT);
    m_color_highlight_default       = is_dark_mode ? wxColour("#36363B") : wxColour("#F1F1F1"); // ORCA row highlighting
    m_color_hovered_btn_label       = is_dark_mode ? wxColour(255, 255, 254) : wxColour(0,0,0);
    m_color_default_btn_label       = is_dark_mode ? wxColour(255, 255, 254): wxColour(0,0,0);
    m_color_selected_btn_bg         = is_dark_mode ? wxColour(84, 84, 91)   : wxColour(206, 206, 206);
#else
    m_color_label_default = wxSystemSettings::GetColour(wxSYS_COLOUR_WINDOWTEXT);
#endif
    m_color_window_default          = is_dark_mode ? wxColour(43, 43, 43)   : wxSystemSettings::GetColour(wxSYS_COLOUR_WINDOW);
    StateColor::SetDarkMode(is_dark_mode);
}

void GUI_App::update_label_colours_from_appconfig()
{
    if (app_config->has("label_clr_sys")) {
        auto str = app_config->get("label_clr_sys");
        if (str != "")
            m_color_label_sys = wxColour(str);
    }

    if (app_config->has("label_clr_modified")) {
        auto str = app_config->get("label_clr_modified");
        if (str != "")
            m_color_label_modified = wxColour(str);
    }
}

void GUI_App::update_publish_status()
{
    // mainframe->show_publish_button(has_model_mall());
    // if (app_config->get("staff_pick_switch") == "true") {
    //     mainframe->m_webview->SendDesignStaffpick(has_model_mall());
    // }
}

bool GUI_App::has_model_mall()
{
    if (auto cc = app_config->get_region(); cc == "CNH" || cc == "China" || cc == "")
        return false;
    return true;
}

void GUI_App::update_label_colours()
{
    for (Tab* tab : tabs_list)
        tab->update_label_colours();
}

#ifdef _WIN32
static bool is_focused(HWND hWnd)
{
    HWND hFocusedWnd = ::GetFocus();
    return hFocusedWnd && hWnd == hFocusedWnd;
}

static bool is_default(wxWindow* win)
{
    wxTopLevelWindow* tlw = find_toplevel_parent(win);
    if (!tlw)
        return false;

    return win == tlw->GetDefaultItem();
}
#endif

void GUI_App::UpdateDarkUI(wxWindow* window, bool highlited/* = false*/, bool just_font/* = false*/)
{
    if (wxButton *btn = dynamic_cast<wxButton*>(window)) {
        if (btn->GetWindowStyleFlag() & wxBU_AUTODRAW)
            return;
        else {
#ifdef _WIN32
            if (btn->GetId() == wxID_OK || btn->GetId() == wxID_CANCEL) {
                bool is_focused_button = false;
                bool is_default_button = false;

                if (!(btn->GetWindowStyle() & wxNO_BORDER)) {
                    btn->SetWindowStyle(btn->GetWindowStyle() | wxNO_BORDER);
                    highlited = true;
                }

                auto mark_button = [this, btn, highlited](const bool mark) {
                    btn->SetBackgroundColour(mark ? m_color_selected_btn_bg : highlited ? m_color_highlight_default : m_color_window_default);
                    btn->SetForegroundColour(mark ? m_color_hovered_btn_label :m_color_default_btn_label);
                    btn->Refresh();
                    btn->Update();
                };

                // hovering
                btn->Bind(wxEVT_ENTER_WINDOW, [mark_button](wxMouseEvent& event) { mark_button(true); event.Skip(); });
                btn->Bind(wxEVT_LEAVE_WINDOW, [mark_button, btn](wxMouseEvent& event) { mark_button(is_focused(btn->GetHWND())); event.Skip(); });
                // focusing
                btn->Bind(wxEVT_SET_FOCUS, [mark_button](wxFocusEvent& event) { mark_button(true); event.Skip(); });
                btn->Bind(wxEVT_KILL_FOCUS, [mark_button](wxFocusEvent& event) { mark_button(false); event.Skip(); });

                is_focused_button = is_focused(btn->GetHWND());
                is_default_button = is_default(btn);
                mark_button(is_focused_button);
            }
#endif
        }
    }

    if (Button* btn = dynamic_cast<Button*>(window)) {
        if (btn->GetWindowStyleFlag() & wxBU_AUTODRAW)
            return;
    }


    /*if (m_is_dark_mode != dark_mode() )
        m_is_dark_mode = dark_mode();*/

    if (m_is_dark_mode) {

        auto orig_col = window->GetBackgroundColour();
        auto bg_col = StateColor::darkModeColorFor(orig_col);
        // there are cases where the background color of an item is bright, specifically:
        // * the background color of a button: #009688  -- 73
        if (bg_col != orig_col) {
            window->SetBackgroundColour(bg_col);
        }

        orig_col = window->GetForegroundColour();
        auto fg_col = StateColor::darkModeColorFor(orig_col);
        auto fg_l = StateColor::GetLightness(fg_col);

        auto color_difference = StateColor::GetColorDifference(bg_col, fg_col);

        // fallback and sanity check with LAB
        // color difference of less than 2 or 3 is not normally visible, and even less than 30-40 doesn't stand out
        if (color_difference < 10) {
            fg_col = StateColor::SetLightness(fg_col, 90);
        }
        // some of the stock colors have a lightness of ~49
        if (fg_l < 45) {
            fg_col = StateColor::SetLightness(fg_col, 70);
        }
        // at this point it shouldn't be possible that fg_col is the same as bg_col, but let's be safe
        if (fg_col == bg_col) {
            fg_col = StateColor::SetLightness(fg_col, 70);
        }

        window->SetForegroundColour(fg_col);
    }
    else {
        auto original_col = window->GetBackgroundColour();
        auto bg_col = StateColor::lightModeColorFor(original_col);

        if (bg_col != original_col) {
            window->SetBackgroundColour(bg_col);
        }

        original_col = window->GetForegroundColour();
        auto fg_col = StateColor::lightModeColorFor(original_col);

        if (fg_col != original_col) {
            window->SetForegroundColour(fg_col);
        }
    }
}

// recursive function for scaling fonts for all controls in Window
static void update_dark_children_ui(wxWindow* window, bool just_buttons_update = false)
{
    /*bool is_btn = dynamic_cast<wxButton*>(window) != nullptr;
    is_btn = false;*/
    if (!window) return;

    if (ScalableButton* btn = dynamic_cast<ScalableButton*>(window)) {
        btn->UpdateDarkUI();
    } else {
        wxGetApp().UpdateDarkUI(window);
    }

    auto children = window->GetChildren();
    for (auto child : children) {
        update_dark_children_ui(child);
    }
}

// Note: Don't use this function for Dialog contains ScalableButtons
void GUI_App::UpdateDarkUIWin(wxWindow* win)
{
    update_dark_children_ui(win);
}

void GUI_App::Update_dark_mode_flag()
{
    m_is_dark_mode = dark_mode();
    BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << boost::format(": switch the current dark mode status to %1% ")%m_is_dark_mode;
}

void GUI_App::UpdateDlgDarkUI(wxDialog* dlg)
{
#ifdef __WINDOWS__
    NppDarkMode::SetDarkExplorerTheme(dlg->GetHWND());
    NppDarkMode::SetDarkTitleBar(dlg->GetHWND());
#endif
    update_dark_children_ui(dlg);
}

void GUI_App::UpdateFrameDarkUI(wxFrame* dlg)
{
#ifdef __WINDOWS__
    NppDarkMode::SetDarkExplorerTheme(dlg->GetHWND());
    NppDarkMode::SetDarkTitleBar(dlg->GetHWND());
#endif
    update_dark_children_ui(dlg);
}

void GUI_App::UpdateDVCDarkUI(wxDataViewCtrl* dvc, bool highlited/* = false*/)
{
#ifdef __WINDOWS__
    UpdateDarkUI(dvc, highlited ? dark_mode() : false);
#ifdef _MSW_DARK_MODE
    //dvc->RefreshHeaderDarkMode(&m_normal_font);
    HWND hwnd;
    if (!dvc->HasFlag(wxDV_NO_HEADER)) {
        hwnd = (HWND) dvc->GenericGetHeader()->GetHandle();
        hwnd = GetWindow(hwnd, GW_CHILD);
        if (hwnd != NULL)
            NppDarkMode::SetDarkListViewHeader(hwnd);
        wxItemAttr attr;
        attr.SetTextColour(NppDarkMode::GetTextColor());
        attr.SetFont(m_normal_font);
        dvc->SetHeaderAttr(attr);
    }
#endif //_MSW_DARK_MODE
    if (dvc->HasFlag(wxDV_ROW_LINES))
        dvc->SetAlternateRowColour(m_color_highlight_default);
    if (dvc->GetBorder() != wxBORDER_SIMPLE)
        dvc->SetWindowStyle(dvc->GetWindowStyle() | wxBORDER_SIMPLE);
#endif
}

void GUI_App::UpdateAllStaticTextDarkUI(wxWindow* parent)
{
#ifdef __WINDOWS__
    wxGetApp().UpdateDarkUI(parent);

    auto children = parent->GetChildren();
    for (auto child : children) {
        if (dynamic_cast<wxStaticText*>(child))
            child->SetForegroundColour(m_color_label_default);
    }
#endif
}

void GUI_App::init_fonts()
{
    // BBS: modify font
    m_small_font = Label::Body_10;
    m_bold_font = Label::Body_10.Bold();
    m_normal_font = Label::Body_10;

#ifdef __WXMAC__
    m_small_font.SetPointSize(11);
    m_bold_font.SetPointSize(13);
#endif /*__WXMAC__*/

    // wxSYS_OEM_FIXED_FONT and wxSYS_ANSI_FIXED_FONT use the same as
    // DEFAULT in wxGtk. Use the TELETYPE family as a work-around
    m_code_font = wxFont(wxFontInfo().Family(wxFONTFAMILY_TELETYPE));
    m_code_font.SetPointSize(m_small_font.GetPointSize());
}

void GUI_App::update_fonts(const MainFrame *main_frame)
{
    /* Only normal and bold fonts are used for an application rescale,
     * because of under MSW small and normal fonts are the same.
     * To avoid same rescaling twice, just fill this values
     * from rescaled MainFrame
     */
	if (main_frame == nullptr)
		main_frame = this->mainframe;
    m_normal_font   = Label::Body_14; // BBS: larger font size
    m_small_font    = m_normal_font;
    m_bold_font     = m_normal_font.Bold();
    m_link_font     = m_bold_font.Underlined();
    m_em_unit       = main_frame->em_unit();
    m_code_font.SetPointSize(m_small_font.GetPointSize());
}

void GUI_App::set_label_clr_modified(const wxColour& clr)
{
    return;
    //BBS
    /*
    if (m_color_label_modified == clr)
        return;
    m_color_label_modified = clr;
    const std::string str = encode_color(ColorRGB(clr.Red(), clr.Green(), clr.Blue()));
    app_config->save();
    */
}

void GUI_App::set_label_clr_sys(const wxColour& clr)
{
    return;
    //BBS
    /*
    if (m_color_label_sys == clr)
        return;
    m_color_label_sys = clr;
    const std::string str = encode_color(ColorRGB(clr.Red(), clr.Green(), clr.Blue()));
    app_config->save();
    */
}

bool GUI_App::get_side_menu_popup_status()
{
    return m_side_popup_status;
}

void GUI_App::set_side_menu_popup_status(bool status)
{
    m_side_popup_status = status;
}

std::string GUI_App::link_to_network_check()
{
    std::string url;
    std::string country_code = app_config->get_country_code();


    if (country_code == "US") {
        url = "https://status.bambulab.com";
    }
    else if (country_code == "CN") {
        url = "https://status.bambulab.cn";
    }
    else {
        url = "https://status.bambulab.com";
    }
    //wxLaunchDefaultBrowser(url);
    return url; // ORCA
}

std::string GUI_App::link_to_lan_only_wiki()
{
    std::string url;
    std::string country_code = app_config->get_country_code();

    if (country_code == "US") {
        url = "https://wiki.bambulab.com/en/knowledge-sharing/enable-lan-mode";
    }
    else if (country_code == "CN") {
        url = "https://wiki.bambulab.com/zh/knowledge-sharing/enable-lan-mode";
    }
    else {
        url = "https://wiki.bambulab.com/en/knowledge-sharing/enable-lan-mode";
    }
    //wxLaunchDefaultBrowser(url);
    return url; // ORCA
}

bool GUI_App::tabs_as_menu() const
{
    return false;
}

wxSize GUI_App::get_min_size() const
{
    return wxSize(76*m_em_unit, 49 * m_em_unit);
}

float GUI_App::toolbar_icon_scale(const bool is_limited/* = false*/) const
{
#ifdef __APPLE__
    const float icon_sc = 1.0f; // for Retina display will be used its own scale
#else
    const float icon_sc = m_em_unit * 0.1f;
#endif // __APPLE__

    //return icon_sc;

    const std::string& auto_val = app_config->get("toolkit_size");

    if (auto_val.empty())
        return icon_sc;

    int int_val =  100;
    // correct value in respect to toolkit_size
    int_val = std::min(atoi(auto_val.c_str()), int_val);

    if (is_limited && int_val < 50)
        int_val = 50;

    return 0.01f * int_val * icon_sc;
}

void GUI_App::set_auto_toolbar_icon_scale(float scale) const
{
#ifdef __APPLE__
    const float icon_sc = 1.0f; // for Retina display will be used its own scale
#else
    const float icon_sc = m_em_unit * 0.1f;
#endif // __APPLE__

    long int_val = std::min(int(std::lround(scale / icon_sc * 100)), 100);
    std::string val = std::to_string(int_val);

    app_config->set("toolkit_size", val);
}

// check user printer_presets for the containing information about "Print Host upload"
void GUI_App::check_printer_presets()
{
//BBS
#if 0
    std::vector<std::string> preset_names = PhysicalPrinter::presets_with_print_host_information(preset_bundle->printers);
    if (preset_names.empty())
        return;

    // BBS: remove "print host upload" message dialog
    preset_bundle->physical_printers.load_printers_from_presets(preset_bundle->printers);
#endif
}

void switch_window_pools();
void release_window_pools();

void GUI_App::recreate_GUI(const wxString &msg_name)
{
    BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << "recreate_GUI enter";
    m_is_recreating_gui = true;

    // The palette injects its translated strings once, at creation; drop the cached dialog so the
    // next open rebuilds it in the current locale (and can't outlive the old mainframe).
    if (m_speed_dial_dialog) {
        m_speed_dial_dialog->Destroy();
        m_speed_dial_dialog = nullptr;
    }

    mainframe->shutdown();
    ProgressDialog dlg(msg_name, msg_name, 100, nullptr, wxPD_AUTO_HIDE);
    dlg.Pulse();
    dlg.Update(10, _L("Rebuild") + dots);

    MainFrame *old_main_frame = mainframe;
    struct ClientData : wxClientData
    {
        ~ClientData() { release_window_pools(); }
    };
    old_main_frame->SetClientObject(new ClientData);

    switch_window_pools();
    mainframe = new MainFrame();
    if (is_editor())
        // hide settings tabs after first Layout
        mainframe->select_tab(TAB_ID_PREPARE);
    // Propagate model objects to object list.
    sidebar().obj_list()->init();
    //sidebar().aux_list()->init_auxiliary();
    //mainframe->m_auxiliary->init_auxiliary();
    SetTopWindow(mainframe);

    dlg.Update(30, _L("Rebuild") + dots);
    old_main_frame->Destroy();

    dlg.Update(80, _L("Loading current presets") + dots);
    m_printhost_job_queue.reset(new PrintHostJobQueue(mainframe->printhost_queue_dlg()));
    load_current_presets();
    mainframe->Show(true);
    //mainframe->refresh_plugin_tips();

    dlg.Update(90, _L("Loading a mode view") + dots);

    obj_list()->set_min_height();
    update_mode();

    // clear previous hms query, so that the hms info can use different language
    if (hms_query) hms_query->clear_hms_info();

    //BBS: trigger restore project logic here, and skip confirm
    plater_->trigger_restore_project(1);
    mainframe->prebuild_pages_when_idle();

    // #ys_FIXME_delete_after_testing  Do we still need this  ?
//     CallAfter([]() {
//         // Run the config wizard, don't offer the "reset user profile" checkbox.
//         config_wizard_startup(true);
//     });


    update_publish_status();

    m_is_recreating_gui = false;

    BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << "recreate_GUI exit";
}

void GUI_App::keyboard_shortcuts(ShortcutContext page, wxWindow* parent)
{
    KBShortcutsDialog dlg(parent != nullptr ? parent : mainframe, page);
    dlg.ShowModal();
}

void GUI_App::on_shortcuts_changed()
{
    m_shortcuts->save(*app_config);
    app_config->save();
    if (mainframe == nullptr)
        return;
    mainframe->update_shortcut_labels();
    if (Plater* plater = this->plater(); plater != nullptr) {
        if (GLCanvas3D* canvas = plater->get_view3D_canvas3D(); canvas != nullptr)
            canvas->update_shortcut_tooltips();
#ifdef __WXOSX__
        obj_list()->update_shortcut_accelerators();
#endif
    }
}

void GUI_App::troubleshoot()
{
    TroubleshootDialog dlg;
    if (dlg.ShowModal() == wxID_REMOVE)
         wxGetApp().mainframe->Close(false);
}

void GUI_App::ShowUserGuide() {
    // BBS:Show NewUser Guide
    try {
        bool res = false;
        GuideFrame GuideDlg(this);
                //if (GuideDlg.IsFirstUse())
        res = GuideDlg.run();
if (res) {
            load_current_presets();
            update_publish_status();
            mainframe->refresh_plugin_tips();
            // BBS: remove SLA related message
        }
    } catch (std::exception &) {
        // wxMessageBox(e.what(), "", MB_OK);
    }
}

void GUI_App::ShowDownNetPluginDlg() {
    try {
        auto iter = std::find_if(dialogStack.begin(), dialogStack.end(), [](auto dialog) {
            return dynamic_cast<DownloadProgressDialog *>(dialog) != nullptr;
        });
        if (iter != dialogStack.end())
            return;
        DownloadProgressDialog dlg(_L("Downloading Bambu Network Plug-in"));
        dlg.ShowModal();
    } catch (std::exception &) {
        ;
    }
}

void GUI_App::ShowUserLogin(bool show, const std::string& provider)
{
    // Show user Login Dialog for specified cloud
    if (show) {
        try {
            delete login_dlg;
            auto cloud_agent = m_agent->get_cloud_agent(provider);
            login_dlg        = new ZUserLogin(cloud_agent);
            login_dlg->ShowModal();
        } catch (std::exception &) {
            ;
        }
    } else {
        if (login_dlg)
            login_dlg->EndModal(wxID_OK);
    }
}


void GUI_App::ShowOnlyFilament() {
    // BBS:Show NewUser Guide
    try {
        bool       res = false;
        GuideFrame GuideDlg(this);
        GuideDlg.SetStartPage(GuideFrame::GuidePage::BBL_FILAMENT_ONLY);
        res = GuideDlg.run();
        if (res) {
            load_current_presets();

            // BBS: remove SLA related message
        }
    } catch (std::exception &) {
        // wxMessageBox(e.what(), "", MB_OK);
    }
}



// static method accepting a wxWindow object as first parameter
bool GUI_App::catch_error(std::function<void()> cb,
    //                       wxMessageDialog* message_dialog,
    const std::string& err /*= ""*/)
{
    if (!err.empty()) {
        if (cb)
            cb();
        //         if (message_dialog)
        //             message_dialog->(err, "Error", wxOK | wxICON_ERROR);
        show_error(/*this*/nullptr, err);
        return true;
    }
    return false;
}

// static method accepting a wxWindow object as first parameter
void fatal_error(wxWindow* parent)
{
    show_error(parent, "");
    //     exit 1; // #ys_FIXME
}

#ifdef __WINDOWS__
#ifdef _MSW_DARK_MODE
static void update_scrolls(wxWindow* window)
{
    wxWindowList::compatibility_iterator node = window->GetChildren().GetFirst();
    while (node)
    {
        wxWindow* win = node->GetData();
        if (dynamic_cast<wxScrollHelper*>(win) ||
            dynamic_cast<wxTreeCtrl*>(win) ||
            dynamic_cast<wxTextCtrl*>(win))
            NppDarkMode::SetDarkExplorerTheme(win->GetHWND());

        update_scrolls(win);
        node = node->GetNext();
    }
}
#endif //_MSW_DARK_MODE


#ifdef _MSW_DARK_MODE
void GUI_App::force_menu_update()
{
    NppDarkMode::SetSystemMenuForApp(app_config->get("sys_menu_enabled") == "1");
}
#endif //_MSW_DARK_MODE
#endif //__WINDOWS__

void GUI_App::force_colors_update()
{
#ifdef _MSW_DARK_MODE
#ifdef __WINDOWS__
    NppDarkMode::SetDarkMode(dark_mode());
#if wxVERSION_NUMBER < 3300
    if (WXHWND wxHWND = wxToolTip::GetToolTipCtrl())
        NppDarkMode::SetDarkExplorerTheme((HWND)wxHWND);
#endif
    NppDarkMode::SetDarkTitleBar(mainframe->GetHWND());


    //NppDarkMode::SetDarkExplorerTheme((HWND)mainframe->m_settings_dialog.GetHWND());
    //NppDarkMode::SetDarkTitleBar(mainframe->m_settings_dialog.GetHWND());

#endif // __WINDOWS__
#endif //_MSW_DARK_MODE
    m_force_colors_update = true;
}

// Called after the Preferences dialog is closed and the program settings are saved.
// Update the UI based on the current preferences.
void GUI_App::update_ui_from_settings()
{
    update_label_colours();
    // Upadte UI colors before Update UI from settings
    if (m_force_colors_update) {
        m_force_colors_update = false;
        //UpdateDlgDarkUI(&mainframe->m_settings_dialog);
        //mainframe->m_settings_dialog.Refresh();
        //mainframe->m_settings_dialog.Update();

        if (mainframe) {
#ifdef __WINDOWS__
            mainframe->force_color_changed();
            update_scrolls(mainframe);
            update_scrolls(&mainframe->m_settings_dialog);
#endif //_MSW_DARK_MODE
            update_dark_children_ui(mainframe);
        }
    }

    if (mainframe) {mainframe->update_ui_from_settings();}
}

void GUI_App::persist_window_geometry(wxTopLevelWindow *window, bool default_maximized)
{
    const std::string name = into_u8(window->GetName());

    window->Bind(wxEVT_CLOSE_WINDOW, [=](wxCloseEvent &event) {
        BOOST_LOG_TRIVIAL(info) << __FUNCTION__<< ": received wxEVT_CLOSE_WINDOW, trigger save for window_mainframe";
        window_pos_save(window, "mainframe");
        event.Skip();
    });

    if (window_pos_restore(window, "mainframe", default_maximized)) {
        on_window_geometry(window, [=]() {
            window_pos_sanitize(window);
        });
    } else {
        on_window_geometry(window, [=]() {
            window_pos_center(window);
        });
    }
}

void GUI_App::load_project(wxWindow *parent, wxString& input_file) const
{
    input_file.Clear();
    wxFileDialog dialog(parent ? parent : GetTopWindow(),
        _L("Choose one file (3MF):"),
        app_config->get_last_dir(), "",
        file_wildcards(FT_PROJECT), wxFD_OPEN | wxFD_FILE_MUST_EXIST);

    if (dialog.ShowModal() == wxID_OK)
        input_file = dialog.GetPath();
}

void GUI_App::import_model(wxWindow *parent, wxArrayString& input_files) const
{
    input_files.Clear();
    wxFileDialog dialog(parent ? parent : GetTopWindow(),
#ifdef __APPLE__
        _L("Choose one or more files (3MF/STEP/STL/SVG/OBJ/AMF/USD*/ABC/PLY):"),
#else
        _L("Choose one or more files (3MF/STEP/STL/SVG/OBJ/AMF):"),
#endif
        from_u8(app_config->get_last_dir()), "",
        file_wildcards(FT_MODEL), wxFD_OPEN | wxFD_MULTIPLE | wxFD_FILE_MUST_EXIST);

    if (dialog.ShowModal() == wxID_OK)
        dialog.GetPaths(input_files);
}

void GUI_App::import_zip(wxWindow* parent, wxString& input_file) const
{
    wxFileDialog dialog(parent ? parent : GetTopWindow(),
                        _L("Choose ZIP file") + ":",
                        from_u8(app_config->get_last_dir()), "",
                        file_wildcards(FT_ZIP), wxFD_OPEN | wxFD_FILE_MUST_EXIST);

    if (dialog.ShowModal() == wxID_OK)
        input_file = dialog.GetPath();
}

void GUI_App::load_gcode(wxWindow* parent, wxString& input_file) const
{
    input_file.Clear();
    wxFileDialog dialog(parent ? parent : GetTopWindow(),
        _L("Choose one file (GCODE/3MF):"),
        app_config->get_last_dir(), "",
        file_wildcards(FT_GCODE), wxFD_OPEN | wxFD_FILE_MUST_EXIST);

    if (dialog.ShowModal() == wxID_OK)
        input_file = dialog.GetPath();
}

wxString GUI_App::transition_tridid(int trid_id) const
{
    if (trid_id == VIRTUAL_TRAY_MAIN_ID || trid_id == VIRTUAL_TRAY_DEPUTY_ID)
    {
        assert(0);
        return _L("Ext");
    }

    wxString maping_dict[] = { "A", "B", "C", "D", "E", "F", "G", "H", "I", "J", "K", "L", "M", "N", "O", "P", "Q", "R", "S", "T", "U", "V", "W", "X", "Y", "Z" };

    if (trid_id >= 128 * 4) {
        trid_id -= 128 * 4;
        int id_index = trid_id / 4;
        return wxString::Format("%s", maping_dict[id_index]);
    }
    else if (trid_id >= 0x80 && trid_id <= 0x87) { // n3s
        const char base = 'A' + (trid_id - 128);
        wxString prefix("HT-");
        prefix.append(base);
        return prefix;
    }
    else {
        int id_index = std::clamp((int)ceil(trid_id / 4), 0, 25);
        int id_suffix = trid_id % 4 + 1;
        return wxString::Format("%s%d", maping_dict[id_index], id_suffix);
    }
}

//BBS
void GUI_App::request_login(bool show_user_info, const std::string& provider/* = ORCA_CLOUD_PROVIDER*/)
{
    ShowUserLogin(true, provider);

    if (show_user_info) {
        CallAfter([this, provider] {
            get_login_info(provider);
        });
    }
}

void GUI_App::get_login_info(const std::string& provider/* = ORCA_CLOUD_PROVIDER*/)
{
    if (m_agent) {
        if (m_agent->is_user_login(provider)) {
            std::string login_cmd = m_agent->build_login_cmd(provider);
            wxString strJS = wxString::Format("window.postMessage(%s)", from_u8(login_cmd));
            GUI::wxGetApp().run_script(strJS);
        } else {
            m_agent->user_logout(false, provider);
            std::string logout_cmd = m_agent->build_logout_cmd(provider);
            wxString    strJS      = wxString::Format("window.postMessage(%s)", from_u8(logout_cmd));
            GUI::wxGetApp().run_script(strJS);
        }
        if (WebViewPanel* home = WebViewPanel::if_built())
            home->SetLoginPanelVisibility(true);
    }
}

bool GUI_App::is_user_login(const std::string& provider/* = ORCA_CLOUD_PROVIDER*/)
{
    if (m_agent) {
        return m_agent->is_user_login(provider);
    }
    return false;
}

std::string GUI_App::get_printer_cloud_provider() const
{
    const auto *agent_option = preset_bundle ?
        preset_bundle->printers.get_edited_preset().config.option<ConfigOptionString>("printer_agent") : nullptr;
    const std::string agent_id = resolve_printer_agent_id(agent_option ? agent_option->value : std::string());
    return agent_id == BBL_PRINTER_AGENT_ID ? BBL_CLOUD_PROVIDER : ORCA_CLOUD_PROVIDER;
}



bool GUI_App::check_login(const std::string& provider/* = ORCA_CLOUD_PROVIDER*/)
{
    bool result = false;
    if (m_agent) {
        result = m_agent->is_user_login(provider);
    }

    if (!result) {
        ShowUserLogin(true, provider);
    }
    return result;
}

void GUI_App::request_user_handle(int online_login, const std::string& provider/* = ORCA_CLOUD_PROVIDER*/)
{
    auto evt = new wxCommandEvent(EVT_USER_LOGIN_HANDLE);
    evt->SetInt(online_login);
    evt->SetString(wxString::FromUTF8(provider));
    wxQueueEvent(this, evt);
}

void GUI_App::request_user_login(int online_login, const std::string& provider/* = ORCA_CLOUD_PROVIDER*/)
{
    auto evt = new wxCommandEvent(EVT_USER_LOGIN);
    evt->SetInt(online_login);
    evt->SetString(wxString::FromUTF8(provider));
    wxQueueEvent(this, evt);
}

void GUI_App::post_logout_to_webview(const std::string& provider)
{
    std::string logout_cmd = m_agent->build_logout_cmd(provider);
    if (!logout_cmd.empty()) {
        wxString strJS = wxString::Format("window.postMessage(%s)", logout_cmd);
        GUI::wxGetApp().run_script(strJS);
    }
}

void GUI_App::request_user_logout(const std::string& provider/* = ORCA_CLOUD_PROVIDER*/, bool user_initiated)
{
    if (m_agent && m_agent->is_user_login(provider)) {
        m_agent->user_logout(true, provider);

        if (provider == get_printer_cloud_provider()) {
            m_agent->set_user_selected_machine("");
            if (m_device_manager) {
                m_device_manager->clean_user_info(true);
            }
        }

        if (provider == ORCA_CLOUD_PROVIDER) {
            // Invalidate any handoff still in flight, so a token minted for the signed-out
            // account is never loaded into the pane.
            ++m_cloud_handoff_gen;
            m_cloud_handoff_state.clear();

            // An explicit user sign-out also ends the webview's own cloud session (guide §8).
            // A session the desktop lost on its own must NOT do this: a 2FA user would otherwise
            // loop through the code prompt on every desktop re-login.
            if (user_initiated) {
                if (auto orca = get_orca_cloud_agent(m_agent)) {
                    if (WebViewPanel* home = WebViewPanel::if_built())
                        home->cloud_signed_out(from_u8(orca->build_web_session_signout_url()));
                }
            }

            /* delete old user settings */
            bool     transfer_preset_changes = false;
            wxString header = _L("Some presets are modified.") + "\n" +
                _L("You can keep the modified presets for the new project, discard, or save changes as new presets.");
            wxGetApp().check_and_keep_current_preset_changes(_L("User logged out"), header, ActionButtons::KEEP | ActionButtons::SAVE, &transfer_preset_changes);

            remove_user_presets();
            enable_user_preset_folder(false);
            // A startup fetch still in flight would re-add this user's cloud metadata.
            if (m_startup_cloud_plugin_fetch_thread.joinable())
                m_startup_cloud_plugin_fetch_thread.join();
            Slic3r::PluginManager::instance().unload_cloud_plugins();
            Slic3r::PluginManager::instance().clear_cloud_plugin_metadata();
            Slic3r::PluginManager::instance().set_cloud_user("");
            preset_bundle->load_user_presets(DEFAULT_USER_FOLDER_NAME, ForwardCompatibilitySubstitutionRule::Enable);
            mainframe->update_side_preset_ui();

            // keep this here. refresh_from_catalog is meant to update the dialog UI.
            if (m_plugins_dlg)
                m_plugins_dlg->update_plugin_dialog_ui();

            GUI::wxGetApp().stop_sync_user_preset();
        }

        post_logout_to_webview(provider);
    }
}

int GUI_App::request_user_unbind(std::string dev_id, const std::string& provider/* = ORCA_CLOUD_PROVIDER*/)
{
    int result = -1;
    if (m_agent) {
        result = m_agent->unbind(dev_id);
        BOOST_LOG_TRIVIAL(info) << "request_user_unbind, dev_id = " << dev_id << ", result = " << result;
        return result;
    }
    return result;
}

std::string GUI_App::handle_web_request(std::string cmd)
{
    try {
        //BBS use nlohmann json format
        std::stringstream ss(cmd), oss;
        pt::ptree root, response;
        pt::read_json(ss, root);
        if (root.empty())
            return "";

        boost::optional<std::string> sequence_id = root.get_optional<std::string>("sequence_id");
        boost::optional<std::string> command = root.get_optional<std::string>("command");
        if (command.has_value()) {
            std::string command_str = command.value();
            static const std::unordered_set<std::string> stealth_blocked_info_commands = {
                "get_login_info",
                "get_orca_login_info",
                "get_bambu_login_info",
            };
            static const std::unordered_set<std::string> stealth_blocked_login_commands = {
                "homepage_login_or_register",
                "homepage_orca_login_or_register",
                "homepage_bambu_login_or_register",
            };
            if (app_config->get_stealth_mode() && stealth_blocked_info_commands.count(command_str)) {
                CallAfter([] {
                    if (WebViewPanel* home = WebViewPanel::if_built())
                        home->SendCloudProvidersInfo();
                });
                return "";
            }
            if (app_config->get_stealth_mode() && stealth_blocked_login_commands.count(command_str)) {
                CallAfter([this, command_str] {
                    MessageDialog dlg(mainframe,
                        _L("You are currently in Stealth Mode. To log into the Cloud, you need to disable Stealth Mode first."),
                        _L("Stealth Mode"),
                        wxOK | wxCANCEL | wxCENTRE);
                    dlg.SetButtonLabel(wxID_OK, _L("Quit Stealth Mode"));
                    if (dlg.ShowModal() == wxID_OK) {
                        app_config->set_bool("stealth_mode", false);
                        app_config->save();
                        if (WebViewPanel* home = WebViewPanel::if_built())
                            home->SendCloudProvidersInfo();
                        // Continue with login
                        if (command_str == "homepage_login_or_register")
                            this->request_login(true);
                        else if (command_str == "homepage_orca_login_or_register")
                            this->request_login(true, ORCA_CLOUD_PROVIDER);
                        else if (command_str == "homepage_bambu_login_or_register")
                            this->request_login(true, BBL_CLOUD_PROVIDER);
                    }
                });
                return "";
            }
            if (command_str.compare("request_project_download") == 0) {
                if (root.get_child_optional("data") != boost::none) {
                    pt::ptree data_node = root.get_child("data");
                    boost::optional<std::string> project_id = data_node.get_optional<std::string>("project_id");
                    if (project_id.has_value()) {
                        this->request_project_download(project_id.value());
                    }
                }
            }
            else if (command_str.compare("open_project") == 0) {
                if (root.get_child_optional("data") != boost::none) {
                    pt::ptree data_node = root.get_child("data");
                    boost::optional<std::string> project_id = data_node.get_optional<std::string>("project_id");
                    if (project_id.has_value()) {
                        this->request_open_project(project_id.value());
                    }
                }
            }
            else if (command_str.compare("get_login_info") == 0) {
                CallAfter([this] {
                        get_login_info();
                    });
            }
            else if (command_str.compare("homepage_login_or_register") == 0) {
                CallAfter([this] {
                    this->request_login(true);
                });
            }
            else if (command_str.compare("homepage_logout") == 0) {
                CallAfter([this] {
                    BOOST_LOG_TRIVIAL(info) << "logout: homepage_logout";
                    request_user_logout(ORCA_CLOUD_PROVIDER, /*user_initiated=*/true);
                });
            }
            else if (command_str.compare("get_orca_login_info") == 0) {
                CallAfter([this] { get_login_info(ORCA_CLOUD_PROVIDER); });
            }
            else if (command_str.compare("get_bambu_login_info") == 0) {
                CallAfter([this] { get_login_info(BBL_CLOUD_PROVIDER); });
            }
            else if (command_str.compare("homepage_bambu_login_or_register") == 0) {
                CallAfter([this] { request_login(true, BBL_CLOUD_PROVIDER); });
            }
            else if (command_str.compare("homepage_bambu_logout") == 0) {
                CallAfter([this] {
                    BOOST_LOG_TRIVIAL(info) << "logout: homepage_bambu_logout";
                    request_user_logout(BBL_CLOUD_PROVIDER, /*user_initiated=*/true);
                });
            }
            else if (command_str.compare("homepage_orca_login_or_register") == 0) {
                CallAfter([this] { request_login(true, ORCA_CLOUD_PROVIDER); });
            }
            else if (command_str.compare("homepage_orca_logout") == 0) {
                CallAfter([this] {
                    BOOST_LOG_TRIVIAL(info) << "logout: homepage_orca_logout";
                    request_user_logout(ORCA_CLOUD_PROVIDER, /*user_initiated=*/true);
                });
            }
            else if (command_str.compare("homepage_modeldepot") == 0) {
                CallAfter([this] { open_mall_page_dialog(); });
            }
            else if (command_str.compare("homepage_newproject") == 0) {
                this->request_open_project("<new>");
            }
            else if (command_str.compare("homepage_openproject") == 0) {
                this->request_open_project({});
            }
            else if (command_str.compare("homepage_open_cloud") == 0) {
                this->open_orca_cloud();
            }
            else if (command_str.compare("homepage_close_cloud") == 0) {
                CallAfter([]() {
                    if (WebViewPanel* home = WebViewPanel::if_built())
                        home->set_cloud_mode(false);
                });
            }
            else if (command_str.compare("get_recent_projects") == 0) {
                if (mainframe) {
                    if (WebViewPanel* home = WebViewPanel::if_built()) {
                        home->SendRecentList(INT_MAX);
                    }
                }
            }
            // else if (command_str.compare("modelmall_model_advise_get") == 0) {
            //     if (mainframe && this->app_config->get("staff_pick_switch") == "true") {
            //         if (mainframe->m_webview) {
            //             mainframe->m_webview->SendDesignStaffpick(has_model_mall());
            //         }
            //     }
            // }
            // else if (command_str.compare("modelmall_model_open") == 0) {
            //     if (root.get_child_optional("data") != boost::none) {
            //         pt::ptree data_node = root.get_child("data");
            //         boost::optional<std::string> id = data_node.get_optional<std::string>("id");
            //         if (id.has_value() && mainframe->m_webview) {
            //             mainframe->m_webview->OpenModelDetail(id.value(), m_agent);
            //         }
            //     }
            // }
            else if (command_str.compare("homepage_open_recentfile") == 0) {
                if (root.get_child_optional("data") != boost::none) {
                    pt::ptree data_node = root.get_child("data");
                    boost::optional<std::string> path = data_node.get_optional<std::string>("path");
                    if (path.has_value()) {
                        this->request_open_project(path.value());
                    }
                }
            }
            else if (command_str.compare("homepage_delete_recentfile") == 0) {
                if (root.get_child_optional("data") != boost::none) {
                    pt::ptree                    data_node = root.get_child("data");
                    boost::optional<std::string> path      = data_node.get_optional<std::string>("path");
                    if (path.has_value()) {
                        this->request_remove_project(path.value());
                    }
                }
            }
            else if (command_str.compare("homepage_delete_all_recentfile") == 0) {
                this->request_remove_project("");
            }
            else if (command_str.compare("homepage_explore_recentfile") == 0) {
                if (root.get_child_optional("data") != boost::none) {
                    pt::ptree                    data_node = root.get_child("data");
                    boost::optional<std::string> path      = data_node.get_optional<std::string>("path");
                    if (path.has_value())
                    {
                        boost::filesystem::path NowFile(path.value());

                        std::string FilePath = NowFile.make_preferred().string();
                        desktop_open_any_folder(FilePath);
                    }
                }
            }
            else if (command_str.compare("homepage_open_hotspot") == 0) {
                if (root.get_child_optional("data") != boost::none) {
                    pt::ptree data_node = root.get_child("data");
                    boost::optional<std::string> url = data_node.get_optional<std::string>("url");
                    if (url.has_value()) {
                        this->request_open_project(url.value());
                    }
                }
            }
            else if (command_str.compare("begin_network_plugin_download") == 0) {
                CallAfter([] { wxGetApp().ShowDownNetPluginDlg(); });
            }
            else if (command_str.compare("get_web_shortcut") == 0) {
                if (root.get_child_optional("key_event") != boost::none) {
                    pt::ptree key_event_node = root.get_child("key_event");
                    auto keyCode = key_event_node.get<int>("key");
                    auto ctrlKey = key_event_node.get<bool>("ctrl");
                    auto shiftKey = key_event_node.get<bool>("shift");
                    auto cmdKey = key_event_node.get<bool>("cmd");

                    wxKeyEvent e(wxEVT_CHAR_HOOK);
#ifdef __APPLE__
                    e.SetControlDown(cmdKey);
                    e.SetRawControlDown(ctrlKey);
#else
                    e.SetControlDown(ctrlKey);
#endif
                    e.SetShiftDown(shiftKey);
                    keyCode     = keyCode == 188 ? ',' : keyCode;
                    e.m_keyCode = keyCode;
                    e.SetEventObject(mainframe);
                    wxPostEvent(mainframe, e);
                }
            }
            else if (command_str.compare("userguide_wiki_open") == 0) {
                if (root.get_child_optional("data") != boost::none) {
                    pt::ptree                    data_node = root.get_child("data");
                    boost::optional<std::string> path      = data_node.get_optional<std::string>("url");
                    if (path.has_value()) {
                        wxLaunchDefaultBrowser(path.value());
                    }
                }
            }
            else if (command_str.compare("homepage_open_ccabin") == 0) {
                if (root.get_child_optional("data") != boost::none) {
                    pt::ptree                    data_node = root.get_child("data");
                    boost::optional<std::string> path      = data_node.get_optional<std::string>("file");
                    if (path.has_value()) {
                        std::string Fullpath = resources_dir() + "/web/homepage/model/" + path.value();

                        this->request_open_project(Fullpath);
                    }
                }
            }
            else if (command_str.compare("common_openurl") == 0) {
                boost::optional<std::string> path      = root.get_optional<std::string>("url");
                if (path.has_value()) {
                    wxLaunchDefaultBrowser(path.value());
                }
            } 
            else if (command_str.compare("homepage_makerlab_get") == 0) {
                //if (mainframe->m_webview) { mainframe->m_webview->SendMakerlabList(); }
            }
            else if (command_str.compare("makerworld_model_open") == 0) 
            {
                if (root.get_child_optional("model") != boost::none) {
                    pt::ptree                    data_node = root.get_child("model");
                    boost::optional<std::string> path      = data_node.get_optional<std::string>("url");
                    if (path.has_value()) 
                    { 
                        wxString realurl = from_u8(url_decode(path.value()));
                        wxGetApp().request_model_download(realurl);
                    }
                }
            }
        }
    }
    catch (...) {
        BOOST_LOG_TRIVIAL(warning) << "parse json cmd failed " << cmd;
        return "";
    }
    return "";
}

void GUI_App::open_orca_cloud(const std::string& next)
{
    // Remembered so a login while the pane is open re-seeds the same page rather than the default.
    m_cloud_open_path = next;
    // Deferred: set_cloud_mode() may create the second native webview, so this must not run inside
    // the caller's frame (a webview script-message callback or an ImGui frame).
    CallAfter([this]() {
        if (mainframe != nullptr)
            mainframe->select_tab(TAB_ID_HOME);
        // The Home page is built lazily, so the tab switch may not have created it yet: ensure() builds
        // it if needed, matching what showing the tab does, rather than dropping the open request.
        if (WebViewPanel* home = WebViewPanel::ensure())
            home->set_cloud_mode(true, cloud_webview_handoff(m_cloud_open_path), cloud_page_url(m_agent, m_cloud_open_path));
    });
}

void GUI_App::handle_script_message(std::string msg, const std::string& provider)
{
    try {
        json j = json::parse(msg);
        if (j.contains("command")) {
            wxString cmd = j["command"];
            if (cmd == "user_login") {
                if (m_agent) {
                    m_agent->change_user(j.dump(), provider);
                    if (m_agent->is_user_login(provider)) {
                        request_user_login(1, provider);
                    }
                }
            }
        }
    }
    catch (...) {
        ;
    }
}

void GUI_App::request_model_download(wxString url)
{
    if (plater_) {
        plater_->request_model_download(url);
    }
}

//BBS download project by project id
void GUI_App::download_project(std::string project_id)
{
    if (plater_) {
        plater_->request_download_project(project_id);
    }
}

void GUI_App::request_project_download(std::string project_id)
{
    if (!check_login()) return;

    download_project(project_id);
}

void GUI_App::request_open_project(std::string project_id)
{
    if (plater()->is_background_process_slicing()) {
        Slic3r::GUI::show_info(nullptr, _L("new or open project file is not allowed during the slicing process!"), _L("Open Project"));
        return;
    }

    if (project_id == "<new>")
        plater()->new_project();
    else if (project_id.empty())
        plater()->load_project();
    else if (std::find_if_not(project_id.begin(), project_id.end(),
        [](char c) { return std::isdigit(c); }) == project_id.end())
        ;
    else if (boost::algorithm::starts_with(project_id, "http"))
        ;
    else
        CallAfter([this, project_id] { mainframe->open_recent_project(-1, wxString::FromUTF8(project_id)); });
}

void GUI_App::request_remove_project(std::string project_id)
{
    mainframe->remove_recent_project(-1, wxString::FromUTF8(project_id));
}

void GUI_App::handle_http_error(unsigned int status, std::string body, const std::string& provider)
{
    // tips body size must less than 1024
    auto evt = new wxCommandEvent(EVT_HTTP_ERROR);
    evt->SetInt(status);
    // Encode provider into the event string alongside body
    json evt_data;
    evt_data["body"] = body;
    evt_data["provider"] = provider;
    evt->SetString(wxString::FromUTF8(evt_data.dump()));
    wxQueueEvent(this, evt);
}

static std::mutex conflict_ids_mutex;

void GUI_App::on_http_error(wxCommandEvent &evt)
{
    int status = evt.GetInt();
    std::string provider = "";
    std::string body_str;

    // Extract provider and body from event data
    try {
        auto evt_str = evt.GetString().utf8_string();
        if (!evt_str.empty()) {
            json evt_data = json::parse(evt_str);
            if (evt_data.contains("provider"))
                provider = evt_data["provider"].get<std::string>();
            if (evt_data.contains("body"))
                body_str = evt_data["body"].get<std::string>();
        }
    } catch (...) {}

    int code = 0;
    std::string error;
    if (status >= 400 && status < 500) {
        try {
            if (!body_str.empty()) {
                json j = json::parse(body_str);
                if (j.contains("code")) {
                    if (!j["code"].is_null())
                        code = j["code"].get<int>();
                }
                if (j.contains("error"))
                    if (!j["error"].is_null())
                        error = j["error"].get<std::string>();
            }
        } catch (...) {}
    }

    // Version limit
    if (code == HttpErrorVersionLimited) {
        MessageDialog msg_dlg(nullptr, _L("The version of Orca Slicer is too low and needs to be updated to the latest version before it can be used normally."), "", wxAPPLY | wxOK);
        if (msg_dlg.ShowModal() == wxOK) {
        }
    }

    // request login
    if (status == 401) {
        if (m_agent) {
            if (!provider.empty() && m_agent->is_user_login(provider)) {
                if (std::chrono::steady_clock::now() - m_last_401_error_time > 30s) {
                    BOOST_LOG_TRIVIAL(warning) << "logout: http error 401.";
                    // Involuntary: a 401 means the desktop session was rejected. Leave the
                    // webview's own session alone (guide §8).
                    this->request_user_logout(provider, /*user_initiated=*/false);

                    if (!m_show_http_error_msgdlg) {
                        MessageDialog msg_dlg(nullptr, _L("Login information expired. Please login again."), "", wxAPPLY | wxOK);
                        m_show_http_error_msgdlg = true;
                        auto modal_result        = msg_dlg.ShowModal();
                        if (modal_result == wxOK || modal_result == wxCLOSE) {
                            m_show_http_error_msgdlg = false;
                            return;
                        }
                    }

                    m_last_401_error_time = std::chrono::steady_clock::now();
                } else {
                    BOOST_LOG_TRIVIAL(warning) << "401 encountered within grace period, suppressing logout";
                }
            }
        }
        return;
    }

    // No need to show dialog for 410: 410 means resource has been deleted from the server.
    if (status == 410) {
        BOOST_LOG_TRIVIAL(info) << "Http error 410.";
        return;
    }

    if (status == 409 && provider == ORCA_CLOUD_PROVIDER) {
        BOOST_LOG_TRIVIAL(info) << "Http error 409.";
        // Parse the conflict body to extract the error code and server profile id
        int conflict_code = 0;
        std::string conflict_setting_id;
        std::string conflict_preset_name;
        try {
            json conflict_body = json::parse(body_str);
            if (conflict_body.contains("code"))
                conflict_code = conflict_body["code"].get<int>();
            if (conflict_body.contains("server_profile") && conflict_body["server_profile"].contains("id")
                && conflict_body["server_profile"]["id"].is_string())
                conflict_setting_id = conflict_body["server_profile"]["id"].get<std::string>();
            // The local preset name is injected into the conflict body by the agent (sync_push),
            // since the server response itself omits it for tombstone (-3) conflicts.
            if (conflict_body.contains("name") && conflict_body["name"].is_string())
                conflict_preset_name = conflict_body["name"].get<std::string>();
        } catch (...) {
            BOOST_LOG_TRIVIAL(warning) << "Failed to parse 409 conflict body.";
        }
        // Capture the user id up front so the force-push closure does not have to touch m_agent.
        std::string conflict_user_id = m_agent ? m_agent->get_user_id() : std::string();
        auto* plater = wxGetApp().plater();
        if (plater != nullptr && wxGetApp().imgui()->display_initialized()) {
            std::string text;

            // Name the specific preset in the header so the user knows which one conflicts.
            // The agent injects the local preset name into every 409 conflict body, so this is
            // normally populated; fall back to a generic header if it is somehow missing.
            const std::string header = conflict_preset_name.empty()
                ? _u8L("Cloud sync conflict:")
                : format(_u8L("Cloud sync conflict for preset \"%s\":"), conflict_preset_name);

            switch (conflict_code) {
            case -1:
                text = header + " " + _u8L("This preset has a newer version in OrcaCloud.\n"
                            "Pull downloads the cloud copy. Force push overwrites it with your local preset.");
                break;
            case -2:
                text = header + " " + _u8L("A preset with this name already exists in OrcaCloud.\n"
                            "Pull downloads the cloud copy. Force push overwrites it with your local preset.");
                break;
            case -3:
                text = header + " " + _u8L("A preset with the same name was previously deleted from the cloud.\n"
                            "Delete will delete your local preset. Force push overwrites it with your local preset.");
                break;
            default:
                text = header + " " + _u8L("There was an unexpected or unidentified preset conflict.\n"
                            "Pull downloads the cloud copy. Force push overwrites it with your local preset.");
                break;
            };

            plater->get_notification_manager()->push_orca_sync_conflict_notification(
                text, conflict_code,
                [this](wxEvtHandler*) {
                    // Runs on the GUI thread (on_http_error is a queued wx event); restart_sync_user_preset()
                    // already joins the old sync thread off the UI thread, so no extra thread is needed here.
                    if (is_closing() || !m_agent || !preset_bundle)
                        return false;
                    BOOST_LOG_TRIVIAL(info) << "Pulling Orca Cloud settings to resolve sync conflict.";
                    restart_sync_user_preset();
                    return true;
                },
                [this, conflict_setting_id, conflict_preset_name, conflict_user_id](wxEvtHandler*) {
                    if (mainframe == nullptr)
                        return false;
                    const wxString confirm_msg = conflict_preset_name.empty()
                        ? _L("Force push will overwrite the cloud copy with your local preset changes.\nDo you want to continue?")
                        : format_wxstr(_L("Force push will overwrite the cloud copy of preset \"%s\" with your local changes.\nDo you want to continue?"),
                                       conflict_preset_name);
                    MessageDialog dlg(mainframe, confirm_msg, _L("Resolve cloud sync conflict"),
                                      wxCENTER | wxYES_NO | wxNO_DEFAULT | wxICON_WARNING);
                    if (dlg.ShowModal() != wxID_YES)
                        return false;

                    std::string setting_id = conflict_setting_id;
                    if (setting_id.empty()) {
                        setting_id = OrcaCloudServiceAgent::generate_uuid_for_setting_id(conflict_preset_name, conflict_user_id);
                        BOOST_LOG_TRIVIAL(info) << "conflict setting id empty, generated one: " << setting_id;
                    }

                    force_push_conflicting_preset(setting_id);
                    return true;
                });
        }
        return;
    }

    // Show general error notification for Orca Cloud API failures (not Bambu)
    if (provider == ORCA_CLOUD_PROVIDER && status >= 400 && code != HttpErrorVersionLimited) {
        BOOST_LOG_TRIVIAL(warning) << "API call to OrcaCloud failed with status=" << status;
    }
}

void GUI_App::enable_user_preset_folder(bool enable)
{
    if (enable) {
        std::string user_id = m_agent->get_user_id();
        app_config->set("preset_folder", user_id);
        GUI::wxGetApp().preset_bundle->update_user_presets_directory(user_id);
        PluginManager::instance().set_cloud_user(user_id);
        m_cloud_delete_queue.start_session(user_id);
    } else {
        BOOST_LOG_TRIVIAL(info) << "preset_folder: set to empty";
        app_config->set("preset_folder", "");
        GUI::wxGetApp().preset_bundle->update_user_presets_directory(DEFAULT_USER_FOLDER_NAME);
        PluginManager::instance().set_cloud_user("");
        m_cloud_delete_queue.start_session("");
    }
}

void GUI_App::on_update_machine_list(wxCommandEvent &evt)
{
    /* DeviceManager* dev = Slic3r::GUI::wxGetApp().getDeviceManager();
     if (dev) {
         dev->add_user_subscribe();
     }*/
}

wxString GUI_App::cloud_webview_handoff(const std::string& next)
{
    // The cloud pane loads the Start URL, not a token: the page checks the webview's own session
    // and asks for a handoff itself (guide §4). Signed out, user_id is omitted and the page will
    // post request_web_session, which is what opens the desktop login dialog.
    auto orca = get_orca_cloud_agent(m_agent);
    if (!orca)
        return {};
    return from_u8(orca->build_web_session_start_url(next));
}

void GUI_App::request_cloud_web_session(const std::string& state)
{
    if (state.empty())
        return;

    // Only the newest request counts: a newer state supersedes any mint or login still in flight.
    m_cloud_handoff_state = state;
    const uint64_t gen    = ++m_cloud_handoff_gen;

    auto orca = get_orca_cloud_agent(m_agent);
    if (!orca || !orca->is_user_login()) {
        // Desktop signed out: open the desktop login dialog and stop here. On success
        // on_user_login_handle reloads the Start URL, which makes the page request again; on
        // cancel nothing happens (the guide's "on cancel, do nothing"). The newest state is
        // already stored, so a repeat request while the dialog is open is dropped rather than
        // stacking another dialog.
        if (!login_dlg || !login_dlg->IsShown())
            request_login(true, ORCA_CLOUD_PROVIDER);
        return;
    }

    mint_cloud_web_session(state, gen);
}

void GUI_App::mint_cloud_web_session(const std::string& state, uint64_t gen)
{
    auto orca = get_orca_cloud_agent(m_agent);
    if (!orca)
        return;

    // The endpoint call blocks on network I/O (and possibly a cross-process token refresh), so
    // it must not run on the UI thread. Hand off to a worker and marshal the token back.
    boost::thread([this, orca, state, gen]() {
        std::string  token_hash;
        std::string  error_code;
        unsigned int http_code = 0;
        orca->request_web_session_handoff(token_hash, error_code, http_code);

        if (is_closing())
            return;

        if (token_hash.empty()) {
            // No token: 401 after retry, 409/429/503 or a transport error. The page owns its own
            // "Sign-in link expired"/"Try again" UI; the desktop stays silent. Never log the body
            // (it may echo account data), only the status/error code.
            BOOST_LOG_TRIVIAL(warning) << "cloud web session handoff not minted - http_code=" << http_code
                                       << " error_code=" << error_code;
            return;
        }

        GUI::wxGetApp().CallAfter([this, state, gen, token_hash]() {
            on_cloud_web_session_minted(state, gen, token_hash);
        });
    }).detach();
}

void GUI_App::on_cloud_web_session_minted(const std::string& state, uint64_t gen, const std::string& token_hash)
{
    if (is_closing())
        return;
    // Drop a result for a superseded request (a newer request_web_session, login or sign-out).
    if (gen != m_cloud_handoff_gen || state != m_cloud_handoff_state)
        return;
    if (token_hash.empty())
        return;

    auto orca = get_orca_cloud_agent(m_agent);
    if (!orca)
        return;

    // Load the Complete URL in the SAME webview that posted request_web_session, because the
    // state lives in that webview's session storage (guide §3/§7).
    if (WebViewPanel* home = WebViewPanel::if_built())
        home->load_cloud_url(from_u8(orca->build_web_session_complete_url(token_hash, state)));
}

void GUI_App::on_user_login_handle(wxCommandEvent &evt)
{
    if (!m_agent) { return; }
    if (app_config->get_stealth_mode()) {
        BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << ": stealth mode enabled, skipping cloud connection";
        return;
    }

    int online_login = evt.GetInt();
    std::string provider = evt.GetString().ToStdString();
    if (provider.empty()) provider = ORCA_CLOUD_PROVIDER;

    // Reset 401 grace period so transient token-propagation 401s
    // during login warmup don't trigger immediate logout.
    m_last_401_error_time = std::chrono::steady_clock::now();

    m_agent->connect_server();
    // get machine list
    DeviceManager* dev = Slic3r::GUI::wxGetApp().getDeviceManager();
    if (!dev) return;

    boost::thread update_thread = boost::thread([dev, provider] {
        dev->update_user_machine_list_info(provider);
    });

    if (online_login && provider == ORCA_CLOUD_PROVIDER) {
        // The steps below run synchronously on the UI thread (cloud plugin fetch and
        // user-preset load both block on network/disk). Show an indeterminate progress
        // dialog so the window isn't frozen without feedback. Percentages are cosmetic
        // milestones, not measured progress.
        ProgressDialog dlg(_L("Loading"), _L("Syncing your account…"), 100, mainframe, wxPD_AUTO_HIDE | wxPD_APP_MODAL);

        dlg.Update(10, _L("Migrating presets…"));
        maybe_migrate_user_presets_on_login();
        remove_user_presets();
        enable_user_preset_folder(true);

        dlg.Update(40, _L("Fetching plugins…"));
        PluginManager::instance().fetch_plugins_from_cloud();
        if (m_plugins_dlg)
            m_plugins_dlg->update_plugin_dialog_ui();

        dlg.Update(70, _L("Loading user presets…"));
        preset_bundle->load_user_presets(m_agent->get_user_id(provider), ForwardCompatibilitySubstitutionRule::Enable);
        mainframe->update_side_preset_ui();

        dlg.Update(100);
        GUI::wxGetApp().mainframe->show_sync_dialog();
    }

    // Ensure sync thread starts after login completes (regardless of login type).
    // Safe: start_sync_user_preset() has a dedup guard (m_user_sync_token) to prevent duplicate threads.
    if (app_config->get("sync_user_preset") == "true") {
        start_sync_user_preset();
    }

    // Re-seed the embedded OrcaCloud pane if it is already open, so it picks up the new session
    // without waiting for the next open. On a fresh login or account switch this invalidates any
    // in-flight handoff for the previous account and loads the Start URL with the new user_id, so
    // the page drops the old account and re-requests (guide §8).
    ++m_cloud_handoff_gen;
    m_cloud_handoff_state.clear();
    if (WebViewPanel* home = WebViewPanel::if_built())
        if (home->cloud_mode_active())
            home->set_cloud_mode(true, cloud_webview_handoff(m_cloud_open_path));
}


void GUI_App::check_track_enable()
{
    // Orca: telemetry only exists on the BBL cloud agent; always disable it.
    if (m_agent) {
        m_agent->track_enable(false);
        m_agent->track_remove_files();
    }
}

void GUI_App::on_user_login(wxCommandEvent &evt)
{
    if (!m_agent) { return; }
    int online_login = evt.GetInt();
    std::string provider = evt.GetString().ToStdString();
    if (provider.empty()) provider = ORCA_CLOUD_PROVIDER;

    // check privacy before handle
    check_privacy_version(online_login, provider);
    check_track_enable();
}

bool GUI_App::is_studio_active()
{
    auto curr_time = std::chrono::system_clock::now();
    auto diff = std::chrono::duration_cast<std::chrono::milliseconds>(curr_time - last_active_point);
    if (diff.count() < STUDIO_INACTIVE_TIMEOUT) {
        return true;
    }
    return false;
}

void GUI_App::reset_to_active()
{
    last_active_point = std::chrono::system_clock::now();
}

void GUI_App::check_update(bool show_tips, int by_user)
{
    if (version_info.version_str.empty()) return;
    if (version_info.url.empty()) return;

    auto curr_version = Semver::parse(SLIC3R_VERSION);
    auto remote_version = Semver::parse(version_info.version_str);
    if (curr_version && remote_version && (*remote_version > *curr_version)) {
        if (version_info.force_upgrade) {
            wxGetApp().app_config->set_bool("force_upgrade", version_info.force_upgrade);
            wxGetApp().app_config->set("upgrade", "force_upgrade", true);
            wxGetApp().app_config->set("upgrade", "description", version_info.description);
            wxGetApp().app_config->set("upgrade", "version", version_info.version_str);
            wxGetApp().app_config->set("upgrade", "url", version_info.url);
            GUI::wxGetApp().enter_force_upgrade();
        }
        else {
            GUI::wxGetApp().request_new_version(by_user);
        }
    } else {
        wxGetApp().app_config->set("upgrade", "force_upgrade", false);
        if (show_tips)
            this->no_new_version();
    }
}

void GUI_App::check_new_version(bool show_tips, int by_user)
{
    return; // orca: not used, see check_new_version_sf
    std::string platform = "windows";

#ifdef __WINDOWS__
    platform = "windows";
#endif
#ifdef __APPLE__
    platform = "macos";
#endif
#ifdef __LINUX__
    platform = "linux";
#endif
    std::string query_params = (boost::format("?name=slicer&version=%1%&guide_version=%2%")
        % VersionInfo::convert_full_version(SLIC3R_VERSION)
        % VersionInfo::convert_full_version("0.0.0.1")
        ).str();

    std::string url = get_http_url(app_config->get_country_code()) + query_params;
    Slic3r::Http http = Slic3r::Http::get(url);

    http.header("accept", "application/json")
        .timeout_connect(TIMEOUT_CONNECT)
        .timeout_max(TIMEOUT_RESPONSE)
        .on_complete([this, show_tips, by_user](std::string body, unsigned) {
        try {
            json j = json::parse(body);
            if (j.contains("message")) {
                if (j["message"].get<std::string>() == "success") {
                    if (j.contains("software")) {
                        if (j["software"].empty() && show_tips) {
                            this->no_new_version();
                        }
                        else {
                            if (j["software"].contains("url")
                                && j["software"].contains("version")
                                && j["software"].contains("description")) {
                                version_info.url = j["software"]["url"].get<std::string>();
                                version_info.version_str = j["software"]["version"].get<std::string>();
                                version_info.description = j["software"]["description"].get<std::string>();
                            }
                            if (j["software"].contains("force_update")) {
                                version_info.force_upgrade = j["software"]["force_update"].get<bool>();
                            }
                            CallAfter([this, show_tips, by_user](){
                                this->check_update(show_tips, by_user);
                            });
                        }
                    }
                }
            }
        }
        catch (...) {
            ;
        }
            })
        .on_error([this](std::string body, std::string error, unsigned int status) {
            handle_http_error(status, body);
            BOOST_LOG_TRIVIAL(error) << "check new version error" << body;
    }).perform();
}

//parse the string, if it doesn't contain a valid version string, return invalid version.
Semver get_version(const std::string& str, const std::regex& regexp) {
    std::smatch match;
    if (std::regex_match(str, match, regexp)) {
        std::string version_cleaned = match[0];
        const boost::optional<Semver> version = Semver::parse(version_cleaned);
        if (version.has_value()) {
            return *version;
        }
    }
    return Semver::invalid();
}

namespace
{

struct UpdaterQuery
{
    std::string iid;
    std::string version;
    std::string os;
    std::string arch;
    std::string os_info;
};

std::string detect_updater_os_info()
{
    wxString description = wxPlatformInfo::Get().GetOperatingSystemDescription();
#if defined(__LINUX__) || defined(__linux__)
    wxLinuxDistributionInfo distro = wxGetLinuxDistributionInfo();
    if (!distro.Id.empty()) {
        wxString normalized = distro.Id;
        if (!distro.Release.empty())
            normalized << " " << distro.Release;
        normalized.Trim(true);
        normalized.Trim(false);
        if (!normalized.empty())
            description = normalized;
    }
#endif
    if (description.empty())
        description = wxGetOsDescription();

    //Orca: workaround: wxGetOsVersion can't recognize Windows 11
    // For Windows, use actual version numbers to properly detect Windows 11
    // Windows 11 starts at build 22000
#if defined(_WIN32)
    int major = 0, minor = 0, micro = 0;
    wxGetOsVersion(&major, &minor, &micro);
    if (micro >= 22000) {
        // replace Windows 10 with Windows 11
        description.Replace("Windows 10", "Windows 11");
    }
#endif
    std::string os_info = description.ToStdString();
    boost::replace_all(os_info, "\r", " ");
    boost::replace_all(os_info, "\n", " ");
    boost::algorithm::trim(os_info);
    if (os_info.size() > 120)
        os_info.resize(120);
    boost::algorithm::to_lower(os_info);
    return os_info;
}

std::string detect_updater_version()
{
    return SoftFever_VERSION;
}

std::string detect_updater_iid(AppConfig* config)
{
    if (config == nullptr)
        return {};
    return instance_id::ensure(*config);
}

std::string encode_uri_component(const std::string& value)
{
    static constexpr const char* hex = "0123456789ABCDEF";
    std::string out;
    out.reserve(value.size());
    for (unsigned char ch : value) {
        if ((ch >= 'A' && ch <= 'Z') ||
            (ch >= 'a' && ch <= 'z') ||
            (ch >= '0' && ch <= '9') ||
            ch == '-' || ch == '_' || ch == '.' || ch == '~' ||
            ch == '!' || ch == '*' || ch == '(' || ch == ')' || ch == '\'') {
            out.push_back(static_cast<char>(ch));
        } else {
            out.push_back('%');
            out.push_back(hex[(ch >> 4) & 0xF]);
            out.push_back(hex[ch & 0xF]);
        }
    }
    return out;
}

std::string build_updater_query(const UpdaterQuery& query)
{
    std::vector<std::pair<std::string, std::string>> params;

    auto add_param = [&params](const char* key, const std::string& value) {
        if (!value.empty())
            params.emplace_back(key, encode_uri_component(value));
    };

    add_param("iid", query.iid);
    add_param("v", query.version);
    add_param("os", query.os);
    add_param("arch", query.arch);
    add_param("os_info", query.os_info);

    std::sort(params.begin(), params.end(), [](const auto& lhs, const auto& rhs) {
        return lhs.first < rhs.first;
    });

    if (params.empty())
        return {};

    std::string encoded;
    for (size_t idx = 0; idx < params.size(); ++idx) {
        if (idx > 0)
            encoded.push_back('&');
        encoded += params[idx].first;
        encoded.push_back('=');
        encoded += params[idx].second;
    }
    return encoded;
}

std::string base64url_encode(const unsigned char* data, std::size_t length)
{
    std::string encoded;
    encoded.resize(boost::beast::detail::base64::encoded_size(length));
    encoded.resize(boost::beast::detail::base64::encode(encoded.data(), data, length));
    std::replace(encoded.begin(), encoded.end(), '+', '-');
    std::replace(encoded.begin(), encoded.end(), '/', '_');
    while (!encoded.empty() && encoded.back() == '=')
        encoded.pop_back();
    return encoded;
}

std::optional<std::vector<unsigned char>> load_signature_key()
{
#if ORCA_UPDATER_SIG_KEY_AVAILABLE
    std::string key = ORCA_UPDATER_SIG_KEY_B64;
    boost::algorithm::trim(key);
    if (key.empty())
        return std::nullopt;

    key.erase(std::remove_if(key.begin(), key.end(), [](unsigned char ch) { return std::isspace(ch); }), key.end());
    std::replace(key.begin(), key.end(), '-', '+');
    std::replace(key.begin(), key.end(), '_', '/');
    while (key.size() % 4 != 0)
        key.push_back('=');

    std::string decoded;
    decoded.resize(boost::beast::detail::base64::decoded_size(key.size()));
    auto decode_result = boost::beast::detail::base64::decode(decoded.data(), key.data(), key.size());
    if (!decode_result.second)
        return std::nullopt;
    decoded.resize(decode_result.first);

    return std::vector<unsigned char>(decoded.begin(), decoded.end());
#else
    return std::nullopt;
#endif
}

const std::optional<std::vector<unsigned char>>& get_signature_key()
{
    static std::optional<std::vector<unsigned char>> cached;
    static bool loaded = false;
    if (!loaded) {
        cached = load_signature_key();
        loaded = true;
    }
    return cached;
}

std::string extract_path_from_url(const std::string& url)
{
    if (url.empty())
        return "/latest";

    std::string path;
    const auto scheme_pos = url.find("://");
    if (scheme_pos != std::string::npos) {
        const auto path_pos = url.find('/', scheme_pos + 3);
        if (path_pos != std::string::npos)
            path = url.substr(path_pos);
        else
            path = "/";
    } else {
        path = url;
    }

    const auto fragment_pos = path.find('#');
    if (fragment_pos != std::string::npos)
        path = path.substr(0, fragment_pos);

    const auto query_pos = path.find('?');
    if (query_pos != std::string::npos)
        path = path.substr(0, query_pos);

    if (path.empty())
        path = "/";
    return path;
}

void maybe_attach_updater_signature(Http& http, const std::string& canonical_query, const std::string& request_url)
{
    if (canonical_query.empty())
        return;

    const auto& key = get_signature_key();
    if (!key || key->empty())
        return;

    const auto now   = std::chrono::time_point_cast<std::chrono::milliseconds>(std::chrono::system_clock::now());
    const std::string timestamp = std::to_string(now.time_since_epoch().count());
    const std::string path      = extract_path_from_url(request_url);

    std::string string_to_sign = "GET\n";
    string_to_sign += path;
    string_to_sign += "\n";
    string_to_sign += canonical_query;
    string_to_sign += "\n";
    string_to_sign += timestamp;

    unsigned int digest_length = 0;
    unsigned char digest[EVP_MAX_MD_SIZE] = {};
    if (HMAC(EVP_sha256(), key->data(), static_cast<int>(key->size()),
             reinterpret_cast<const unsigned char*>(string_to_sign.data()),
             string_to_sign.size(), digest, &digest_length) == nullptr || digest_length == 0)
        return;

    const std::string signature = base64url_encode(digest, digest_length);
    http.header("X-Orca-Ts", timestamp);
    http.header("X-Orca-Sig", "v1:" + signature);
}

} // namespace

void GUI_App::check_new_version_sf(bool show_tips, int by_user)
{
    AppConfig* app_config = wxGetApp().app_config;
    bool       check_stable_only = app_config->get_bool("check_stable_update_only");
    auto version_check_url = app_config->version_check_url();

    UpdaterQuery query{
        detect_updater_iid(app_config),
        detect_updater_version(),
        platform_os_type(),
        platform_architecture(),
        detect_updater_os_info()
    };

    const std::string query_string = build_updater_query(query);
    if (!query_string.empty()) {
        const bool has_query = version_check_url.find('?') != std::string::npos;
        if (!has_query)
            version_check_url.push_back('?');
        else if (!version_check_url.empty() && version_check_url.back() != '&' && version_check_url.back() != '?')
            version_check_url.push_back('&');
        version_check_url += query_string;
    }

    auto http = Http::get(version_check_url);
    maybe_attach_updater_signature(http, query_string, version_check_url);

    http.header("accept", "application/vnd.github.v3+json")
        .timeout_connect(5)
        .timeout_max(10)
        .on_error([&](std::string body, std::string error, unsigned http_status) {
          (void)body;
          BOOST_LOG_TRIVIAL(error) << format("Error getting: `%1%`: HTTP %2%, %3%", "check_new_version_sf", http_status,
                                             error);
        })
        .on_complete([this, by_user, check_stable_only](std::string body, unsigned http_status) {
          if (http_status != 200)
            return;
          try {
            boost::trim(body);
            if (body.empty()) {
                if (by_user != 0)
                    this->no_new_version();
                return;
            }

            boost::property_tree::ptree root;
            std::stringstream           json_stream(body);
            boost::property_tree::read_json(json_stream, root);

            std::regex matcher("[0-9]+\\.[0-9]+(\\.[0-9]+)*(-[A-Za-z0-9]+)?(\\+[A-Za-z0-9]+)?");
            Semver    current_version = get_version(SoftFever_VERSION, matcher);
            Semver    best_pre(0, 0, 0);
            Semver    best_release(0, 0, 0);
            bool      best_pre_valid = false;
            bool      best_release_valid = false;
            std::string best_pre_url;
            std::string best_release_url;
            std::string best_release_content;
            std::string best_pre_content;

            auto consider_release = [&](const boost::property_tree::ptree& node) {
                auto tag_opt = node.get_optional<std::string>("tag_name");
                if (!tag_opt)
                    return;

                std::string tag = *tag_opt;
                if (!tag.empty() && tag.front() == 'v')
                    tag.erase(0, 1);

                Semver tag_version = get_version(tag, matcher);
                if (!tag_version.valid())
                    return;

                const bool is_prerelease = node.get_optional<bool>("prerelease").get_value_or(false);
                const std::string html_url = node.get_optional<std::string>("html_url").get_value_or(std::string());
                const std::string body_copy = node.get_optional<std::string>("body").get_value_or(std::string());

                if (is_prerelease) {
                    if (!best_pre_valid || best_pre < tag_version) {
                        best_pre        = tag_version;
                        best_pre_url    = html_url;
                        best_pre_content = body_copy;
                        best_pre_valid  = true;
                    }
                } else {
                    if (!best_release_valid || best_release < tag_version) {
                        best_release         = tag_version;
                        best_release_url     = html_url;
                        best_release_content = body_copy;
                        best_release_valid   = true;
                    }
                }
            };

            if (root.get_optional<std::string>("tag_name")) {
                consider_release(root);
            } else {
                for (const auto& child : root)
                    consider_release(child.second);
            }

            if (!best_release_valid && !best_pre_valid) {
                if (by_user != 0)
                    this->no_new_version();
                return;
            }

            if (best_pre_valid && best_release_valid && best_pre < best_release) {
                best_pre        = best_release;
                best_pre_url    = best_release_url;
                best_pre_content = best_release_content;
                best_pre_valid  = true;
            }

            const bool        prefer_release = check_stable_only || !best_pre_valid;
            const Semver&     chosen_version = prefer_release ? best_release : best_pre;
            const bool        chosen_valid   = prefer_release ? best_release_valid : best_pre_valid;

            if (!chosen_valid) {
                if (by_user != 0)
                    this->no_new_version();
                return;
            }

            if (current_version.valid() && chosen_version <= current_version) {
                if (by_user != 0)
                    this->no_new_version();
                return;
            }

            version_info.url           = prefer_release ? best_release_url : best_pre_url;
            version_info.version_str   = prefer_release ? best_release.to_string_sf() : best_pre.to_string_sf();
            version_info.description   = prefer_release ? best_release_content : best_pre_content;
            version_info.force_upgrade = false;

            wxCommandEvent* evt = new wxCommandEvent(EVT_SLIC3R_VERSION_ONLINE);
            evt->SetString((prefer_release ? best_release : best_pre).to_string());
            GUI::wxGetApp().QueueEvent(evt);
          } catch (...) {}
        });

    http.perform();
}

// return true if handled
bool GUI_App::process_network_msg(std::string dev_id, std::string msg)
{
    if (dev_id.empty()) {
        if (msg == "wait_info") {
            BOOST_LOG_TRIVIAL(info) << "process_network_msg, wait_info";
            Slic3r::DeviceManager* dev = Slic3r::GUI::wxGetApp().getDeviceManager();
            if (!dev)
                return true;
            MachineObject* obj = dev->get_selected_machine();
            if (obj && m_agent)
                m_agent->install_device_cert(obj->get_dev_id(), obj->is_lan_mode_printer());
            if (!m_show_error_msgdlg) {
                MessageDialog msg_dlg(nullptr, _L("Retrieving printer information, please try again later."), "", wxAPPLY | wxOK);
                m_show_error_msgdlg = true;
                msg_dlg.ShowModal();
                m_show_error_msgdlg = false;
            }
            return true;
        }
        else if (msg == "update_studio") {
            BOOST_LOG_TRIVIAL(info) << "process_network_msg, update_studio";
            if (!m_show_error_msgdlg) {
                MessageDialog msg_dlg(nullptr, _L("Please try updating OrcaSlicer and then try again."), "", wxAPPLY | wxOK);
                m_show_error_msgdlg = true;
                msg_dlg.ShowModal();
                m_show_error_msgdlg = false;
            }
            return true;
        }
        else if (msg == "update_fixed_studio") {
            BOOST_LOG_TRIVIAL(info) << "process_network_msg, update_fixed_studio";
            if (!m_show_error_msgdlg) {
                MessageDialog msg_dlg(nullptr, _L("Please try updating OrcaSlicer and then try again."), "", wxAPPLY | wxOK);
                m_show_error_msgdlg = true;
                msg_dlg.ShowModal();
                m_show_error_msgdlg = false;
            }
            return true;
        }
        else if (msg == "cert_expired") {
            BOOST_LOG_TRIVIAL(info) << "process_network_msg, cert_expired";
            if (!m_show_error_msgdlg) {
                MessageDialog msg_dlg(nullptr, _L("The certificate has expired. Please check the time settings or update OrcaSlicer and try again."), "", wxAPPLY | wxOK);
                m_show_error_msgdlg = true;
                msg_dlg.ShowModal();
                m_show_error_msgdlg = false;
            }
            return true;
        }
        else if (msg == "cert_revoked") {
            BOOST_LOG_TRIVIAL(info) << "process_network_msg, cert_revoked";
            if (!m_show_error_msgdlg) {
                MessageDialog msg_dlg(nullptr, _L("The certificate is no longer valid and the printing functions are unavailable."), "", wxAPPLY | wxOK);
                m_show_error_msgdlg = true;
                msg_dlg.ShowModal();
                m_show_error_msgdlg = false;
            }
            return true;
        }
        else if (msg == "update_firmware_studio") {
            BOOST_LOG_TRIVIAL(info) << "process_network_msg, firmware internal error";
            if (!m_show_error_msgdlg) {
                MessageDialog msg_dlg(nullptr, _L("Internal error. Please try upgrading the firmware and OrcaSlicer version. If the issue persists, contact support."), "", wxAPPLY | wxOK);
                m_show_error_msgdlg = true;
                msg_dlg.ShowModal();
                m_show_error_msgdlg = false;
            }
            return true;
        }
        else if (msg == "unsigned_studio") {
            BOOST_LOG_TRIVIAL(info) << "process_network_msg, unsigned_studio";
            // Plugin re-emits this on every subscribe retry; latch it so it shows
            // once per connection episode.
            if (!m_show_error_msgdlg && !m_unsigned_plugin_warning_shown) {
                m_unsigned_plugin_warning_shown = true;
                MessageDialog
                    msg_dlg(nullptr,
                            _L("To use OrcaSlicer with Bambu Lab printers, you need to enable LAN mode and Developer mode on your printer.\n\n"
                               "Please go to your printer's settings and:\n"
                               "1. Turn on LAN mode\n"
                               "2. Enable Developer mode\n\n"
                               "Developer mode allows the printer to work exclusively through local network access, "
                               "enabling full functionality with OrcaSlicer."),
                            _L("Network Plug-in Restriction"), wxAPPLY | wxOK);
                m_show_error_msgdlg = true;
                msg_dlg.ShowModal();
                m_show_error_msgdlg = false;
            }
            return true;
        }
    }
    else if (msg == "device_cert_installed") {
        BOOST_LOG_TRIVIAL(info) << "process_network_msg, device_cert_installed";
        if (Slic3r::DeviceManager* dev = Slic3r::GUI::wxGetApp().getDeviceManager()) {
            if (MachineObject* obj = dev->get_my_machine(dev_id)) {
                obj->update_device_cert_state(true);
            }
        }
        return true;
    }
    else if (msg == "device_cert_uninstalled") {
        BOOST_LOG_TRIVIAL(info) << "process_network_msg, device_cert_uninstalled";
        if (Slic3r::DeviceManager *dev = Slic3r::GUI::wxGetApp().getDeviceManager()) {
            if (MachineObject* obj = dev->get_my_machine(dev_id)){
                obj->update_device_cert_state(false);
            }
        }
        return true;
    }

    return false;
}

//BBS pop up a dialog and download files
void GUI_App::request_new_version(int by_user)
{
    wxCommandEvent* evt = new wxCommandEvent(EVT_SLIC3R_VERSION_ONLINE);
    evt->SetString(GUI::from_u8(version_info.version_str));
    evt->SetInt(by_user);
    GUI::wxGetApp().QueueEvent(evt);
}

void GUI_App::enter_force_upgrade()
{
    wxCommandEvent *evt = new wxCommandEvent(EVT_ENTER_FORCE_UPGRADE);
    GUI::wxGetApp().QueueEvent(evt);
}

void GUI_App::set_skip_version(bool skip)
{
    BOOST_LOG_TRIVIAL(info) << "set_skip_version, skip = " << skip << ", version = " <<version_info.version_str;
    if (skip) {
        app_config->set("skip_version", version_info.version_str);
    }else {
        app_config->set("skip_version", "");
    }
}

void GUI_App::show_check_privacy_dlg(wxCommandEvent& evt)
{
    int online_login = evt.GetInt();
    std::string provider = evt.GetString().ToStdString();
    if (provider.empty()) provider = ORCA_CLOUD_PROVIDER;
    PrivacyUpdateDialog privacy_dlg(this->mainframe, wxID_ANY, _L("Privacy Policy Update"));
    privacy_dlg.Bind(EVT_PRIVACY_UPDATE_CONFIRM, [this, online_login, provider](wxCommandEvent &e) {
        app_config->set("privacy_version", privacy_version_info.version_str);
        app_config->set_bool("privacy_update_checked", true);
        request_user_handle(online_login, provider);
        });
    privacy_dlg.Bind(EVT_PRIVACY_UPDATE_CANCEL, [this, provider](wxCommandEvent &e) {
            app_config->set_bool("privacy_update_checked", false);
            if (m_agent) {
                BOOST_LOG_TRIVIAL(info) << "logout: Privacy update dialog cancelled.";
                m_agent->user_logout(false, provider);
                post_logout_to_webview(provider);
            }
        });

    privacy_dlg.set_text(privacy_version_info.description);
    privacy_dlg.on_show();
}

void GUI_App::on_show_check_privacy_dlg(int online_login, const std::string& provider)
{
    auto evt = new wxCommandEvent(EVT_CHECK_PRIVACY_SHOW);
    evt->SetInt(online_login);
    evt->SetString(wxString::FromUTF8(provider));
    wxQueueEvent(this, evt);
}

bool GUI_App::check_privacy_update()
{
    if (privacy_version_info.version_str.empty() || privacy_version_info.description.empty()
        || privacy_version_info.url.empty()) {
        return false;
    }

    std::string local_privacy_ver = app_config->get("privacy_version");
    auto curr_version = Semver::parse(local_privacy_ver);
    auto remote_version = Semver::parse(privacy_version_info.version_str);
    if (curr_version && remote_version) {
        if (*remote_version > *curr_version || app_config->get("privacy_update_checked") != "true") {
            return true;
        }
    }
    return false;
}

void GUI_App::on_check_privacy_update(wxCommandEvent& evt)
{
    int online_login = evt.GetInt();
    std::string provider = evt.GetString().ToStdString();
    if (provider.empty()) provider = ORCA_CLOUD_PROVIDER;
    bool result = check_privacy_update();
    if (result)
        on_show_check_privacy_dlg(online_login, provider);
    else
        request_user_handle(online_login, provider);
}

void GUI_App::check_privacy_version(int online_login, const std::string& provider)
{
    if (app_config->get_stealth_mode()) {
        request_user_handle(online_login);
        return;
    }

    std::string query_params = "?policy/privacy=00.00.00.00";
    std::string url = get_http_url(app_config->get_country_code()) + query_params;
    Slic3r::Http http = Slic3r::Http::get(url);

    http.header("accept", "application/json")
        .timeout_connect(TIMEOUT_CONNECT)
        .timeout_max(TIMEOUT_RESPONSE)
        .on_complete([this, online_login, provider](std::string body, unsigned) {
            try {
                json j = json::parse(body);
                if (j.contains("message")) {
                    if (j["message"].get<std::string>() == "success") {
                        if (j.contains("resources")) {
                            for (auto it = j["resources"].begin(); it != j["resources"].end(); it++) {
                                if (it->contains("type")) {
                                    if ((*it)["type"] == std::string("policy/privacy")
                                        && it->contains("version")
                                        && it->contains("description")
                                        && it->contains("url")
                                        && it->contains("force_update")) {
                                        privacy_version_info.version_str = (*it)["version"].get<std::string>();
                                        privacy_version_info.description = (*it)["description"].get<std::string>();
                                        privacy_version_info.url = (*it)["url"].get<std::string>();
                                        privacy_version_info.force_upgrade = (*it)["force_update"].get<bool>();
                                        break;
                                    }
                                }
                            }
                            CallAfter([this, online_login, provider]() {
                                auto evt = new wxCommandEvent(EVT_CHECK_PRIVACY_VER);
                                evt->SetInt(online_login);
                                evt->SetString(wxString::FromUTF8(provider));
                                wxQueueEvent(this, evt);
                            });
                        }
                    }
                }
            }
            catch (...) {
                request_user_handle(online_login, provider);
            }
        })
        .on_error([this, online_login, provider](std::string body, std::string error, unsigned int status) {
            request_user_handle(online_login, provider);
            BOOST_LOG_TRIVIAL(error) << "check privacy version error" << body;
    }).perform();
}

void GUI_App::no_new_version()
{
    wxCommandEvent* evt = new wxCommandEvent(EVT_SHOW_NO_NEW_VERSION);
    GUI::wxGetApp().QueueEvent(evt);
}

std::string GUI_App::version_display = "";
std::string GUI_App::format_display_version()
{
    if (!version_display.empty()) return version_display;

    version_display = SoftFever_VERSION;
    return version_display;
}

std::string GUI_App::format_IP(const std::string& ip)
{
    std::string format_ip = ip;
    size_t pos_st = 0;
    size_t pos_en = 0;

    for (int i = 0; i < 2; i++) {
        pos_en = format_ip.find('.', pos_st + 1);
        if (pos_en == std::string::npos) {
            return ip;
        }
        format_ip.replace(pos_st, pos_en - pos_st, "***");
        pos_st = pos_en + 1;
    }

    return format_ip;
}

void GUI_App::show_dialog(wxString msg)
{
    if (m_info_dialog_content.empty()) {
        wxCommandEvent* evt = new wxCommandEvent(EVT_SHOW_DIALOG);
        evt->SetString(msg);
        GUI::wxGetApp().QueueEvent(evt);
        m_info_dialog_content = msg;
    }
}

void  GUI_App::push_notification(const MachineObject* obj, wxString msg, wxString title, UserNotificationStyle style)
{
    if (this->is_enable_multi_machine())
    {
        if (m_device_manager && (obj != m_device_manager->get_selected_machine()))
        {
            return;
        }
    }

    if (style == UserNotificationStyle::UNS_NORMAL)
    {
        if (m_info_dialog_content.empty())
        {
            wxCommandEvent* evt = new wxCommandEvent(EVT_SHOW_DIALOG);
            evt->SetString(msg);
            GUI::wxGetApp().QueueEvent(evt);
            m_info_dialog_content = msg;
        }
    }
    else if (style == UserNotificationStyle::UNS_WARNING_CONFIRM)
    {
        GUI::wxGetApp().CallAfter([msg, title]
            {
                GUI::MessageDialog msg_dlg(nullptr, msg, title, wxICON_WARNING | wxOK);
                msg_dlg.ShowModal();
            });
    }
}

bool GUI_App::reload_settings()
{
    if (preset_bundle && m_agent) {
        // Load user's personal presets
        std::map<std::string, std::map<std::string, std::string>> user_presets;
        int result = m_agent->get_user_presets(&user_presets);
        if (result != 0) {
            BOOST_LOG_TRIVIAL(error) << __FUNCTION__ << ": get_user_presets failed with code " << result << ", skipping sync";
            return false;
        }
        BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << __LINE__ << " cloud user preset number is: " << user_presets.size();
        auto refresh_synced_ui = [this, user_presets = std::move(user_presets)]() mutable {
            if (is_closing() || !preset_bundle || !app_config || !mainframe)
                return;

            // Snapshot each collection's edited config BEFORE any mutation.
            // load_pending_vendors() via apply_vendor_config() can call select_preset(0)
            // resetting all selections to defaults and overwriting m_edited_preset.
            // The cloud load_user_presets() can also trigger select_preset() via
            // remove_users_preset() and overwrite m_edited_preset.config via load_user_preset().
            struct PresetSnapshot { std::string name; DynamicPrintConfig config; bool dirty; };
            auto snapshot_collection = [](const PresetCollection& col) -> PresetSnapshot {
                auto& sel = col.get_selected_preset();
                auto& ed  = col.get_edited_preset();
                return {sel.name, ed.config, sel.is_dirty};
            };
            PresetSnapshot print_snap    = snapshot_collection(preset_bundle->prints);
            PresetSnapshot filament_snap = snapshot_collection(preset_bundle->filaments);
            PresetSnapshot printer_snap  = snapshot_collection(preset_bundle->printers);

            // Check the user presets for any system vendors that need to be installed
            for (auto data : user_presets) {
                if (!check_preset_parent_available(data))
                    add_pending_vendor_preset(data);
            }
            load_pending_vendors();

            preset_bundle->load_user_presets(*app_config, user_presets, ForwardCompatibilitySubstitutionRule::Enable);
            // save_user_presets() never fills this list; cloud deletes go through m_cloud_delete_queue.
            std::map<std::string, std::string> unused_delete_list;
            preset_bundle->save_user_presets(*app_config, unused_delete_list);

            // Re-apply any edited config that was wiped during vendor loading or sync.
            auto restore_snapshot = [](PresetCollection& col, const PresetSnapshot& snap, const char* label) {
                auto& ed = col.get_edited_preset();
                bool changed = !ed.config.equals(snap.config);
                BOOST_LOG_TRIVIAL(info) << "reload_settings restore " << label
                    << ": snap_name=" << snap.name << " snap_dirty=" << snap.dirty
                    << " current_name=" << ed.name << " changed=" << changed;
                if (!snap.dirty) return; // nothing to protect, let cloud updates stand
                Preset* p = col.find_preset(snap.name, false, true);
                if (p && p->name == snap.name) {
                    BOOST_LOG_TRIVIAL(info) << "reload_settings RESTORING " << label
                        << ": name=" << snap.name;
                    // If the snapshot preset is not currently selected, re-select it first.
                    if (col.get_selected_preset().name != snap.name)
                        col.select_preset_by_name(snap.name, true);
                    ed = col.get_edited_preset();
                    ed.config = snap.config;
                    col.get_selected_preset().is_dirty = snap.dirty;
                    ed.is_dirty = snap.dirty;
                } else {
                    BOOST_LOG_TRIVIAL(info) << "reload_settings restore " << label
                        << ": preset not found name=" << snap.name;
                }
            };
            restore_snapshot(preset_bundle->prints, print_snap, "print");
            restore_snapshot(preset_bundle->filaments, filament_snap, "filament");
            restore_snapshot(preset_bundle->printers, printer_snap, "printer");

            // Orca: settings changed, refresh ui to reflect the new preset values
            mainframe->update_side_preset_ui();
            for (auto tab : tabs_list) {
                tab->reload_config();
                tab->update_changed_ui();
            }
            if (plater_) {
                plater_->sidebar().update_all_preset_comboboxes();
                plater_->normalize_bed_types(false);
            }
        };
        if (is_main_thread_active())
            refresh_synced_ui();
        else
            CallAfter(refresh_synced_ui);
        return true;
    }
    return false;
}

void GUI_App::check_legacy_user_filament_presets(bool by_user)
{
    // One check at a time: the startup check can come due while the manual one is open, and on macOS the menu bar
    // stays usable while a modal dialog is up.
    if (m_legacy_filament_check_running)
        return;
    if (!by_user && app_config->get_bool("legacy_user_filament_presets_dont_remind"))
        return;
    // The local copies may be older than the cloud ones another machine changed: migrating them would push changes
    // made against stale copies and conflict with the cloud. The startup check waits for the presets to be pulled.
    if (!by_user && m_user_preset_pull_pending) {
        m_legacy_filament_check_due = true;
        return;
    }
    // This check also answers a startup check that is still waiting.
    m_legacy_filament_check_due = false;
    m_legacy_filament_check_running = true;
    ScopeGuard running_guard([this] { m_legacy_filament_check_running = false; });

    const std::vector<LegacyUserFilamentPreset> legacy_presets = preset_bundle->legacy_user_filament_presets();
    if (legacy_presets.empty()) {
        if (by_user)
            MessageDialog(mainframe, _L("All your filament presets are available on the printers they were made for."),
                          _L("Migrate Filament Presets"), wxOK | wxICON_INFORMATION).ShowModal();
        return;
    }

    wxString message = _L("OrcaSlicer 2.5.0 restructured many system filament presets to fix incorrect profiles and prepare "
                          "for future features. As a result, the presets below no longer show on some printers they were made "
                          "for. Sorry for the trouble; this is a one-time fix.\n\n"
                          "Add those printers back to your presets now? Your presets are backed up first. You can also do this "
                          "later from Help > Migrate Filament Presets.") + "\n";
    for (const LegacyUserFilamentPreset &legacy : legacy_presets) {
        message += "\n" + format_wxstr(_L("%1% (based on %2%)"), legacy.preset, legacy.parent);
        for (const std::string &printer : legacy.printers)
            message += "\n    " + from_u8(printer);
    }
    RichMessageDialog dlg(mainframe, message, _L("Migrate Filament Presets"), wxYES | wxNO | wxICON_QUESTION);
    if (!by_user)
        dlg.ShowCheckBox(_L("Don't remind me again"));
    const bool migrate = dlg.ShowModal() == wxID_YES;
    if (dlg.IsCheckBoxChecked())
        app_config->set_bool("legacy_user_filament_presets_dont_remind", true);
    if (!migrate)
        return;

    const PresetBundle::LegacyUserFilamentPresetMigration migration = preset_bundle->migrate_legacy_user_filament_presets(legacy_presets);
    const std::string              &backup = migration.backup;
    const std::vector<std::string> &failed = migration.failed;
    if (backup.empty()) {
        show_error(mainframe, _L("Your presets could not be backed up, so they were not migrated."));
        return;
    }
    if (!migration.locked) {
        // The lock is also refused for a while after a miss, and when the lock file itself cannot be opened.
        show_error(mainframe, _L("The user presets folder could not be locked, so nothing was migrated. Another OrcaSlicer "
                                 "instance may be saving presets; try again later from Help > Migrate Filament Presets."));
        return;
    }
    if (failed.size() == legacy_presets.size()) {
        show_error(mainframe, format_wxstr(_L("Your filament presets could not be migrated. A backup of your presets was saved to:\n%1%"), backup));
        return;
    }
    // Ask the sync loop to push on its next pass instead of its next 60 s round, which shortens the time the migrated
    // presets stay unpushed.
    m_sync_user_presets_now.store(true, std::memory_order_release);
    preset_bundle->update_compatible(PresetSelectCompatibleType::Never);
    mainframe->update_side_preset_ui();
    for (auto tab : tabs_list) {
        tab->reload_config();
        tab->update_changed_ui();
    }

    message = format_wxstr(_L("Your filament presets were migrated. Select them again in the filament list where you used them.\n\n"
                              "A backup of your presets was saved to:\n%1%"), backup);
    if (!failed.empty()) {
        message += "\n\n" + _L("These presets could not be migrated:");
        for (const std::string &name : failed)
            message += "\n" + from_u8(name);
    }
    MessageDialog(mainframe, message, _L("Migrate Filament Presets"), wxOK | (failed.empty() ? wxICON_INFORMATION : wxICON_WARNING)).ShowModal();
}

//BBS reload when logout
void GUI_App::remove_user_presets()
{
    if (preset_bundle && m_agent) {
        preset_bundle->remove_users_preset(*app_config);

        // Not remove user preset cache
        //std::string user_id = m_agent->get_user_id();
        //preset_bundle->remove_user_presets_directory(user_id);

        //update ui
        mainframe->update_side_preset_ui();
    }
}

// Check if the user's OrcaCloud profile directory is empty and offer to migrate
// existing profiles from the default or BambuCloud user folder.
// Returns true if migration was performed, false otherwise.
bool GUI_App::maybe_migrate_user_presets_on_login()
{
    namespace fs = boost::filesystem;

    BOOST_LOG_TRIVIAL(info) << "Migrate user presets to the OrcaCloud user folder if needed.";

    if (!m_agent || !m_agent->is_user_login())
        return false;

    std::string new_user_id = m_agent->get_user_id();
    if (new_user_id.empty()) {
        BOOST_LOG_TRIVIAL(warning) << "Failed to get user ID, skipping migration.";
        return false;
    }

    fs::path user_base = fs::path(data_dir()) / PRESET_USER_DIR;
    fs::path target_dir = user_base / new_user_id;

    // Check if the user already has presets on OrcaCloud.
    // We must query the cloud (not the local folder) to avoid overwriting existing cloud profiles
    // that haven't been synced down yet (e.g. fresh install with existing cloud account).
    {
        std::map<std::string, std::map<std::string, std::string>> cloud_presets;
        int ret = m_agent->get_user_presets(&cloud_presets);
        if (ret == 0 && !cloud_presets.empty()) {
            BOOST_LOG_TRIVIAL(info) << "OrcaCloud already has " << cloud_presets.size()
                                    << " presets, skipping migration for user: " << new_user_id;
            return false;
        }
        if (ret != 0) {
            BOOST_LOG_TRIVIAL(warning) << "Failed to query OrcaCloud presets (error " << ret
                                       << "), skipping migration to avoid overwriting cloud data.";
            // If this looks like a transient 401 from token propagation delay (within grace period),
            // schedule one deferred retry so first-time users don't silently lose their preset migration.
            if (std::chrono::steady_clock::now() - m_last_401_error_time < std::chrono::seconds(30)
                && !m_migration_retry_pending.exchange(true)) {
                BOOST_LOG_TRIVIAL(info) << "Scheduling migration retry after token propagation window.";
                boost::thread([this]() {
                    std::this_thread::sleep_for(std::chrono::seconds(5));
                    CallAfter([this]() {
                        m_migration_retry_pending = false;
                        if (is_closing() || !m_agent || !m_agent->is_user_login()) return;
                        BOOST_LOG_TRIVIAL(info) << "Retrying preset migration after token propagation window.";
                        if (maybe_migrate_user_presets_on_login()) {
                            const std::string user_id = m_agent->get_user_id();
                            preset_bundle->load_user_presets(user_id, ForwardCompatibilitySubstitutionRule::Enable);
                            if (mainframe) mainframe->update_side_preset_ui();
                        }
                    });
                }).detach();
            }
            return false;
        }
        BOOST_LOG_TRIVIAL(info) << "OrcaCloud has no presets for user " << new_user_id << ", proceeding with migration check.";
    }

    // Helper to check if a local directory has any .json preset files.
    auto has_json_presets = [](const fs::path& dir) -> bool {
        try {
            if (!fs::exists(dir) || !fs::is_directory(dir))
                return false;
            boost::system::error_code ec;
            for (auto it = fs::recursive_directory_iterator(dir, ec); it != fs::recursive_directory_iterator(); it.increment(ec)) {
                if (ec) {
                    BOOST_LOG_TRIVIAL(warning) << "Error scanning directory " << dir << ": " << ec.message();
                    continue;
                }
                if (fs::is_regular_file(*it) && it->path().extension() == ".json")
                    return true;
            }
        } catch (const fs::filesystem_error& e) {
            BOOST_LOG_TRIVIAL(warning) << "Failed to scan directory for presets: " << e.what();
        }
        return false;
    };

    // Determine the source directory to migrate from.
    // Priority: 1) Bambu Cloud user folder (if user was logged in), 2) "default" folder, 3) any other user-ID folder
    fs::path source_dir;
    bool source_is_default = false;
    bool source_is_bbl = false;
    fs::path default_dir = user_base / DEFAULT_USER_FOLDER_NAME;

    // Check if the user was previously logged into Bambu Cloud and has presets there
    if (m_agent->is_user_login(BBL_CLOUD_PROVIDER)) {
        std::string bbl_user_id = m_agent->get_user_id(BBL_CLOUD_PROVIDER);
        if (!bbl_user_id.empty() && bbl_user_id != new_user_id) {
            fs::path bbl_dir = user_base / bbl_user_id;
            if (has_json_presets(bbl_dir)) {
                source_dir = bbl_dir;
                source_is_bbl = true;
                BOOST_LOG_TRIVIAL(info) << "Migration source: Bambu Cloud user folder: " << source_dir;
            }
        }
    }

    // Fallback to default folder
    if (source_dir.empty() && has_json_presets(default_dir)) {
        source_dir = default_dir;
        source_is_default = true;
        BOOST_LOG_TRIVIAL(info) << "Migration source: default user folder: " << source_dir;
    }

    // Last resort: scan for any other user-ID folder with presets
    if (source_dir.empty() && fs::exists(user_base) && fs::is_directory(user_base)) {
        for (auto& entry : fs::directory_iterator(user_base)) {
            if (!fs::is_directory(entry))
                continue;
            std::string folder_name = entry.path().filename().string();
            if (folder_name == new_user_id || folder_name == DEFAULT_USER_FOLDER_NAME)
                continue;
            if (has_json_presets(entry.path())) {
                source_dir = entry.path();
                BOOST_LOG_TRIVIAL(info) << "Migration source: user folder: " << source_dir;
                break;
            }
        }
    }

    if (source_dir.empty()) {
        BOOST_LOG_TRIVIAL(info) << "No existing user presets found to migrate.";
        return false;
    }

    // Ask the user for confirmation with a message tailored to the source type
    wxString source_description;
    if (source_is_bbl) {
        source_description = wxString::Format(
            _L("your Orca Cloud profile (user ID: \"%s\")"),
            from_u8(source_dir.filename().string()));
    } else if (source_is_default) {
        source_description = _L("your default profile");
    } else {
        source_description = wxString::Format(
            _L("a user profile (folder: \"%s\")"),
            from_u8(source_dir.filename().string()));
    }

    wxString msg = wxString::Format(
        _L("Existing user presets were found in %s.\n"
           "Do you want to migrate them to your OrcaCloud profile?\n"
           "This will copy your presets so they are available under your new account."),
        source_description);

    MessageDialog dlg(mainframe, msg, _L("Migrate User Presets"),
                      wxCENTER | wxYES_DEFAULT | wxYES_NO | wxICON_INFORMATION);
    if (dlg.ShowModal() != wxID_YES) {
        BOOST_LOG_TRIVIAL(info) << "User declined preset migration.";
        return false;
    }

    // Perform the migration using copy_directory_recursively in merge mode
    // to preserve any existing files (e.g. .info sync markers) in the target directory.
    try {
        wxBusyCursor busy;
        BOOST_LOG_TRIVIAL(info) << "Migrating user presets from " << source_dir << " to " << target_dir;

        auto info_filter = [](const std::string& filename) -> bool {
            // Return true to skip .info files
            return filename.size() >= 5 &&
                   filename.compare(filename.size() - 5, 5, ".info") == 0;
        };

        copy_directory_recursively(source_dir, target_dir, info_filter, /*merge_mode=*/true);
        BOOST_LOG_TRIVIAL(info) << "User preset migration completed successfully.";
    } catch (const std::exception& ex) {
        BOOST_LOG_TRIVIAL(error) << "Failed to migrate user presets: " << ex.what();
        wxString err_msg = wxString::Format(
            _L("Failed to migrate user presets:\n%s"),
            from_u8(ex.what()));
        show_error(nullptr, err_msg);
        return false;
    }

    return true;
}

bool GUI_App::check_preset_parent_available(const std::pair<std::string, std::map<std::string, std::string>>& preset_data)
{
    auto it = preset_data.second.find(BBL_JSON_KEY_INHERITS);
    if (it == preset_data.second.end() || it->second.empty())
        return true;
    const std::string& inherits_name = it->second;
    // If contains "fdm_", "@System", and "@base", is a common base template that doesn't need to be installed
    if (inherits_name.find("fdm_") != std::string::npos || inherits_name.find("@System") != std::string::npos || inherits_name.find("@base") != std::string::npos)
        return true;

    if (preset_data.second.at(BBL_JSON_KEY_TYPE) == PRESET_IOT_PRINT_TYPE)
        return preset_bundle->prints.find_preset2(inherits_name) != nullptr;
    else if (preset_data.second.at(BBL_JSON_KEY_TYPE) == PRESET_IOT_PRINTER_TYPE)
        return preset_bundle->printers.find_preset2(inherits_name) != nullptr;
    else if (preset_data.second.at(BBL_JSON_KEY_TYPE) == PRESET_IOT_FILAMENT_TYPE)
        return preset_bundle->filaments.find_preset2(inherits_name) != nullptr;
    return true;
}

void GUI_App::add_pending_vendor_preset(const std::pair<std::string, std::map<std::string, std::string>>& preset_data)
{
    Preset::Type type = Preset::Type::TYPE_INVALID;
    if (preset_data.second.at(BBL_JSON_KEY_TYPE) == PRESET_IOT_PRINT_TYPE)
        type = Preset::Type::TYPE_PRINT;
    else if (preset_data.second.at(BBL_JSON_KEY_TYPE) == PRESET_IOT_PRINTER_TYPE)
        type = Preset::Type::TYPE_PRINTER;
    else if (preset_data.second.at(BBL_JSON_KEY_TYPE) == PRESET_IOT_FILAMENT_TYPE)
        type = Preset::Type::TYPE_FILAMENT;
    std::string inherits_name = preset_data.second.at(BBL_JSON_KEY_INHERITS);

    // Add the corresponding vendor
    std::string vendor_name = PresetBundle::find_preset_vendor(inherits_name, type);
    if (vendor_name.empty()) {
        // No vendor ships this preset's parent. An unnamed entry here becomes an
        // unnamed bundle at install time, which nothing can install.
        BOOST_LOG_TRIVIAL(warning) << __FUNCTION__ << ": no vendor carries " << inherits_name << ", skipping";
        return;
    }
    if (need_add_vendors.find(vendor_name) == need_add_vendors.end())
        need_add_vendors[vendor_name] = std::map<std::string, std::set<std::string>>();

    // Add printers/filament if applicable
    if (type == Preset::Type::TYPE_PRINTER) {
        // Extract float from preset name if present
        std::string model_name = inherits_name;
        std::regex float_regex(R"((\b\d+\.\d+))");
        std::smatch match;
        if (std::regex_search(model_name, match, float_regex) && match.size() > 1) {
            // Get variant i.e., nozzle diameter
            std::string nozzle_diameter = match[1].str();
            // Get model name
            model_name.erase(model_name.find(nozzle_diameter));
            model_name.erase(model_name.rfind(' '));
            if(need_add_vendors[vendor_name].find(model_name) == need_add_vendors[vendor_name].end())
                need_add_vendors[vendor_name][model_name] = std::set<std::string>();
            
            need_add_vendors[vendor_name][model_name].insert(nozzle_diameter);
        }
    }
    else if (type == Preset::Type::TYPE_FILAMENT) {
        need_add_filaments[inherits_name] = "true";
    }
}

void GUI_App::load_pending_vendors()
{
    if (need_add_vendors.size() == 0 && need_add_filaments.size() == 0)
        return;

    preset_bundle->apply_vendor_config(need_add_vendors, need_add_filaments, app_config, false);
    if (is_main_thread_active())
        app_config->save();
    else
        CallAfter([this] { app_config->save(); });
    need_add_vendors.clear();
    need_add_filaments.clear();
}

void GUI_App::sync_preset(Preset* preset, bool force)
{
    int result = -1;
    unsigned int http_code = 200;
    std::string updated_info;
    long long update_time = 0;
    // only sync user's preset
    if (!m_agent) return;
    if (!preset->is_user()) return;

    auto setting_id = preset->setting_id;
    std::map<std::string, std::string> values_map;

    // Check and catch if the file is new and missing .info
    bool needs_init = setting_id.empty() && preset->sync_info.empty();

    // Actually process sync info
    if (needs_init || preset->sync_info.compare("create") == 0) {
        if (m_create_preset_blocked[preset->type])
            return;
        int ret = preset_bundle->get_differed_values_to_update(*preset, values_map);
        if (!ret) {
            std::string new_setting_id = m_agent->request_setting_id(preset->name, &values_map, &http_code);
            if (!new_setting_id.empty()) {
                setting_id = new_setting_id;
                result = 0;
                auto update_time_str = values_map[ORCA_JSON_KEY_UPDATE_TIME];
                if (!update_time_str.empty())
                    update_time = std::atoll(update_time_str.c_str());
            }
            else {
                BOOST_LOG_TRIVIAL(trace) << "[sync_preset]init: request_setting_id failed, http code "<<http_code;
                // do not post new preset this time if http code >= 400
                if (http_code >= 400) {
                    result = 0;
                    updated_info = "hold";
                } else
                    result = -1;
            }
        }
        else {
            BOOST_LOG_TRIVIAL(trace) << "[sync_preset]init: can not generate differed key-values";
            result = 0;
            updated_info = "hold";
        }
    }
    else if (preset->sync_info.compare("create") == 0) {
        if (m_create_preset_blocked[preset->type])
            return;
        int ret = preset_bundle->get_differed_values_to_update(*preset, values_map);
        if (!ret) {
            std::string new_setting_id = m_agent->request_setting_id(preset->name, &values_map, &http_code);
            if (!new_setting_id.empty()) {
                setting_id = new_setting_id;
                result = 0;
                auto update_time_str = values_map[ORCA_JSON_KEY_UPDATE_TIME];
                if (!update_time_str.empty())
                    update_time = std::atoll(update_time_str.c_str());
            } else {
                BOOST_LOG_TRIVIAL(trace) << "[sync_preset]create: request_setting_id failed, http code "<<http_code;
                // do not post new preset this time if http code >= 400
                if (http_code >= 400) {
                    result = 0;
                    updated_info = "hold";
                }
            }
        } else {
            BOOST_LOG_TRIVIAL(trace) << "[sync_preset]create: can not generate differed preset";
        }
    } else if (preset->sync_info.compare("update") == 0) {
        if (!setting_id.empty()) {
            int ret = preset_bundle->get_differed_values_to_update(*preset, values_map);
            if (!ret) {
                if (auto iter = values_map.find(BBL_JSON_KEY_BASE_ID); iter != values_map.end() && iter->second == setting_id) {
                    //clear the setting_id in this case ???
                    setting_id.clear();
                    result = 0;
                }
                else {
                    result = m_agent->put_setting(setting_id, preset->name, &values_map, &http_code, ORCA_CLOUD_PROVIDER, force);
                    if (http_code >= 400) {
                        result       = 0;
                        updated_info = "hold";
                        BOOST_LOG_TRIVIAL(error) << "[sync_preset] put setting_id = " << setting_id << " failed, http_code = " << http_code;
                    } else {
                            auto update_time_str = values_map[ORCA_JSON_KEY_UPDATE_TIME];
                            if (!update_time_str.empty())
                                update_time = std::atoll(update_time_str.c_str());
                    }
                }

            }
            else {
                BOOST_LOG_TRIVIAL(trace) << "[sync_preset]update: can not generate differed key-values, we need to skip this preset "<< preset->name;
                result = 0;
            }
        }
        else {
            //clear the sync_info
            result = 0;
        }
    }

    if (http_code >= 400 && values_map["code"] == "14") { // Limit
        m_create_preset_blocked[preset->type] = true;
        CallAfter([this] {
            plater()->get_notification_manager()->push_notification(NotificationType::BBLUserPresetExceedLimit);
            static bool dialog_notified = false;
            if (dialog_notified)
                return;
            dialog_notified = true;
            if (mainframe == nullptr)
                return;
            auto msg = _L("The number of user presets cached in the cloud has exceeded the upper limit, newly created user presets can only be used locally.");
            MessageDialog(mainframe, msg, _L("Sync user presets"), wxICON_WARNING | wxOK).ShowModal();
        });
        return; // this error not need hold, and should not hold
    }

    // Handle HTTP 413 - Payload Too Large
    if (http_code == 413) {
        // Set sync_info to "will_not_sync" so this preset won't be synced again
        updated_info = "will_not_sync";
        result = 0; // Set to 0 so the sync_info gets saved below

        // Show user notification
        CallAfter([this, name = preset->name] {
            static bool size_limit_dialog_notified = false;
            if (size_limit_dialog_notified)
                return;
            size_limit_dialog_notified = true;
            if (mainframe == nullptr)
                return;
            auto msg = format_wxstr(_L("The preset \"%s\" is too large to sync to the cloud (exceeds 1MB). Please reduce the preset size by removing custom configurations or use it locally only."), name);
            MessageDialog(mainframe, msg, _L("Sync user presets"), wxICON_WARNING | wxOK).ShowModal();
        });
        // NOTE: Don't return here - let execution continue to save the sync_info
    }

    // update sync_info preset info in file
    if (result == 0) {
        //PresetBundle* preset_bundle = wxGetApp().preset_bundle;
        if (!this->preset_bundle) return;

        BOOST_LOG_TRIVIAL(trace) << "sync_preset: sync operation: " << preset->sync_info << " success! preset = " << preset->name;
        if (preset->type == Preset::Type::TYPE_FILAMENT) {
            preset_bundle->filaments.set_sync_info_and_save(preset->name, setting_id, updated_info, update_time, m_agent->get_user_id());
        } else if (preset->type == Preset::Type::TYPE_PRINT) {
            preset_bundle->prints.set_sync_info_and_save(preset->name, setting_id, updated_info, update_time, m_agent->get_user_id());
        } else if (preset->type == Preset::Type::TYPE_PRINTER) {
            preset_bundle->printers.set_sync_info_and_save(preset->name, setting_id, updated_info, update_time, m_agent->get_user_id());
        }
    }
}

void GUI_App::update_single_bundle(wxCommandEvent& evt)
{
    if (!m_agent || !m_agent->is_user_login()) return;
    auto orca_agent = std::dynamic_pointer_cast<OrcaCloudServiceAgent>(m_agent->get_cloud_agent());
    if (!orca_agent) return;

    const std::string bundle_id = evt.GetString().ToStdString();

    // Fetch the latest bundle data from cloud
    std::map<std::string, std::map<std::string, std::string>> bundle_presets;
    BundleMetadata remote_metadata;
    int result = orca_agent->get_shared_bundle(bundle_id, &bundle_presets, &remote_metadata);

    if (result != 0) {
        BOOST_LOG_TRIVIAL(warning) << "sync_bundle: failed to fetch bundle " << bundle_id << ", result=" << result;
        return;
    }

    // Import the updated bundle on the main thread
    CallAfter([this, bundle_id, bundle_presets, remote_metadata]() {
        if (!is_closing() && preset_bundle && app_config) {
            // Check the presets for any system vendors that need to be installed
            for (auto data : bundle_presets) {
                if (!check_preset_parent_available(data)) {
                    add_pending_vendor_preset(data);
                }
            }
            load_pending_vendors();

            preset_bundle->bundles.ReadLock();
            std::string initial_version = preset_bundle->bundles.m_bundles[bundle_id].version;
            preset_bundle->bundles.ReadUnlock();

            BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << __LINE__ << "ORCA : CallAfter from update_single_bundle function actually updating subscribed presets";
            
            preset_bundle->bundles.WriteLock();
            
            preset_bundle->update_subscribed_presets(*app_config, bundle_presets, remote_metadata, ForwardCompatibilitySubstitutionRule::Enable);

            preset_bundle->bundles.WriteUnlock();
            
            std::string text = format(_L("%s updated from %s to %s"), remote_metadata.name, initial_version, remote_metadata.version);
            wxGetApp().plater()->get_notification_manager()->push_notification(NotificationType::CustomNotification,NotificationManager::NotificationLevel::RegularNotificationLevel,text);
            
            auto* evt = new wxCommandEvent(EVT_UPDATE_BUNDLE_COMPLETE);                                                                                                                                                       
            // evt->SetString(wxString::FromUTF8(bundle_id));               
            if (m_preset_bundle_dlg)                                                                                                                                                                                                                                                          
                wxQueueEvent(m_preset_bundle_dlg, evt);                                                                                                                                                                                                                                       
            else                                                                                                                                                                                                                                                                                 
                delete evt;                                                                                                                                                                           
            // wxQueueEvent(&wxGetApp(), evt); //  GUI_App -> dialog
        
            if (mainframe)
                mainframe->update_side_preset_ui();
            BOOST_LOG_TRIVIAL(info) << "sync_bundle: successfully updated bundle " << bundle_id;
            
        }
    });
}

int GUI_App::sync_bundle(std::string bundle_id, std::string version)
{
    // if(preset_bundle->bundles.pauseReads.load())
    // {
    //     BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << __LINE__ << "ORCA : Update thread sync_bundle function yielded to main thread. 1";
    //     return; // if the main thread acquires the lock at the start of our operations, we will yield
    // }
    if (!m_agent || !m_agent->is_user_login()) return 0;
    auto orca_agent = std::dynamic_pointer_cast<OrcaCloudServiceAgent>(m_agent->get_cloud_agent());
    if (!orca_agent) return 0;

    BOOST_LOG_TRIVIAL(info) << "sync_bundle: checking bundle " << bundle_id << " for updates";

    bool is_new  =  false;
    bool is_update = false;

    preset_bundle->bundles.ReadLock(); // acquire a read lock to check for updates

    // if bundle already downloaded, check for updates
    auto bundle_it = preset_bundle->bundles.m_bundles.find(bundle_id);
    if (bundle_it != preset_bundle->bundles.m_bundles.end()) {

        // Check if remote version is newer using Semver comparison
        auto local_version = Semver::parse(bundle_it->second.version);
        auto remote_version = Semver::parse(version);
        
        BOOST_LOG_TRIVIAL(info) << "sync_bundle: comparing local version: " << local_version << " to remote version: " << remote_version;

        if (!local_version || !remote_version) {
            BOOST_LOG_TRIVIAL(warning) << "sync_bundle: failed to parse versions for bundle " << bundle_id
                                    << " (local: " << local_version << ", remote: " << remote_version << ")";
            preset_bundle->bundles.ReadUnlock(); // unlock read when fail
            return -1;
        }
        if (remote_version <= local_version) {
            BOOST_LOG_TRIVIAL(info) << "sync_bundle: bundle " << bundle_id << " is up-to-date (version " << local_version << ")";
            preset_bundle->bundles.ReadUnlock(); // unlock read when fail
            return -1;
        }
        BOOST_LOG_TRIVIAL(info) << "sync_bundle: updating bundle " << bundle_id
                                << " from version " << local_version
                                << " to version " << remote_version;
        is_update = true;

    }
    else {
        BOOST_LOG_TRIVIAL(info) << "sync_bundle: pulling newly subscribed bundle " << bundle_id << " at version " << version;
        is_new = true;
    }

    preset_bundle->bundles.ReadUnlock(); // yield the read lock after checking for updates 

    // if it is an update, we will lock and write
    std::string ver;
    if (is_update) {
        preset_bundle->bundles.WriteLock();
        preset_bundle->bundles.m_bundles[bundle_id].update_available = true;
        preset_bundle->bundles.m_bundles[bundle_id].is_subscribed = true;
        ver = preset_bundle->bundles.m_bundles[bundle_id].version;
        preset_bundle->bundles.WriteUnlock();
    }

    const bool auto_update = app_config->get_bool("preset_bundle_auto_update");

    if (is_update && !auto_update) {
        return 1;
    }

    if (auto_update || is_new) {
        // Fetch the latest bundle data from cloud
        std::map<std::string, std::map<std::string, std::string>> bundle_presets;
        BundleMetadata remote_metadata;
        int result = orca_agent->get_shared_bundle(bundle_id, &bundle_presets, &remote_metadata);

        if (result != 0) {
            BOOST_LOG_TRIVIAL(warning) << "sync_bundle: failed to fetch bundle " << bundle_id << ", result=" << result;
            return -1;
        }

        // Import the updated bundle on the main thread
        CallAfter(
            [this, bundle_id, bundle_presets, remote_metadata, is_new, is_update, ver]() {
                if (!is_closing() && preset_bundle && app_config) {
                    // Check the presets for any system vendors that need to be installed
                    for (auto data : bundle_presets) {
                        if (!check_preset_parent_available(data)) {
                            add_pending_vendor_preset(data);
                        }
                    }
                    load_pending_vendors();

                    // if(!preset_bundle->bundles.pauseReads.load()) // check again if we can actually update so as to not block the main thread
                    // {
                    BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << __LINE__ << "ORCA : CallAfter from sync_bundle function actually updating subscribed presets";
                    
                    preset_bundle->bundles.WriteLock();
                    
                    preset_bundle->update_subscribed_presets(*app_config, bundle_presets, remote_metadata, ForwardCompatibilitySubstitutionRule::Enable);

                    preset_bundle->bundles.WriteUnlock();

                    if(is_new)
                    {
                        std::string text = format(_L("%s has been downloaded."), remote_metadata.name);
                        wxGetApp().plater()->get_notification_manager()->push_notification(NotificationType::CustomNotification,NotificationManager::NotificationLevel::RegularNotificationLevel,text);
                    }
                    else if(is_update)
                    {
                        std::string text = format(_L("%s updated from %s to %s"), remote_metadata.name, ver, remote_metadata.version);
                        wxGetApp().plater()->get_notification_manager()->push_notification(NotificationType::CustomNotification,NotificationManager::NotificationLevel::RegularNotificationLevel,text);
                    }

                    auto* evt = new wxCommandEvent(EVT_UPDATE_BUNDLE_COMPLETE);                                                                                                                                                       
                    // evt->SetString(wxString::FromUTF8(bundle_id));               
                    if (m_preset_bundle_dlg)                                                                                                                                                                                                                                                          
                        wxQueueEvent(m_preset_bundle_dlg, evt);                                                                                                                                                                                                                                       
                    else                                                                                                                                                                                                                                                                                 
                        delete evt;
                
                    if (mainframe)
                        mainframe->update_side_preset_ui();
                    BOOST_LOG_TRIVIAL(info) << "sync_bundle: successfully updated bundle " << bundle_id;
                    // }
                }
            });
    }

    return 0;
}


void GUI_App::check_bundle_updates()
{
    if (!m_agent || !m_agent->is_user_login()) return;
    auto orca_agent = std::dynamic_pointer_cast<OrcaCloudServiceAgent>(m_agent->get_cloud_agent());
    if (!orca_agent) return;

    BOOST_LOG_TRIVIAL(info) << "check_bundle_updates: checking for bundle updates";

    // Fetch all subscribed bundles from cloud
    std::vector<std::pair<std::string, std::string>> subscribed_bundles;
    std::vector<std::string> notfound;
    std::vector<std::string> unauthorized;
    int result = orca_agent->get_subscribed_bundles(&subscribed_bundles,notfound,unauthorized);

    if (result != 0) {
        BOOST_LOG_TRIVIAL(warning) << "check_bundle_updates: failed to fetch subscribed bundles, result=" << result;
        return;
    }

    if(!notfound.empty())
    {
        for(auto& n : notfound)
        {
            std::string text = format(_L("Bundle %s is no longer available."), n);
            wxGetApp().plater()->get_notification_manager()->push_notification(NotificationType::CustomNotification,NotificationManager::NotificationLevel::RegularNotificationLevel,text);
        }
    }
    if(!unauthorized.empty())
    {
        for(auto& i : unauthorized)
        {
            std::string text = format(_L("Bundle %s access is unauthorized."), i);
            wxGetApp().plater()->get_notification_manager()->push_notification(NotificationType::CustomNotification,NotificationManager::NotificationLevel::RegularNotificationLevel,text);
        }
    }

    // Fetch presets for each bundle
    std::map<std::string, std::map<std::string, std::map<std::string, std::string>>> subscribed_bundle_presets;
    std::map<std::string, BundleMetadata> subscribed_bundle_metadata;

    for (const auto& bundle : subscribed_bundles) {
        std::map<std::string, std::map<std::string, std::string>> presets;
        BundleMetadata metadata;
        int preset_result = orca_agent->get_shared_bundle(bundle.first, &presets, &metadata);

        if (preset_result == 0) {
            subscribed_bundle_presets[bundle.first] = presets;
            subscribed_bundle_metadata[bundle.first] = metadata;
        } else {
            BOOST_LOG_TRIVIAL(warning) << "check_bundle_updates: Failed to get presets for bundle_id=" << bundle.first << ", result=" << preset_result;
            // Continue with other bundles even if one fails
        }
    }

    // Iterate through local bundles and check for updates
    if (!preset_bundle) return;

    int bundles_checked = 0;
    int updates_available = 0;

    for (auto& [bundle_id, local_metadata] : preset_bundle->bundles.m_bundles) {
        // Only check subscribed bundles (those with UUID-style IDs from Orca Cloud)
        // Skip external bundles (those with name+timestamp IDs)
        if (!local_metadata.is_subscribed) {
            continue;
        }

        // Find corresponding remote metadata
        auto remote_it = subscribed_bundle_metadata.find(bundle_id);
        if (remote_it == subscribed_bundle_metadata.end()) {
            BOOST_LOG_TRIVIAL(info) << "check_bundle_updates: bundle " << bundle_id << " not found in remote subscriptions";
            continue;
        }

        const auto& remote_metadata = remote_it->second;

        // Compare versions using Semver
        auto local_version = Semver::parse(local_metadata.version);
        auto remote_version = Semver::parse(remote_metadata.version);

        if (!local_version || !remote_version) {
            BOOST_LOG_TRIVIAL(warning) << "check_bundle_updates: failed to parse versions for bundle " << bundle_id
                                       << " (local: " << local_metadata.version << ", remote: " << remote_metadata.version << ")";
            continue;
        }

        bundles_checked++;

        // Update the runtime-only flag if remote version is newer
        if (remote_version > local_version) {
            local_metadata.update_available = true;
            updates_available++;
            BOOST_LOG_TRIVIAL(info) << "check_bundle_updates: bundle " << bundle_id << " (" << local_metadata.name
                                    << ") has update available: local=" << local_metadata.version
                                    << ", remote=" << remote_metadata.version;
        } else {
            local_metadata.update_available = false;
        }
    }

    BOOST_LOG_TRIVIAL(info) << "check_bundle_updates: checked " << bundles_checked
                            << " bundles, found " << updates_available << " updates available";
}

bool GUI_App::unsubscribe_bundle(const std::string& id)
{
    auto orca_agent = std::dynamic_pointer_cast<OrcaCloudServiceAgent>(m_agent->get_cloud_agent());
    return orca_agent->unsubscribe_bundle(id);
}

void GUI_App::start_sync_user_preset(bool with_progress_dlg)
{
    if (app_config->get_stealth_mode())
        return;

    if (!m_agent || !m_agent->is_user_login()) return;
    if(!m_agent->get_cloud_agent())
        return;

    // has already start sync
    if (m_user_sync_token) return;

    // Sync only when login
    ProgressFn progressFn;
    WasCancelledFn cancelFn;
    std::function<void(bool)> finishFn;

    BOOST_LOG_TRIVIAL(info) << "start_sync_service...";
    // BBS
    m_user_sync_token.reset(new int(0));
    m_user_preset_pull_pending = true;
    if (with_progress_dlg) {
        // Mark a manual progress dialog as active so restart_sync_user_preset() ignores
        // repeat triggers while it is on screen (prevents stacking modal dialogs).
        m_sync_user_preset_dlg_active = true;
        auto dlg = new ProgressDialog(_L("Loading"), "", 100, this->mainframe, wxPD_AUTO_HIDE | wxPD_APP_MODAL | wxPD_CAN_ABORT);
        dlg->Update(0, _L("Loading user preset"));
        progressFn = [this, dlg](int percent) {
            CallAfter([=]{
                dlg->Update(percent, _L("Loading user preset"));
            });
        };
        cancelFn = [this, dlg, t = std::weak_ptr<int>(m_user_sync_token)]() {
            return is_closing() || dlg->WasCanceled() || t.expired();
        };
        finishFn = [this, dlg](bool) {
            // Clear the guard together with destroying the dialog, on the GUI thread, so the
            // next manual sync is allowed exactly once this dialog leaves the screen.
            CallAfter([=]{ dlg->Destroy(); m_sync_user_preset_dlg_active = false; });
        };
    }
    else {
        finishFn = [](bool) {}; // reload_settings() is now triggered from the background thread
        cancelFn = [this, t = std::weak_ptr<int>(m_user_sync_token)]() {
            return is_closing() || t.expired();
        };
    }

    Bind(EVT_UPDATE_PRESET_BUNDLE,&GUI_App::update_single_bundle,this);

    m_sync_update_thread = Slic3r::create_thread(
        [this, progressFn, cancelFn, finishFn, t = std::weak_ptr<int>(m_user_sync_token)] {
            // NotificationManager is not thread safe and is destroyed before this thread is joined
            const auto notify = [this, t](const std::string& text) {
                CallAfter([this, t, text] {
                    if (t.expired() || is_closing())
                        return;
                    plater()->get_notification_manager()->push_notification(NotificationType::CustomNotification,
                                                                             NotificationManager::NotificationLevel::RegularNotificationLevel, text);
                });
            };
            // finishFn tears down the progress dialog (and clears the re-entrancy guard), so it
            // must run on every exit path — otherwise an early bail-out would leak the modal
            // dialog and leave the guard stuck, blocking all later manual syncs.
            // Guard the whole thread body: an uncaught exception here (e.g. a transient
            // boost::filesystem error while scanning the preset folder) would otherwise
            // propagate out of the thread and terminate the entire application.
            try {
            if (!m_agent) { finishFn(false); return; }

            // One-time scan for orphaned .info files left over from offline deletions; queues HTTP DELETEs.
            scan_orphaned_info_files();
            process_delete_presets();

            // get setting list, update setting list
            std::string version = preset_bundle->get_vendor_profile_version(PresetBundle::ORCA_DEFAULT_BUNDLE).to_string();

            // run check_and_fix_user_presets_syncinfo once before syncing to make sure all presets have correct sync_info
            // So that we can sync presets that are migrated from old version or users manually put preset files in preset folder
            preset_bundle->check_and_fix_user_presets_syncinfo(m_agent->get_user_id());

            int ret = m_agent->get_setting_list2(version, [this](auto info) {
                auto type = info[BBL_JSON_KEY_TYPE];
                auto name = info[BBL_JSON_KEY_NAME];
                auto setting_id = info[BBL_JSON_KEY_SETTING_ID];
                auto update_time_str = info[ORCA_JSON_KEY_UPDATE_TIME];
                long long update_time = 0;
                if (!update_time_str.empty())
                    update_time = std::atoll(update_time_str.c_str());
                if (type == "filament") {
                    return preset_bundle->filaments.need_sync(name, setting_id, update_time);
                } else if (type == "print") {
                    return preset_bundle->prints.need_sync(name, setting_id, update_time);
                } else if (type == "printer") {
                    return preset_bundle->printers.need_sync(name, setting_id, update_time);
                } else {
                    return true;
                }
            }, progressFn, cancelFn);
            BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << __LINE__ << " get_setting_list2 ret = " << ret << " m_is_closing = " << m_is_closing;

            finishFn(ret == 0);

            // Queued after the refresh reload_settings() queues, so it runs once the pulled presets are loaded.
            if (ret == 0 && m_agent && !t.expired() && reload_settings())
                CallAfter([this, t] {
                    // A stopped or restarted sync: the next sync, if one starts, pulls the presets again.
                    if (t.expired() || is_closing())
                        return;
                    m_user_preset_pull_pending = false;
                    if (m_legacy_filament_check_due)
                        check_legacy_user_filament_presets(false);
                });

            // For orca specific syncing
            auto orca_agent = std::dynamic_pointer_cast<OrcaCloudServiceAgent>(m_agent->get_cloud_agent());
            int tick_tock = -1, sync_count = 0; // tick_tock = -1 to immediately run sync the frist time this thread runs
            std::vector<Preset> presets_to_sync;
            std::vector<std::pair<std::string, std::string>> bundles_to_sync;
            std::unordered_set<std::string> bundles_synced;

            std::unordered_set<std::string> known_available_updates;

            bool update_available = false;
            // Sync once immediately, then every 60 seconds.
            while (!t.expired()) {
                ++tick_tock;
                // Sync once immediately, then every 60s, or right away when a force-push or a preset migration asked
                // for it. The request is consumed on every tick, so one made before a scheduled pass is served by it
                // instead of running a second pass straight after.
                const bool push_now = m_sync_user_presets_now.exchange(false, std::memory_order_acq_rel);
                if (tick_tock % 120 == 0 || push_now) {
                    tick_tock = 0;
                    if (m_agent) {
                        if (!m_agent->is_user_login()) {
                            continue;
                        }
                        //sync preset
                        if (!preset_bundle) continue;

                        int total_count = 0;
                        sync_count = preset_bundle->prints.get_user_presets(preset_bundle, presets_to_sync);

                        auto sync_with_lock = [this](Preset& preset) {
                            bool force = false;
                            {
                                std::scoped_lock lock(conflict_ids_mutex);
                                auto it = std::find_if(m_pending_conflict_setting_ids.begin(), m_pending_conflict_setting_ids.end(),
                                                [&preset](const std::string& id) { return id == preset.setting_id; });
                                if (it != m_pending_conflict_setting_ids.end()) {
                                    force = true;
                                    m_pending_conflict_setting_ids.erase(it);
                                }
                            }
                            sync_preset(&preset, force);
                        };

                        if (sync_count > 0) {
                            for (Preset& preset : presets_to_sync) {
                                sync_with_lock(preset);
                                boost::this_thread::sleep_for(boost::chrono::milliseconds(100));
                            }
                        }
                        total_count += sync_count;

                        sync_count = preset_bundle->filaments.get_user_presets(preset_bundle, presets_to_sync);
                        if (sync_count > 0) {
                            for (Preset& preset : presets_to_sync) {
                                sync_with_lock(preset);
                                boost::this_thread::sleep_for(boost::chrono::milliseconds(100));
                            }
                        }
                        total_count += sync_count;

                        sync_count = preset_bundle->printers.get_user_presets(preset_bundle, presets_to_sync);
                        if (sync_count > 0) {
                            for (Preset& preset : presets_to_sync) {
                                sync_with_lock(preset);
                                boost::this_thread::sleep_for(boost::chrono::milliseconds(100));
                            }
                        }
                        total_count += sync_count;

                        if (total_count == 0) {
                            CallAfter([this] {
                                if (!is_closing())
                                    plater()->get_notification_manager()->close_notification_of_type(NotificationType::BBLUserPresetExceedLimit);
                            });
                        }

                        process_delete_presets();
                    }

                    // sync subscribed bundles, if orca
                    if (orca_agent)
                    {
                        bundles_to_sync.clear();
                        bundles_synced.clear();
                        std::vector<std::string> not_found;
                        std::vector<std::string> unauthorized;
                        
                        int result = orca_agent->get_subscribed_bundles(&bundles_to_sync, not_found, unauthorized);
                        if (result != 0) {
                            BOOST_LOG_TRIVIAL(warning) << "start_sync_user_preset: failed to fetch subscribed bundles, result=" << result;
                            continue;
                        }

                        if(!not_found.empty())
                        {
                            for(auto& n : not_found)
                            {
                                notify(format(_L("Bundle %s is no longer available."), n));
                            }
                        }
                        if(!unauthorized.empty())
                        {
                            for(auto& i : unauthorized)
                            {
                                notify(format(_L("Bundle %s access is unauthorized."), i));
                                preset_bundle->bundles.ReadLock();
                                if(preset_bundle->bundles.m_bundles.find(i) != preset_bundle->bundles.m_bundles.end())
                                {
                                    preset_bundle->bundles.m_bundles[i].unauthorized = true;
                                }
                                preset_bundle->bundles.ReadUnlock();
                            }
                        }
                        
                            // Iterate over the bundles, and update/create
                        for (const auto& bundle_entry : bundles_to_sync) {
                            // a partial bundles_synced would delete the unvisited bundles below
                            if (t.expired() || is_closing())
                                return;
                            bundles_synced.insert(bundle_entry.first);
                            // Sync each bundle individually
                            // if(!preset_bundle->bundles.pauseReads.load()) // if pause is true we will skip updating this frame altogether
                            // {
                            BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << __LINE__ << "ORCA : Update thread syncing bundles";
                            int res = sync_bundle(bundle_entry.first, bundle_entry.second);

                            const std::string known_update_key = bundle_entry.first + ":" + bundle_entry.second;
                            if (res == 1 && known_available_updates.insert(known_update_key).second) {
                                update_available = true;
                            }

                            // }
                            // Small delay between bundle syncs to avoid overwhelming the server
                            boost::this_thread::sleep_for(boost::chrono::milliseconds(100));
                        }

                        if (update_available) {
                            notify(_u8L("There is an update available. Open the preset bundle dialog to update it."));
                            update_available = false;
                        }
                        
                        std::vector<BundleMetadata> to_delete;
                        preset_bundle->bundles.ReadLock();
                        for (const auto& [id, bundle] : preset_bundle->bundles.m_bundles) {                                                                                                                                                    
                            if (bundle.bundle_type != BundleType::Subscribed)                                                                                                                                                                                         
                                continue;                                                                                                                                                                                                      
                            if (bundles_synced.find(id) != bundles_synced.end())                                                                                                                                                               
                                continue;
                            if(bundle.unauthorized && bundle.is_subscribed)
                                continue;
                            
                            to_delete.push_back(bundle);
                        }
                        preset_bundle->bundles.ReadUnlock();  

                        bool has_deletion = false;
                        for (const auto& bundle : to_delete) {

                            // Delete the presets first (force=true: bundle presets have is_from_bundle=true)
                            for (auto printer : bundle.printer_presets)
                                preset_bundle->printers.delete_preset(printer, true);
                            for (auto filament : bundle.filament_presets)
                                preset_bundle->filaments.delete_preset(filament, true);
                            for (auto print : bundle.print_presets)
                                preset_bundle->prints.delete_preset(print, true);

                            // Delete the bundle folder and bundle
                            fs::path bundle_folder = fs::path(bundle.path.c_str()).parent_path();
                            {
                                boost::system::error_code ec;
                                InstanceLock instance_lock(user_presets_lock_path());
                                boost::filesystem::remove_all(bundle_folder, ec);
                            }

                            preset_bundle->bundles.WriteLock();
                            preset_bundle->bundles.m_bundles.erase(bundle.id);
                            preset_bundle->bundles.WriteUnlock();

                            notify(format(_L("%s has been removed."), bundle.name));
                            has_deletion = true;
                        }

                        // Update UI on main thread after deletion
                        if (has_deletion)
                            CallAfter([this]() {
                                if (!is_closing() && preset_bundle && mainframe) {
                                    // update_compatible() ensures proper selection state after deletion
                                    preset_bundle->update_compatible(PresetSelectCompatibleType::Never);
                                    preset_bundle->update_multi_material_filament_presets();
                                    mainframe->update_side_preset_ui();

                                    auto* evt = new wxCommandEvent(EVT_UPDATE_BUNDLE_COMPLETE);                                                                                                                                                       
                                    // evt->SetString(wxString::FromUTF8(bundle_id));               
                                    if (m_preset_bundle_dlg)                                                                                                                                                                                                                                                          
                                        wxQueueEvent(m_preset_bundle_dlg, evt);                                                                                                                                                                                                                                       
                                    else                                                                                                                                                                                                                                                                                 
                                        delete evt;
                                }
                        });
                    }
                } else {
                    boost::this_thread::sleep_for(boost::chrono::milliseconds(500));
                }
            }
            } catch (const std::exception& e) {
                BOOST_LOG_TRIVIAL(error) << "user preset sync thread terminated by exception: " << e.what();
            } catch (...) {
                BOOST_LOG_TRIVIAL(error) << "user preset sync thread terminated by unknown exception";
            }
        });
}

void GUI_App::stop_sync_user_preset()
{
    if (!m_user_sync_token)
        return;

    m_user_sync_token.reset();
    if (m_sync_update_thread.joinable()) {
        if (is_closing())
            m_sync_update_thread.join();
        else
            m_sync_update_thread.detach();
    }
}

void GUI_App::restart_sync_user_preset()
{
    // A manual sync's progress dialog is already on screen — ignore repeat triggers so a
    // second modal dialog can never stack. This matters most offline: each attempt blocks
    // on a long HTTP timeout and can't be cancelled mid-request, and on macOS the global
    // menu bar stays clickable even while the dialog disables the main window, so without
    // this guard repeated clicks pile up modal dialogs and wedge the UI (force-quit only).
    if (m_sync_user_preset_dlg_active)
        return;

    if (!m_user_sync_token) {
        // No sync running. If a restart helper is already in flight it will
        // start the new sync once the old thread is joined — don't race it.
        if (!m_restart_sync_pending)
            start_sync_user_preset(true);
        return;
    }

    // Resetting the token signals the old thread to stop (cancelFn checks
    // t.expired(), so it exits after its current HTTP request completes).
    // A helper thread joins the old thread off the UI thread — no freeze —
    // then starts the new sync via CallAfter once the old one is fully done.
    m_user_sync_token.reset();
    m_restart_sync_pending = true;

    auto old_thread = std::move(m_sync_update_thread);

    std::thread([this, old_thread = std::move(old_thread)]() mutable {
        if (old_thread.joinable())
            old_thread.join();
        m_restart_sync_pending = false;
        if (!is_closing())
            CallAfter([this]() {
                if (!is_closing())
                    start_sync_user_preset(true);
            });
    }).detach();
}

void GUI_App::force_push_conflicting_preset(const std::string& setting_id)
{
    if (setting_id.empty() || !preset_bundle)
        return;

    // Queue the id so the next push-sync re-uploads this preset with force=true.
    {
        std::scoped_lock lock(conflict_ids_mutex);
        m_pending_conflict_setting_ids.push_back(setting_id);
    }

    const std::string user_id = m_agent ? m_agent->get_user_id() : std::string();

    // The 409 left this preset on "hold", which get_user_presets() skips. Restore it to
    // "update" so the next push-sync re-includes it and consumes the queued force flag.
    // (We must NOT pull from the cloud here as the Pull path does — that would overwrite
    // the local changes the user is trying to force-push.)
    // For a -3 tombstone on a newly created preset the on-disk setting_id is EMPTY (it only
    // gets assigned after a successful first push), so derive it on the fly from the preset
    // name and stamp it onto the preset — otherwise sync_with_lock's `id == preset.setting_id`
    // check never fires and the force-push silently no-ops.
    PresetCollection* collections[] = {&preset_bundle->prints, &preset_bundle->filaments, &preset_bundle->printers};
    for (PresetCollection* coll : collections) {
        for (const Preset& preset : coll->get_presets()) {
            if (preset.sync_info != "hold")
                continue;
            const std::string preset_id = preset.setting_id.empty()
                ? OrcaCloudServiceAgent::generate_uuid_for_setting_id(preset.name, user_id)
                : preset.setting_id;
            if (preset_id == setting_id) {
                coll->set_sync_info_and_save(preset.name, setting_id, "update", 0, user_id);
                break;
            }
        }
    }

    // Nudge the sync loop to push on its next tick instead of waiting for the 60s cadence.
    m_sync_user_presets_now.store(true, std::memory_order_release);
}

void GUI_App::on_stealth_mode_enter()
{
    stop_sync_user_preset();
    BOOST_LOG_TRIVIAL(info) << "logout: on_stealth_mode_enter";
    // Stealth mode forces a desktop logout, but the user did not choose "Sign out": guide §8 ties
    // ?signout=1 to the explicit desktop sign-out only. Leave the cloud webview's own session
    // alone, so it is re-checked (and re-seeded with the right account) on the next open.
    request_user_logout(ORCA_CLOUD_PROVIDER, /*user_initiated=*/false);
    request_user_logout(BBL_CLOUD_PROVIDER, /*user_initiated=*/false);
    if (WebViewPanel* home = WebViewPanel::if_built()) {
        home->SendCloudProvidersInfo();
    }
}

void GUI_App::start_http_server(const std::string& provider)
{
    m_http_server->set_request_handler([provider](const std::string& url) {
        return HttpServer::auth_handle_request(url, provider);
    });

    if (!m_http_server->is_started())
        m_http_server->start();
}

void GUI_App::start_http_server(int port, const std::string& provider)
{
    if (port <= 0) {
        start_http_server(provider);
        return;
    }

    m_http_server->set_request_handler([provider](const std::string& url) {
        return HttpServer::auth_handle_request(url, provider);
    });

    if (m_http_server->is_started()) {
        if (m_http_server->get_port() == static_cast<boost::asio::ip::port_type>(port)) {
            return;
        }
        m_http_server->stop();
    }

    m_http_server->set_port(static_cast<boost::asio::ip::port_type>(port));
    m_http_server->start();
}

void GUI_App::stop_http_server()
{
    m_http_server->stop();
}

#ifdef __linux__
static const wxLanguageInfo* linux_get_existing_locale_language(const wxLanguageInfo* language,
                                                                const wxLanguageInfo* system_language)
{
    constexpr size_t max_len = 50;
    char path[max_len] = "";
    std::vector<std::string> locales;
    const std::string lang_prefix = into_u8(language->CanonicalName.BeforeFirst('_'));

    // Call locale -a so we can parse the output to get the list of available locales
    // We expect lines such as "en_US.utf8". Pick ones starting with the language code
    // we are switching to. Lines with different formatting will be removed later.
    FILE* fp = popen("locale -a", "r");
    if (fp != NULL) {
        while (fgets(path, max_len, fp) != NULL) {
            std::string line(path);
            line = line.substr(0, line.find('\n'));
            if (boost::starts_with(line, lang_prefix))
                locales.push_back(line);
        }
        pclose(fp);
    }

    // locales now contain all candidates for this language.
    // Sort them so ones containing anything about UTF-8 are at the end.
    std::sort(locales.begin(), locales.end(), [](const std::string& a, const std::string& b)
    {
        auto has_utf8 = [](const std::string & s) {
            auto S = boost::to_upper_copy(s);
            return S.find("UTF8") != std::string::npos || S.find("UTF-8") != std::string::npos;
        };
        return ! has_utf8(a) && has_utf8(b);
    });

    // Remove the suffix behind a dot, if there is one.
    for (std::string& s : locales)
        s = s.substr(0, s.find("."));

    // We just hope that dear Linux "locale -a" returns country codes
    // in ISO 3166-1 alpha-2 code (two letter) format.
    // https://en.wikipedia.org/wiki/List_of_ISO_3166_country_codes
    // To be sure, remove anything not looking as expected
    // (any number of lowercase letters, underscore, two uppercase letters).
    locales.erase(std::remove_if(locales.begin(),
                                 locales.end(),
                                 [](const std::string& s) {
                                     return ! std::regex_match(s,
                                         std::regex("^[a-z]+_[A-Z]{2}$"));
                                 }),
                   locales.end());

    // Is there a candidate matching a country code of a system language? Move it to the end,
    // while maintaining the order of matches, so that the best match ends up at the very end.
    std::string temp_local = into_u8(system_language->CanonicalName.AfterFirst('_'));
    if (temp_local.size() >= 2) {
        temp_local = temp_local.substr(0, 2);
    }
    std::string system_country = "_" + temp_local;
    int cnt = locales.size();
    for (int i=0; i<cnt; ++i)
        if (locales[i].find(system_country) != std::string::npos) {
            locales.emplace_back(std::move(locales[i]));
            locales[i].clear();
        }

    // Now try them one by one.
    for (auto it = locales.rbegin(); it != locales.rend(); ++ it)
        if (! it->empty()) {
            const std::string &locale = *it;
            const wxLanguageInfo* lang = wxLocale::FindLanguageInfo(from_u8(locale));
            if (lang != nullptr && wxLocale::IsAvailable(lang->Language))
                return lang;
        }
    return language;
}
#endif

int GUI_App::GetSingleChoiceIndex(const wxString& message,
                                const wxString& caption,
                                const wxArrayString& choices,
                                int initialSelection)
{
#ifdef _WIN32
    wxSingleChoiceDialog dialog(nullptr, message, caption, choices);
    dialog.SetBackgroundColour(*wxWHITE);
    wxGetApp().UpdateDlgDarkUI(&dialog);

    dialog.SetSelection(initialSelection);
    return dialog.ShowModal() == wxID_OK ? dialog.GetSelection() : -1;
#else
    return wxGetSingleChoiceIndex(message, caption, choices, initialSelection);
#endif
}


// Load gettext translation files and activate them at the start of the application,
// based on the "language" key stored in the application config.
bool GUI_App::load_language(wxString language, bool initial)
{
    BOOST_LOG_TRIVIAL(info) << boost::format("%1%: language %2%, initial: %3%") %__FUNCTION__ %language %initial;
    if (initial) {
    	// There is a static list of lookup path prefixes in wxWidgets. Add ours.
	    wxFileTranslationsLoader::AddCatalogLookupPathPrefix(from_u8(localization_dir()));
    	// Get the active language from PrusaSlicer.ini, or empty string if the key does not exist.
        language = app_config->get("language");
        if (! language.empty())
        	BOOST_LOG_TRIVIAL(info) << boost::format("language provided by OrcaSlicer.conf: %1%") % language;
        else {
            // Get the system language.
            const wxLanguage lang_system = wxLanguage(wxLocale::GetSystemLanguage());
            if (lang_system != wxLANGUAGE_UNKNOWN) {
                m_language_info_system = wxLocale::GetLanguageInfo(lang_system);
#ifdef __WXMSW__
                WCHAR wszLanguagesBuffer[LOCALE_NAME_MAX_LENGTH];
                ::LCIDToLocaleName(LOCALE_USER_DEFAULT, wszLanguagesBuffer, LOCALE_NAME_MAX_LENGTH, 0);
                wxString lang(wszLanguagesBuffer);
                lang.Replace('-', '_');
                if (auto info = wxLocale::FindLanguageInfo(lang))
                    m_language_info_system = info;
#endif
                BOOST_LOG_TRIVIAL(info) << boost::format("System language detected (user locales and such): %1%") % m_language_info_system->CanonicalName.ToUTF8().data();
                // BBS set language to app config
                app_config->set("language", m_language_info_system->CanonicalName.ToUTF8().data());
            } else {
                {
                    // Allocating a temporary locale will switch the default wxTranslations to its internal wxTranslations instance.
                    wxLocale temp_locale;
                    temp_locale.Init();
                    // Set the current translation's language to default, otherwise GetBestTranslation() may not work (see the wxWidgets source code).
                    wxTranslations::Get()->SetLanguage(wxLANGUAGE_DEFAULT);
                    // Let the wxFileTranslationsLoader enumerate all translation dictionaries for PrusaSlicer
                    // and try to match them with the system specific "preferred languages".
                    // There seems to be a support for that on Windows and OSX, while on Linuxes the code just returns wxLocale::GetSystemLanguage().
                    // The last parameter gets added to the list of detected dictionaries. This is a workaround
                    // for not having the English dictionary. Let's hope wxWidgets of various versions process this call the same way.
                    wxString best_language = wxTranslations::Get()->GetBestTranslation(SLIC3R_APP_KEY, wxLANGUAGE_ENGLISH);
                    if (!best_language.IsEmpty()) {
                        m_language_info_best = wxLocale::FindLanguageInfo(best_language);
                        BOOST_LOG_TRIVIAL(info) << boost::format("Best translation language detected (may be different from user locales): %1%") %
                                                        m_language_info_best->CanonicalName.ToUTF8().data();
                        app_config->set("language", m_language_info_best->CanonicalName.ToUTF8().data());
                    }
#ifdef __linux__
                    wxString lc_all;
                    if (wxGetEnv("LC_ALL", &lc_all) && !lc_all.IsEmpty()) {
                        // Best language returned by wxWidgets on Linux apparently does not respect LC_ALL.
                        // Disregard the "best" suggestion in case LC_ALL is provided.
                        m_language_info_best = nullptr;
                    }
#endif
                }
            }
        }
    }

	const wxLanguageInfo *language_info = language.empty() ? nullptr : wxLocale::FindLanguageInfo(language);
	if (! language.empty() && (language_info == nullptr || language_info->CanonicalName.empty())) {
		// Fix for wxWidgets issue, where the FindLanguageInfo() returns locales with undefined ANSII code (wxLANGUAGE_KONKANI or wxLANGUAGE_MANIPURI).
		language_info = nullptr;
    	BOOST_LOG_TRIVIAL(error) << boost::format("Language code \"%1%\" is not supported") % language.ToUTF8().data();
	}

	if (language_info != nullptr && language_info->LayoutDirection == wxLayout_RightToLeft) {
    	BOOST_LOG_TRIVIAL(trace) << boost::format("The following language code requires right to left layout, which is not supported by OrcaSlicer: %1%") % language_info->CanonicalName.ToUTF8().data();
		language_info = nullptr;
	}

    if (language_info == nullptr) {
        // PrusaSlicer does not support the Right to Left languages yet.
        if (m_language_info_system != nullptr && m_language_info_system->LayoutDirection != wxLayout_RightToLeft)
            language_info = m_language_info_system;
        if (m_language_info_best != nullptr && m_language_info_best->LayoutDirection != wxLayout_RightToLeft)
        	language_info = m_language_info_best;
	    if (language_info == nullptr)
			language_info = wxLocale::GetLanguageInfo(wxLANGUAGE_ENGLISH_US);
    }

    const wxLanguageInfo *translation_language_info = language_info;
    const wxString requested_language_code = translation_language_info->CanonicalName;
    const wxLanguageInfo *locale_language_info = translation_language_info;
    BOOST_LOG_TRIVIAL(trace) << boost::format("Requested translation language %1%") % requested_language_code.ToUTF8().data();

    // Select language for locales. This language may be different from the language of the dictionary.
    //if (language_info == m_language_info_best || language_info == m_language_info_system) {
    //    // The current language matches user's default profile exactly. That's great.
    //} else if (m_language_info_best != nullptr && language_info->CanonicalName.BeforeFirst('_') == m_language_info_best->CanonicalName.BeforeFirst('_')) {
    //    // Use whatever the operating system recommends, if it the language code of the dictionary matches the recommended language.
    //    // This allows a Swiss guy to use a German dictionary without forcing him to German locales.
    //    language_info = m_language_info_best;
    //} else if (m_language_info_system != nullptr && language_info->CanonicalName.BeforeFirst('_') == m_language_info_system->CanonicalName.BeforeFirst('_'))
    //    language_info = m_language_info_system;

    // Alternate language code.
    wxLanguage language_dict = wxLanguage(translation_language_info->Language);
    if (translation_language_info->CanonicalName.BeforeFirst('_') == "sk") {
    	// Slovaks understand Czech well. Give them the Czech translation.
    	language_dict = wxLANGUAGE_CZECH;
		BOOST_LOG_TRIVIAL(info) << "Using Czech dictionaries for Slovak language";
    }

#ifdef __linux__
    // If we can't find this locale , try to use different one for the language
    // instead of just reporting that it is impossible to switch.
    if (!wxLocale::IsAvailable(locale_language_info->Language) && m_language_info_system) {
        std::string original_lang = into_u8(locale_language_info->CanonicalName);
        locale_language_info = linux_get_existing_locale_language(locale_language_info, m_language_info_system);
        if (locale_language_info != nullptr && locale_language_info != translation_language_info) {
            BOOST_LOG_TRIVIAL(info) << boost::format("Can't use locale %1% directly (missing locales). Using locale %2% instead.")
                                        % original_lang % locale_language_info->CanonicalName.ToUTF8().data();
        }
    }
#endif

    // Try base language without region (e.g., "en" from "en_IL") on all platforms
    if (locale_language_info == nullptr || !wxLocale::IsAvailable(locale_language_info->Language)) {
        wxString base_lang = requested_language_code.BeforeFirst('_');
        if (base_lang != requested_language_code) {
            const wxLanguageInfo *base_info = wxLocale::FindLanguageInfo(base_lang);
            if (base_info && wxLocale::IsAvailable(base_info->Language)) {
                BOOST_LOG_TRIVIAL(info) << boost::format("Locale %1% not available. Falling back to base language %2%.")
                    % requested_language_code.ToUTF8().data() % base_info->CanonicalName.ToUTF8().data();
                locale_language_info = base_info;
            }
        }
    }

    // Generic fallback chain for all platforms
    if (locale_language_info == nullptr || !wxLocale::IsAvailable(locale_language_info->Language)) {
        auto try_locale = [](const wxLanguageInfo* candidate) -> const wxLanguageInfo* {
            return (candidate && wxLocale::IsAvailable(candidate->Language)) ? candidate : nullptr;
        };
        const wxLanguageInfo* fallback_locale_info =
            try_locale(m_wxLocale ? wxLocale::GetLanguageInfo(wxLanguage(m_wxLocale->GetLanguage())) : nullptr);
        if (!fallback_locale_info) fallback_locale_info = try_locale(m_language_info_system);
        if (!fallback_locale_info) fallback_locale_info = try_locale(m_language_info_best);
        if (!fallback_locale_info) fallback_locale_info = try_locale(wxLocale::GetLanguageInfo(wxLANGUAGE_ENGLISH_US));
        if (!fallback_locale_info) fallback_locale_info = try_locale(wxLocale::GetLanguageInfo(wxLANGUAGE_ENGLISH_UK));
        if (fallback_locale_info != nullptr) {
            BOOST_LOG_TRIVIAL(info) << boost::format("Using fallback locale %1% while keeping translation dictionary %2%.")
                                        % fallback_locale_info->CanonicalName.ToUTF8().data() % requested_language_code.ToUTF8().data();
            locale_language_info = fallback_locale_info;
        }
    }

    if (initial) {
        // bbs supported languages
        //TODO: use a global one with Preference
        //wxLanguage supported_languages[]{
        //    wxLANGUAGE_ENGLISH,
        //    wxLANGUAGE_CHINESE_SIMPLIFIED,
        //    wxLANGUAGE_GERMAN,
        //    wxLANGUAGE_FRENCH,
        //    wxLANGUAGE_SPANISH,
        //    wxLANGUAGE_SWEDISH,
        //    wxLANGUAGE_DUTCH,
        //    wxLANGUAGE_HUNGARIAN,
        //    wxLANGUAGE_JAPANESE,
        //    wxLANGUAGE_ITALIAN
        //};
        //std::string cur_language = app_config->get("language");
        //if (cur_language != "") {
        //    //cleanup the language wrongly set before
        //    const wxLanguageInfo *langinfo = nullptr;
        //    bool embedded_language = false;
        //    int language_num = sizeof(supported_languages) / sizeof(supported_languages[0]);
        //    for (auto index = 0; index < language_num; index++) {
        //        langinfo = wxLocale::GetLanguageInfo(supported_languages[index]);
        //        std::string temp_lan = langinfo->CanonicalName.ToUTF8().data();
        //        if (cur_language == temp_lan) {
        //            embedded_language = true;
        //            break;
        //        }
        //    }
        //    if (!embedded_language)
        //        app_config->erase("app", "language");
        //}
    }

	BOOST_LOG_TRIVIAL(trace) << boost::format("Switching wxLocales to %1%") % locale_language_info->CanonicalName.ToUTF8().data();

    if (!wxLocale::IsAvailable(locale_language_info->Language)) {
    	// Loading the language dictionary failed.
	    wxString message = wxString::Format(_L("Switching Orca Slicer to language %s failed."), requested_language_code);
#if !defined(_WIN32) && !defined(__APPLE__)
        // likely some linux system
        message += _L("\nYou may need to reconfigure the missing locales, likely by running the \"locale-gen\" and \"dpkg-reconfigure locales\" commands.\n");
#endif
        if (initial)
        	message += "\n\n" + _L("Application will close.");
        wxMessageBox(message, _L("Orca Slicer - Switching language failed"), wxOK | wxICON_ERROR);
        if (initial)
			std::exit(EXIT_FAILURE);
		else
			return false;
    }

    // Release the old locales, create new locales.
    //FIXME wxWidgets cause havoc if the current locale is deleted. We just forget it causing memory leaks for now.
    m_wxLocale.release();
    m_wxLocale = Slic3r::make_unique<wxLocale>();
    m_wxLocale->Init(locale_language_info->Language);
    // Override language at the active wxTranslations class (which is stored in the active m_wxLocale)
    // to load possibly different dictionary, for example, load Czech dictionary for Slovak language.
    wxTranslations::Get()->SetLanguage(language_dict);
    m_wxLocale->AddCatalog(SLIC3R_APP_KEY);
    m_active_language_code = requested_language_code;
    m_imgui->set_language(into_u8(requested_language_code));

    //FIXME This is a temporary workaround, the correct solution is to switch to "C" locale during file import / export only.
    //wxSetlocale(LC_NUMERIC, "C");
    Preset::update_suffix_modified((_L("*") + " ").ToUTF8().data());
    HintDatabase::get_instance().reinit();
	return true;
}

Tab* GUI_App::get_tab(Preset::Type type)
{
    for (Tab* tab: tabs_list)
        if (tab->type() == type)
            return tab->completed() ? tab : nullptr; // To avoid actions with no-completed Tab
    return nullptr;
}

Tab* GUI_App::get_plate_tab()
{
    return plate_tab;
}

Tab* GUI_App::get_model_tab(bool part)
{
    return model_tabs_list[part ? 1 : 0];
}

Tab* GUI_App::get_layer_tab()
{
    return model_tabs_list[2];
}

namespace
{
ConfigOptionMode saved_mode_from_string(const std::string& mode)
{
    return mode == "expert" ? comExpert :
           mode == "advanced" ? comAdvanced :
           mode == "develop" ? comAdvanced :
           comSimple;
}

std::string saved_mode_to_string(ConfigOptionMode mode)
{
    return mode == comExpert ? "expert" :
           mode == comAdvanced ? "advanced" :
           "simple";
}

std::string effective_mode_to_string(ConfigOptionMode mode)
{
    return mode == comDevelop ? "develop" : saved_mode_to_string(mode);
}
}

ConfigOptionMode GUI_App::get_saved_mode()
{
    if (!app_config->has("user_mode"))
        return comSimple;

    return saved_mode_from_string(app_config->get("user_mode"));
}

bool GUI_App::starts_on_prepare() const
{
#ifdef _WIN32
    // A GUI smoke fixture must map its actual 3D canvas from the first frame,
    // rather than starting on the hidden Home/WebView page.
    wxString smoke;
    if (wxGetEnv("ENTROPY_WORKSPACE_GUI_SMOKE", &smoke) && smoke == "1")
        return true;
#endif
    return app_config->get("default_page") == "1";
}

int GUI_App::input_idle_ms() const
{
    return int(std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - m_last_input).count());
}

// Every wxCommandEvent claims the user-input category, so only real mouse and key events count,
// plus main window resizes, since a border drag produces no mouse events.
int GUI_App::FilterEvent(wxEvent& event)
{
    if ((!event.IsCommandEvent() && (event.GetEventCategory() & wxEVT_CATEGORY_USER_INPUT)) ||
        (event.GetEventType() == wxEVT_SIZE && event.GetEventObject() == mainframe))
        m_last_input = std::chrono::steady_clock::now();
    return Event_Skip;
}

ConfigOptionMode GUI_App::get_mode()
{
    return app_config->get_bool("developer_mode") ? comDevelop : get_saved_mode();
}

std::string GUI_App::get_saved_mode_str()
{
    return saved_mode_to_string(get_saved_mode());
}

std::string GUI_App::get_mode_str()
{
    return effective_mode_to_string(get_mode());
}

void GUI_App::save_mode(const /*ConfigOptionMode*/int mode)
{
    const auto saved_mode = mode == comExpert ? comExpert :
                            mode == comAdvanced ? comAdvanced :
                            mode == comSimple ? comSimple :
                            get_saved_mode();
    app_config->set("user_mode", saved_mode_to_string(saved_mode));
    update_mode();
}

void GUI_App::set_mode(ConfigOptionMode mode)
{
    const bool was_developer = app_config->get_bool("developer_mode");
    if (was_developer)
        app_config->set_bool("developer_mode", false);
    save_mode(mode);
    if (was_developer)
        app_config->save();
}

void GUI_App::enable_developer_mode()
{
    app_config->set_bool("developer_mode", true);
    update_mode();
}

// Update view mode according to selected menu
void GUI_App::update_mode()
{
    sidebar().update_mode();

    //BBS: GUI refactor
    if (mainframe->m_param_panel)
        mainframe->m_param_panel->update_mode();
    if (mainframe->m_param_dialog)
        mainframe->m_param_dialog->panel()->update_mode();
    if (PrinterWebView* view = PrinterWebView::if_built())
        view->update_mode();
    if (WebViewPanel* home = WebViewPanel::if_built())
        home->update_mode();

#ifdef _MSW_DARK_MODE
    if (!wxGetApp().tabs_as_menu())
        dynamic_cast<Notebook*>(mainframe->m_tabpanel)->UpdateMode();
#endif

    for (auto tab : tabs_list)
        tab->update_mode();
    for (auto tab : model_tabs_list)
        tab->update_mode();

    //BBS plater()->update_menus();

    plater()->canvas3D()->update_gizmos_on_off_state();
}

void GUI_App::update_internal_development() {
    if (WebViewPanel* home = WebViewPanel::if_built())
        home->update_mode();
    if (PrinterWebView* view = PrinterWebView::if_built())
        view->update_mode();
}

void GUI_App::show_ip_address_enter_dialog(wxString title)
{
    auto evt = new wxCommandEvent(EVT_SHOW_IP_DIALOG);
    evt->SetString(title);
    evt->SetInt(-1);
    wxQueueEvent(this, evt);
}

bool GUI_App::show_modal_ip_address_enter_dialog(bool input_sn, wxString title)
{
    DeviceManager* dev = Slic3r::GUI::wxGetApp().getDeviceManager();
    if (!dev) return false;
    if (!dev->get_selected_machine()) return false;
    auto obj = dev->get_selected_machine();

    InputIpAddressDialog dlg(nullptr);
    dlg.m_need_input_sn = input_sn;
    dlg.set_machine_obj(obj);
    if (!title.empty()) dlg.update_title(title);

    dlg.Bind(EVT_ENTER_IP_ADDRESS, [obj](wxCommandEvent& e) {
        auto selection_data_arr = wxSplit(e.GetString().ToStdString(), '|');

        if (selection_data_arr.size() == 2) {
            auto ip_address = selection_data_arr[0];
            auto access_code = selection_data_arr[1];

            BOOST_LOG_TRIVIAL(info) << "User enter IP address is " << ip_address;
            if (!ip_address.empty()) {
                wxGetApp().app_config->set_str("ip_address", obj->get_dev_id(), ip_address.ToStdString());
                wxGetApp().app_config->save();

                obj->set_dev_ip(ip_address.ToStdString());
                obj->set_access_code(access_code.ToStdString());
            }
        }
    });

    if (dlg.ShowModal() == wxID_YES) {
        return true;
    }
    return false;
}

void  GUI_App::show_ip_address_enter_dialog_handler(wxCommandEvent& evt)
{
    wxString title = evt.GetString();
    int mode = evt.GetInt();
    show_modal_ip_address_enter_dialog(mode == -1?false:true, title);
}

void GUI_App::open_presetbundledialog(size_t open_on_tab, const std::string& highlight_option)
{
    bool app_layout_changed = false;
    {

        if(m_preset_bundle_dlg)
        {
            return;
        }
        m_preset_bundle_dlg = new PresetBundleDialog(mainframe, open_on_tab, highlight_option);
        m_preset_bundle_dlg->Bind(wxEVT_DESTROY, [this](wxWindowDestroyEvent&) {                                                                                                                                                                                                          
            if (m_preset_bundle_dlg)                                                                                                                                                                                                                                           
                m_preset_bundle_dlg = nullptr;                                                                                                                                                                                                                                                
        });
        // PresetBundleDialog dlg(mainframe, open_on_tab, highlight_option);
        m_preset_bundle_dlg->ShowModal();
        if (m_preset_bundle_dlg) {                                                                                                                                                                                                                                             
            m_preset_bundle_dlg->Destroy();                                                                                                                                                                                                                                                              
            m_preset_bundle_dlg = nullptr;                                                                                                                                                                                                                                            
        }
        this->plater_->get_current_canvas3D()->force_set_focus();
        
    }
}

void GUI_App::open_plugins_dialog(size_t open_on_tab, const std::string& highlight_option)
{
    if (m_plugins_dlg) {
        m_plugins_dlg->Show();
        m_plugins_dlg->Raise();
        return;
    }

    try {
        m_plugins_dlg = new PluginsDialog(mainframe, wxID_ANY, _L("Plugins"));
        m_plugins_dlg->set_open_terminal_dlg_fn();
        m_plugins_dlg->Bind(wxEVT_DESTROY, [this](wxWindowDestroyEvent& event) {
            if (event.GetEventObject() == m_plugins_dlg)
                m_plugins_dlg = nullptr;
            event.Skip();
        });

        m_plugins_dlg->Show();
        m_plugins_dlg->Raise();
    } catch (const std::exception& e) {
        BOOST_LOG_TRIVIAL(error) << "open_plugins_dialog failed: " << e.what();
        if (m_plugins_dlg) {
            m_plugins_dlg->Destroy();
            m_plugins_dlg = nullptr;
        }
        wxMessageBox(wxString::Format(_L("Failed to open the Plugins dialog:\n%s"), from_u8(e.what())), _L("Plugins"),
                     wxOK | wxICON_ERROR, mainframe);
    } catch (...) {
        BOOST_LOG_TRIVIAL(error) << "open_plugins_dialog failed with a non-standard exception";
        if (m_plugins_dlg) {
            m_plugins_dlg->Destroy();
            m_plugins_dlg = nullptr;
        }
        wxMessageBox(_L("Failed to open the Plugins dialog (unknown error)."), _L("Plugins"), wxOK | wxICON_ERROR, mainframe);
    }
}

void GUI_App::notify_plugin_permissions_changed(const std::string& plugin_key)
{
    // The dialog owns its webview and clears m_plugins_dlg from its destroy handler, so check the
    // pointer here on the GUI thread rather than capturing it in an asynchronous callback.
    if (is_closing() || m_plugins_dlg == nullptr)
        return;

    BOOST_LOG_TRIVIAL(debug) << "Plugins dialog refresh after a stored permission change for " << plugin_key;
    m_plugins_dlg->refresh_permissions_if_visible();
}

void GUI_App::refresh_plugins()
{
    // The metadata refresh blocks on disc discovery and a cloud round-trip, so run it on a worker
    // and report completion through the notification manager -- the speed dial needs no dialog.
    std::thread([]() {
        wxString error;
        bool unknown_error = false;
        try {
            refresh_plugin_metadata_blocking(/*fetch_cloud=*/true);
        } catch (const std::exception& ex) {
            error = from_u8(ex.what());
        } catch (...) {
            unknown_error = true; // translated in CallAfter: wx translation isn't safe off the UI thread
        }
        if (!wxTheApp)
            return;
        wxTheApp->CallAfter([error, unknown_error]() {
            if (wxGetApp().is_closing())
                return;
            Plater* plater = wxGetApp().plater();
            if (plater == nullptr)
                return;
            if (error.IsEmpty() && !unknown_error)
                plater->get_notification_manager()->push_notification(
                    NotificationType::CustomNotification,
                    NotificationManager::NotificationLevel::RegularNotificationLevel,
                    into_u8(_L("Plugins refreshed.")));
            else
                plater->get_notification_manager()->push_notification(
                    NotificationType::CustomNotification,
                    NotificationManager::NotificationLevel::ErrorNotificationLevel,
                    into_u8(wxString::Format(_L("Failed to refresh plugins: %s"), unknown_error ? _L("Unknown error") : error)));
        });
    }).detach();
}

void GUI_App::install_local_plugin()
{
    if (mainframe == nullptr)
        return;

    wxFileDialog dialog(mainframe, _L("Select plugin package"), wxEmptyString, wxEmptyString, _L("Plugin files (*.py;*.whl)|*.py;*.whl"),
                        wxFD_OPEN | wxFD_FILE_MUST_EXIST);
    if (dialog.ShowModal() != wxID_OK)
        return;

    wxString message;
    const bool ok = install_local_plugin_package(boost::filesystem::path(dialog.GetPath().ToUTF8().data()), mainframe, message);
    if (message.IsEmpty())
        return; // user cancelled the overwrite prompt

    Plater* plater = this->plater();
    if (plater == nullptr)
        return;
    plater->get_notification_manager()->push_notification(
        NotificationType::CustomNotification,
        ok ? NotificationManager::NotificationLevel::RegularNotificationLevel : NotificationManager::NotificationLevel::ErrorNotificationLevel,
        into_u8(message));
}

void GUI_App::open_terminal_dialog()
{
    // Reached from the plugins dialog's webview ("open_terminal" command), i.e. from
    // inside the webview script-message callback, which GTK/macOS deliver synchronously
    // (see ui_create_window in PluginHostUi.cpp). TerminalDialog hosts a webview of its
    // own, so creating or presenting it on that stack is the same class as the Linux
    // gtk_window_present crash — defer all window work to a clean main-loop iteration.
    CallAfter([this]() {
        if (m_terminal_dlg) {
            // Re-front the existing window; guard Show() per #13657 (GTK re-enters
            // layout when showing an already-visible window).
            if (!m_terminal_dlg->IsShown())
                m_terminal_dlg->Show();
            m_terminal_dlg->Raise();
            return;
        }

        m_terminal_dlg = new TerminalDialog(mainframe, wxID_ANY, _L("Plugin Terminal"),
                                            wxDefaultPosition, wxSize(820, 600));
        m_terminal_dlg->Bind(wxEVT_DESTROY, [this](wxWindowDestroyEvent& event) {
            if (event.GetEventObject() == m_terminal_dlg)
                m_terminal_dlg = nullptr;
            event.Skip();
        });

        // Show() alone activates and fronts a freshly created window on every platform.
        m_terminal_dlg->Show();
    });
}

void GUI_App::open_speed_dial()
{
    if (!mainframe)
        return;
    if (!m_speed_dial_dialog) {
        m_speed_dial_dialog = new SpeedDialWebDialog(mainframe);
        m_speed_dial_dialog->Bind(wxEVT_DESTROY, [this](wxWindowDestroyEvent& event) {
            if (event.GetEventObject() == m_speed_dial_dialog)
                m_speed_dial_dialog = nullptr;
            event.Skip();
        });
    }
    m_speed_dial_dialog->request_show();
}

void GUI_App::open_exportpresetbundledialog(size_t open_on_tab, const std::string& highlight_option)
{
    bool app_layout_changed = false;
    {
        ExportPresetBundleDialog dlg(mainframe, open_on_tab, highlight_option);
        dlg.ShowModal();
        this->plater_->get_current_canvas3D()->force_set_focus();
        #if ENABLE_GCODE_LINES_ID_IN_H_SLIDER
            if (dlg.seq_top_layer_only_changed() || dlg.seq_seq_top_gcode_indices_changed())
        #else
                if (dlg.seq_top_layer_only_changed())
        #endif // ENABLE_GCODE_LINES_ID_IN_H_SLIDER
                    this->plater_->reload_print();
    }
}

void GUI_App::open_preferences() { open_preferences(PreferencesTab::General); }

void GUI_App::open_preferences(PreferencesTab tab, const std::string& highlight_option)
{
    // Render settings the canvas reads every frame; a change needs one redraw to show.
    static constexpr const char* opengl_render_setting_keys[] = {
        SETTING_OPENGL_FXAA_ENABLED, SETTING_OPENGL_FPS_CAP, SETTING_OPENGL_SHOW_FPS_OVERLAY, SETTING_OPENGL_SHOW_RENDER_TIMINGS,
        SETTING_OPENGL_SCENE_CACHE, SETTING_OPENGL_SKIP_IDENTICAL_FRAMES, SETTING_OPENGL_REALISTIC_SHADOWS,
        SETTING_OPENGL_REALISTIC_GLOSS
    };
    std::vector<std::string> previous_opengl_render_settings;
    for (const char* key : opengl_render_setting_keys)
        previous_opengl_render_settings.emplace_back(app_config->get(key));

    bool need_recreate_gui = false;
    std::string pending_language;
    {
        // the dialog needs to be destroyed before the call to recreate_GUI()
        // or sometimes the application crashes into wxDialogBase() destructor
        // so we put it into an inner scope
        PreferencesDialog dlg(mainframe);
        dlg.select_tab(tab, highlight_option);
        dlg.ShowModal();
        need_recreate_gui = dlg.recreate_GUI();
        pending_language = dlg.pending_language();
        if (!need_recreate_gui) {
            this->plater_->get_current_canvas3D()->force_set_focus();
#if ENABLE_GCODE_LINES_ID_IN_H_SLIDER
            if (dlg.seq_top_layer_only_changed() || dlg.seq_seq_top_gcode_indices_changed())
#else
            if (dlg.seq_top_layer_only_changed())
#endif // ENABLE_GCODE_LINES_ID_IN_H_SLIDER
                this->plater_->reload_print();
#ifdef _WIN32
            if (is_editor()) {
                if (app_config->get("associate_3mf") == "true")
                    associate_files(L"3mf");
                if (app_config->get("associate_stl") == "true")
                    associate_files(L"stl");
                if (app_config->get("associate_step") == "true") {
                    associate_files(L"step");
                    associate_files(L"stp");
                }
                associate_url(L"orcaslicer");
            }
            else {
                if (app_config->get("associate_gcode") == "true")
                    associate_files(L"gcode");
            }
#endif // _WIN32
        }
    }

    bool opengl_render_settings_changed = false;
    for (size_t i = 0; i < previous_opengl_render_settings.size(); ++i)
        opengl_render_settings_changed |= app_config->get(opengl_render_setting_keys[i]) != previous_opengl_render_settings[i];
    if (opengl_render_settings_changed && !need_recreate_gui && this->plater_ != nullptr) {
        this->plater_->set_current_canvas_as_dirty();
        this->plater_->get_current_canvas3D()->force_set_focus();
    }

    if (!pending_language.empty()) {
        const std::string previous_language = app_config->get("language");
        app_config->set("language", pending_language);
        if (!load_language(wxString::FromUTF8(pending_language), false)) {
            app_config->set("language", previous_language);
            if (this->plater_)
                this->plater_->get_current_canvas3D()->force_set_focus();
            return;
        }
        // Built-in Speed Dial command titles are copied from the catalog at init and don't follow a
        // live locale switch; rebuild them in the new language before the GUI (and palette) rebuilds.
        m_action_registry->relocalize_builtins();
    }

    if (need_recreate_gui)
        recreate_GUI(_L("Changing application language"));
}

bool GUI_App::has_unsaved_preset_changes() const
{
    PrinterTechnology printer_technology = preset_bundle->printers.get_edited_preset().printer_technology();
    for (const Tab* const tab : tabs_list) {
        if (tab->supports_printer_technology(printer_technology) && tab->saved_preset_is_dirty())
            return true;
    }
    return false;
}

bool GUI_App::has_current_preset_changes() const
{
    PrinterTechnology printer_technology = preset_bundle->printers.get_edited_preset().printer_technology();
    for (const Tab* const tab : tabs_list) {
        if (tab->supports_printer_technology(printer_technology) && tab->current_preset_is_dirty())
            return true;
    }
    return false;
}

void GUI_App::update_saved_preset_from_current_preset()
{
    PrinterTechnology printer_technology = preset_bundle->printers.get_edited_preset().printer_technology();
    for (Tab* tab : tabs_list) {
        if (tab->supports_printer_technology(printer_technology))
            tab->update_saved_preset_from_current_preset();
    }
}

std::vector<std::pair<unsigned int, std::string>> GUI_App::get_selected_presets() const
{
    std::vector<std::pair<unsigned int, std::string>> ret;
    PrinterTechnology printer_technology = preset_bundle->printers.get_edited_preset().printer_technology();
    for (Tab* tab : tabs_list) {
        if (tab->supports_printer_technology(printer_technology)) {
            const PresetCollection* presets = tab->get_presets();
            ret.push_back({ static_cast<unsigned int>(presets->type()), presets->get_selected_preset_name() });
        }
    }
    return ret;
}

// To notify the user whether he is aware that some preset changes will be lost,
// UnsavedChangesDialog: "Discard / Save / Cancel"
// This is called when:
// - Close Application & Current project isn't saved
// - Load Project      & Current project isn't saved
// - Undo / Redo with change of print technologie
// - Loading snapshot
// - Loading config_file/bundle
// UnsavedChangesDialog: "Don't save / Save / Cancel"
// This is called when:
// - Exporting config_bundle
// - Taking snapshot
bool GUI_App::check_and_save_current_preset_changes(const wxString& caption, const wxString& header, bool remember_choice/* = true*/, bool dont_save_insted_of_discard/* = false*/)
{
    if (has_current_preset_changes()) {
        int act_buttons = ActionButtons::SAVE;
        if (dont_save_insted_of_discard)
            act_buttons |= ActionButtons::DONT_SAVE;
        if (remember_choice)
            act_buttons |= ActionButtons::REMEMBER_CHOISE;
        UnsavedChangesDialog dlg(caption, header, "", act_buttons);
        bool no_need_change = dlg.getUpdateItemCount() == 0 ? true : false;
        if (!no_need_change && dlg.ShowModal() == wxID_CANCEL)
            return false;

        if (dlg.save_preset())  // save selected changes
        {
            //BBS: add project embedded preset relate logic
            for (const UnsavedChangesDialog::PresetData& nt : dlg.get_names_and_types())
                preset_bundle->save_changes_for_preset(nt.name, nt.type, dlg.get_unselected_options(nt.type), nt.save_to_project);
            //for (const std::pair<std::string, Preset::Type>& nt : dlg.get_names_and_types())
            //    preset_bundle->save_changes_for_preset(nt.first, nt.second, dlg.get_unselected_options(nt.second));

            load_current_presets(false);

            // if we saved changes to the new presets, we should to
            // synchronize config.ini with the current selections.
            preset_bundle->export_selections(*app_config);

            //MessageDialog(nullptr, _L_PLURAL("Modifications to the preset have been saved",
            //                                 "Modifications to the presets have been saved", dlg.get_names_and_types().size())).ShowModal();
        }
    }

    return true;
}

void GUI_App::apply_keeped_preset_modifications()
{
    PrinterTechnology printer_technology = preset_bundle->printers.get_edited_preset().printer_technology();
    for (Tab* tab : tabs_list) {
        if (tab->supports_printer_technology(printer_technology))
            tab->apply_config_from_cache();
    }
    load_current_presets(false);
}

// This is called when creating new project or load another project
// OR close ConfigWizard
// to ask the user what should we do with unsaved changes for presets.
// New Project          => Current project is saved    => UnsavedChangesDialog: "Keep / Discard / Cancel"
//                      => Current project isn't saved => UnsavedChangesDialog: "Keep / Discard / Save / Cancel"
// Close ConfigWizard   => Current project is saved    => UnsavedChangesDialog: "Keep / Discard / Save / Cancel"
// Note: no_nullptr postponed_apply_of_keeped_changes indicates that thie function is called after ConfigWizard is closed
bool GUI_App::check_and_keep_current_preset_changes(const wxString& caption, const wxString& header, int action_buttons, bool* postponed_apply_of_keeped_changes/* = nullptr*/)
{
    if (has_current_preset_changes()) {
        bool is_called_from_configwizard = postponed_apply_of_keeped_changes != nullptr;

        UnsavedChangesDialog dlg(caption, header, "", action_buttons);
        bool no_need_change = dlg.getUpdateItemCount() == 0 ? true : false;
        if (!no_need_change && dlg.ShowModal() == wxID_CANCEL)
            return false;

        auto reset_modifications = [this]() {
            //if (is_called_from_configwizard)
            //    return; // no need to discared changes. It will be done fromConfigWizard closing

            PrinterTechnology printer_technology = preset_bundle->printers.get_edited_preset().printer_technology();
            for (const Tab* const tab : tabs_list) {
                if (tab->supports_printer_technology(printer_technology) && tab->current_preset_is_dirty())
                    tab->m_presets->discard_current_changes();
            }
            load_current_presets(false);
        };

        if (dlg.discard() || no_need_change)
            reset_modifications();
        else  // save selected changes
        {
            //BBS: add project embedded preset relate logic
            const auto& preset_names_and_types = dlg.get_names_and_types();
            if (dlg.save_preset()) {
                for (const UnsavedChangesDialog::PresetData& nt : preset_names_and_types)
                    preset_bundle->save_changes_for_preset(nt.name, nt.type, dlg.get_unselected_options(nt.type), nt.save_to_project);

                // if we saved changes to the new presets, we should to
                // synchronize config.ini with the current selections.
                preset_bundle->export_selections(*app_config);

                //wxString text = _L_PLURAL("Modifications to the preset have been saved",
                //    "Modifications to the presets have been saved", preset_names_and_types.size());
                //if (!is_called_from_configwizard)
                //    text += "\n\n" + _L("All modifications will be discarded for new project.");

                //MessageDialog(nullptr, text).ShowModal();
                reset_modifications();
            }
            else if (dlg.transfer_changes() && (dlg.has_unselected_options() || is_called_from_configwizard)) {
                // execute this part of code only if not all modifications are keeping to the new project
                // OR this function is called when ConfigWizard is closed and "Keep modifications" is selected
                for (const UnsavedChangesDialog::PresetData& nt : preset_names_and_types) {
                    Preset::Type type = nt.type;
                    Tab* tab = get_tab(type);
                    std::vector<std::string> selected_options = dlg.get_selected_options(type);
                    if (type == Preset::TYPE_PRINTER) {
                        auto it = std::find(selected_options.begin(), selected_options.end(), "extruders_count");
                        if (it != selected_options.end()) {
                            // erase "extruders_count" option from the list
                            selected_options.erase(it);
                            // cache the extruders count
                            static_cast<TabPrinter*>(tab)->cache_extruder_cnt();
                        }
                    }
                    std::vector<std::string> selected_options2;
                    std::transform(selected_options.begin(), selected_options.end(), std::back_inserter(selected_options2), [](auto & o) {
                        auto i = o.find('#');
                        return i != std::string::npos ? o.substr(0, i) : o;
                    });
                    tab->cache_config_diff(selected_options2);
                    if (!is_called_from_configwizard)
                        tab->m_presets->discard_current_changes();
                }
                if (is_called_from_configwizard)
                    *postponed_apply_of_keeped_changes = true;
                else
                    apply_keeped_preset_modifications();
            }
        }
    }

    return true;
}

bool GUI_App::can_load_project()
{
    return true;
}

bool GUI_App::check_print_host_queue()
{
    wxString dirty;
    std::vector<std::pair<std::string, std::string>> jobs;
    // Get ongoing jobs from dialog
    mainframe->m_printhost_queue_dlg->get_active_jobs(jobs);
    if (jobs.empty())
        return true;
    // Show dialog
    wxString job_string = wxString();
    for (const auto& job : jobs) {
        job_string += format_wxstr("   %1% : %2% \n", job.first, job.second);
    }
    wxString message;
    message += _(L("The uploads are still ongoing")) + ":\n\n" + job_string +"\n" + _(L("Stop them and continue anyway?"));
    //wxMessageDialog dialog(mainframe,
    MessageDialog dialog(mainframe,
        message,
        wxString(SLIC3R_APP_NAME) + " - " + _(L("Ongoing uploads")),
        wxICON_QUESTION | wxYES_NO | wxNO_DEFAULT);
    if (dialog.ShowModal() == wxID_YES)
        return true;

    // TODO: If already shown, bring forward
    mainframe->m_printhost_queue_dlg->Show();
    return false;
}

bool GUI_App::checked_tab(Tab* tab)
{
    bool ret = true;
    if (find(tabs_list.begin(), tabs_list.end(), tab) == tabs_list.end() &&
        find(model_tabs_list.begin(), model_tabs_list.end(), tab) == model_tabs_list.end())
        ret = false;
    return ret;
}

// Update UI / Tabs to reflect changes in the currently loaded presets
//BBS: add preset combo box re-activate logic
void GUI_App::load_current_presets(bool active_preset_combox/*= false*/, bool check_printer_presets_ /*= true*/)
{
    // check printer_presets for the containing information about "Print Host upload"
    // and create physical printer from it, if any exists
    if (check_printer_presets_)
        check_printer_presets();

    auto& edited_printer_preset = preset_bundle->printers.get_edited_preset();
    PrinterTechnology printer_technology = edited_printer_preset.printer_technology();
    // ORCA: Sync filament count with the printer's nozzle count before loading presets for multi-tool printers.
    // This ensures filament_presets vector is properly sized when combo boxes are created/updated.
    if (printer_technology == ptFFF && !edited_printer_preset.config.opt_bool("single_extruder_multi_material")) {
        auto* nozzle_diameter = edited_printer_preset.config.option<ConfigOptionFloats>("nozzle_diameter");
        if (nozzle_diameter) {
            // Mixed-color slots are virtual filaments kept at the tail of the list, so they have no
            // nozzle of their own and the count has to allow for them. Only ever grow: this sizes
            // the list so the combo boxes have something to bind to, and set_num_filaments() trims
            // at the raw tail, so shrinking here would eat the mixes rather than the surplus
            // physical slots. A list longer than the nozzle count is a state the app reaches
            // legitimately - raising the extruder count and not saving the printer preset leaves
            // exactly that on the next start - and losing the project's mixes to it is worse than
            // carrying a filament the printer has no nozzle for until the count is next changed.
            const size_t target = nozzle_diameter->values.size() + preset_bundle->num_mixed_filaments();
            if (target > preset_bundle->filament_presets.size())
                preset_bundle->set_num_filaments(target);
        }
    }
	this->plater()->set_printer_technology(printer_technology);
    for (Tab *tab : tabs_list)
		if (tab->supports_printer_technology(printer_technology)) {
			if (tab->type() == Preset::TYPE_PRINTER) {
				static_cast<TabPrinter*>(tab)->update_pages();
				// Mark the plater to update print bed by tab->load_current_preset() from Plater::on_config_change().
				this->plater()->force_print_bed_update();
			}
			tab->load_current_preset();
			//BBS: add preset combox re-active logic
			if (active_preset_combox)
				tab->reactive_preset_combo_box();
		}
    // Preset loading can resize the filament list without an extruder-count change event.
    // Refresh the controls even when the list already matches the printer's nozzle count.
    if (printer_technology == ptFFF)
        this->plater()->on_filament_count_change(preset_bundle->filament_presets.size());

    // BBS: model config
    for (Tab *tab : model_tabs_list)
		if (tab->supports_printer_technology(printer_technology)) {
            tab->rebuild_page_tree();
        }
}

// Sends the due cloud deletes of the signed-in account. Runs on the preset sync thread.
void GUI_App::process_delete_presets()
{
    const auto orca = get_orca_cloud_agent(m_agent);
    if (!orca)
        return;
    send_cloud_deletes(m_cloud_delete_queue, *orca, [this](const CloudDeleteQueue::Entry& entry) {
        m_create_preset_blocked = { false, false, false, false, false, false };
        BOOST_LOG_TRIVIAL(trace) << "sync_preset: sync operation: delete success! setting id = " << entry.setting_id;
    });
}

void GUI_App::delete_preset_from_cloud(const Preset& preset)
{
    // System, bundle and project presets, and user presets never uploaded, name no cloud profile of this account.
    if (!preset.is_user() || preset.setting_id.empty())
        return;
    fs::path info_path = fs::path(preset.file);
    info_path.replace_extension("info");
    // No owner given: the delete belongs to the session's account, whose presets the UI shows.
    m_cloud_delete_queue.add(m_cloud_delete_queue.generation(), preset.setting_id, info_path.string(), {});
}

// Scan for orphaned .info files on startup
void GUI_App::scan_orphaned_info_files()
{
    // Read the session before the folder: if the account changes after this point, every add is refused,
    // so a scan that started for one account never queues deletes into another's session.
    const uint64_t generation = m_cloud_delete_queue.generation();
    std::string user_sub_folder = app_config->get("preset_folder");
    if (user_sub_folder.empty())
        user_sub_folder = DEFAULT_USER_FOLDER_NAME;
    queue_orphaned_info_files(m_cloud_delete_queue, generation, data_dir() + "/" + PRESET_USER_DIR + "/" + user_sub_folder);
}

wxString GUI_App::filter_string(wxString str)
{
    std::string result = str.utf8_string();
    std::string input = str.utf8_string();


    std::regex domainRegex(R"(([a-zA-Z0-9.-]+\.[a-zA-Z]{2,}(?:\.[a-zA-Z]{2,})?))");
    std::sregex_iterator it(input.begin(), input.end(), domainRegex);
    std::sregex_iterator end;

    while (it != end) {
        std::smatch match = *it;
        std::string domain = match.str();
        result.replace(match.position(), domain.length(), "[***]");
        ++it;
    }

    return wxString::FromUTF8(result);
}

bool GUI_App::OnExceptionInMainLoop()
{
    generic_exception_handle();
    return false;
}

#ifdef __APPLE__
// This callback is called from wxEntry()->wxApp::CallOnInit()->NSApplication run
// that is, before GUI_App::OnInit(), so we have a chance to switch GUI_App
// to a G-code viewer.
void GUI_App::OSXStoreOpenFiles(const wxArrayString &fileNames)
{
    //BBS: remove GCodeViewer as seperate APP logic
    /*size_t num_gcodes = 0;
    for (const wxString &filename : fileNames)
        if (is_gcode_file(into_u8(filename)))
            ++ num_gcodes;
    if (fileNames.size() == num_gcodes) {
        // Opening PrusaSlicer by drag & dropping a G-Code onto OrcaSlicer icon in Finder,
        // just G-codes were passed. Switch to G-code viewer mode.
        m_app_mode = EAppMode::GCodeViewer;
        unlock_lockfile(get_instance_hash_string() + ".lock", data_dir() + "/cache/");
        if(app_config != nullptr)
            delete app_config;
        app_config = nullptr;
        init_app_config();
    }*/
    wxApp::OSXStoreOpenFiles(fileNames);
}

void GUI_App::MacOpenURL(const wxString& url)
{
    if (url.empty())
        return;
    start_download(into_u8(url));
}

// wxWidgets override to get an event on open files.
void GUI_App::MacOpenFiles(const wxArrayString &fileNames)
{
    bool single_instance = app_config->get("app", "single_instance") == "true";
    if (m_post_initialized && !single_instance) {
        bool has3mf = false;
        std::vector<wxString> names;
        for (auto & n : fileNames) {
            has3mf |= n.EndsWith(".3mf");
            names.push_back(n);
        }
        if (has3mf) {
            start_new_slicer(names);
            return;
        }
    }
    std::vector<std::string> files;
    std::vector<wxString>    gcode_files;
    std::vector<wxString>    non_gcode_files;
    BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << ", open files, size " << fileNames.size();
    for (const auto& filename : fileNames) {
        if (is_gcode_file(into_u8(filename)))
            gcode_files.emplace_back(filename);
        else {
            files.emplace_back(into_u8(filename));
            non_gcode_files.emplace_back(filename);
        }
    }
    //BBS: remove GCodeViewer as seperate APP logic
    /*if (m_app_mode == EAppMode::GCodeViewer) {
        // Running in G-code viewer.
        // Load the first G-code into the G-code viewer.
        // Or if no G-codes, send other files to slicer.
        if (! gcode_files.empty())
            this->plater()->load_gcode(gcode_files.front());
        if (!non_gcode_files.empty())
            start_new_slicer(non_gcode_files, true);
    } else*/
    {
        if (! files.empty()) {
            if (m_post_initialized) {
                wxArrayString input_files;
                for (size_t i = 0; i < non_gcode_files.size(); ++i) {
                    input_files.push_back(non_gcode_files[i]);
                }
                this->plater()->load_files(input_files);
            } else {
                for (size_t i = 0; i < files.size(); ++i) {
                    this->init_params->input_files.emplace_back(files[i]);
                }
            }
        } else {
            if (m_post_initialized) {
                this->plater()->load_gcode(gcode_files.front());
            } else {
                this->init_params->input_gcode = true;
                this->init_params->input_files = { into_u8(gcode_files.front()) };
            }
        }
        /*for (const wxString &filename : gcode_files)
            start_new_gcodeviewer(&filename);*/
    }
}

#endif /* __APPLE */

Sidebar& GUI_App::sidebar()
{
    return plater_->sidebar();
}

GizmoObjectManipulation *GUI_App::obj_manipul()
{
    // If this method is called before plater_ has been initialized, return nullptr (to avoid a crash)
    return (plater_ != nullptr) ? &plater_->get_view3D_canvas3D()->get_gizmos_manager().get_object_manipulation() : nullptr;
}

ObjectSettings* GUI_App::obj_settings()
{
    return sidebar().obj_settings();
}

ObjectList* GUI_App::obj_list()
{
    return sidebar().obj_list();
}

ObjectLayers* GUI_App::obj_layers()
{
    return sidebar().obj_layers();
}

Plater* GUI_App::plater()
{
    return plater_;
}

const Plater* GUI_App::plater() const
{
    return plater_;
}

ParamsPanel* GUI_App::params_panel()
{
    if (mainframe)
        return mainframe->m_param_panel;
    return nullptr;
}

ParamsDialog* GUI_App::params_dialog()
{
    if (mainframe)
        return mainframe->m_param_dialog;
    return nullptr;
}

Model& GUI_App::model()
{
    return plater_->model();
}

Downloader* GUI_App::downloader()
{
    return m_downloader.get();
}

void GUI_App::load_url(wxString url)
{
    if (mainframe)
        return mainframe->load_url(url);
}

void GUI_App::open_mall_page_dialog()
{
    std::string host_url;
    std::string model_url;
    std::string link_url;

    int result = -1;

    //model api url
    host_url = get_model_http_url(app_config->get_country_code());

    //model url

    wxString language_code = this->current_language_code().BeforeFirst('_');
    model_url = language_code.ToStdString();

    if (getAgent() && mainframe) {

        //login already
        if (getAgent()->is_user_login()) {
            std::string ticket;
            result = getAgent()->request_bind_ticket(&ticket);

            if(result == 0){
                link_url = host_url + "api/sign-in/ticket?to=" + host_url + url_encode(model_url) + "&ticket=" + ticket;
            }
        }
    }

    if (result < 0) {
       link_url = host_url + model_url;
    }

    if (link_url.find("?") != std::string::npos) {
        link_url += "&from=orcaslicer";
    } else {
        link_url += "?from=orcaslicer";
    }

    wxLaunchDefaultBrowser(link_url);
}

void GUI_App::open_publish_page_dialog()
{
    std::string host_url;
    std::string model_url;
    std::string link_url;

    int result = -1;

    //model api url
    host_url = get_model_http_url(app_config->get_country_code());

    //publish url
    wxString language_code = this->current_language_code().BeforeFirst('_');
    model_url += (language_code.ToStdString() + "/my/models/publish");

    if (getAgent() && mainframe) {

        //login already
        if (getAgent()->is_user_login()) {
            std::string ticket;
            result = getAgent()->request_bind_ticket(&ticket);

            if (result == 0) {
                link_url = host_url + "api/sign-in/ticket?to=" + host_url + url_encode(model_url) + "&ticket=" + ticket;
            }
        }
    }

    if (result < 0) {
        link_url = host_url + model_url;
    }

    wxLaunchDefaultBrowser(link_url);
}

char GUI_App::from_hex(char ch) {
    return isdigit(ch) ? ch - '0' : tolower(ch) - 'a' + 10;
}

std::string GUI_App::url_decode(std::string value) {
    return Http::url_decode(value);
}

std::string GUI_App::url_encode(std::string value) {
    return Http::url_encode(value);
}

void GUI_App::popup_ping_bind_dialog()
{
    if (m_ping_code_binding_dialog == nullptr) {
        m_ping_code_binding_dialog = new PingCodeBindDialog();
        m_ping_code_binding_dialog->ShowModal();
        remove_ping_bind_dialog();
    }
}

void GUI_App::remove_ping_bind_dialog()
{
    if (m_ping_code_binding_dialog != nullptr) {
        m_ping_code_binding_dialog->Destroy();
        delete m_mall_publish_dialog;
        m_ping_code_binding_dialog = nullptr;
    }
}


void GUI_App::remove_mall_system_dialog()
{
    if (m_mall_publish_dialog != nullptr) {
        m_mall_publish_dialog->Destroy();
        delete m_mall_publish_dialog;
    }
}

void GUI_App::run_script(wxString js)
{
    if (mainframe)
        return mainframe->RunScript(js);
}

Notebook* GUI_App::tab_panel() const
{
    if (mainframe)
        return mainframe->m_tabpanel;
    return nullptr;
}

NotificationManager * GUI_App::notification_manager()
{
    if (plater_)
        return plater_->get_notification_manager();
    return nullptr;
}

// extruders count from selected printer preset
int GUI_App::extruders_cnt() const
{
    const Preset& preset = preset_bundle->printers.get_selected_preset();
    return preset.printer_technology() == ptSLA ? 1 :
           preset.config.option<ConfigOptionFloats>("nozzle_diameter")->values.size();
}

// extruders count from edited printer preset
int GUI_App::extruders_edited_cnt() const
{
    const Preset& preset = preset_bundle->printers.get_edited_preset();
    return preset.printer_technology() == ptSLA ? 1 :
           preset.config.option<ConfigOptionFloats>("nozzle_diameter")->values.size();
}

// BBS
int GUI_App::filaments_cnt() const
{
    return preset_bundle->filament_presets.size();
}

PrintSequence GUI_App::global_print_sequence() const
{
    PrintSequence global_print_seq = PrintSequence::ByDefault;
    const auto &curr_preset_config = preset_bundle->prints.get_edited_preset().config;
    if (curr_preset_config.has("print_sequence"))
        global_print_seq = curr_preset_config.option<ConfigOptionEnum<PrintSequence>>("print_sequence")->value;
    return global_print_seq;
}

wxString GUI_App::current_language_code_safe() const
{
	// Translate the language code to a code, for which Prusa Research maintains translations.
	const std::map<wxString, wxString> mapping {
		{ "cs", 	"cs_CZ", },
		{ "sk", 	"cs_CZ", },
		{ "de", 	"de_DE", },
		{ "nl", 	"nl_NL", },
		{ "sv", 	"sv_SE", },
		{ "es", 	"es_ES", },
		{ "fr", 	"fr_FR", },
		{ "it", 	"it_IT", },
		{ "ja", 	"ja_JP", },
		{ "ko", 	"ko_KR", },
		{ "pl", 	"pl_PL", },
		{ "uk", 	"uk_UA", },
		{ "zh", 	"zh_CN", },
		{ "ru", 	"ru_RU", },
        { "tr", 	"tr_TR", },
        { "pt", 	"pt_BR", },
        { "lt", 	"lt_LT", },
        { "vi", 	"vi_VN", },
        { "th", 	"th_TH", },
	};
	wxString language_code = this->current_language_code().BeforeFirst('_');
	auto it = mapping.find(language_code);
	if (it != mapping.end())
		language_code = it->second;
	else
		language_code = "en_US";
	return language_code;
}

void GUI_App::open_web_page_localized(const std::string &http_address)
{
    open_browser_with_warning_dialog(http_address + "&lng=" + this->current_language_code_safe());
}

// If we are switching from the FFF-preset to the SLA, we should to control the printed objects if they have a part(s).
// Because of we can't to print the multi-part objects with SLA technology.
bool GUI_App::may_switch_to_SLA_preset(const wxString& caption)
{
    // Do not activate the native resin engine until its parameter tabs are ready.
    if (!get_tab(Preset::TYPE_SLA_PRINT) || !get_tab(Preset::TYPE_SLA_MATERIAL)) {
        wxMessageBox(_L("The native SLA/LCD workspace is not ready: resin process and material settings must be available before switching."), caption, wxOK | wxICON_INFORMATION, mainframe);
        return false;
    }
    if (model_has_multi_part_objects(model())) {
        wxMessageBox(_L("The current project contains multi-part objects. Save it and open a compatible resin project before switching."), caption, wxOK | wxICON_WARNING, mainframe);
        return false;
    }
    return true;
}

bool GUI_App::run_wizard(RunReason reason, StartPage start_page)
{
    wxCHECK_MSG(mainframe != nullptr, false, "Internal error: Main frame not created / null");

#ifdef __APPLE__
     if (is_adding_script_handler()) {
        BOOST_LOG_TRIVIAL(info) << "run_wizard: Script handler is being added, delaying wizard creation";
        auto timer = new wxTimer();
        timer->Bind(wxEVT_TIMER, [this, reason, start_page, timer](wxTimerEvent &) {
            timer->Stop();
            run_wizard(reason, start_page);
            delete timer;
        });
        timer->StartOnce(200);

        return true;
    }
#endif

    //if (reason == RunReason::RR_USER) {
    //    //TODO: turn off it currently, maybe need to turn on in the future
    //    if (preset_updater->config_update(app_config->orig_version(), PresetUpdater::UpdateParams::FORCED_BEFORE_WIZARD) == PresetUpdater::R_ALL_CANCELED)
    //        return false;
    //}

    //auto wizard_t = new ConfigWizard(mainframe);
    //const bool res = wizard_t->run(reason, start_page);

    std::string strFinish = wxGetApp().app_config->get("firstguide", "finish");
    long        pStyle    = wxCAPTION | wxCLOSE_BOX | wxSYSTEM_MENU;
    if (strFinish == "false" || strFinish.empty())
        pStyle = wxCAPTION | wxTAB_TRAVERSAL;

    GuideFrame wizard(this, pStyle);
    auto page = start_page == StartPage::SP_WELCOME ? GuideFrame::BBL_WELCOME :
                start_page == StartPage::SP_FILAMENTS ? GuideFrame::BBL_FILAMENT_ONLY :
                start_page == StartPage::SP_PRINTERS ? GuideFrame::BBL_MODELS_ONLY :
                GuideFrame::BBL_MODELS;
    wizard.SetStartPage(page);
    bool       res = wizard.run();

    if (res) {
        load_current_presets();
        update_publish_status();
        mainframe->refresh_plugin_tips();
        // BBS: remove SLA related message
    }

    return res;
}

void GUI_App::show_desktop_integration_dialog()
{
#ifdef __linux__
    //wxCHECK_MSG(mainframe != nullptr, false, "Internal error: Main frame not created / null");
    DesktopIntegrationDialog dialog(mainframe);
    dialog.ShowModal();
#endif //__linux__
}

#if ENABLE_THUMBNAIL_GENERATOR_DEBUG
void GUI_App::gcode_thumbnails_debug()
{
    const std::string BEGIN_MASK = "; thumbnail begin";
    const std::string END_MASK = "; thumbnail end";
    std::string gcode_line;
    bool reading_image = false;
    unsigned int width = 0;
    unsigned int height = 0;

    wxFileDialog dialog(GetTopWindow(), _L("Select a G-code file:"), "", "", "G-code files (*.gcode)|*.gcode;*.GCODE;", wxFD_OPEN | wxFD_FILE_MUST_EXIST);
    if (dialog.ShowModal() != wxID_OK)
        return;

    std::string in_filename = into_u8(dialog.GetPath());
    std::string out_path = boost::filesystem::path(in_filename).remove_filename().append(L"thumbnail").string();

    boost::nowide::ifstream in_file(in_filename.c_str());
    std::vector<std::string> rows;
    std::string row;
    if (in_file.good())
    {
        while (std::getline(in_file, gcode_line))
        {
            if (in_file.good())
            {
                if (boost::starts_with(gcode_line, BEGIN_MASK))
                {
                    reading_image = true;
                    gcode_line = gcode_line.substr(BEGIN_MASK.length() + 1);
                    std::string::size_type x_pos = gcode_line.find('x');
                    std::string width_str = gcode_line.substr(0, x_pos);
                    width = (unsigned int)::atoi(width_str.c_str());
                    std::string height_str = gcode_line.substr(x_pos + 1);
                    height = (unsigned int)::atoi(height_str.c_str());
                    row.clear();
                }
                else if (reading_image && boost::starts_with(gcode_line, END_MASK))
                {
                    std::string out_filename = out_path + std::to_string(width) + "x" + std::to_string(height) + ".png";
                    boost::nowide::ofstream out_file(out_filename.c_str(), std::ios::binary);
                    if (out_file.good())
                    {
                        std::string decoded;
                        decoded.resize(boost::beast::detail::base64::decoded_size(row.size()));
                        decoded.resize(boost::beast::detail::base64::decode((void*)&decoded[0], row.data(), row.size()).first);

                        out_file.write(decoded.c_str(), decoded.size());
                        out_file.close();
                    }

                    reading_image = false;
                    width = 0;
                    height = 0;
                    rows.clear();
                } else if (reading_image)
                    row += gcode_line.substr(2);
            }
        }

        in_file.close();
    }
}
#endif // ENABLE_THUMBNAIL_GENERATOR_DEBUG

void GUI_App::window_pos_save(wxTopLevelWindow* window, const std::string &name)
{
    if (name.empty()) { return; }
    const auto config_key = (boost::format("window_%1%") % name).str();

    WindowMetrics metrics = WindowMetrics::from_window(window);
    app_config->set(config_key, metrics.serialize());
    app_config->save();
}

bool GUI_App::window_pos_restore(wxTopLevelWindow* window, const std::string &name, bool default_maximized)
{
    if (name.empty()) { return false; }
    const auto config_key = (boost::format("window_%1%") % name).str();

    if (! app_config->has(config_key)) {
        //window->Maximize(default_maximized);
        return false;
    }

    auto metrics = WindowMetrics::deserialize(app_config->get(config_key));
    if (! metrics) {
        window->Maximize(default_maximized);
        return true;
    }

    const wxRect& rect = metrics->get_rect();
#if defined(__WXGTK__)
    // On Wayland, SetPosition() is a no-op for top-level windows.
    // Only restore size and maximize state.
    if (!Slic3r::GUI::is_running_on_wayland())
#endif
        window->SetPosition(rect.GetPosition());
    window->SetSize(rect.GetSize());
    window->Maximize(metrics->get_maximized());
    return true;
}

void GUI_App::window_pos_sanitize(wxTopLevelWindow* window)
{
    /*unsigned*/int display_idx = wxDisplay::GetFromWindow(window);
    wxRect display;
    if (display_idx == wxNOT_FOUND) {
        display = wxDisplay(0u).GetClientArea();
        window->Move(display.GetTopLeft());
    } else {
        display = wxDisplay(display_idx).GetClientArea();
    }

    auto metrics = WindowMetrics::from_window(window);
    metrics.sanitize_for_display(display);
    if (window->GetScreenRect() != metrics.get_rect()) {
        window->SetSize(metrics.get_rect());
    }
}

void GUI_App::window_pos_center(wxTopLevelWindow *window)
{
    /*unsigned*/int display_idx = wxDisplay::GetFromWindow(window);
    wxRect display;
    if (display_idx == wxNOT_FOUND) {
        display = wxDisplay(0u).GetClientArea();
        window->Move(display.GetTopLeft());
    } else {
        display = wxDisplay(display_idx).GetClientArea();
    }

    auto metrics = WindowMetrics::from_window(window);
    metrics.center_for_display(display);
    if (window->GetScreenRect() != metrics.get_rect()) {
        window->SetSize(metrics.get_rect());
    }
}

bool GUI_App::config_wizard_startup()
{
    if (!m_app_conf_exists || preset_bundle->printers.only_default_printers()) {
        BOOST_LOG_TRIVIAL(info) << "run wizard...";
        run_wizard(RunReason::RR_DATA_EMPTY);
        BOOST_LOG_TRIVIAL(info) << "finished run wizard";
        return true;
    } /*else if (get_app_config()->legacy_datadir()) {
        // Looks like user has legacy pre-vendorbundle data directory,
        // explain what this is and run the wizard

        MsgDataLegacy dlg;
        dlg.ShowModal();

        run_wizard(RunReason::RR_DATA_LEGACY);
        return true;
    }*/
    return false;
}

void GUI_App::check_updates(const bool verbose)
{
	PresetUpdater::UpdateResult updater_result;
	try {
		updater_result = preset_updater->config_update(app_config->orig_version(), verbose ? PresetUpdater::UpdateParams::SHOW_TEXT_BOX : PresetUpdater::UpdateParams::SHOW_NOTIFICATION);
		if (updater_result == PresetUpdater::R_INCOMPAT_EXIT) {
			mainframe->Close();
		}
		else if (updater_result == PresetUpdater::R_INCOMPAT_CONFIGURED) {
            m_app_conf_exists = true;
		}
		else if (verbose && updater_result == PresetUpdater::R_NOOP) {
			MsgNoUpdates dlg;
			dlg.ShowModal();
		}
	}
	catch (const std::exception & ex) {
		show_error(nullptr, ex.what());
	}
}


FilamentColorCodeQuery* GUI_App::get_filament_color_code_query()
{
    if (!m_filament_color_code_query)
    {
        m_filament_color_code_query = new FilamentColorCodeQuery();
    }

    return m_filament_color_code_query;
}

bool GUI_App::open_browser_with_warning_dialog(const wxString& url, int flags/* = 0*/)
{
    return wxLaunchDefaultBrowser(url, flags);
}

// static method accepting a wxWindow object as first parameter
// void warning_catcher{
//     my($self, $message_dialog) = @_;
//     return sub{
//         my $message = shift;
//         return if $message = ~/ GLUquadricObjPtr | Attempt to free unreferenced scalar / ;
//         my @params = ($message, 'Warning', wxOK | wxICON_WARNING);
//         $message_dialog
//             ? $message_dialog->(@params)
//             : Wx::MessageDialog->new($self, @params)->ShowModal;
//     };
// }

// Do we need this function???
// void GUI_App::notify(message) {
//     auto frame = GetTopWindow();
//     // try harder to attract user attention on OS X
//     if (!frame->IsActive())
//         frame->RequestUserAttention(defined(__WXOSX__/*&Wx::wxMAC */)? wxUSER_ATTENTION_ERROR : wxUSER_ATTENTION_INFO);
//
//     // There used to be notifier using a Growl application for OSX, but Growl is dead.
//     // The notifier also supported the Linux X D - bus notifications, but that support was broken.
//     //TODO use wxNotificationMessage ?
// }


#ifdef __WXMSW__
static bool set_into_win_registry(HKEY hkeyHive, const wchar_t* pszVar, const wchar_t* pszValue)
{
    // see as reference: https://stackoverflow.com/questions/20245262/c-program-needs-an-file-association
    wchar_t szValueCurrent[1000];
    DWORD dwType;
    DWORD dwSize = sizeof(szValueCurrent);

    int iRC = ::RegGetValueW(hkeyHive, pszVar, nullptr, RRF_RT_ANY, &dwType, szValueCurrent, &dwSize);

    bool bDidntExist = iRC == ERROR_FILE_NOT_FOUND;

    if ((iRC != ERROR_SUCCESS) && !bDidntExist)
        // an error occurred
        return false;

    if (!bDidntExist) {
        if (dwType != REG_SZ)
            // invalid type
            return false;

        if (::wcscmp(szValueCurrent, pszValue) == 0)
            // value already set
            return false;
    }

    DWORD dwDisposition;
    HKEY hkey;
    iRC = ::RegCreateKeyExW(hkeyHive, pszVar, 0, 0, 0, KEY_ALL_ACCESS, nullptr, &hkey, &dwDisposition);
    bool ret = false;
    if (iRC == ERROR_SUCCESS) {
        iRC = ::RegSetValueExW(hkey, L"", 0, REG_SZ, (BYTE*)pszValue, (::wcslen(pszValue) + 1) * sizeof(wchar_t));
        if (iRC == ERROR_SUCCESS)
            ret = true;
    }

    RegCloseKey(hkey);
    return ret;
}

static bool del_win_registry(HKEY hkeyHive, const wchar_t *pszVar, const wchar_t *pszValue)
{
    wchar_t szValueCurrent[1000];
    DWORD   dwType;
    DWORD   dwSize = sizeof(szValueCurrent);

    int iRC = ::RegGetValueW(hkeyHive, pszVar, nullptr, RRF_RT_ANY, &dwType, szValueCurrent, &dwSize);

    bool bDidntExist = iRC == ERROR_FILE_NOT_FOUND;

    if ((iRC != ERROR_SUCCESS) && !bDidntExist)
        return false;

    if (!bDidntExist) {
        iRC      = ::RegDeleteKeyExW(hkeyHive, pszVar, KEY_ALL_ACCESS, 0);
        if (iRC == ERROR_SUCCESS) {
            return true;
        }
    }

    return false;
}

#endif // __WXMSW__

void GUI_App::associate_files(std::wstring extend)
{
#ifdef WIN32
    // MSIX: shell integration is declared in the package manifest; registry
    // writes from a packaged process are virtualized and invisible to the shell.
    if (is_running_in_msix())
        return;
    wchar_t app_path[MAX_PATH];
    ::GetModuleFileNameW(nullptr, app_path, sizeof(app_path));

    std::wstring prog_path = L"\"" + std::wstring(app_path) + L"\"";
    std::wstring prog_id = L" Orca.Slicer.1";
    std::wstring prog_desc = L"OrcaSlicer";
    std::wstring prog_command = prog_path + L" \"%1\"";
    std::wstring reg_base = L"Software\\Classes";
    std::wstring reg_extension = reg_base + L"\\." + extend;
    std::wstring reg_prog_id = reg_base + L"\\" + prog_id;
    std::wstring reg_prog_id_command = reg_prog_id + L"\\Shell\\Open\\Command";

    bool is_new = false;
    is_new |= set_into_win_registry(HKEY_CURRENT_USER, reg_extension.c_str(), prog_id.c_str());
    is_new |= set_into_win_registry(HKEY_CURRENT_USER, reg_prog_id.c_str(), prog_desc.c_str());
    is_new |= set_into_win_registry(HKEY_CURRENT_USER, reg_prog_id_command.c_str(), prog_command.c_str());
    if (is_new)
        // notify Windows only when any of the values gets changed
        ::SHChangeNotify(SHCNE_ASSOCCHANGED, SHCNF_IDLIST, nullptr, nullptr);
#endif // WIN32
}

void GUI_App::disassociate_files(std::wstring extend)
{
#ifdef WIN32
    if (is_running_in_msix())
        return;
    wchar_t app_path[MAX_PATH];
    ::GetModuleFileNameW(nullptr, app_path, sizeof(app_path));

    std::wstring prog_path = L"\"" + std::wstring(app_path) + L"\"";
    std::wstring prog_id = L" Orca.Slicer.1";
    std::wstring prog_desc = L"OrcaSlicer";
    std::wstring prog_command = prog_path + L" \"%1\"";
    std::wstring reg_base = L"Software\\Classes";
    std::wstring reg_extension = reg_base + L"\\." + extend;
    std::wstring reg_prog_id = reg_base + L"\\" + prog_id;
    std::wstring reg_prog_id_command = reg_prog_id + L"\\Shell\\Open\\Command";

    bool is_new = false;
    is_new |= del_win_registry(HKEY_CURRENT_USER, reg_extension.c_str(), prog_id.c_str());

    bool is_associate_3mf  = app_config->get("associate_3mf") == "true";
    bool is_associate_stl  = app_config->get("associate_stl") == "true";
    bool is_associate_step = app_config->get("associate_step") == "true";
    if (!is_associate_3mf && !is_associate_stl && !is_associate_step)
    {
        is_new |= del_win_registry(HKEY_CURRENT_USER, reg_prog_id.c_str(), prog_desc.c_str());
        is_new |= del_win_registry(HKEY_CURRENT_USER, reg_prog_id_command.c_str(), prog_command.c_str());
    }

    if (is_new)
       ::SHChangeNotify(SHCNE_ASSOCCHANGED, SHCNF_IDLIST, nullptr, nullptr);
#endif // WIN32
}

bool GUI_App::check_url_association(std::wstring url_prefix, std::wstring& reg_bin)
{
    reg_bin = L"";
#ifdef WIN32
    wxRegKey key_full(wxRegKey::HKCU, L"Software\\Classes\\" + url_prefix + L"\\shell\\open\\command");
    if (!key_full.Exists()) {
        return false;
    }
    wxString reg_value = key_full.QueryDefaultValue();
    reg_bin = reg_value.ToStdWstring();

    boost::filesystem::path binary_path(boost::filesystem::canonical(boost::dll::program_location()));
    wxString key_string = "\"" + from_path(binary_path) + "\" \"%1\"";
    return key_string == reg_value;
#else
    return false;
#endif // WIN32
}

void GUI_App::associate_url(std::wstring url_prefix)
{
#ifdef WIN32
    if (is_running_in_msix())
        return;
    boost::filesystem::path binary_path(boost::filesystem::canonical(boost::dll::program_location()));
    wxString wbinary = from_path(binary_path);
    BOOST_LOG_TRIVIAL(info) << "Downloader registration: Path of binary: " << wbinary.ToUTF8().data();

    wxString key_string = "\"" + wbinary + "\" \"%1\"";

    wxRegKey key_first(wxRegKey::HKCU, L"Software\\Classes\\" + url_prefix);
    wxRegKey key_full(wxRegKey::HKCU, L"Software\\Classes\\" + url_prefix + L"\\shell\\open\\command");
    if (!key_first.Exists()) {
        key_first.Create(false);
    }
    key_first.SetValue("URL Protocol", "");

    if (!key_full.Exists()) {
        key_full.Create(false);
    }
    key_full = key_string;
#elif defined(__linux__) && defined(SLIC3R_DESKTOP_INTEGRATION)
    DesktopIntegrationDialog::perform_downloader_desktop_integration(into_u8(url_prefix));
#endif // WIN32
}

void GUI_App::disassociate_url(std::wstring url_prefix)
{
#ifdef WIN32
    if (is_running_in_msix())
        return;
    wxRegKey key_full(wxRegKey::HKCU, L"Software\\Classes\\" + url_prefix + L"\\shell\\open\\command");
    if (!key_full.Exists()) {
        return;
    }
    key_full = "";
#endif // WIN32
}


void GUI_App::start_download(std::string url)
{
    if (!plater_) {
        BOOST_LOG_TRIVIAL(error) << "Could not start URL download: plater is nullptr.";
        return;
    }
    //lets always init so if the download dest folder was changed, new dest is used
    boost::filesystem::path dest_folder(app_config->get("download_path"));
    // ORCA: non-throwing probe, as in init_download_path(); ec is deliberately unread.
    boost::system::error_code ec;
    if (dest_folder.empty() || !boost::filesystem::is_directory(dest_folder, ec)) {
        std::string msg = _u8L("Could not start URL download. Destination folder is not set. Please choose destination folder in Configuration Wizard.");
        BOOST_LOG_TRIVIAL(error) << msg;
        show_error(nullptr, msg);
        return;
    }
    m_downloader->init(dest_folder);
    m_downloader->start_download(url);

}

bool is_soluble_filament(int extruder_id)
{
    auto &filament_presets = Slic3r::GUI::wxGetApp().preset_bundle->filament_presets;
    auto &filaments        = Slic3r::GUI::wxGetApp().preset_bundle->filaments;

    if (extruder_id >= filament_presets.size()) return false;

    Slic3r::Preset *filament = filaments.find_preset(filament_presets[extruder_id]);
    if (filament == nullptr) return false;

    Slic3r::ConfigOptionBools *support_option = dynamic_cast<Slic3r::ConfigOptionBools *>(filament->config.option("filament_soluble"));
    if (support_option == nullptr) return false;

    return support_option->get_at(0);
};

bool has_filaments(const std::vector<std::string>& model_filaments) {
    auto &filament_presets = Slic3r::GUI::wxGetApp().preset_bundle->filament_presets;
    if (!Slic3r::GUI::wxGetApp().plater()) return false;
    auto model_objects = Slic3r::GUI::wxGetApp().plater()->model().objects;
    const Slic3r::DynamicPrintConfig &config = wxGetApp().preset_bundle->full_config();
    Model::setExtruderParams(config, filament_presets.size());

    auto get_filament_name = [](int id) { return Model::extruderParamsMap.find(id) != Model::extruderParamsMap.end() ? Model::extruderParamsMap.at(id).materialName : "PLA"; };
    for (const ModelObject *mo : model_objects) {
        for (auto vol : mo->volumes) {
            auto ve = vol->get_extruders();
            for (auto id : ve) {
                auto name = get_filament_name(id);
                if (find(model_filaments.begin(), model_filaments.end(), name) != model_filaments.end()) return true;
            }
        }
    }
    return false;
}

bool is_support_filament(int extruder_id, bool strict_check)
{
    auto &filament_presets = Slic3r::GUI::wxGetApp().preset_bundle->filament_presets;
    auto &filaments        = Slic3r::GUI::wxGetApp().preset_bundle->filaments;

    if (extruder_id >= filament_presets.size()) return false;

    Slic3r::Preset *filament = filaments.find_preset(filament_presets[extruder_id]);
    if (filament == nullptr) return false;

    std::string filament_type = filament->config.option<ConfigOptionStrings>("filament_type")->values[0];

    Slic3r::ConfigOptionBools *support_option = dynamic_cast<Slic3r::ConfigOptionBools *>(filament->config.option("filament_is_support"));

    if(!strict_check &&(filament_type == "PETG" || filament_type == "PLA")) {
        std::vector<std::string> model_filaments;
        if (filament_type == "PETG")
            model_filaments.emplace_back("PLA");
        else {
            model_filaments = {"PETG", "TPU", "TPU-AMS"};
        }
        if (has_filaments(model_filaments)) return true;
    }
    if (support_option == nullptr) return false;
    return support_option->get_at(0);
};

Vec3d build_plate_tilt_up_direction()
{
    const DynamicPrintConfig &cfg    = wxGetApp().preset_bundle->printers.get_edited_preset().config;
    const auto               *opt_x  = cfg.option<ConfigOptionFloat>("build_plate_tilt_x");
    const auto               *opt_y  = cfg.option<ConfigOptionFloat>("build_plate_tilt_y");
    const double              tilt_x = opt_x != nullptr ? opt_x->value : 0.;
    const double              tilt_y = opt_y != nullptr ? opt_y->value : 0.;
    if (tilt_x == 0. && tilt_y == 0.)
        return Vec3d::UnitZ();
    return Vec3d(std::tan(Geometry::deg2rad(tilt_y)), std::tan(Geometry::deg2rad(tilt_x)), 1.).normalized();
}

} // GUI
} //Slic3r
