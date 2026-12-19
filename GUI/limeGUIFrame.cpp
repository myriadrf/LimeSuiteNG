#include "wx/wxprec.h"

#ifdef __BORLANDC__
    #pragma hdrstop
#endif //__BORLANDC__

#include <wx/msgdlg.h>
#include <wx/persist/toplevel.h>
#include <wx/splitter.h>
#include <wx/display.h>
#include <algorithm>

#include "chips/LMS7002M/lms7002_mainPanel.h"
#include "chips/LMS8001/lms8001_mainPanel.h"

#include "limeGUIFrame.h"
#include "dlgAbout.h"
#include "fftviewer_frFFTviewer.h"
#include "chips/ADF4002/ADF4002_wxgui.h"
#include "chips/Si5351C/Si5351C_wxgui.h"
#include "chips/CDCM6208/CDCM6208_wxgui.h"
#include "chips/LA9310/LA9310_wxgui.h"
#include "LMS_Programming/LMS_Programming_wxgui.h"
#include "utility/pnlMiniLog.h"
#include "utility/SPI_wxgui.h"
#include "utility/CSR_wxgui.h"
#include "utility/GTKBackdrop.h"
#include <wx/string.h>
#include <functional>
#include "boards/pnlBoardControls.h"
#include "boards/pnlGPIO_Interface.h"
#include "protocols/LMSBoards.h"
#include "utility/SPI_wxgui.h"
#include "events.h"
#include "ISOCPanel.h"
#include "SDRConfiguration_view.h"
#include "limesuiteng/DeviceHandle.h"
#include "limesuiteng/DeviceRegistry.h"
#include "limesuiteng/SDRDevice.h"
#include "limesuiteng/SDRDescriptor.h"
#include "DeviceTreeNode.h"
#include "limesuiteng/Logger.h"
#include "SOC_GUIFactory.h"

using namespace std;
using namespace lime;
using namespace std::literals::string_literals;

static constexpr int controlColumn = 1;

limeGUIFrame* limeGUIFrame::obj_ptr = nullptr;

int limeGUIFrame::m_lmsSelection = 0;

void limeGUIFrame::OnGlobalLogEvent(const lime::LogLevel level, const std::string& message)
{
    if (obj_ptr == nullptr || obj_ptr->mMiniLog == nullptr)
        return;
    wxCommandEvent evt;
    evt.SetString(message);
    evt.SetEventType(LOG_MESSAGE);
    evt.SetInt(static_cast<int>(level));
    wxPostEvent(obj_ptr, evt);
}

struct DeviceTreeItemData : public wxTreeItemData {
    DeviceTreeItemData(const std::shared_ptr<DeviceTreeNode> soc)
        : wxTreeItemData()
        , soc(soc)
    {
    }

    ~DeviceTreeItemData() override
    {
        if (gui)
            gui->Destroy();
    }

    ISOCPanel* gui{ nullptr };
    std::shared_ptr<DeviceTreeNode> soc;
};

static bool FoundDevice(const wxString& criteria, DeviceHandle& outHandle, uint32_t& outIndex)
{
    std::vector<lime::DeviceHandle> allDevices;
    allDevices = lime::DeviceRegistry::enumerate();
    for (uint32_t i = 0; i < allDevices.size(); ++i)
    {
        const lime::DeviceHandle& device = allDevices[i];

        if (device.name.find(criteria) != std::string::npos)
        {
            outHandle = device;
            outIndex = i;
            return true;
        }
    }
    return false;
}

static std::vector<std::string> SplitString(const std::string& s, const char delimiter)
{
    std::vector<std::string> list;

    size_t right = 0;
    size_t left = 0;

    while ((right = s.find(delimiter, left)) != std::string::npos)
    {
        std::string str = s.substr(left, right - left);
        list.push_back(str);
        left = right + 1;
    }
    if (left != s.size())
        list.push_back(s.substr(left));
    return list;
}

static bool GetTreeNode(const wxTreeCtrl* treeControl,
    const wxTreeItemId current,
    const std::vector<std::string>& path,
    const uint32_t currentDepth,
    wxTreeItemId& result)
{
    if (treeControl->GetItemText(current).ToStdString() != path.at(currentDepth))
        return false;

    if (currentDepth + 1 == path.size())
    {
        result = current;
        return true;
    }

    wxTreeItemIdValue cookie;
    wxTreeItemId child = treeControl->GetFirstChild(current, cookie);
    while (child.IsOk())
    {
        if (GetTreeNode(treeControl, child, path, currentDepth + 1, result))
            return true;
        child = treeControl->GetNextSibling(child);
    }
    return false;
}

/// @brief Finds the item at @p branch, a '/' separated path of item names below the device (root) item
static bool GetTreeNode(wxTreeCtrl* treeControl, const wxString& branch, wxTreeItemId& result)
{
    if (branch.IsEmpty())
        return false;
    const std::vector<std::string> nodes = SplitString(branch.ToStdString(), '/');

    const wxTreeItemId root = treeControl->GetRootItem();
    if (!root.IsOk())
        return false;
    wxTreeItemIdValue cookie;
    for (wxTreeItemId child = treeControl->GetFirstChild(root, cookie); child.IsOk(); child = treeControl->GetNextSibling(child))
        if (GetTreeNode(treeControl, child, nodes, 0, result))
            return true;
    return false;
}

limeGUIFrame::limeGUIFrame(wxWindow* parent, const AppArgs& appArgs)
    : wxFrame(parent, wxNewId(), _("Lime Suite NG"))
    , lmsControl(nullptr)
    , mMiniLog(new pnlMiniLog(this, wxNewId()))
    , fftviewer(new fftviewer_frFFTviewer(this, wxNewId()))
    , mbar(new wxMenuBar(0))
    , fileMenu(new wxMenu())
    , mnuModules(new wxMenu())
    , helpMenu(new wxMenu())
    , contentSizer(new wxFlexGridSizer(0, 2, 0, 0))
    , mContent(nullptr)
    , pnlDeviceConnection(new DeviceConnectionPanel(this, wxNewId()))
{
    obj_ptr = this;

    wxMenuItem* menuFileQuit = new wxMenuItem(
        fileMenu, idMenuQuit, wxString(wxT("&Quit")) + wxT('\t') + wxT("Alt+F4"), wxT("Quit the application"), wxITEM_NORMAL);
    fileMenu->Append(menuFileQuit);
    Connect(menuFileQuit->GetId(), wxEVT_COMMAND_MENU_SELECTED, wxCommandEventHandler(limeGUIFrame::OnQuit));
    mbar->Append(fileMenu, wxT("&File"));

    mbar->Append(mnuModules, wxT("Modules"));

    wxMenuItem* menuHelpAbout = new wxMenuItem(helpMenu,
        idMenuAbout,
        wxString(wxT("&About")) + wxT('\t') + wxT("F1"),
        wxT("Show info about this application"),
        wxITEM_NORMAL);
    helpMenu->Append(menuHelpAbout);
    Connect(menuHelpAbout->GetId(), wxEVT_COMMAND_MENU_SELECTED, wxCommandEventHandler(limeGUIFrame::OnAbout));

    mbar->Append(helpMenu, wxT("&Help"));
    SetMenuBar(mbar);

    statusBar = CreateStatusBar(3, wxSTB_DEFAULT_STYLE, wxNewId());
    const int mainColumns = 1;
    mainSizer = new wxFlexGridSizer(mainColumns, 0, 0);
    mainSizer->AddGrowableCol(0);
    mainSizer->AddGrowableRow(1);
    mainSizer->SetFlexibleDirection(wxBOTH);
    mainSizer->SetNonFlexibleGrowMode(wxFLEX_GROWMODE_SPECIFIED);

    mainSizer->Add(pnlDeviceConnection, 0, wxEXPAND, 0);

    wxSplitterWindow* splitter = new wxSplitterWindow(this, wxNewId());
    m_scrolledWindow1 = new wxScrolledWindow(splitter, wxNewId(), wxDefaultPosition, wxDefaultSize, wxHSCROLL | wxVSCROLL);
    m_scrolledWindow1->SetScrollRate(5, 5);

    contentSizer->AddGrowableCol(1);
    contentSizer->AddGrowableRow(0);
    contentSizer->SetFlexibleDirection(wxBOTH);
    contentSizer->SetNonFlexibleGrowMode(wxFLEX_GROWMODE_SPECIFIED);

    deviceTree = new wxTreeCtrl(
        m_scrolledWindow1, wxNewId(), wxPoint(0, 0), wxSize(200, 385), wxTR_HAS_BUTTONS | wxTR_SINGLE | wxTR_ROW_LINES);
    contentSizer->Add(deviceTree, 0, wxEXPAND, 0);

    m_scrolledWindow1->SetSizerAndFit(contentSizer);

    // splitter between the content and the log, so the log height is adjustable
    mMiniLog->Reparent(splitter);
    splitter->SplitHorizontally(m_scrolledWindow1, mMiniLog, -150);
    splitter->SetMinimumPaneSize(40);
    splitter->SetSashGravity(1.0); // window resizing grows the content pane, the log keeps its height
    mainSizer->Add(splitter, 1, wxEXPAND, 5);

    //SetSizer( mainSizer );
    SetSizerAndFit(mainSizer);
    // Layout();
    // Fit();

    // restore the last used window size and position, and save them on exit
    wxPersistentRegisterAndRestore(this, "limeGUIFrame");

    // focus changes would otherwise repaint every control
    DisableBackdropRestyle(this);

#ifndef __unix__
    SetIcon(wxIcon(_("aaaaAPPicon")));
#endif

    AddModule(fftviewer, "fftviewer"s);

    SPI_wxgui* spigui = new SPI_wxgui(this, wxNewId());
    AddModule(spigui, "SPI"s);

    CSR_wxgui* csrgui = new CSR_wxgui(this, wxNewId());
    AddModule(csrgui, "CSR"s);

    boardControlsGui = new pnlBoardControls(this, wxNewId());
    AddModule(boardControlsGui, "Board controls"s);

    programmer = new LMS_Programming_wxgui(this, wxNewId());
    AddModule(programmer, "Programming"s);

    int x, y1, y2;
    m_scrolledWindow1->GetVirtualSize(&x, &y1);
    mMiniLog->GetSize(nullptr, &y2);

    wxCommandEvent event;
    //OnControlBoardConnect(event);

    //UpdateConnections(lmsControl);

    // mnuCacheValues->Check(false);
    const int statusWidths[] = { -1, -3, -3 };
    statusBar->SetStatusWidths(3, statusWidths);
    Bind(limeEVT_SDR_HANDLE_SELECTED, wxCommandEventHandler(limeGUIFrame::OnDeviceHandleChange), this);
    Connect(LOG_MESSAGE, wxCommandEventHandler(limeGUIFrame::OnLogMessage), nullptr, this);
    lime::registerLogHandler(&limeGUIFrame::OnGlobalLogEvent);

    deviceTree->Bind(
        wxEVT_TREE_SEL_CHANGED, wxTreeEventHandler(limeGUIFrame::DeviceTreeSelectionChanged), this, deviceTree->GetId());
    Bind(limeEVT_CONTENT_SIZE_CHANGED, [this](wxCommandEvent&) { GrowToFitContent(); });

    DeviceHandle handle;
    uint32_t initialIndex{ 0 };
    if (!appArgs.device.IsEmpty() && FoundDevice(appArgs.device, handle, initialIndex))
    {
        pnlDeviceConnection->SetSelection(initialIndex);
        wxCommandEvent event(limeEVT_SDR_HANDLE_SELECTED, GetId());
        event.SetString(handle.Serialize());
        ProcessWindowEvent(event);

        wxTreeItemId searchTreeID;
        if (GetTreeNode(deviceTree, appArgs.searchTree, searchTreeID))
            deviceTree->SelectItem(searchTreeID); // shows the item's panel
    }
}

limeGUIFrame::~limeGUIFrame()
{
    for (auto iter : mModules)
        iter.second->Destroy();

    OnDeviceDisconnect();

    Disconnect(idMenuQuit, wxEVT_COMMAND_MENU_SELECTED, wxCommandEventHandler(limeGUIFrame::OnQuit));
    Disconnect(idMenuAbout, wxEVT_COMMAND_MENU_SELECTED, wxCommandEventHandler(limeGUIFrame::OnAbout));
    Disconnect(LOG_MESSAGE, wxCommandEventHandler(limeGUIFrame::OnLogMessage), nullptr, this);

    obj_ptr = nullptr;
}

void limeGUIFrame::OnClose(wxCloseEvent& event)
{
    Destroy();
}

void limeGUIFrame::OnQuit(wxCommandEvent& event)
{
    Destroy();
}

void limeGUIFrame::OnAbout(wxCommandEvent& event)
{
    dlgAbout dlg(this);
    dlg.ShowModal();
}

void limeGUIFrame::UpdateConnections(SDRDevice* device)
{
    for (auto iter : mModules)
    {
        iter.second->Initialize(device);
    }
}

void limeGUIFrame::OnDeviceDisconnect()
{
    if (fftviewer)
        fftviewer->StopStreaming();
    if (lmsControl)
    {
        const SDRDescriptor& info = lmsControl->GetDescriptor();
        statusBar->SetStatusText(_("Control port: Not Connected"), controlColumn);
        wxCommandEvent evt;
        evt.SetEventType(LOG_MESSAGE);
        evt.SetInt(static_cast<int>(lime::LogLevel::Info));
        evt.SetString("Disconnected: "s + info.name);
        wxPostEvent(this, evt);
        UpdateConnections(nullptr);
        lime::DeviceRegistry::freeDevice(lmsControl);
        lmsControl = nullptr;
    }

    deviceTree->DeleteAllItems();
    mContent = nullptr;
}

void CreateBranch(wxTreeCtrl* treeRoot, wxTreeItemId parentId, const std::shared_ptr<DeviceTreeNode> node)
{
    wxString title;
    if (node->name.empty())
        title = node->moduleClass;
    else
        title = node->name;

    wxTreeItemId branchId = treeRoot->AppendItem(parentId, title, 0, 0, new DeviceTreeItemData(node));
    if (node->children.size() == 0)
        return;

    for (const auto& soc : node->children)
        CreateBranch(treeRoot, branchId, soc);
}

void FillDeviceTree(wxTreeCtrl* root, lime::SDRDevice* device, wxWindow* parentWindow)
{
    if (!root || !device)
        return;

    SDRConfiguration_view* sdrUI = new SDRConfiguration_view(parentWindow, wxNewId());
    sdrUI->Initialize(device);
    sdrUI->Hide();

    std::shared_ptr<DeviceTreeNode> node = device->GetDescriptor().socTree;
    DeviceTreeItemData* treeRootData = new DeviceTreeItemData(node);
    treeRootData->gui = sdrUI;
    wxTreeItemId rootId = root->AddRoot(node->name, 0, 0, treeRootData);

    for (const auto& soc : node->children)
        CreateBranch(root, rootId, soc);
    root->ExpandAll();
    root->SelectItem(rootId, true);
}

void limeGUIFrame::OnDeviceHandleChange(wxCommandEvent& event)
{
    OnDeviceDisconnect();
    // event.GetString() is the target device handle text
    try
    {
        if (event.GetString().length() == 0)
            return;

        DeviceHandle handle(event.GetString().ToStdString());
        lmsControl = lime::DeviceRegistry::makeDevice(handle);

        if (!lmsControl)
        {
            wxMessageBox("Failed to connect to: " + event.GetString(), wxT("Connection error"), wxICON_ERROR);
            return;
        }

        lmsControl->SetMessageLogCallback(&limeGUIFrame::OnGlobalLogEvent);

        //bind callback for spi data logging
        const SDRDescriptor& info = lmsControl->GetDescriptor();
        wxString controlDev = _("Device: ");
        controlDev.Append(handle.ToString());
        const int LMS_CLOCK_REF = 0x0000;
        double refClk = lmsControl->GetClockFreq(LMS_CLOCK_REF,
            0); // use reference clock of the 0th channel
        controlDev.Append(wxString::Format(_(" FW:%s HW:%s Protocol:%s GW:%s.%s Ref Clk: %1.2f MHz"),
            info.firmwareVersion,
            info.hardwareVersion,
            info.protocolVersion,
            info.gatewareVersion,
            info.gatewareRevision,
            refClk / 1e6));
        statusBar->SetStatusText(controlDev, controlColumn);

        FillDeviceTree(deviceTree, lmsControl, m_scrolledWindow1);
        wxTreeEvent eee(wxEVT_TREE_SEL_CHANGED, deviceTree, deviceTree->GetFocusedItem());
        DeviceTreeSelectionChanged(eee);

        wxCommandEvent evt;
        evt.SetEventType(LOG_MESSAGE);
        evt.SetInt(static_cast<int>(lime::LogLevel::Info));
        evt.SetString(_("Connected ") + controlDev);
        wxPostEvent(this, evt);
        UpdateConnections(lmsControl);
    } catch (std::runtime_error& e)
    {
        lime::error("Failed to connect "s + e.what());
    }
}

void limeGUIFrame::OnLogMessage(wxCommandEvent& event)
{
    if (mMiniLog)
        mMiniLog->HandleMessage(event);
}

void limeGUIFrame::AddModule(IModuleFrame* module, const std::string& title)
{
    wxWindowID moduleId = module->GetId();
    lime::debug("Add module %i", moduleId);
    wxMenuItem* item;
    item = new wxMenuItem(mnuModules, moduleId, title, wxEmptyString, wxITEM_NORMAL);
    mnuModules->Append(item);

    mModules[moduleId] = module;
    DisableBackdropRestyle(module);
    module->Connect(wxEVT_CLOSE_WINDOW, wxCloseEventHandler(limeGUIFrame::OnModuleClose), nullptr, this);
    Connect(item->GetId(), wxEVT_COMMAND_MENU_SELECTED, wxCommandEventHandler(limeGUIFrame::OnShowModule));
}

void limeGUIFrame::RemoveModule(IModuleFrame* module)
{
}

void limeGUIFrame::OnModuleClose(wxCloseEvent& event)
{
    lime::debug("Close module %i", event.GetId());
    IModuleFrame* module = mModules.at(event.GetId());
    if (module)
    {
        module->Show(false);
    }
}

void limeGUIFrame::OnShowModule(wxCommandEvent& event)
{
    lime::debug("show module %i", event.GetId());
    IModuleFrame* module = mModules.at(event.GetId());
    if (module) //it's already opened
    {
        module->Initialize(lmsControl);
        module->Show(true);
        module->Iconize(false); // restore the window if minimized
        module->SetFocus(); // focus on my window
        module->Raise(); // bring window to front
    }
}

static ISOCPanel* CreateGUI(wxWindow* parent, std::string_view nodeClass, void* node)
{
    ISOCPanel* gui = SOC_GUIFactory::make(nodeClass, parent, wxNewId());
    if (!gui)
        return nullptr;

    gui->Initialize(node);
    return gui;
}

void limeGUIFrame::DeviceTreeSelectionChanged(wxTreeEvent& event)
{
    DeviceTreeItemData* item = reinterpret_cast<DeviceTreeItemData*>(deviceTree->GetItemData(event.GetItem()));
    if (item->gui != nullptr && mContent == item->gui)
    {
        return;
    }

    if (item->gui == nullptr)
    {
        item->gui = CreateGUI(m_scrolledWindow1, item->soc->moduleClass, item->soc->module);
    }

    if (mContent && mContent != item->gui)
    {
        contentSizer->Remove(1);
        mContent->Hide();
        mContent = nullptr;
    }

    mContent = item->gui;
    if (!mContent)
        return;
    mContent->Show();
    contentSizer->Add(mContent, 0, 0, 5);
    GrowToFitContent();
}

/** @brief Enlarges the window when the selected panel doesn't fit in the content area.

    The window is never shrunk, so switching between panels doesn't resize it every time. A panel that doesn't
    fit even on the whole screen is scrolled.
*/
void limeGUIFrame::GrowToFitContent()
{
    // the virtual size follows the content, scrollbars appear where it doesn't fit
    m_scrolledWindow1->FitInside();
    m_scrolledWindow1->Layout();

    if (IsMaximized() || IsFullScreen())
        return;

    const wxSize needed = contentSizer->GetMinSize();
    const wxSize available = m_scrolledWindow1->GetClientSize();
    const wxSize grow(std::max(0, needed.x - available.x), std::max(0, needed.y - available.y));
    if (grow.x == 0 && grow.y == 0)
        return;

    wxSize size = GetSize() + grow;
    const int displayIndex = wxDisplay::GetFromWindow(this);
    const wxRect screen = wxDisplay(displayIndex == wxNOT_FOUND ? 0 : displayIndex).GetClientArea();
    size.DecTo(screen.GetSize());
    SetSize(size);
}
