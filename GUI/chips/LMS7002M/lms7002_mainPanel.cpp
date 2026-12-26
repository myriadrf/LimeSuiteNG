#include "lms7002_mainPanel.h"

#include <wx/button.h>
#include <wx/filedlg.h>
#include <wx/listbox.h>
#include <wx/msgdlg.h>
#include <wx/radiobut.h>
#include <wx/simplebook.h>
#include <wx/sizer.h>
#include <wx/stattext.h>
#include <wx/time.h>
#include <wx/wupdlock.h>

#include "lms7002_pnlAFE_view.h"
#include "lms7002_pnlBIAS_view.h"
#include "lms7002_pnlBIST_view.h"
#include "lms7002_pnlCDS_view.h"
#include "lms7002_pnlCLKGEN_view.h"
#include "lms7002_pnlCalibrations_view.h"
#include "lms7002_pnlGains_view.h"
#include "lms7002_pnlLDO_view.h"
#include "lms7002_pnlLimeLightPAD_view.h"
#include "lms7002_pnlMCU_BD_view.h"
#include "lms7002_pnlR3.h"
#include "lms7002_pnlRBB_view.h"
#include "lms7002_pnlRFE_view.h"
#include "lms7002_pnlSX_view.h"
#include "lms7002_pnlTBB_view.h"
#include "lms7002_pnlTRF_view.h"
#include "lms7002_pnlTSP_view.h"
#include "lms7002_pnlXBUF_view.h"
#include "SOC_GUIFactory.h"
#include "events.h"

#include "limesuiteng/LMS7002M.h"
#include "limesuiteng/Logger.h"

using namespace lime;
using namespace std::literals::string_literals;

static bool isRegistered = RegisterToFactory<SOC_GUIFactory, &lms7002_mainPanel::Create>("LMS7002M");

ISOCPanel* lms7002_mainPanel::Create(wxWindow* parent, wxWindowID id)
{
    return new lms7002_mainPanel(parent, id);
}

lms7002_mainPanel::lms7002_mainPanel(wxWindow* parent, wxWindowID id, const wxPoint& pos, const wxSize& size, long style)
    : ISOCPanel(parent, id, pos, size, style)
    , chip(nullptr)
{
    wxFlexGridSizer* mainSizer = new wxFlexGridSizer(3, 1, 0, 0);
    mainSizer->AddGrowableCol(0);
    mainSizer->AddGrowableRow(1);

    wxBoxSizer* toolbarSizer = new wxBoxSizer(wxHORIZONTAL);
    const auto addButton = [&](const wxString& label, void (lms7002_mainPanel::*handler)(wxCommandEvent&)) {
        wxButton* button = new wxButton(this, wxID_ANY, label);
        button->Bind(wxEVT_BUTTON, handler, this);
        toolbarSizer->Add(button, 0, wxALIGN_CENTER_VERTICAL, 0);
    };
    addButton("Open", &lms7002_mainPanel::OnOpenProject);
    addButton("Save", &lms7002_mainPanel::OnSaveProject);
    toolbarSizer->AddSpacer(10);
    rbChannelA = new wxRadioButton(this, wxID_ANY, "A CHANNEL", wxDefaultPosition, wxDefaultSize, wxRB_GROUP);
    rbChannelA->Bind(wxEVT_RADIOBUTTON, &lms7002_mainPanel::OnChannelChange, this);
    toolbarSizer->Add(rbChannelA, 0, wxALIGN_CENTER_VERTICAL, 0);
    rbChannelB = new wxRadioButton(this, wxID_ANY, "B CHANNEL");
    rbChannelB->Bind(wxEVT_RADIOBUTTON, &lms7002_mainPanel::OnChannelChange, this);
    toolbarSizer->Add(rbChannelB, 0, wxALIGN_CENTER_VERTICAL, 0);
    addButton("Chip-->GUI", &lms7002_mainPanel::OnDownloadAll);
    addButton("GUI-->Chip", &lms7002_mainPanel::OnUploadAll);
    addButton("Reset", &lms7002_mainPanel::OnResetChip);
    toolbarSizer->AddStretchSpacer();
    txtTemperature = new wxStaticText(this, wxID_ANY, "Temperature: ?????");
    toolbarSizer->Add(txtTemperature, 0, wxTOP | wxRIGHT | wxLEFT | wxALIGN_CENTER_VERTICAL, 5);
    addButton("Read Temp", &lms7002_mainPanel::OnReadTemperature);
    mainSizer->Add(toolbarSizer, 0, wxEXPAND, 0);

    // a list instead of notebook tabs: the tab handles of all the blocks do not fit into the window's width
    wxBoxSizer* blocksSizer = new wxBoxSizer(wxHORIZONTAL);
    blocksList = new wxListBox(this, wxID_ANY, wxDefaultPosition, wxDefaultSize, 0, nullptr, wxLB_SINGLE);
    blocksBook = new wxSimplebook(this, wxID_ANY);
    AddTab(ID_TAB_CALIBRATIONS, "Calibration", [](wxWindow* p) { return new lms7002_pnlCalibrations_view(p); });
    AddTab(ID_TAB_RFE, "RFE", [](wxWindow* p) { return new lms7002_pnlRFE_view(p); });
    AddTab(ID_TAB_RBB, "RBB", [](wxWindow* p) { return new lms7002_pnlRBB_view(p); });
    AddTab(ID_TAB_TRF, "TRF", [](wxWindow* p) { return new lms7002_pnlTRF_view(p); });
    AddTab(ID_TAB_TBB, "TBB", [](wxWindow* p) { return new lms7002_pnlTBB_view(p); });
    AddTab(ID_TAB_AFE, "AFE", [](wxWindow* p) { return new lms7002_pnlAFE_view(p); });
    AddTab(ID_TAB_BIAS, "BIAS", [](wxWindow* p) { return new lms7002_pnlBIAS_view(p); });
    AddTab(ID_TAB_LDO, "LDO", [](wxWindow* p) { return new lms7002_pnlLDO_view(p); });
    AddTab(ID_TAB_XBUF, "XBUF", [](wxWindow* p) { return new lms7002_pnlXBUF_view(p); });
    AddTab(ID_TAB_CLKGEN, "CLKGEN", [](wxWindow* p) { return new lms7002_pnlCLKGEN_view(p); });
    AddTab(ID_TAB_SXR, "SXR", [](wxWindow* p) { return new lms7002_pnlSX_view(p, wxID_ANY, TRXDir::Rx); });
    AddTab(ID_TAB_SXT, "SXT", [](wxWindow* p) { return new lms7002_pnlSX_view(p, wxID_ANY, TRXDir::Tx); });
    AddTab(ID_TAB_LIMELIGHT, "LimeLight & PAD", [](wxWindow* p) { return new lms7002_pnlLimeLightPAD_view(p); });
    AddTab(ID_TAB_TXTSP, "TXTSP", [](wxWindow* p) { return new lms7002_pnlTSP_view(p, wxID_ANY, TRXDir::Tx); });
    AddTab(ID_TAB_RXTSP, "RXTSP", [](wxWindow* p) { return new lms7002_pnlTSP_view(p, wxID_ANY, TRXDir::Rx); });
    AddTab(ID_TAB_CDS, "CDS", [](wxWindow* p) { return new lms7002_pnlCDS_view(p); });
    AddTab(ID_TAB_BIST, "BIST", [](wxWindow* p) { return new lms7002_pnlBIST_view(p); });
    AddTab(ID_TAB_GAINS, "TRX Gain", [](wxWindow* p) { return new lms7002_pnlGains_view(p); });
    AddTab(ID_TAB_MCU, "MCU", [](wxWindow* p) { return new lms7002_pnlMCU_BD_view(p, wxID_ANY); });
    AddTab(ID_TAB_R3, "R3 Controls", [](wxWindow* p) { return new lms7002_pnlR3_view(p); });
    // the default size of a list box is limited to some 10 rows, make all of the blocks visible without scrolling
    const int rowHeight = blocksList->GetCharHeight() * 3 / 2;
    blocksList->SetMinSize(wxSize(-1, rowHeight * (blocksList->GetCount() + 1)));
    blocksList->SetSelection(0);
    GetTab(blocksBook->GetCurrentPage()->GetId());
    blocksList->Bind(wxEVT_LISTBOX, &lms7002_mainPanel::OnBlockSelected, this);
    blocksSizer->Add(blocksList, 0, wxEXPAND | wxRIGHT, 5);
    blocksSizer->Add(blocksBook, 1, wxEXPAND, 0);
    mainSizer->Add(blocksSizer, 0, wxEXPAND, 0);

    SetSizerAndFit(mainSizer);
}

/** @brief Adds a block to the list and its page, whose tab is built by @p factory when the page is first shown

    The page is a container that carries the tab's ID, so the page ID identifies the tab before the tab exists.
*/
void lms7002_mainPanel::AddTab(wxWindowID id, const wxString& title, TabFactory factory)
{
    wxPanel* page = new wxPanel(blocksBook, id);
    page->SetSizer(new wxBoxSizer(wxVERTICAL));
    blocksBook->AddPage(page, title, false);
    blocksList->Append(title);
    mTabFactories[id] = std::move(factory);
}

/// @brief Returns the tab of the page @p id, builds it if its page has not been shown yet
ILMS7002MTab* lms7002_mainPanel::GetTab(wxWindowID id)
{
    if (auto built = mTabs.find(id); built != mTabs.end())
        return built->second;
    auto factory = mTabFactories.find(id);
    if (factory == mTabFactories.end())
        return nullptr;

    wxWindow* page = blocksBook->FindWindow(id);
    ILMS7002MTab* tab = factory->second(page);
    mTabFactories.erase(factory);
    page->GetSizer()->Add(tab, 1, wxEXPAND, 0);
    mTabs[id] = tab;
    tab->Initialize(chip);
    tab->SetChannel(ChannelOfTab(id));
    // the book is as large as its largest page, InvalidateBestSize() lets the panel grow with it
    page->InvalidateBestSize();
    page->Layout();
    return tab;
}

/// @brief The channel the registers of tab @p id are in: the SXR registers are in channel A, the SXT registers in channel B
int lms7002_mainPanel::ChannelOfTab(wxWindowID id) const
{
    if (id == ID_TAB_SXR)
        return 0;
    if (id == ID_TAB_SXT)
        return 1;
    return rbChannelA->GetValue() ? 0 : 1;
}

void lms7002_mainPanel::UpdateVisiblePanel()
{
    if (chip == nullptr)
        return;
    wxWindowUpdateLocker noUpdates(this);

    wxWindow* currentPage = blocksBook->GetCurrentPage();
    const wxWindowID pageId = currentPage->GetId();

    if (pageId == ID_TAB_SXR)
        chip->Modify_SPI_Reg_bits(LMS7002MCSR::MAC, 1);
    else if (pageId == ID_TAB_SXT)
        chip->Modify_SPI_Reg_bits(LMS7002MCSR::MAC, 2);
    else
        chip->Modify_SPI_Reg_bits(LMS7002MCSR::MAC, rbChannelA->GetValue() ? 1 : 2);

    const bool controlledByMCU = chip->SPI_read(0x0006) & 1;
    if (controlledByMCU)
    {
        if (pageId != ID_TAB_MCU && pageId != ID_TAB_GAINS)
            currentPage->Disable();
        return;
    }
    currentPage->Enable();

    const wxLongLong startTime = wxGetUTCTimeMillis();
    if (ILMS7002MTab* currentTab = GetTab(pageId))
        currentTab->UpdateGUI();
    lime::debug("Visible GUI update time: %li", (wxGetUTCTimeMillis() - startTime).ToLong());
}

bool lms7002_mainPanel::Initialize(lime::LMS7002M* socPtr)
{
    chip = socPtr;
    for (auto& [id, tab] : mTabs)
        tab->Initialize(chip);
    if (chip == nullptr)
        return false;

    const int channel = chip->GetActiveChannelIndex();
    rbChannelA->SetValue(channel == 0);
    rbChannelB->SetValue(channel == 1);
    for (auto& [id, tab] : mTabs)
        tab->SetChannel(ChannelOfTab(id));
    UpdateGUI();
    Layout();
    return true;
}

bool lms7002_mainPanel::Initialize(void* socPtr)
{
    return Initialize(reinterpret_cast<lime::LMS7002M*>(socPtr));
}

void lms7002_mainPanel::UpdateGUI()
{
    UpdateVisiblePanel();
}

void lms7002_mainPanel::OnResetChip(wxCommandEvent& event)
{
    try
    {
        chip->ResetChip();
    } catch (std::runtime_error& e)
    {
        wxMessageBox("Reset failed: "s + e.what(), _("Warning"));
        return;
    }
    // the reset may change the active channel, refresh the channel of the shown tab
    ShowCurrentBlock();
}

void lms7002_mainPanel::OnOpenProject(wxCommandEvent& event)
{
    wxFileDialog dialog(this, _("Open config file"), "", "", "Project-File (*.ini)|*.ini", wxFD_OPEN | wxFD_FILE_MUST_EXIST);
    if (dialog.ShowModal() == wxID_CANCEL)
        return;

    if (chip == nullptr)
    {
        wxMessageBox(_("Failed to load file: invalid chip index"), _("Warning"));
        return;
    }
    try
    {
        if (chip->LoadConfig(dialog.GetPath().ToStdString()) != OpStatus::Success)
            wxMessageBox(_("Failed to load file"), _("Warning"));
    } catch (std::runtime_error& e)
    {
        wxMessageBox("Failed to load file: "s + e.what(), _("Warning"));
        return;
    }
    UpdateGUI();
}

void lms7002_mainPanel::OnSaveProject(wxCommandEvent& event)
{
    wxFileDialog dialog(this, _("Save config file"), "", "", "Project-File (*.ini)|*.ini", wxFD_SAVE | wxFD_OVERWRITE_PROMPT);
    if (dialog.ShowModal() == wxID_CANCEL)
        return;

    if (chip == nullptr)
    {
        wxMessageBox(_("Failed to save file: invalid chip index"), _("Warning"));
        return;
    }
    if (chip->SaveConfig(dialog.GetPath().ToStdString()) != OpStatus::Success)
        wxMessageBox(_("Failed to save file"), _("Warning"));
}

void lms7002_mainPanel::OnChannelChange(wxCommandEvent& event)
{
    for (auto& [id, tab] : mTabs)
        tab->SetChannel(ChannelOfTab(id));
    UpdateVisiblePanel();
}

void lms7002_mainPanel::OnBlockSelected(wxCommandEvent& event)
{
    const int selection = blocksList->GetSelection();
    if (selection == wxNOT_FOUND || selection == blocksBook->GetSelection())
        return;
    blocksBook->ChangeSelection(selection);
    ShowCurrentBlock();
}

/// @brief Builds the selected block's tab if needed and updates it, and the channel selection, from the chip
void lms7002_mainPanel::ShowCurrentBlock()
{
    const wxWindowID pageId = blocksBook->GetCurrentPage()->GetId();
    if (mTabs.find(pageId) == mTabs.end())
    {
        GetTab(pageId);
        // a new tab can be larger than the ones built before: renew the minimum size (SetSizerAndFit() fixed it)
        // and let the window holding the panel grow
        GetSizer()->SetSizeHints(this);
        Layout();
        wxCommandEvent sizeEvent(limeEVT_CONTENT_SIZE_CHANGED, GetId());
        sizeEvent.SetEventObject(this);
        ProcessWindowEvent(sizeEvent);
    }

    // the channel selection does not apply to the registers of these tabs
    switch (pageId)
    {
    case ID_TAB_AFE:
    case ID_TAB_BIAS:
    case ID_TAB_LDO:
    case ID_TAB_XBUF:
    case ID_TAB_CLKGEN:
    case ID_TAB_CDS:
    case ID_TAB_BIST:
    case ID_TAB_SXR:
    case ID_TAB_SXT:
        rbChannelA->Disable();
        rbChannelB->Disable();
        break;
    default:
        rbChannelA->Enable();
        rbChannelB->Enable();
    }

    UpdateVisiblePanel();
}

void lms7002_mainPanel::OnDownloadAll(wxCommandEvent& event)
{
    try
    {
        chip->DownloadAll();
    } catch (std::runtime_error& e)
    {
        wxMessageBox("Download all registers failed: "s + e.what(), _("Warning"));
        return;
    }
    UpdateVisiblePanel();
}

void lms7002_mainPanel::OnUploadAll(wxCommandEvent& event)
{
    try
    {
        chip->UploadAll();
    } catch (std::runtime_error& e)
    {
        wxMessageBox("Upload all registers failed: "s + e.what(), _("Warning"));
        return;
    }
    UpdateVisiblePanel();
}

void lms7002_mainPanel::OnReadTemperature(wxCommandEvent& event)
{
    const double temperature = chip->GetTemperature();
    if (temperature == 0)
        wxMessageBox(_("Failed to read chip temperature"), _("Warning"));
    txtTemperature->SetLabel(wxString::Format("Temperature: %.0f C", temperature));
}
