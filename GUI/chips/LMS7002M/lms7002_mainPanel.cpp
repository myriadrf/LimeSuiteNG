#include "lms7002_mainPanel.h"

#include <wx/button.h>
#include <wx/filedlg.h>
#include <wx/msgdlg.h>
#include <wx/notebook.h>
#include <wx/radiobut.h>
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

    tabsNotebook = new wxNotebook(this, wxID_ANY);
    const auto addTab = [this](ILMS7002MTab* tab, const wxString& title) {
        tabsNotebook->AddPage(tab, title, false);
        mTabs[tab->GetId()] = tab;
    };
    addTab(new lms7002_pnlCalibrations_view(tabsNotebook, ID_TAB_CALIBRATIONS), "Calibration");
    addTab(new lms7002_pnlRFE_view(tabsNotebook, ID_TAB_RFE), "RFE");
    addTab(new lms7002_pnlRBB_view(tabsNotebook, ID_TAB_RBB), "RBB");
    addTab(new lms7002_pnlTRF_view(tabsNotebook, ID_TAB_TRF), "TRF");
    addTab(new lms7002_pnlTBB_view(tabsNotebook, ID_TAB_TBB), "TBB");
    addTab(new lms7002_pnlAFE_view(tabsNotebook, ID_TAB_AFE), "AFE");
    addTab(new lms7002_pnlBIAS_view(tabsNotebook, ID_TAB_BIAS), "BIAS");
    addTab(new lms7002_pnlLDO_view(tabsNotebook, ID_TAB_LDO), "LDO");
    addTab(new lms7002_pnlXBUF_view(tabsNotebook, ID_TAB_XBUF), "XBUF");
    addTab(new lms7002_pnlCLKGEN_view(tabsNotebook, ID_TAB_CLKGEN), "CLKGEN");
    // the SXR registers are in channel A, the SXT registers in channel B
    ILMS7002MTab* sxrTab = new lms7002_pnlSX_view(tabsNotebook, ID_TAB_SXR, TRXDir::Rx);
    sxrTab->SetChannel(0);
    addTab(sxrTab, "SXR");
    ILMS7002MTab* sxtTab = new lms7002_pnlSX_view(tabsNotebook, ID_TAB_SXT, TRXDir::Tx);
    sxtTab->SetChannel(1);
    addTab(sxtTab, "SXT");
    addTab(new lms7002_pnlLimeLightPAD_view(tabsNotebook, ID_TAB_LIMELIGHT), "LimeLight && PAD");
    addTab(new lms7002_pnlTSP_view(tabsNotebook, ID_TAB_TXTSP, TRXDir::Tx), "TXTSP");
    addTab(new lms7002_pnlTSP_view(tabsNotebook, ID_TAB_RXTSP, TRXDir::Rx), "RXTSP");
    addTab(new lms7002_pnlCDS_view(tabsNotebook, ID_TAB_CDS), "CDS");
    addTab(new lms7002_pnlBIST_view(tabsNotebook, ID_TAB_BIST), "BIST");
    addTab(new lms7002_pnlGains_view(tabsNotebook, ID_TAB_GAINS), "TRX Gain");
    addTab(new lms7002_pnlMCU_BD_view(tabsNotebook, ID_TAB_MCU), "MCU");
    addTab(new lms7002_pnlR3_view(tabsNotebook, ID_TAB_R3), "R3 Controls");
    tabsNotebook->Bind(wxEVT_NOTEBOOK_PAGE_CHANGED, &lms7002_mainPanel::OnPageChanged, this);
    mainSizer->Add(tabsNotebook, 0, wxEXPAND, 5);

    SetSizerAndFit(mainSizer);
}

void lms7002_mainPanel::UpdateVisiblePanel()
{
    if (chip == nullptr)
        return;
    wxWindowUpdateLocker noUpdates(this);

    wxWindow* currentPage = tabsNotebook->GetCurrentPage();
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
    auto currentTab = mTabs.find(pageId);
    if (currentTab != mTabs.end())
        currentTab->second->UpdateGUI();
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
        if (id != ID_TAB_SXR && id != ID_TAB_SXT)
            tab->SetChannel(channel);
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
    wxNotebookEvent pageEvent;
    OnPageChanged(pageEvent);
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
    const int channel = rbChannelA->GetValue() ? 0 : 1;
    for (auto& [id, tab] : mTabs)
        if (id != ID_TAB_SXR && id != ID_TAB_SXT) // the SX tabs keep their channel
            tab->SetChannel(channel);
    UpdateVisiblePanel();
}

void lms7002_mainPanel::OnPageChanged(wxNotebookEvent& event)
{
    // the channel selection does not apply to the registers of these tabs
    switch (tabsNotebook->GetCurrentPage()->GetId())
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

#ifdef __APPLE__
    //force show the page selected by the event (needed on apple)
    if (event.GetSelection() != -1)
        tabsNotebook->GetPage(event.GetSelection())->Show(true);
#endif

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
