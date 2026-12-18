#include "lms8001_mainPanel.h"

#include <wx/button.h>
#include <wx/filedlg.h>
#include <wx/msgdlg.h>
#include <wx/notebook.h>
#include <wx/radiobox.h>
#include <wx/sizer.h>
#include <wx/wupdlock.h>

#include "lms8001_pnlChannel_view.h"
#include "lms8001_pnlConfig_view.h"
#include "lms8001_pnlHLMIX_view.h"
#include "lms8001_pnlLDO_view.h"
#include "lms8001_pnlPLLConfig_view.h"
#include "lms8001_pnlPLLProfiles_view.h"
#include "SOC_GUIFactory.h"

#include "chips/LMS8001/LMS8001.h"
#include "limesuiteng/OpStatus.h"
#include "limesuiteng/ToString.h"

using namespace lime;

static bool isRegistered = RegisterToFactory<SOC_GUIFactory, &lms8001_mainPanel::Create>("LMS8001");

ISOCPanel* lms8001_mainPanel::Create(wxWindow* parent, wxWindowID id)
{
    return new lms8001_mainPanel(parent, id);
}

lms8001_mainPanel::lms8001_mainPanel(wxWindow* parent, wxWindowID id, const wxPoint& pos, const wxSize& size, long style)
    : ISOCPanel(parent, id, pos, size, style)
    , lmsControl(nullptr)
{
    wxFlexGridSizer* mainSizer = new wxFlexGridSizer(2, 1, 0, 0);
    mainSizer->AddGrowableCol(0);
    mainSizer->AddGrowableRow(1);

    wxBoxSizer* toolbarSizer = new wxBoxSizer(wxHORIZONTAL);
    auto addButton = [&](const wxString& label, void (lms8001_mainPanel::*handler)(wxCommandEvent&), const wxString& tooltip) {
        wxButton* button = new wxButton(this, wxID_ANY, label);
        button->SetToolTip(tooltip);
        button->Bind(wxEVT_BUTTON, handler, this);
        toolbarSizer->Add(button, 0, wxEXPAND);
    };
    addButton("New", &lms8001_mainPanel::OnNewProject, "Reset the chip");
    addButton("Open", &lms8001_mainPanel::OnOpenProject, "Load a configuration file to the chip");
    addButton("Save", &lms8001_mainPanel::OnSaveProject, "Save the chip registers to a configuration file");

    wxArrayString channels;
    for (int channel = 0; channel < LMS8001::CHANNEL_COUNT; ++channel)
        channels.push_back(wxString::Format("%c", 'A' + channel));
    rgrChannel = new wxRadioBox(this, wxID_ANY, "CHANNEL", wxDefaultPosition, wxDefaultSize, channels, 1, wxRA_SPECIFY_ROWS);
    rgrChannel->Disable();
    rgrChannel->Bind(wxEVT_RADIOBOX, &lms8001_mainPanel::OnSwitchChannel, this);
    toolbarSizer->Add(rgrChannel, 1, wxALIGN_CENTER_VERTICAL | wxLEFT | wxRIGHT, 5);

    addButton("Reset", &lms8001_mainPanel::OnResetChip, "Reset the chip");
    addButton("Chip-->GUI", &lms8001_mainPanel::OnRefresh, "Read the registers of the visible tab from the chip");
    mainSizer->Add(toolbarSizer, 0, wxEXPAND | wxBOTTOM, 5);

    tabsNotebook = new wxNotebook(this, wxID_ANY);
    auto addTab = [&](ILMS8001Tab* tab, const wxString& title) {
        mTabs.push_back(tab);
        tabsNotebook->AddPage(tab, title, mTabs.size() == 1);
    };
    addTab(new lms8001_pnlConfig_view(tabsNotebook), "Chip Configuration");
    addTab(new lms8001_pnlLDO_view(tabsNotebook), "LDOs Configuration");
    addTab(new lms8001_pnlChannel_view(tabsNotebook), "LMS8001A - Channel");
    addTab(new lms8001_pnlHLMIX_view(tabsNotebook), "LMS8001B - High-Linearity Mixer");
    addTab(new lms8001_pnlPLLConfig_view(tabsNotebook), "PLL Configuration");
    addTab(new lms8001_pnlPLLProfiles_view(tabsNotebook), "PLL Profiles");
    tabsNotebook->Bind(wxEVT_NOTEBOOK_PAGE_CHANGED, &lms8001_mainPanel::OnTabChanged, this);
    mainSizer->Add(tabsNotebook, 1, wxEXPAND);

    SetSizerAndFit(mainSizer);
}

bool lms8001_mainPanel::Initialize(LMS8001* pControl)
{
    if (!pControl)
        return false;

    lmsControl = pControl;
    for (ILMS8001Tab* tab : mTabs)
    {
        tab->Initialize(lmsControl);
        tab->SetChannel(rgrChannel->GetSelection());
    }
    UpdateGUI();
    return true;
}

bool lms8001_mainPanel::Initialize(void* pControl)
{
    return Initialize(reinterpret_cast<LMS8001*>(pControl));
}

void lms8001_mainPanel::UpdateGUI()
{
    ILMS8001Tab* tab = dynamic_cast<ILMS8001Tab*>(tabsNotebook->GetCurrentPage());
    if (tab == nullptr)
        return;
    wxWindowUpdateLocker noUpdates(this);
    tab->UpdateGUI();
}

void lms8001_mainPanel::ResetChip()
{
    OpStatus status = lmsControl->ResetChip();
    if (status != OpStatus::Success)
        wxMessageBox(wxString::Format("Chip reset: %s", wxString(ToString(status))), "Warning");
    UpdateGUI();
}

void lms8001_mainPanel::OnResetChip(wxCommandEvent& event)
{
    ResetChip();
}

void lms8001_mainPanel::OnNewProject(wxCommandEvent& event)
{
    ResetChip();
}

void lms8001_mainPanel::OnOpenProject(wxCommandEvent& event)
{
    wxFileDialog dlg(this, "Open config file", "", "", "Project-File (*.ini)|*.ini", wxFD_OPEN | wxFD_FILE_MUST_EXIST);
    if (dlg.ShowModal() == wxID_CANCEL)
        return;
    if (lmsControl->LoadConfig(dlg.GetPath().ToStdString()) != OpStatus::Success)
        wxMessageBox("Failed to load file", "Warning");
    UpdateGUI();
}

void lms8001_mainPanel::OnSaveProject(wxCommandEvent& event)
{
    wxFileDialog dlg(this, "Save config file", "", "", "Project-File (*.ini)|*.ini", wxFD_SAVE | wxFD_OVERWRITE_PROMPT);
    if (dlg.ShowModal() == wxID_CANCEL)
        return;
    if (lmsControl->SaveConfig(dlg.GetPath().ToStdString()) != OpStatus::Success)
        wxMessageBox("Failed to save file", "Warning");
}

void lms8001_mainPanel::OnRefresh(wxCommandEvent& event)
{
    UpdateGUI();
}

void lms8001_mainPanel::OnSwitchChannel(wxCommandEvent& event)
{
    for (ILMS8001Tab* tab : mTabs)
        tab->SetChannel(rgrChannel->GetSelection());
    UpdateGUI();
}

void lms8001_mainPanel::OnTabChanged(wxNotebookEvent& event)
{
    ILMS8001Tab* tab = dynamic_cast<ILMS8001Tab*>(tabsNotebook->GetCurrentPage());
    rgrChannel->Enable(tab && tab->IsChannelSpecific());
    UpdateGUI();
}
