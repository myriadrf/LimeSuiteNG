#include "LimeRFE_8001P_wxgui.h"

#include "SOC_GUIFactory.h"
#include "boards/LimeRFE_8001P/LimeRFE_8001P.h"
#include "limesuiteng/Logger.h"
#include "limesuiteng/ToString.h"

#include <wx/button.h>
#include <wx/checkbox.h>
#include <wx/choice.h>
#include <wx/filedlg.h>
#include <wx/msgdlg.h>
#include <wx/sizer.h>
#include <wx/statbox.h>
#include <wx/stattext.h>

#include <initializer_list>

using namespace lime;

static bool limerfe_8001p_gui_isRegistered =
    RegisterToFactory<SOC_GUIFactory, &LimeRFE_8001P_wxgui::Create>(LimeRFE_8001P::DeviceTreeClass);

namespace {

// wxArrayString has no initializer_list constructor before wxWidgets 3.1
wxArrayString ItemList(std::initializer_list<const char*> items)
{
    wxArrayString list;
    for (const char* item : items)
        list.Add(item);
    return list;
}

wxChoice* NewChoice(wxWindow* parent, const wxArrayString& items, int selection = 0)
{
    wxChoice* choice = new wxChoice(parent, wxID_ANY, wxDefaultPosition, wxDefaultSize, items);
    choice->SetSelection(selection);
    return choice;
}

} // namespace

ISOCPanel* LimeRFE_8001P_wxgui::Create(wxWindow* parent, wxWindowID id)
{
    return new LimeRFE_8001P_wxgui(parent, id);
}

LimeRFE_8001P_wxgui::LimeRFE_8001P_wxgui(wxWindow* parent, wxWindowID id, const wxPoint& pos, const wxSize& size, long style)
    : ISOCPanel(parent, id, pos, size, style)
    , board(nullptr)
{
    wxFlexGridSizer* mainSizer = new wxFlexGridSizer(0, 1, 5, 5);

    wxBoxSizer* topSizer = new wxBoxSizer(wxHORIZONTAL);
    lblInfo = new wxStaticText(this, wxID_ANY, "Not connected");
    topSizer->Add(lblInfo, 0, wxALIGN_CENTER_VERTICAL | wxALL, 5);
    mainSizer->Add(topSizer);

    mainSizer->Add(CreateBoardPage(this), 1, wxEXPAND);

    SetSizer(mainSizer);
    mainSizer->Fit(this);
    mainSizer->SetSizeHints(this);
}

wxWindow* LimeRFE_8001P_wxgui::CreateBoardPage(wxWindow* parent)
{
    wxPanel* page = new wxPanel(parent, wxID_ANY);
    wxFlexGridSizer* pageSizer = new wxFlexGridSizer(0, 1, 5, 5);

    // Board level buttons
    wxBoxSizer* buttons = new wxBoxSizer(wxHORIZONTAL);
    auto addButton = [&](const wxString& label, void (LimeRFE_8001P_wxgui::*handler)(wxCommandEvent&), const wxString& tip) {
        wxButton* btn = new wxButton(page, wxID_ANY, label);
        btn->SetToolTip(tip);
        btn->Bind(wxEVT_BUTTON, handler, this);
        buttons->Add(btn, 0, wxALL, 2);
        return btn;
    };
    btnApply = addButton("Apply", &LimeRFE_8001P_wxgui::OnApply, "Write the controls below to the board");
    addButton("Read", &LimeRFE_8001P_wxgui::OnRead, "Read the board state into the controls (Board->GUI)");
    addButton("Reset", &LimeRFE_8001P_wxgui::OnReset, "Reset the board controller to its default state");
    addButton("Open...", &LimeRFE_8001P_wxgui::OnLoadConfig, "Load the board state from an .ini file and apply it");
    addButton("Save...", &LimeRFE_8001P_wxgui::OnSaveConfig, "Save the board's state into an .ini file");
    addButton("LMS8001 On", &LimeRFE_8001P_wxgui::OnLMS8001Enable, "Enable both LMS8001 chips");
    addButton("LMS8001 Off", &LimeRFE_8001P_wxgui::OnLMS8001Disable, "Disable both LMS8001 chips");
    pageSizer->Add(buttons);

    // Board wide controls
    wxStaticBoxSizer* boardBox = new wxStaticBoxSizer(wxHORIZONTAL, page, "Board");
    wxWindow* bp = boardBox->GetStaticBox();
    boardBox->Add(new wxStaticText(bp, wxID_ANY, "SPI routed to:"), 0, wxALIGN_CENTER_VERTICAL | wxALL, 2);
    cmbActiveChannel = NewChoice(bp, ItemList({ "Channel 1", "Channel 2" }));
    cmbActiveChannel->SetToolTip("The channel whose LMS8001 and SC1905 the board's SPI goes to. "
                                 "The LMS8001 and SC1905 panels select their channel on their own.");
    cmbActiveChannel->Bind(wxEVT_CHOICE, &LimeRFE_8001P_wxgui::OnBoardControlChanged, this);
    boardBox->Add(cmbActiveChannel, 0, wxALL, 2);
    chkEXT_PLL_SSENn = new wxCheckBox(bp, wxID_ANY, "EXT_PLL_SSENn");
    chkEXT_PLL_SSENn->SetToolTip("ADF4002 SPI chip select pin level");
    chkEXT_PLL_SSENn->Bind(wxEVT_CHECKBOX, &LimeRFE_8001P_wxgui::OnBoardControlChanged, this);
    boardBox->Add(chkEXT_PLL_SSENn, 0, wxALIGN_CENTER_VERTICAL | wxALL, 2);
    chkSPI_2_MCU_DIR_OUT_in = new wxCheckBox(bp, wxID_ANY, "SPI_2_MCU_DIR_OUT_in");
    chkSPI_2_MCU_DIR_OUT_in->Bind(wxEVT_CHECKBOX, &LimeRFE_8001P_wxgui::OnBoardControlChanged, this);
    boardBox->Add(chkSPI_2_MCU_DIR_OUT_in, 0, wxALIGN_CENTER_VERTICAL | wxALL, 2);
    pageSizer->Add(boardBox, 0, wxEXPAND);

    // Per channel controls, side by side
    wxArrayString attenuations;
    for (int i = 0; i <= LimeRFE_8001P::AttenuationMaxCode; ++i)
        attenuations.Add(wxString::Format("%.2f", i * LimeRFE_8001P::AttenuationStep_dB));

    wxBoxSizer* channelsSizer = new wxBoxSizer(wxHORIZONTAL);
    for (int ch = 0; ch < LimeRFE_8001P::ChannelCount; ++ch)
    {
        ChannelControls& c = channels.at(ch);
        wxStaticBoxSizer* box = new wxStaticBoxSizer(wxVERTICAL, page, wxString::Format("Channel %i", ch + 1));
        wxWindow* p = box->GetStaticBox();
        wxFlexGridSizer* grid = new wxFlexGridSizer(0, 2, 3, 5);

        auto addCheck = [&](const wxString& label, const wxString& tip) {
            wxCheckBox* chk = new wxCheckBox(p, wxID_ANY, label);
            chk->SetToolTip(tip);
            chk->Bind(wxEVT_CHECKBOX, &LimeRFE_8001P_wxgui::OnBoardControlChanged, this);
            grid->Add(chk, 0, wxALIGN_CENTER_VERTICAL);
            grid->AddSpacer(1);
            return chk;
        };
        auto addChoice = [&](const wxString& label, const wxArrayString& items, const wxString& tip) {
            grid->Add(new wxStaticText(p, wxID_ANY, label), 0, wxALIGN_CENTER_VERTICAL);
            wxChoice* choice = NewChoice(p, items);
            choice->SetToolTip(tip);
            choice->Bind(wxEVT_CHOICE, &LimeRFE_8001P_wxgui::OnBoardControlChanged, this);
            grid->Add(choice, 0, wxEXPAND);
            return choice;
        };

        const wxString n = wxString::Format("%i", ch + 1);
        c.txrx = addChoice("TX/RX switch", ItemList({ "RX", "TX" }), "TXRX_" + n);
        c.txAttenuation = addChoice("TX attenuation [dB]", attenuations, "TX" + n + "_ATT");
        c.orxAttenuation = addChoice("ORX attenuation [dB]", attenuations, "ORX" + n + "_ATT");
        c.lnaEnable = addCheck("LNA enable", "LNA" + n + "_EN");
        c.bypassAmp = addCheck("Bypass AMP", "BP_AMP" + n);
        c.disableAmp = addCheck("Disable AMP", "SD_AMP" + n);
        c.pdaEnable = addCheck("PDA enable", "PDA" + n + "_EN");
        c.daA_B_CTRL = addChoice("DA select", ItemList({ "B", "A" }), "DA" + n + "_A_B_CTRL");
        c.daA_EN = addCheck("DA A enable", "DA" + n + "_A_EN");
        c.daB_EN = addCheck("DA B enable", "DA" + n + "_B_EN");
        c.lms8001_RESETn = addCheck("LMS8001 enable", "LMS8001_#" + n + "_RESETn: the LMS8001 is out of reset when checked");
        c.sc1905_RESETn = addCheck("SC1905 enable", "SC1905_#" + n + "_RESETn: the SC1905 is out of reset when checked");
        c.lms8001_SSENn = addCheck("LMS8001_SSENn", "LMS8001_#" + n + "_SSENn chip select pin level");
        c.sc1905_SSENn = addCheck("SC1905_SSENn", "SC1905_#" + n + "_SSENn chip select pin level");

        box->Add(grid, 0, wxALL, 5);
        channelsSizer->Add(box, 0, wxALL, 2);
    }
    pageSizer->Add(channelsSizer);

    page->SetSizerAndFit(pageSizer);
    return page;
}

bool LimeRFE_8001P_wxgui::Initialize(void* soc)
{
    return Initialize(reinterpret_cast<LimeRFE_8001P*>(soc));
}

bool LimeRFE_8001P_wxgui::Initialize(LimeRFE_8001P* pBoard)
{
    board = pBoard;
    if (!board)
        return false;

    LimeRFE_8001P::BoardInfo info;
    if (board->GetInfo(info) == OpStatus::Success)
        lblInfo->SetLabel(wxString::Format("LimeRFE-8001P  firmware: %i  hardware: 0x%02X  link: %s",
            info.firmwareVersion,
            info.hardwareVersion,
            board->HasSPIPeripherals() ? "USB" : "I2C (no LMS8001/ADF4002 access)"));
    else
        lblInfo->SetLabel("LimeRFE-8001P: no answer from the board");
    ReadBoardState();
    return true;
}

void LimeRFE_8001P_wxgui::UpdateGUI()
{
    ReadBoardState();
}

bool LimeRFE_8001P_wxgui::Check(OpStatus status, const wxString& what)
{
    if (status == OpStatus::Success)
        return true;
    wxString message = what + ": " + wxString(ToString(status));
    const std::string& details = lime::GetLastErrorMessage();
    if (!details.empty())
        message += "\n" + wxString(details);
    wxMessageBox(message, "LimeRFE-8001P", wxICON_ERROR, this);
    return false;
}

void LimeRFE_8001P_wxgui::SetApplied(bool applied)
{
    btnApply->SetLabel(applied ? "Apply" : "Apply *");
}

/*******************************************************************************
 * Board page
 ******************************************************************************/

void LimeRFE_8001P_wxgui::ReadBoardState()
{
    if (!board)
        return;
    LimeRFE_8001P::BoardState state;
    if (!Check(board->GetState(state), "Reading the board state"))
        return;

    cmbActiveChannel->SetSelection(state.activeChannel);
    chkEXT_PLL_SSENn->SetValue(state.extPLL_SSENn);
    chkSPI_2_MCU_DIR_OUT_in->SetValue(state.spi2_MCU_DIR_OUT_in);
    for (int ch = 0; ch < LimeRFE_8001P::ChannelCount; ++ch)
    {
        const LimeRFE_8001P::ChannelState& s = state.channels.at(ch);
        ChannelControls& c = channels.at(ch);
        c.lnaEnable->SetValue(s.lnaEnable);
        c.pdaEnable->SetValue(s.pdaEnable);
        c.daA_EN->SetValue(s.daA_EN);
        c.daB_EN->SetValue(s.daB_EN);
        c.daA_B_CTRL->SetSelection(s.daA_B_CTRL ? 1 : 0);
        c.bypassAmp->SetValue(s.bypassAmp);
        c.disableAmp->SetValue(s.disableAmp);
        c.txrx->SetSelection(s.txrx ? 1 : 0);
        c.txAttenuation->SetSelection(s.txAttenuation);
        c.orxAttenuation->SetSelection(s.orxAttenuation);
        c.lms8001_RESETn->SetValue(s.lms8001_RESETn);
        c.sc1905_RESETn->SetValue(s.sc1905_RESETn);
        c.lms8001_SSENn->SetValue(s.lms8001_SSENn);
        c.sc1905_SSENn->SetValue(s.sc1905_SSENn);
    }
    SetApplied(true);
}

void LimeRFE_8001P_wxgui::OnBoardControlChanged(wxCommandEvent& event)
{
    SetApplied(false);
}

void LimeRFE_8001P_wxgui::OnApply(wxCommandEvent& event)
{
    if (!board)
        return;
    LimeRFE_8001P::BoardState state;
    state.activeChannel = cmbActiveChannel->GetSelection();
    state.extPLL_SSENn = chkEXT_PLL_SSENn->GetValue();
    state.spi2_MCU_DIR_OUT_in = chkSPI_2_MCU_DIR_OUT_in->GetValue();
    for (int ch = 0; ch < LimeRFE_8001P::ChannelCount; ++ch)
    {
        LimeRFE_8001P::ChannelState& s = state.channels.at(ch);
        const ChannelControls& c = channels.at(ch);
        s.lnaEnable = c.lnaEnable->GetValue();
        s.pdaEnable = c.pdaEnable->GetValue();
        s.daA_EN = c.daA_EN->GetValue();
        s.daB_EN = c.daB_EN->GetValue();
        s.daA_B_CTRL = c.daA_B_CTRL->GetSelection() == 1;
        s.bypassAmp = c.bypassAmp->GetValue();
        s.disableAmp = c.disableAmp->GetValue();
        s.txrx = c.txrx->GetSelection() == 1;
        s.txAttenuation = c.txAttenuation->GetSelection();
        s.orxAttenuation = c.orxAttenuation->GetSelection();
        s.lms8001_RESETn = c.lms8001_RESETn->GetValue();
        s.sc1905_RESETn = c.sc1905_RESETn->GetValue();
        s.lms8001_SSENn = c.lms8001_SSENn->GetValue();
        s.sc1905_SSENn = c.sc1905_SSENn->GetValue();
    }
    if (Check(board->SetState(state), "Applying the board state"))
        SetApplied(true);
}

void LimeRFE_8001P_wxgui::OnRead(wxCommandEvent& event)
{
    ReadBoardState();
}

void LimeRFE_8001P_wxgui::OnReset(wxCommandEvent& event)
{
    if (board && Check(board->Reset(), "Resetting the board"))
        ReadBoardState();
}

void LimeRFE_8001P_wxgui::OnLoadConfig(wxCommandEvent& event)
{
    if (!board)
        return;
    wxFileDialog dlg(
        this, "Open LimeRFE-8001P configuration", "", "", "Configuration (*.ini)|*.ini", wxFD_OPEN | wxFD_FILE_MUST_EXIST);
    if (dlg.ShowModal() == wxID_CANCEL)
        return;
    if (Check(board->LoadConfig(dlg.GetPath().ToStdString()), "Loading the configuration"))
        ReadBoardState();
}

void LimeRFE_8001P_wxgui::OnSaveConfig(wxCommandEvent& event)
{
    if (!board)
        return;
    wxFileDialog dlg(
        this, "Save LimeRFE-8001P configuration", "", "", "Configuration (*.ini)|*.ini", wxFD_SAVE | wxFD_OVERWRITE_PROMPT);
    if (dlg.ShowModal() == wxID_CANCEL)
        return;
    // Saves what the board has, not unapplied control changes
    Check(board->SaveConfig(dlg.GetPath().ToStdString()), "Saving the configuration");
}

void LimeRFE_8001P_wxgui::OnLMS8001Enable(wxCommandEvent& event)
{
    if (board)
        Check(board->EnableLMS8001(true), "Enabling the LMS8001 chips");
}

void LimeRFE_8001P_wxgui::OnLMS8001Disable(wxCommandEvent& event)
{
    if (board)
        Check(board->EnableLMS8001(false), "Disabling the LMS8001 chips");
}
