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
#include <wx/notebook.h>
#include <wx/progdlg.h>
#include <wx/sizer.h>
#include <wx/statbox.h>
#include <wx/stattext.h>
#include <wx/textctrl.h>
#include <wx/utils.h>

#include <algorithm>

using namespace lime;

static bool limerfe_8001p_gui_isRegistered =
    RegisterToFactory<SOC_GUIFactory, &LimeRFE_8001P_wxgui::Create>(LimeRFE_8001P::DeviceTreeClass);

namespace {

/// @brief SC1905 frequency ranges, as code and band edges in MHz.
struct FrequencyRange {
    uint8_t code;
    int min_MHz;
    int max_MHz;
};
constexpr std::array<FrequencyRange, 6> frequencyRanges{ {
    { 4, 698, 1040 },
    { 5, 1040, 2080 },
    { 6, 698, 2700 },
    { 7, 1800, 2700 },
    { 8, 2700, 3500 },
    { 9, 3300, 3800 },
} };
constexpr int defaultFrequencyRangeIndex = 3;

// SC1905 message memory
constexpr uint16_t SC1905_FW_VERSION_0 = 0x003;
constexpr uint16_t SC1905_FW_VERSION_1 = 0x004;
constexpr uint16_t SC1905_STATUS = 0x005;
constexpr uint16_t SC1905_ERROR_CODE = 0x006;
constexpr uint16_t SC1905_WARNING_CODE = 0x007;
constexpr uint16_t SC1905_CORRECTION_ENABLE = 0x008;
constexpr uint16_t SC1905_FW_VERSION_2 = 0x00A;
constexpr uint16_t SC1905_FREQUENCY_RANGE = 0x010;
constexpr uint16_t SC1905_MIN_FREQUENCY = 0x011;
constexpr uint16_t SC1905_MAX_FREQUENCY = 0x013;
constexpr uint16_t SC1905_DUTY_CYCLE_FEEDBACK = 0x017;
constexpr uint16_t SC1905_SIGNAL_BANDWIDTH = 0x018;
constexpr uint16_t SC1905_CENTER_FREQUENCY = 0x01A;
constexpr uint16_t SC1905_ADAPTATION_STATE = 0x023;
constexpr uint16_t SC1905_RFIN_AGC = 0x23C;
constexpr uint16_t SC1905_RFFB_PMU = 0x245;
constexpr uint16_t SC1905_RFIN_PMU = 0x247;
constexpr uint16_t SC1905_PRODUCT_ID = 0x959;
constexpr uint16_t SC1905_RFFB_AGC = 0x9C4;
constexpr uint16_t SC1905_MAX_PWR_CLEAR_ONGOING = 0xDC3;
constexpr uint16_t SC1905_MAX_PWR_CAL_ONGOING_A = 0xDC4;
constexpr uint16_t SC1905_MAX_PWR_CAL_ONGOING_B = 0xDC6;
// SC1905 EEPROM
constexpr uint16_t SC1905_EE_RFFB_OFFSET = 0xFC17;
constexpr uint16_t SC1905_EE_RFIN_OFFSET = 0xFC19;
constexpr uint16_t SC1905_EE_MAX_PWR_CAL_PARAM_1A = 0xFC1B;
constexpr uint16_t SC1905_EE_GUARD_BAND = 0xFC62;

constexpr int maxPowerClearAttempts = 20;
constexpr double pmuStep_dB = 3.01 / 1024.0; // PMU and offset codes, signed 16 bit little endian

enum EEPROMType { EE_UINT8, EE_INT8, EE_UINT16, EE_INT16 };

wxTextCtrl* AddReadOnly(wxWindow* parent, wxSizer* sizer, const wxString& label, int width = 90)
{
    sizer->Add(new wxStaticText(parent, wxID_ANY, label), 0, wxALIGN_CENTER_VERTICAL);
    wxTextCtrl* ctrl = new wxTextCtrl(parent, wxID_ANY, wxEmptyString, wxDefaultPosition, wxSize(width, -1), wxTE_READONLY);
    sizer->Add(ctrl, 0, wxEXPAND);
    return ctrl;
}

wxChoice* NewChoice(wxWindow* parent, const wxArrayString& items, int selection = 0)
{
    wxChoice* choice = new wxChoice(parent, wxID_ANY, wxDefaultPosition, wxDefaultSize, items);
    choice->SetSelection(selection);
    return choice;
}

int16_t LittleEndian16(const uint8_t* v)
{
    return static_cast<int16_t>((v[1] << 8) | v[0]);
}

} // namespace

ISOCPanel* LimeRFE_8001P_wxgui::Create(wxWindow* parent, wxWindowID id)
{
    return new LimeRFE_8001P_wxgui(parent, id);
}

LimeRFE_8001P_wxgui::LimeRFE_8001P_wxgui(wxWindow* parent, wxWindowID id, const wxPoint& pos, const wxSize& size, long style)
    : ISOCPanel(parent, id, pos, size, style)
    , board(nullptr)
    , mBusy(false)
    , refreshTimer(this)
{
    wxFlexGridSizer* mainSizer = new wxFlexGridSizer(0, 1, 5, 5);

    wxBoxSizer* topSizer = new wxBoxSizer(wxHORIZONTAL);
    lblInfo = new wxStaticText(this, wxID_ANY, "Not connected");
    topSizer->Add(lblInfo, 0, wxALIGN_CENTER_VERTICAL | wxALL, 5);
    mainSizer->Add(topSizer);

    wxNotebook* notebook = new wxNotebook(this, wxID_ANY);
    notebook->AddPage(CreateBoardPage(notebook), "Board", true);
    notebook->AddPage(CreateSC1905Page(notebook), "SC1905 (RFPAL)");
    mainSizer->Add(notebook, 1, wxEXPAND);

    Bind(wxEVT_TIMER, &LimeRFE_8001P_wxgui::OnTimer, this, refreshTimer.GetId());

    SetSizer(mainSizer);
    mainSizer->Fit(this);
    mainSizer->SetSizeHints(this);
}

LimeRFE_8001P_wxgui::~LimeRFE_8001P_wxgui()
{
    refreshTimer.Stop();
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
    cmbActiveChannel = NewChoice(bp, { "Channel 1", "Channel 2" });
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
        c.txrx = addChoice("TX/RX switch", { "RX", "TX" }, "TXRX_" + n);
        c.txAttenuation = addChoice("TX attenuation [dB]", attenuations, "TX" + n + "_ATT");
        c.orxAttenuation = addChoice("ORX attenuation [dB]", attenuations, "ORX" + n + "_ATT");
        c.lnaEnable = addCheck("LNA enable", "LNA" + n + "_EN");
        c.bypassAmp = addCheck("Bypass AMP", "BP_AMP" + n);
        c.disableAmp = addCheck("Disable AMP", "SD_AMP" + n);
        c.pdaEnable = addCheck("PDA enable", "PDA" + n + "_EN");
        c.daA_B_CTRL = addChoice("DA select", { "B", "A" }, "DA" + n + "_A_B_CTRL");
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

wxWindow* LimeRFE_8001P_wxgui::CreateSC1905Page(wxWindow* parent)
{
    wxPanel* page = new wxPanel(parent, wxID_ANY);
    wxFlexGridSizer* pageSizer = new wxFlexGridSizer(0, 1, 5, 5);

    // Channel and refresh
    wxBoxSizer* top = new wxBoxSizer(wxHORIZONTAL);
    top->Add(new wxStaticText(page, wxID_ANY, "SC1905 of:"), 0, wxALIGN_CENTER_VERTICAL | wxALL, 2);
    cmbSC1905Channel = NewChoice(page, { "Channel 1", "Channel 2" });
    cmbSC1905Channel->Bind(wxEVT_CHOICE, &LimeRFE_8001P_wxgui::OnSC1905Refresh, this);
    top->Add(cmbSC1905Channel, 0, wxALL, 2);
    wxButton* btnRefresh = new wxButton(page, wxID_ANY, "Read all");
    btnRefresh->SetToolTip("Read the SC1905 state, and the settings below");
    btnRefresh->Bind(wxEVT_BUTTON, &LimeRFE_8001P_wxgui::OnSC1905Refresh, this);
    top->Add(btnRefresh, 0, wxALL, 2);
    top->Add(new wxStaticText(page, wxID_ANY, "Auto refresh:"), 0, wxALIGN_CENTER_VERTICAL | wxALL, 2);
    cmbRefreshRate = NewChoice(page, { "Off", "0.5 s", "1 s" });
    cmbRefreshRate->Bind(wxEVT_CHOICE, &LimeRFE_8001P_wxgui::OnSC1905AutoRefresh, this);
    top->Add(cmbRefreshRate, 0, wxALL, 2);
    wxButton* btnReset = new wxButton(page, wxID_ANY, "Reset RFPAL");
    btnReset->Bind(wxEVT_BUTTON, &LimeRFE_8001P_wxgui::OnSC1905Reset, this);
    top->Add(btnReset, 0, wxALL, 2);
    pageSizer->Add(top);

    wxBoxSizer* columns = new wxBoxSizer(wxHORIZONTAL);

    // IC configuration and status
    wxStaticBoxSizer* infoBox = new wxStaticBoxSizer(wxVERTICAL, page, "Status");
    wxWindow* ip = infoBox->GetStaticBox();
    wxFlexGridSizer* info = new wxFlexGridSizer(0, 2, 3, 5);
    txtProduct = AddReadOnly(ip, info, "Product");
    txtFirmware = AddReadOnly(ip, info, "FW version");
    txtFrequencyRange = AddReadOnly(ip, info, "Frequency range", 140);
    txtMinFrequency = AddReadOnly(ip, info, "Min frequency [MHz]");
    txtMaxFrequency = AddReadOnly(ip, info, "Max frequency [MHz]");
    txtOperationMode = AddReadOnly(ip, info, "Operation mode", 140);
    txtDutyCycleFeedback = AddReadOnly(ip, info, "Duty cycled feedback");
    txtStatus = AddReadOnly(ip, info, "Overall status");
    txtCenterFrequency = AddReadOnly(ip, info, "Center frequency [MHz]");
    txtBandwidth = AddReadOnly(ip, info, "24 dBc BW [MHz]");
    txtErrorCode = AddReadOnly(ip, info, "Error", 220);
    txtWarningCode = AddReadOnly(ip, info, "Warning", 220);
    txtRFIN_AGC = AddReadOnly(ip, info, "RFIN AGC (PDET)");
    txtRFFB_AGC = AddReadOnly(ip, info, "RFFB AGC");
    infoBox->Add(info, 0, wxALL, 5);
    columns->Add(infoBox, 0, wxALL, 2);

    wxFlexGridSizer* right = new wxFlexGridSizer(0, 1, 5, 5);

    // Power measurements
    wxStaticBoxSizer* pmuBox = new wxStaticBoxSizer(wxVERTICAL, page, "Power [dBm]: PMU + offset = power");
    wxWindow* pp = pmuBox->GetStaticBox();
    wxFlexGridSizer* pmu = new wxFlexGridSizer(0, 6, 3, 5);
    pmu->AddSpacer(1);
    pmu->Add(new wxStaticText(pp, wxID_ANY, "PMU"));
    pmu->Add(new wxStaticText(pp, wxID_ANY, "Offset"));
    pmu->Add(new wxStaticText(pp, wxID_ANY, "Power"));
    pmu->Add(new wxStaticText(pp, wxID_ANY, "Measured"));
    pmu->AddSpacer(1);
    auto addPmuRow = [&](const wxString& name,
                         wxTextCtrl*& txtPmu,
                         wxTextCtrl*& txtOffset,
                         wxTextCtrl*& txtPower,
                         wxTextCtrl*& txtCal,
                         void (LimeRFE_8001P_wxgui::*handler)(wxCommandEvent&)) {
        pmu->Add(new wxStaticText(pp, wxID_ANY, name), 0, wxALIGN_CENTER_VERTICAL);
        txtPmu = new wxTextCtrl(pp, wxID_ANY, wxEmptyString, wxDefaultPosition, wxSize(70, -1), wxTE_READONLY);
        pmu->Add(txtPmu);
        txtOffset = new wxTextCtrl(pp, wxID_ANY, wxEmptyString, wxDefaultPosition, wxSize(70, -1));
        txtOffset->SetToolTip("Offset stored in the SC1905 EEPROM. Edit and press 'Set offsets' to write it.");
        pmu->Add(txtOffset);
        txtPower = new wxTextCtrl(pp, wxID_ANY, wxEmptyString, wxDefaultPosition, wxSize(70, -1), wxTE_READONLY);
        pmu->Add(txtPower);
        txtCal = new wxTextCtrl(pp, wxID_ANY, wxEmptyString, wxDefaultPosition, wxSize(70, -1));
        txtCal->SetToolTip("Externally measured power: Calibrate sets the offset so that the power reads this value");
        pmu->Add(txtCal);
        wxButton* btn = new wxButton(pp, wxID_ANY, "Calibrate");
        btn->Bind(wxEVT_BUTTON, handler, this);
        pmu->Add(btn);
    };
    addPmuRow("RFIN", txtRFIN_PMU, txtRFIN_Offset, txtRFIN_Power, txtCalibrateRFIN, &LimeRFE_8001P_wxgui::OnSC1905CalibrateRFIN);
    addPmuRow("RFFB", txtRFFB_PMU, txtRFFB_Offset, txtRFFB_Power, txtCalibrateRFFB, &LimeRFE_8001P_wxgui::OnSC1905CalibrateRFFB);
    pmuBox->Add(pmu, 0, wxALL, 5);
    wxButton* btnSetOffsets = new wxButton(pp, wxID_ANY, "Set offsets");
    btnSetOffsets->SetToolTip("Write both offsets to the SC1905 EEPROM");
    btnSetOffsets->Bind(wxEVT_BUTTON, &LimeRFE_8001P_wxgui::OnSC1905SetOffsets, this);
    pmuBox->Add(btnSetOffsets, 0, wxALL, 2);
    right->Add(pmuBox, 0, wxEXPAND);

    // Application configuration
    wxStaticBoxSizer* confBox = new wxStaticBoxSizer(wxVERTICAL, page, "Configure application");
    wxWindow* cp = confBox->GetStaticBox();
    wxFlexGridSizer* conf = new wxFlexGridSizer(0, 2, 3, 5);
    wxArrayString ranges;
    for (const auto& r : frequencyRanges)
        ranges.Add(wxString::Format("%02i (%i-%i MHz)", r.code, r.min_MHz, r.max_MHz));
    conf->Add(new wxStaticText(cp, wxID_ANY, "Frequency range"), 0, wxALIGN_CENTER_VERTICAL);
    cmbFrequencyRange = NewChoice(cp, ranges, defaultFrequencyRangeIndex);
    cmbFrequencyRange->Bind(wxEVT_CHOICE, &LimeRFE_8001P_wxgui::OnSC1905FrequencyRangeChanged, this);
    conf->Add(cmbFrequencyRange);
    conf->Add(new wxStaticText(cp, wxID_ANY, "Min frequency [MHz]"), 0, wxALIGN_CENTER_VERTICAL);
    txtSetMinFrequency = new wxTextCtrl(cp, wxID_ANY, "1950");
    conf->Add(txtSetMinFrequency);
    conf->Add(new wxStaticText(cp, wxID_ANY, "Max frequency [MHz]"), 0, wxALIGN_CENTER_VERTICAL);
    txtSetMaxFrequency = new wxTextCtrl(cp, wxID_ANY, "2050");
    conf->Add(txtSetMaxFrequency);
    conf->AddSpacer(1);
    wxButton* btnApplyFreq = new wxButton(cp, wxID_ANY, "Apply frequency");
    btnApplyFreq->Bind(wxEVT_BUTTON, &LimeRFE_8001P_wxgui::OnSC1905ApplyFrequency, this);
    conf->Add(btnApplyFreq);

    auto addSetting =
        [&](const wxString& label, const wxArrayString& items, void (LimeRFE_8001P_wxgui::*handler)(wxCommandEvent&)) {
            conf->Add(new wxStaticText(cp, wxID_ANY, label), 0, wxALIGN_CENTER_VERTICAL);
            wxChoice* choice = NewChoice(cp, items);
            choice->Bind(wxEVT_CHOICE, handler, this);
            conf->Add(choice);
            return choice;
        };
    cmbDutyCycleFeedback = addSetting("Duty cycled feedback", { "Off", "On" }, &LimeRFE_8001P_wxgui::OnSC1905DutyCycleFeedback);
    cmbAdaptationState = addSetting("Adaptation state", { "Frozen", "Running" }, &LimeRFE_8001P_wxgui::OnSC1905AdaptationState);
    cmbCorrectionEnable = addSetting("Correction", { "Disabled", "FW Control" }, &LimeRFE_8001P_wxgui::OnSC1905CorrectionEnable);
    cmbGuardBand = addSetting(
        "Guard band", { "20% of SBW", "0.5 MHz", "1 MHz", "1.5 MHz", "2 MHz", "2.5 MHz" }, &LimeRFE_8001P_wxgui::OnSC1905GuardBand);
    confBox->Add(conf, 0, wxALL, 5);

    wxBoxSizer* calButtons = new wxBoxSizer(wxHORIZONTAL);
    auto addCalButton = [&](const wxString& label, void (LimeRFE_8001P_wxgui::*handler)(wxCommandEvent&), const wxString& tip) {
        wxButton* btn = new wxButton(cp, wxID_ANY, label);
        btn->SetToolTip(tip);
        btn->Bind(wxEVT_BUTTON, handler, this);
        calButtons->Add(btn, 0, wxALL, 2);
    };
    addCalButton("Clear warnings", &LimeRFE_8001P_wxgui::OnSC1905ClearWarnings, "");
    addCalButton("Set max power A", &LimeRFE_8001P_wxgui::OnSC1905SetMaxPowerA, "Store the max power calibration parameter A");
    addCalButton("Set max power B", &LimeRFE_8001P_wxgui::OnSC1905SetMaxPowerB, "Store the max power calibration parameter B");
    addCalButton("Clear max power", &LimeRFE_8001P_wxgui::OnSC1905ClearMaxPower, "Clear both max power calibration parameters");
    confBox->Add(calButtons);
    right->Add(confBox, 0, wxEXPAND);

    // Raw EEPROM access
    wxStaticBoxSizer* eeBox = new wxStaticBoxSizer(wxHORIZONTAL, page, "EEPROM");
    wxWindow* ep = eeBox->GetStaticBox();
    eeBox->Add(new wxStaticText(ep, wxID_ANY, "Address 0x"), 0, wxALIGN_CENTER_VERTICAL | wxALL, 2);
    txtEEPROMAddress = new wxTextCtrl(ep, wxID_ANY, "FC00", wxDefaultPosition, wxSize(60, -1));
    txtEEPROMAddress->SetToolTip("For example FC00 MinFrequencyScan (UINT16), FC02 MaxFrequencyScan (UINT16), "
                                 "FDAC Enable special mode for GaN PA (UINT8)");
    eeBox->Add(txtEEPROMAddress, 0, wxALL, 2);
    cmbEEPROMType = NewChoice(ep, { "UINT8", "INT8", "UINT16", "INT16" }, EE_UINT16);
    eeBox->Add(cmbEEPROMType, 0, wxALL, 2);
    txtEEPROMValue = new wxTextCtrl(ep, wxID_ANY, wxEmptyString, wxDefaultPosition, wxSize(70, -1));
    eeBox->Add(txtEEPROMValue, 0, wxALL, 2);
    wxButton* btnEERead = new wxButton(ep, wxID_ANY, "Read");
    btnEERead->Bind(wxEVT_BUTTON, &LimeRFE_8001P_wxgui::OnSC1905EEPROMRead, this);
    eeBox->Add(btnEERead, 0, wxALL, 2);
    wxButton* btnEEWrite = new wxButton(ep, wxID_ANY, "Write");
    btnEEWrite->Bind(wxEVT_BUTTON, &LimeRFE_8001P_wxgui::OnSC1905EEPROMWrite, this);
    eeBox->Add(btnEEWrite, 0, wxALL, 2);
    right->Add(eeBox, 0, wxEXPAND);

    columns->Add(right, 0, wxALL, 2);
    pageSizer->Add(columns);

    page->SetSizerAndFit(pageSizer);
    return page;
}

bool LimeRFE_8001P_wxgui::Initialize(void* soc)
{
    return Initialize(reinterpret_cast<LimeRFE_8001P*>(soc));
}

bool LimeRFE_8001P_wxgui::Initialize(LimeRFE_8001P* pBoard)
{
    refreshTimer.Stop();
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

/*******************************************************************************
 * SC1905 page
 ******************************************************************************/

bool LimeRFE_8001P_wxgui::SelectSC1905Channel()
{
    if (!board)
        return false;
    return Check(board->EnsureChannelSelected(cmbSC1905Channel->GetSelection()), "Selecting the SC1905 channel");
}

void LimeRFE_8001P_wxgui::UpdateSC1905(bool full)
{
    if (!board || mBusy)
        return;
    mBusy = true;
    struct BusyGuard {
        bool& busy;
        ~BusyGuard() { busy = false; }
    } guard{ mBusy };

    if (!SelectSC1905Channel())
    {
        refreshTimer.Stop();
        cmbRefreshRate->SetSelection(0);
        return;
    }

    bool ok = true;
    auto read = [&](uint16_t address, uint8_t bytes, bool eeprom = false) -> std::array<uint8_t, 2> {
        std::array<uint8_t, 2> v{};
        if (ok)
            ok = board->SC1905_Read(address, v.data(), bytes, eeprom) == OpStatus::Success;
        return v;
    };
    auto be16 = [](const std::array<uint8_t, 2>& v) { return static_cast<uint16_t>((v[0] << 8) | v[1]); };

    if (full)
    {
        txtProduct->SetValue(wxString::Format("SC%u", be16(read(SC1905_PRODUCT_ID, 2))));
        const uint8_t fw0 = read(SC1905_FW_VERSION_0, 1)[0];
        const uint8_t fw1 = read(SC1905_FW_VERSION_1, 1)[0];
        const uint8_t fw2 = read(SC1905_FW_VERSION_2, 1)[0];
        txtFirmware->SetValue(wxString::Format("%i.%i.%02i.%02i", fw0 >> 4, fw0 & 0x0F, fw1, fw2));

        const uint8_t range = read(SC1905_FREQUENCY_RANGE, 1)[0];
        auto it = std::find_if(
            frequencyRanges.begin(), frequencyRanges.end(), [range](const FrequencyRange& r) { return r.code == range; });
        if (it != frequencyRanges.end())
        {
            txtFrequencyRange->SetValue(wxString::Format("%02i (%i-%i MHz)", range, it->min_MHz, it->max_MHz));
            cmbFrequencyRange->SetSelection(it - frequencyRanges.begin());
        }
        else
            txtFrequencyRange->SetValue(wxString::Format("%02i (Unknown)", range));

        const int minFreq = be16(read(SC1905_MIN_FREQUENCY, 2)) / 2;
        const int maxFreq = be16(read(SC1905_MAX_FREQUENCY, 2)) / 2;
        txtMinFrequency->SetValue(wxString::Format("%i", minFreq));
        txtMaxFrequency->SetValue(wxString::Format("%i", maxFreq));
        txtSetMinFrequency->SetValue(wxString::Format("%i", minFreq));
        txtSetMaxFrequency->SetValue(wxString::Format("%i", maxFreq));

        const int16_t maxPwrCalParam = static_cast<int16_t>(be16(read(SC1905_EE_MAX_PWR_CAL_PARAM_1A, 2, true)));
        txtOperationMode->SetValue(maxPwrCalParam == 0 ? "Optimized Correction" : "Smooth Adaptation");

        const uint8_t dutyCycle = read(SC1905_DUTY_CYCLE_FEEDBACK, 1)[0];
        txtDutyCycleFeedback->SetValue(dutyCycle ? "On" : "Off");
        cmbDutyCycleFeedback->SetSelection(dutyCycle ? 1 : 0);
        cmbAdaptationState->SetSelection(read(SC1905_ADAPTATION_STATE, 1)[0] ? 1 : 0);
        cmbCorrectionEnable->SetSelection(read(SC1905_CORRECTION_ENABLE, 1)[0] ? 1 : 0);
        const uint8_t guardBand = read(SC1905_EE_GUARD_BAND, 1, true)[0];
        if (guardBand < cmbGuardBand->GetCount())
            cmbGuardBand->SetSelection(guardBand);

        const double rfinOffset = LittleEndian16(read(SC1905_EE_RFIN_OFFSET, 2, true).data()) * pmuStep_dB;
        const double rffbOffset = LittleEndian16(read(SC1905_EE_RFFB_OFFSET, 2, true).data()) * pmuStep_dB;
        txtRFIN_Offset->SetValue(wxString::Format("%.2f", rfinOffset));
        txtRFFB_Offset->SetValue(wxString::Format("%.2f", rffbOffset));
    }

    const uint8_t status = read(SC1905_STATUS, 1)[0];
    txtStatus->SetValue(wxString(LimeRFE_8001P::SC1905_StatusToString(status).data()));

    auto center = read(SC1905_CENTER_FREQUENCY, 2);
    txtCenterFrequency->SetValue(wxString::Format("%.1f", (center[0] * 100 + center[1]) / 2.0));
    auto bandwidth = read(SC1905_SIGNAL_BANDWIDTH, 2);
    txtBandwidth->SetValue(wxString::Format("%.1f", (bandwidth[0] * 100 + bandwidth[1]) / 2.0));

    const uint8_t error = read(SC1905_ERROR_CODE, 2)[0];
    txtErrorCode->SetValue(wxString::Format("%i: %s", error, LimeRFE_8001P::SC1905_ErrorToString(error).data()));
    const uint8_t warning = read(SC1905_WARNING_CODE, 2)[0];
    txtWarningCode->SetValue(wxString::Format("%i: %s", warning, LimeRFE_8001P::SC1905_WarningToString(warning).data()));

    txtRFIN_AGC->SetValue(wxString::Format("%i", read(SC1905_RFIN_AGC, 1)[0]));
    txtRFFB_AGC->SetValue(wxString::Format("%i", read(SC1905_RFFB_AGC, 1)[0]));

    double rfinOffset = 0;
    double rffbOffset = 0;
    txtRFIN_Offset->GetValue().ToDouble(&rfinOffset);
    txtRFFB_Offset->GetValue().ToDouble(&rffbOffset);
    const double rfin = LittleEndian16(read(SC1905_RFIN_PMU, 2).data()) * pmuStep_dB;
    const double rffb = LittleEndian16(read(SC1905_RFFB_PMU, 2).data()) * pmuStep_dB;
    txtRFIN_PMU->SetValue(wxString::Format("%.2f", rfin));
    txtRFIN_Power->SetValue(wxString::Format("%.2f", rfin + rfinOffset));
    txtRFFB_PMU->SetValue(wxString::Format("%.2f", rffb));
    txtRFFB_Power->SetValue(wxString::Format("%.2f", rffb + rffbOffset));

    if (!ok)
    {
        refreshTimer.Stop();
        cmbRefreshRate->SetSelection(0);
        Check(OpStatus::IOFailure, "Reading the SC1905");
    }
}

void LimeRFE_8001P_wxgui::OnSC1905Refresh(wxCommandEvent& event)
{
    UpdateSC1905(true);
}

void LimeRFE_8001P_wxgui::OnSC1905AutoRefresh(wxCommandEvent& event)
{
    switch (cmbRefreshRate->GetSelection())
    {
    case 1:
        refreshTimer.Start(500);
        break;
    case 2:
        refreshTimer.Start(1000);
        break;
    default:
        refreshTimer.Stop();
    }
}

void LimeRFE_8001P_wxgui::OnTimer(wxTimerEvent& event)
{
    // Only while the panel is on screen
    if (!IsShownOnScreen())
        return;
    UpdateSC1905(false);
}

void LimeRFE_8001P_wxgui::OnSC1905Reset(wxCommandEvent& event)
{
    if (SelectSC1905Channel())
        Check(board->SC1905_Reset(), "Resetting the SC1905");
}

void LimeRFE_8001P_wxgui::OnSC1905FrequencyRangeChanged(wxCommandEvent& event)
{
    const FrequencyRange& r = frequencyRanges.at(cmbFrequencyRange->GetSelection());
    txtSetMinFrequency->SetValue(wxString::Format("%i", r.min_MHz));
    txtSetMaxFrequency->SetValue(wxString::Format("%i", r.max_MHz));
}

void LimeRFE_8001P_wxgui::OnSC1905ApplyFrequency(wxCommandEvent& event)
{
    long minFreq = 0;
    long maxFreq = 0;
    if (!txtSetMinFrequency->GetValue().ToLong(&minFreq) || !txtSetMaxFrequency->GetValue().ToLong(&maxFreq) || minFreq <= 0 ||
        maxFreq < minFreq || maxFreq > 0x7FFF)
    {
        wxMessageBox("The frequencies must be whole MHz, min <= max", "LimeRFE-8001P", wxICON_WARNING, this);
        return;
    }
    if (!SelectSC1905Channel())
        return;
    const FrequencyRange& r = frequencyRanges.at(cmbFrequencyRange->GetSelection());
    Check(board->SC1905_ApplyFrequency(r.code, minFreq, maxFreq), "Applying the SC1905 frequency");
}

bool LimeRFE_8001P_wxgui::SC1905Write(uint16_t address, uint8_t value, bool eeprom)
{
    if (!SelectSC1905Channel())
        return false;
    return Check(board->SC1905_Write(address, &value, 1, eeprom), wxString::Format("Writing SC1905 0x%04X", address));
}

void LimeRFE_8001P_wxgui::OnSC1905DutyCycleFeedback(wxCommandEvent& event)
{
    SC1905Write(SC1905_DUTY_CYCLE_FEEDBACK, cmbDutyCycleFeedback->GetSelection());
}

void LimeRFE_8001P_wxgui::OnSC1905AdaptationState(wxCommandEvent& event)
{
    SC1905Write(SC1905_ADAPTATION_STATE, cmbAdaptationState->GetSelection());
}

void LimeRFE_8001P_wxgui::OnSC1905CorrectionEnable(wxCommandEvent& event)
{
    if (!SC1905Write(SC1905_CORRECTION_ENABLE, cmbCorrectionEnable->GetSelection()))
        return;
    Check(board->SC1905_SpecialCommand(LimeRFE_8001P::SC1905Command::ActivateOutputs), "Activating the SC1905 outputs");
}

void LimeRFE_8001P_wxgui::OnSC1905ClearWarnings(wxCommandEvent& event)
{
    if (SelectSC1905Channel())
        Check(board->SC1905_SpecialCommand(LimeRFE_8001P::SC1905Command::ClearWarning), "Clearing the SC1905 warnings");
}

void LimeRFE_8001P_wxgui::OnSC1905GuardBand(wxCommandEvent& event)
{
    SC1905Write(SC1905_EE_GUARD_BAND, cmbGuardBand->GetSelection(), true);
}

bool LimeRFE_8001P_wxgui::SC1905WriteOffset(uint16_t eepromAddress, double offset_dB)
{
    if (!SelectSC1905Channel())
        return false;
    const int16_t code = static_cast<int16_t>(offset_dB / pmuStep_dB);
    const uint8_t value[2]{ static_cast<uint8_t>(code & 0xFF), static_cast<uint8_t>((code >> 8) & 0xFF) };
    return Check(board->SC1905_Write(eepromAddress, value, 2, true), "Writing the SC1905 power offset");
}

void LimeRFE_8001P_wxgui::OnSC1905SetOffsets(wxCommandEvent& event)
{
    double rfin = 0;
    double rffb = 0;
    if (!txtRFIN_Offset->GetValue().ToDouble(&rfin) || !txtRFFB_Offset->GetValue().ToDouble(&rffb))
    {
        wxMessageBox("Invalid offset value", "LimeRFE-8001P", wxICON_WARNING, this);
        return;
    }
    if (SC1905WriteOffset(SC1905_EE_RFIN_OFFSET, rfin) && SC1905WriteOffset(SC1905_EE_RFFB_OFFSET, rffb))
        UpdateSC1905(true);
}

void LimeRFE_8001P_wxgui::OnSC1905CalibrateRFIN(wxCommandEvent& event)
{
    double measured = 0;
    double pmu = 0;
    if (!txtCalibrateRFIN->GetValue().ToDouble(&measured) || !txtRFIN_PMU->GetValue().ToDouble(&pmu))
    {
        wxMessageBox("Enter the measured RFIN power, and read the SC1905 first", "LimeRFE-8001P", wxICON_WARNING, this);
        return;
    }
    if (SC1905WriteOffset(SC1905_EE_RFIN_OFFSET, measured - pmu))
        UpdateSC1905(true);
}

void LimeRFE_8001P_wxgui::OnSC1905CalibrateRFFB(wxCommandEvent& event)
{
    double measured = 0;
    double pmu = 0;
    if (!txtCalibrateRFFB->GetValue().ToDouble(&measured) || !txtRFFB_PMU->GetValue().ToDouble(&pmu))
    {
        wxMessageBox("Enter the measured RFFB power, and read the SC1905 first", "LimeRFE-8001P", wxICON_WARNING, this);
        return;
    }
    if (SC1905WriteOffset(SC1905_EE_RFFB_OFFSET, measured - pmu))
        UpdateSC1905(true);
}

void LimeRFE_8001P_wxgui::SC1905SetMaxPower(bool frequencyB)
{
    if (!SelectSC1905Channel())
        return;
    if (!Check(board->SC1905_SpecialCommand(frequencyB ? LimeRFE_8001P::SC1905Command::WriteMaxPowerCalParamB
                                                       : LimeRFE_8001P::SC1905Command::WriteMaxPowerCalParamA),
            "Setting the SC1905 max power"))
        return;

    // The SC1905 clears the ongoing flag when it is done
    mBusy = true;
    const uint16_t flag = frequencyB ? SC1905_MAX_PWR_CAL_ONGOING_B : SC1905_MAX_PWR_CAL_ONGOING_A;
    wxProgressDialog progress("LimeRFE-8001P", "Setting max power. Please wait...", 100, this, wxPD_APP_MODAL | wxPD_CAN_ABORT);
    OpStatus status = OpStatus::Success;
    while (true)
    {
        uint8_t value = 0;
        status = board->SC1905_Read(flag, &value, 1);
        if (status != OpStatus::Success || value == 0)
            break;
        if (!progress.Pulse())
        {
            status = OpStatus::Aborted;
            break;
        }
        wxMilliSleep(500);
    }
    mBusy = false;
    if (status != OpStatus::Aborted)
        Check(status, "Waiting for the SC1905 max power calibration");
}

void LimeRFE_8001P_wxgui::OnSC1905SetMaxPowerA(wxCommandEvent& event)
{
    SC1905SetMaxPower(false);
}

void LimeRFE_8001P_wxgui::OnSC1905SetMaxPowerB(wxCommandEvent& event)
{
    SC1905SetMaxPower(true);
}

void LimeRFE_8001P_wxgui::OnSC1905ClearMaxPower(wxCommandEvent& event)
{
    if (!SelectSC1905Channel())
        return;
    for (auto command :
        { LimeRFE_8001P::SC1905Command::ClearMaxPowerCalParamA, LimeRFE_8001P::SC1905Command::ClearMaxPowerCalParamB })
    {
        if (!Check(board->SC1905_SpecialCommand(command), "Clearing the SC1905 max power"))
            return;
        wxMilliSleep(100);
        bool done = false;
        for (int i = 0; i < maxPowerClearAttempts && !done; ++i)
        {
            uint8_t value = 0;
            if (!Check(board->SC1905_Read(SC1905_MAX_PWR_CLEAR_ONGOING, &value, 1), "Clearing the SC1905 max power"))
                return;
            done = value == 0;
            if (!done)
                wxMilliSleep(100);
        }
        if (!done)
        {
            wxMessageBox("The SC1905 did not finish clearing the max power parameter", "LimeRFE-8001P", wxICON_ERROR, this);
            return;
        }
    }
}

void LimeRFE_8001P_wxgui::OnSC1905EEPROMRead(wxCommandEvent& event)
{
    unsigned long address = 0;
    if (!txtEEPROMAddress->GetValue().ToULong(&address, 16) || address > 0xFFFF)
    {
        wxMessageBox("Invalid EEPROM address", "LimeRFE-8001P", wxICON_WARNING, this);
        return;
    }
    if (!SelectSC1905Channel())
        return;
    const int type = cmbEEPROMType->GetSelection();
    const uint8_t bytes = (type == EE_UINT16 || type == EE_INT16) ? 2 : 1;
    uint8_t v[2]{};
    if (!Check(board->SC1905_Read(address, v, bytes, true), "Reading the SC1905 EEPROM"))
        return;
    long value = 0;
    switch (type)
    {
    case EE_UINT8:
        value = v[0];
        break;
    case EE_INT8:
        value = static_cast<int8_t>(v[0]);
        break;
    case EE_UINT16:
        value = static_cast<uint16_t>(LittleEndian16(v));
        break;
    case EE_INT16:
        value = LittleEndian16(v);
        break;
    }
    txtEEPROMValue->SetValue(wxString::Format("%ld", value));
}

void LimeRFE_8001P_wxgui::OnSC1905EEPROMWrite(wxCommandEvent& event)
{
    unsigned long address = 0;
    long value = 0;
    if (!txtEEPROMAddress->GetValue().ToULong(&address, 16) || address > 0xFFFF || !txtEEPROMValue->GetValue().ToLong(&value))
    {
        wxMessageBox("Invalid EEPROM address or value", "LimeRFE-8001P", wxICON_WARNING, this);
        return;
    }
    const int type = cmbEEPROMType->GetSelection();
    const uint8_t bytes = (type == EE_UINT16 || type == EE_INT16) ? 2 : 1;
    // Little endian, as the SC1905 EEPROM parameters are stored
    const uint8_t v[2]{ static_cast<uint8_t>(value & 0xFF), static_cast<uint8_t>((value >> 8) & 0xFF) };
    if (!SelectSC1905Channel())
        return;
    Check(board->SC1905_Write(address, v, bytes, true), "Writing the SC1905 EEPROM");
}
