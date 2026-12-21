#include "SC1905_wxgui.h"

#include "SOC_GUIFactory.h"
#include "chips/SC1905/SC1905.h"
#include "limesuiteng/Logger.h"
#include "limesuiteng/ToString.h"

#include <wx/button.h>
#include <wx/choice.h>
#include <wx/msgdlg.h>
#include <wx/progdlg.h>
#include <wx/sizer.h>
#include <wx/statbox.h>
#include <wx/stattext.h>
#include <wx/textctrl.h>
#include <wx/utils.h>

#include <initializer_list>

using namespace lime;

static bool sc1905_gui_isRegistered = RegisterToFactory<SOC_GUIFactory, &SC1905_wxgui::Create>(SC1905::DeviceTreeClass);

namespace {

constexpr int defaultFrequencyRangeIndex = 3;
constexpr const char* title = "SC1905";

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

// wxWidgets 3.0's wxArrayString has no std::initializer_list constructor
using Names = std::initializer_list<const char*>;

wxChoice* NewChoice(wxWindow* parent, Names names, int selection = 0)
{
    wxArrayString items;
    for (const char* name : names)
        items.Add(name);
    return NewChoice(parent, items, selection);
}

wxString RangeText(const SC1905::FrequencyRange& r)
{
    return wxString::Format("%02i (%i-%i MHz)", r.code, r.min_MHz, r.max_MHz);
}

/// @brief Sets a flag for the scope, so the refresh timer skips its turns meanwhile.
struct BusyGuard {
    explicit BusyGuard(bool& b)
        : busy(b)
    {
        busy = true;
    }
    ~BusyGuard() { busy = false; }
    bool& busy;
};

} // namespace

ISOCPanel* SC1905_wxgui::Create(wxWindow* parent, wxWindowID id)
{
    return new SC1905_wxgui(parent, id);
}

SC1905_wxgui::SC1905_wxgui(wxWindow* parent, wxWindowID id, const wxPoint& pos, const wxSize& size, long style)
    : ISOCPanel(parent, id, pos, size, style)
    , chip(nullptr)
    , mBusy(false)
    , refreshTimer(this)
{
    wxFlexGridSizer* mainSizer = new wxFlexGridSizer(0, 1, 5, 5);

    // Refresh
    wxBoxSizer* top = new wxBoxSizer(wxHORIZONTAL);
    wxButton* btnRefresh = new wxButton(this, wxID_ANY, "Read all");
    btnRefresh->SetToolTip("Read the SC1905 state, and the settings below");
    btnRefresh->Bind(wxEVT_BUTTON, &SC1905_wxgui::OnRefresh, this);
    top->Add(btnRefresh, 0, wxALL, 2);
    top->Add(new wxStaticText(this, wxID_ANY, "Auto refresh:"), 0, wxALIGN_CENTER_VERTICAL | wxALL, 2);
    cmbRefreshRate = NewChoice(this, { "Off", "0.5 s", "1 s" });
    cmbRefreshRate->Bind(wxEVT_CHOICE, &SC1905_wxgui::OnAutoRefresh, this);
    top->Add(cmbRefreshRate, 0, wxALL, 2);
    wxButton* btnReset = new wxButton(this, wxID_ANY, "Reset RFPAL");
    btnReset->Bind(wxEVT_BUTTON, &SC1905_wxgui::OnReset, this);
    top->Add(btnReset, 0, wxALL, 2);
    mainSizer->Add(top);

    wxBoxSizer* columns = new wxBoxSizer(wxHORIZONTAL);

    // IC configuration and status
    wxStaticBoxSizer* infoBox = new wxStaticBoxSizer(wxVERTICAL, this, "Status");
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
    wxStaticBoxSizer* pmuBox = new wxStaticBoxSizer(wxVERTICAL, this, "Power [dBm]: PMU + offset = power");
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
                         void (SC1905_wxgui::*handler)(wxCommandEvent&)) {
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
    addPmuRow("RFIN", txtRFIN_PMU, txtRFIN_Offset, txtRFIN_Power, txtCalibrateRFIN, &SC1905_wxgui::OnCalibrateRFIN);
    addPmuRow("RFFB", txtRFFB_PMU, txtRFFB_Offset, txtRFFB_Power, txtCalibrateRFFB, &SC1905_wxgui::OnCalibrateRFFB);
    pmuBox->Add(pmu, 0, wxALL, 5);
    wxButton* btnSetOffsets = new wxButton(pp, wxID_ANY, "Set offsets");
    btnSetOffsets->SetToolTip("Write both offsets to the SC1905 EEPROM");
    btnSetOffsets->Bind(wxEVT_BUTTON, &SC1905_wxgui::OnSetOffsets, this);
    pmuBox->Add(btnSetOffsets, 0, wxALL, 2);
    right->Add(pmuBox, 0, wxEXPAND);

    // Application configuration
    wxStaticBoxSizer* confBox = new wxStaticBoxSizer(wxVERTICAL, this, "Configure application");
    wxWindow* cp = confBox->GetStaticBox();
    wxFlexGridSizer* conf = new wxFlexGridSizer(0, 2, 3, 5);
    wxArrayString ranges;
    for (const auto& r : SC1905::FrequencyRanges)
        ranges.Add(RangeText(r));
    conf->Add(new wxStaticText(cp, wxID_ANY, "Frequency range"), 0, wxALIGN_CENTER_VERTICAL);
    cmbFrequencyRange = NewChoice(cp, ranges, defaultFrequencyRangeIndex);
    cmbFrequencyRange->Bind(wxEVT_CHOICE, &SC1905_wxgui::OnFrequencyRangeChanged, this);
    conf->Add(cmbFrequencyRange);
    conf->Add(new wxStaticText(cp, wxID_ANY, "Min frequency [MHz]"), 0, wxALIGN_CENTER_VERTICAL);
    txtSetMinFrequency = new wxTextCtrl(cp, wxID_ANY, "1950");
    conf->Add(txtSetMinFrequency);
    conf->Add(new wxStaticText(cp, wxID_ANY, "Max frequency [MHz]"), 0, wxALIGN_CENTER_VERTICAL);
    txtSetMaxFrequency = new wxTextCtrl(cp, wxID_ANY, "2050");
    conf->Add(txtSetMaxFrequency);
    conf->AddSpacer(1);
    wxButton* btnApplyFreq = new wxButton(cp, wxID_ANY, "Apply frequency");
    btnApplyFreq->Bind(wxEVT_BUTTON, &SC1905_wxgui::OnApplyFrequency, this);
    conf->Add(btnApplyFreq);

    auto addSetting = [&](const wxString& label, Names items, void (SC1905_wxgui::*handler)(wxCommandEvent&)) {
        conf->Add(new wxStaticText(cp, wxID_ANY, label), 0, wxALIGN_CENTER_VERTICAL);
        wxChoice* choice = NewChoice(cp, items);
        choice->Bind(wxEVT_CHOICE, handler, this);
        conf->Add(choice);
        return choice;
    };
    cmbDutyCycleFeedback = addSetting("Duty cycled feedback", { "Off", "On" }, &SC1905_wxgui::OnDutyCycleFeedback);
    cmbAdaptationState = addSetting("Adaptation state", { "Frozen", "Running" }, &SC1905_wxgui::OnAdaptationState);
    cmbCorrectionEnable = addSetting("Correction", { "Disabled", "FW Control" }, &SC1905_wxgui::OnCorrectionEnable);
    cmbGuardBand =
        addSetting("Guard band", { "20% of SBW", "0.5 MHz", "1 MHz", "1.5 MHz", "2 MHz", "2.5 MHz" }, &SC1905_wxgui::OnGuardBand);
    confBox->Add(conf, 0, wxALL, 5);

    wxBoxSizer* calButtons = new wxBoxSizer(wxHORIZONTAL);
    auto addCalButton = [&](const wxString& label, void (SC1905_wxgui::*handler)(wxCommandEvent&), const wxString& tip) {
        wxButton* btn = new wxButton(cp, wxID_ANY, label);
        btn->SetToolTip(tip);
        btn->Bind(wxEVT_BUTTON, handler, this);
        calButtons->Add(btn, 0, wxALL, 2);
    };
    addCalButton("Clear warnings", &SC1905_wxgui::OnClearWarnings, "");
    addCalButton("Set max power A", &SC1905_wxgui::OnSetMaxPowerA, "Store the max power calibration parameter A");
    addCalButton("Set max power B", &SC1905_wxgui::OnSetMaxPowerB, "Store the max power calibration parameter B");
    addCalButton("Clear max power", &SC1905_wxgui::OnClearMaxPower, "Clear both max power calibration parameters");
    confBox->Add(calButtons);
    right->Add(confBox, 0, wxEXPAND);

    // Raw EEPROM access
    wxStaticBoxSizer* eeBox = new wxStaticBoxSizer(wxHORIZONTAL, this, "EEPROM");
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
    btnEERead->Bind(wxEVT_BUTTON, &SC1905_wxgui::OnEEPROMRead, this);
    eeBox->Add(btnEERead, 0, wxALL, 2);
    wxButton* btnEEWrite = new wxButton(ep, wxID_ANY, "Write");
    btnEEWrite->Bind(wxEVT_BUTTON, &SC1905_wxgui::OnEEPROMWrite, this);
    eeBox->Add(btnEEWrite, 0, wxALL, 2);
    right->Add(eeBox, 0, wxEXPAND);

    columns->Add(right, 0, wxALL, 2);
    mainSizer->Add(columns);

    Bind(wxEVT_TIMER, &SC1905_wxgui::OnTimer, this, refreshTimer.GetId());

    SetSizer(mainSizer);
    mainSizer->Fit(this);
    mainSizer->SetSizeHints(this);
}

SC1905_wxgui::~SC1905_wxgui()
{
    refreshTimer.Stop();
}

bool SC1905_wxgui::Initialize(void* soc)
{
    return Initialize(reinterpret_cast<SC1905*>(soc));
}

bool SC1905_wxgui::Initialize(SC1905* pChip)
{
    StopAutoRefresh();
    chip = pChip;
    return chip != nullptr;
}

void SC1905_wxgui::UpdateGUI()
{
}

bool SC1905_wxgui::Check(OpStatus status, const wxString& what)
{
    if (status == OpStatus::Success)
        return true;
    wxString message = what + ": " + wxString(ToString(status));
    const std::string& details = lime::GetLastErrorMessage();
    if (!details.empty())
        message += "\n" + wxString(details);
    wxMessageBox(message, title, wxICON_ERROR, this);
    return false;
}

void SC1905_wxgui::StopAutoRefresh()
{
    refreshTimer.Stop();
    cmbRefreshRate->SetSelection(0);
}

void SC1905_wxgui::Update(bool full)
{
    if (!chip || mBusy)
        return;
    BusyGuard guard(mBusy);

    // Reads until the first failure, the rest read as zeros
    OpStatus status = OpStatus::Success;
    auto ok = [&](OpStatus s) {
        if (status == OpStatus::Success)
            status = s;
    };
    auto read8 = [&](uint16_t address, bool eeprom = false) {
        uint8_t v = 0;
        if (status == OpStatus::Success)
            ok(chip->Read8(address, v, eeprom));
        return v;
    };
    auto readBE16 = [&](uint16_t address, bool eeprom = false) {
        uint16_t v = 0;
        if (status == OpStatus::Success)
            ok(chip->ReadBE16(address, v, eeprom));
        return v;
    };

    if (full)
    {
        txtProduct->SetValue(wxString::Format("SC%u", readBE16(SC1905::PRODUCT_ID)));
        std::string firmware;
        if (status == OpStatus::Success)
            ok(chip->GetFirmwareVersion(firmware));
        txtFirmware->SetValue(firmware);

        const uint8_t range = read8(SC1905::FREQUENCY_RANGE);
        if (const SC1905::FrequencyRange* r = SC1905::FindFrequencyRange(range))
        {
            txtFrequencyRange->SetValue(RangeText(*r));
            cmbFrequencyRange->SetSelection(r - SC1905::FrequencyRanges.data());
        }
        else
            txtFrequencyRange->SetValue(wxString::Format("%02i (Unknown)", range));

        const int minFreq = readBE16(SC1905::MIN_FREQUENCY) / 2;
        const int maxFreq = readBE16(SC1905::MAX_FREQUENCY) / 2;
        txtMinFrequency->SetValue(wxString::Format("%i", minFreq));
        txtMaxFrequency->SetValue(wxString::Format("%i", maxFreq));
        txtSetMinFrequency->SetValue(wxString::Format("%i", minFreq));
        txtSetMaxFrequency->SetValue(wxString::Format("%i", maxFreq));

        const uint16_t maxPwrCalParam = readBE16(SC1905::EE_MAX_PWR_CAL_PARAM_1A, true);
        txtOperationMode->SetValue(maxPwrCalParam == 0 ? "Optimized Correction" : "Smooth Adaptation");

        const uint8_t dutyCycle = read8(SC1905::DUTY_CYCLE_FEEDBACK);
        txtDutyCycleFeedback->SetValue(dutyCycle ? "On" : "Off");
        cmbDutyCycleFeedback->SetSelection(dutyCycle ? 1 : 0);
        cmbAdaptationState->SetSelection(read8(SC1905::ADAPTATION_STATE) ? 1 : 0);
        cmbCorrectionEnable->SetSelection(read8(SC1905::CORRECTION_ENABLE) ? 1 : 0);
        const uint8_t guardBand = read8(SC1905::EE_GUARD_BAND, true);
        if (guardBand < cmbGuardBand->GetCount())
            cmbGuardBand->SetSelection(guardBand);

        double rfinOffset = 0;
        double rffbOffset = 0;
        if (status == OpStatus::Success)
            ok(chip->GetPowerOffset(SC1905::PowerInput::RFIN, rfinOffset));
        if (status == OpStatus::Success)
            ok(chip->GetPowerOffset(SC1905::PowerInput::RFFB, rffbOffset));
        txtRFIN_Offset->SetValue(wxString::Format("%.2f", rfinOffset));
        txtRFFB_Offset->SetValue(wxString::Format("%.2f", rffbOffset));
    }

    txtStatus->SetValue(wxString(SC1905::StatusToString(read8(SC1905::STATUS)).data()));

    double center = 0;
    double bandwidth = 0;
    if (status == OpStatus::Success)
        ok(chip->ReadFrequency_MHz(SC1905::CENTER_FREQUENCY, center));
    if (status == OpStatus::Success)
        ok(chip->ReadFrequency_MHz(SC1905::SIGNAL_BANDWIDTH, bandwidth));
    txtCenterFrequency->SetValue(wxString::Format("%.1f", center));
    txtBandwidth->SetValue(wxString::Format("%.1f", bandwidth));

    const uint8_t error = readBE16(SC1905::ERROR_CODE) >> 8;
    txtErrorCode->SetValue(wxString::Format("%i: %s", error, SC1905::ErrorToString(error).data()));
    const uint8_t warning = readBE16(SC1905::WARNING_CODE) >> 8;
    txtWarningCode->SetValue(wxString::Format("%i: %s", warning, SC1905::WarningToString(warning).data()));

    txtRFIN_AGC->SetValue(wxString::Format("%i", read8(SC1905::RFIN_AGC)));
    txtRFFB_AGC->SetValue(wxString::Format("%i", read8(SC1905::RFFB_AGC)));

    double rfinOffset = 0;
    double rffbOffset = 0;
    txtRFIN_Offset->GetValue().ToDouble(&rfinOffset);
    txtRFFB_Offset->GetValue().ToDouble(&rffbOffset);
    double rfin = 0;
    double rffb = 0;
    if (status == OpStatus::Success)
        ok(chip->ReadPMU(SC1905::PowerInput::RFIN, rfin));
    if (status == OpStatus::Success)
        ok(chip->ReadPMU(SC1905::PowerInput::RFFB, rffb));
    txtRFIN_PMU->SetValue(wxString::Format("%.2f", rfin));
    txtRFIN_Power->SetValue(wxString::Format("%.2f", rfin + rfinOffset));
    txtRFFB_PMU->SetValue(wxString::Format("%.2f", rffb));
    txtRFFB_Power->SetValue(wxString::Format("%.2f", rffb + rffbOffset));

    if (status != OpStatus::Success)
    {
        StopAutoRefresh();
        Check(status, "Reading the SC1905");
    }
}

void SC1905_wxgui::OnRefresh(wxCommandEvent& event)
{
    Update(true);
}

void SC1905_wxgui::OnAutoRefresh(wxCommandEvent& event)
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

void SC1905_wxgui::OnTimer(wxTimerEvent& event)
{
    // Only while the panel is on screen
    if (!IsShownOnScreen())
        return;
    Update(false);
}

void SC1905_wxgui::OnReset(wxCommandEvent& event)
{
    if (chip)
        Check(chip->Reset(), "Resetting the SC1905");
}

void SC1905_wxgui::OnFrequencyRangeChanged(wxCommandEvent& event)
{
    const SC1905::FrequencyRange& r = SC1905::FrequencyRanges.at(cmbFrequencyRange->GetSelection());
    txtSetMinFrequency->SetValue(wxString::Format("%i", r.min_MHz));
    txtSetMaxFrequency->SetValue(wxString::Format("%i", r.max_MHz));
}

void SC1905_wxgui::OnApplyFrequency(wxCommandEvent& event)
{
    long minFreq = 0;
    long maxFreq = 0;
    if (!txtSetMinFrequency->GetValue().ToLong(&minFreq) || !txtSetMaxFrequency->GetValue().ToLong(&maxFreq) || minFreq <= 0 ||
        maxFreq < minFreq || maxFreq > 0x7FFF)
    {
        wxMessageBox("The frequencies must be whole MHz, min <= max", title, wxICON_WARNING, this);
        return;
    }
    if (!chip)
        return;
    const SC1905::FrequencyRange& r = SC1905::FrequencyRanges.at(cmbFrequencyRange->GetSelection());
    Check(chip->ApplyFrequency(r.code, minFreq, maxFreq), "Applying the SC1905 frequency");
}

bool SC1905_wxgui::Write(uint16_t address, uint8_t value, bool eeprom)
{
    if (!chip)
        return false;
    return Check(chip->Write8(address, value, eeprom), wxString::Format("Writing SC1905 0x%04X", address));
}

void SC1905_wxgui::OnDutyCycleFeedback(wxCommandEvent& event)
{
    Write(SC1905::DUTY_CYCLE_FEEDBACK, cmbDutyCycleFeedback->GetSelection());
}

void SC1905_wxgui::OnAdaptationState(wxCommandEvent& event)
{
    Write(SC1905::ADAPTATION_STATE, cmbAdaptationState->GetSelection());
}

void SC1905_wxgui::OnCorrectionEnable(wxCommandEvent& event)
{
    if (!Write(SC1905::CORRECTION_ENABLE, cmbCorrectionEnable->GetSelection()))
        return;
    Check(chip->SpecialCommand(SC1905::Command::ActivateOutputs), "Activating the SC1905 outputs");
}

void SC1905_wxgui::OnClearWarnings(wxCommandEvent& event)
{
    if (chip)
        Check(chip->SpecialCommand(SC1905::Command::ClearWarning), "Clearing the SC1905 warnings");
}

void SC1905_wxgui::OnGuardBand(wxCommandEvent& event)
{
    Write(SC1905::EE_GUARD_BAND, cmbGuardBand->GetSelection(), true);
}

void SC1905_wxgui::OnSetOffsets(wxCommandEvent& event)
{
    double rfin = 0;
    double rffb = 0;
    if (!txtRFIN_Offset->GetValue().ToDouble(&rfin) || !txtRFFB_Offset->GetValue().ToDouble(&rffb))
    {
        wxMessageBox("Invalid offset value", title, wxICON_WARNING, this);
        return;
    }
    if (!chip)
        return;
    if (Check(chip->SetPowerOffset(SC1905::PowerInput::RFIN, rfin), "Writing the SC1905 RFIN power offset") &&
        Check(chip->SetPowerOffset(SC1905::PowerInput::RFFB, rffb), "Writing the SC1905 RFFB power offset"))
        Update(true);
}

void SC1905_wxgui::Calibrate(bool rfin)
{
    wxTextCtrl* txtMeasured = rfin ? txtCalibrateRFIN : txtCalibrateRFFB;
    wxTextCtrl* txtPmu = rfin ? txtRFIN_PMU : txtRFFB_PMU;
    double measured = 0;
    double pmu = 0;
    if (!txtMeasured->GetValue().ToDouble(&measured) || !txtPmu->GetValue().ToDouble(&pmu))
    {
        wxMessageBox(wxString::Format("Enter the measured %s power, and read the SC1905 first", rfin ? "RFIN" : "RFFB"),
            title,
            wxICON_WARNING,
            this);
        return;
    }
    if (!chip)
        return;
    if (Check(chip->SetPowerOffset(rfin ? SC1905::PowerInput::RFIN : SC1905::PowerInput::RFFB, measured - pmu),
            "Writing the SC1905 power offset"))
        Update(true);
}

void SC1905_wxgui::OnCalibrateRFIN(wxCommandEvent& event)
{
    Calibrate(true);
}

void SC1905_wxgui::OnCalibrateRFFB(wxCommandEvent& event)
{
    Calibrate(false);
}

void SC1905_wxgui::SetMaxPower(bool frequencyB)
{
    if (!chip)
        return;
    if (!Check(chip->SpecialCommand(frequencyB ? SC1905::Command::WriteMaxPowerCalParamB : SC1905::Command::WriteMaxPowerCalParamA),
            "Setting the SC1905 max power"))
        return;

    // The SC1905 clears the ongoing flag when it is done
    OpStatus status = OpStatus::Success;
    {
        BusyGuard guard(mBusy);
        wxProgressDialog progress(title, "Setting max power. Please wait...", 100, this, wxPD_APP_MODAL | wxPD_CAN_ABORT);
        while (true)
        {
            bool ongoing = false;
            status = chip->IsMaxPowerCalibrationOngoing(frequencyB, ongoing);
            if (status != OpStatus::Success || !ongoing)
                break;
            if (!progress.Pulse())
            {
                status = OpStatus::Aborted;
                break;
            }
            wxMilliSleep(500);
        }
    }
    if (status != OpStatus::Aborted)
        Check(status, "Waiting for the SC1905 max power calibration");
}

void SC1905_wxgui::OnSetMaxPowerA(wxCommandEvent& event)
{
    SetMaxPower(false);
}

void SC1905_wxgui::OnSetMaxPowerB(wxCommandEvent& event)
{
    SetMaxPower(true);
}

void SC1905_wxgui::OnClearMaxPower(wxCommandEvent& event)
{
    if (!chip)
        return;
    wxBusyCursor busy;
    BusyGuard guard(mBusy);
    Check(chip->ClearMaxPowerCalibration(), "Clearing the SC1905 max power");
}

void SC1905_wxgui::OnEEPROMRead(wxCommandEvent& event)
{
    unsigned long address = 0;
    if (!txtEEPROMAddress->GetValue().ToULong(&address, 16) || address > 0xFFFF)
    {
        wxMessageBox("Invalid EEPROM address", title, wxICON_WARNING, this);
        return;
    }
    if (!chip)
        return;
    const int type = cmbEEPROMType->GetSelection();
    long value = 0;
    if (type == EE_UINT16 || type == EE_INT16)
    {
        uint16_t v = 0;
        if (!Check(chip->ReadLE16(address, v, true), "Reading the SC1905 EEPROM"))
            return;
        value = type == EE_INT16 ? static_cast<int16_t>(v) : v;
    }
    else
    {
        uint8_t v = 0;
        if (!Check(chip->Read8(address, v, true), "Reading the SC1905 EEPROM"))
            return;
        value = type == EE_INT8 ? static_cast<int8_t>(v) : v;
    }
    txtEEPROMValue->SetValue(wxString::Format("%ld", value));
}

void SC1905_wxgui::OnEEPROMWrite(wxCommandEvent& event)
{
    unsigned long address = 0;
    long value = 0;
    if (!txtEEPROMAddress->GetValue().ToULong(&address, 16) || address > 0xFFFF || !txtEEPROMValue->GetValue().ToLong(&value))
    {
        wxMessageBox("Invalid EEPROM address or value", title, wxICON_WARNING, this);
        return;
    }
    if (!chip)
        return;
    const int type = cmbEEPROMType->GetSelection();
    // Little endian, as the SC1905 EEPROM parameters are stored
    const OpStatus status = (type == EE_UINT16 || type == EE_INT16) ? chip->WriteLE16(address, static_cast<uint16_t>(value), true)
                                                                    : chip->Write8(address, static_cast<uint8_t>(value), true);
    Check(status, "Writing the SC1905 EEPROM");
}
