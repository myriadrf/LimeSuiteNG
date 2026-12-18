#include "lms8001_pnlPLLProfiles_view.h"

#include <wx/button.h>
#include <wx/checkbox.h>
#include <wx/combobox.h>
#include <wx/msgdlg.h>
#include <wx/radiobox.h>
#include <wx/sizer.h>
#include <wx/spinctrl.h>
#include <wx/statbox.h>
#include <wx/stattext.h>
#include <wx/textctrl.h>
#include <wx/wupdlock.h>

#include "chips/LMS8001/LMS8001_parameters.h"

using namespace lime;

namespace {

const LMS8Parameter* const LO_OUTPUT_ENABLE[] = {
    &PLL_LODIST_EN_OUT0_n, &PLL_LODIST_EN_OUT1_n, &PLL_LODIST_EN_OUT2_n, &PLL_LODIST_EN_OUT3_n
};
const LMS8Parameter* const LO_OUTPUT_DIV1[] = {
    &PLL_LODIST_FSP_OUT02_n, &PLL_LODIST_FSP_OUT12_n, &PLL_LODIST_FSP_OUT22_n, &PLL_LODIST_FSP_OUT32_n
};
const LMS8Parameter* const LO_OUTPUT_PHASE[] = {
    &PLL_LODIST_FSP_OUT010_n, &PLL_LODIST_FSP_OUT110_n, &PLL_LODIST_FSP_OUT210_n, &PLL_LODIST_FSP_OUT310_n
};
const LMS8Parameter* const FAST_LOCK_LO_OUTPUT_ENABLE[] = {
    &FLOCK_LODIST_EN_OUT0_n, &FLOCK_LODIST_EN_OUT1_n, &FLOCK_LODIST_EN_OUT2_n, &FLOCK_LODIST_EN_OUT3_n
};

/// @brief Replaces the combo box items, keeping the selection
void SetItems(wxComboBox* comboBox, const wxArrayString& items)
{
    if (comboBox->GetStrings() == items)
        return;
    const int selection = comboBox->GetSelection();
    comboBox->Set(items);
    comboBox->SetSelection(selection);
}

void SetLabelIfChanged(wxStaticText* text, const wxString& label)
{
    if (text->GetLabel() != label)
        text->SetLabel(label);
}

/// @brief Parses a positive number from the text control, shows an error and returns false when it is not one
bool ParsePositive(wxTextCtrl* textCtrl, const wxString& name, double& value)
{
    if (!textCtrl->GetValue().ToDouble(&value))
    {
        wxMessageBox(name + " value should be a number", "Error");
        return false;
    }
    if (value <= 0)
    {
        wxMessageBox(name + " value should be > 0", "Error");
        return false;
    }
    return true;
}

} // namespace

lms8001_pnlPLLProfiles_view::lms8001_pnlPLLProfiles_view(
    wxWindow* parent, wxWindowID id, const wxPoint& pos, const wxSize& size, long style)
    : ILMS8001Tab(parent, id, pos, size, style)
{
    wxBoxSizer* mainSizer = new wxBoxSizer(wxHORIZONTAL);
    mainSizer->Add(CreateProfileStatus(), 0, wxEXPAND);

    wxStaticBoxSizer* configSizer = new wxStaticBoxSizer(wxVERTICAL, this, "Profile Configuration");
    configSizer->Add(CreateProfileConfiguration(configSizer->GetStaticBox()), 0, wxEXPAND);
    mainSizer->Add(configSizer, 0, wxEXPAND | wxALL, 2);

    mainSizer->Add(CreateTuning(), 0, wxEXPAND | wxALL, 2);

    SetSizerAndFit(mainSizer);
    UpdateTooltips();
}

wxSizer* lms8001_pnlPLLProfiles_view::CreateProfileStatus()
{
    wxBoxSizer* sizer = new wxBoxSizer(wxVERTICAL);

    wxArrayString profiles;
    for (int profile = 0; profile < LMS8001::PLL_PROFILE_COUNT; ++profile)
        profiles.push_back(wxString::Format("%i", profile));
    rgrProfile = new wxRadioBox(
        this, wxID_ANY, "Profile", wxDefaultPosition, wxDefaultSize, profiles, LMS8001::PLL_PROFILE_COUNT, wxRA_SPECIFY_ROWS);
    rgrProfile->Bind(wxEVT_RADIOBOX, &lms8001_pnlPLLProfiles_view::OnSwitchProfile, this);
    sizer->Add(rgrProfile, 0, wxEXPAND | wxALL, 2);

    wxStaticBoxSizer* statusSizer = new wxStaticBoxSizer(wxVERTICAL, this, wxEmptyString);
    wxWindow* statusBox = statusSizer->GetStaticBox();
    AddLabel(statusBox, statusSizer, "Active\nProfile\nStatus:");
    AddCheckBox(statusBox, statusSizer, VTUNE_HIGH, "High")->Disable();
    AddCheckBox(statusBox, statusSizer, VTUNE_LOW, "Low")->Disable();
    AddCheckBox(statusBox, statusSizer, PLL_LOCK, "Lock")->Disable();
    sizer->Add(statusSizer, 0, wxEXPAND | wxALL, 2);

    wxStaticBoxSizer* frequencySizer = new wxStaticBoxSizer(wxVERTICAL, this, "PLL Freq.");
    txtPLLFrequency = new wxStaticText(frequencySizer->GetStaticBox(), wxID_ANY, "0.0000");
    frequencySizer->Add(txtPLLFrequency, 0, wxALL, 2);
    AddLabel(frequencySizer->GetStaticBox(), frequencySizer, "GHz");
    sizer->Add(frequencySizer, 0, wxEXPAND | wxALL, 2);
    return sizer;
}

wxSizer* lms8001_pnlPLLProfiles_view::CreateProfileConfiguration(wxWindow* parent)
{
    wxFlexGridSizer* sizer = new wxFlexGridSizer(0, 4, 0, 0);
    auto addBox = [&](const wxString& title) {
        wxStaticBoxSizer* boxSizer = new wxStaticBoxSizer(wxVERTICAL, parent, title);
        sizer->Add(boxSizer, 0, wxEXPAND | wxALL, 2);
        return boxSizer;
    };
    auto addGrid = [](wxStaticBoxSizer* boxSizer) {
        wxFlexGridSizer* grid = new wxFlexGridSizer(0, 2, 0, 0);
        boxSizer->Add(grid, 0, wxEXPAND);
        return grid;
    };

    // Pulse and offset lists are filled with the currents when the parameters are read
    const wxArrayString currentPlaceholders = [] {
        wxArrayString items;
        for (int i = 0; i < 64; ++i)
            items.push_back(wxString::Format("%i", i));
        return items;
    }();
    // Loop filter resistor [kOhm] and capacitor [pF] values of the codes
    wxArrayString R3Values = MakeChoices({ "Open" });
    wxArrayString R2Values = MakeChoices({ "Open" });
    for (int i = 1; i < 16; ++i)
    {
        R3Values.push_back(wxString::Format("%.3f", 14.9 / i));
        R2Values.push_back(wxString::Format("%.3f", 24.6 / i));
    }
    wxArrayString C1Values;
    wxArrayString C2Values;
    wxArrayString C3Values;
    for (int i = 0; i < 16; ++i)
    {
        C1Values.push_back(wxString::Format("%.3f", 1.2 * i));
        C2Values.push_back(wxString::Format("%.2f", 10.0 * i + 150.0));
        C3Values.push_back(wxString::Format("%.3f", 1.2 * i + 4.8));
    }
    const wxArrayString feedForwardModuli = MakeChoices({ "No division", "Div by 2", "Div by 4", "Div by 8" });

    wxStaticBoxSizer* enableSizer = addBox("Enable");
    const std::pair<const LMS8Parameter*, const char*> enables[] = {
        { &PLL_LODIST_EN_BIAS_n, "LODIST_EN_BIAS" },
        { &PLL_LODIST_EN_DIV2IQ_n, "LODIST_EN_DIV2IQ" },
        { &PLL_EN_VTUNE_COMP_n, "EN_VTUNE_COMP" },
        { &PLL_EN_LD_n, "EN_LD" },
        { &PLL_EN_PFD_n, "EN_PFD" },
        { &PLL_EN_CP_n, "EN_CP" },
        { &PLL_EN_CPOFS_n, "EN_CPOFS" },
        { &PLL_EN_VCO_n, "EN_VCO" },
        { &PLL_EN_FFDIV_n, "EN_FFDIV" },
        { &PLL_EN_FB_PDIV2_n, "EN_FB_PDIV2" },
        { &PLL_EN_FFCORE_n, "EN_FFCORE" },
        { &PLL_EN_FBDIV_n, "EN_FBDIV" },
        { &PLL_SDM_CLK_EN_n, "SDM_CLK_EN" },
    };
    for (const auto& [param, label] : enables)
        AddCheckBox(enableSizer->GetStaticBox(), enableSizer, *param, label);

    wxStaticBoxSizer* chargePumpSizer = addBox("Charge Pump");
    wxWindow* chargePumpBox = chargePumpSizer->GetStaticBox();
    AddCheckBox(chargePumpBox, chargePumpSizer, FLIP_n, "FLIP");
    wxFlexGridSizer* chargePumpGrid = addGrid(chargePumpSizer);
    AddSpinCtrl(chargePumpBox, chargePumpGrid, DEL_n, "DEL");
    cmbPulse = AddComboBox(chargePumpBox, chargePumpGrid, PULSE_n, currentPlaceholders, wxT("PULSE [µA]"));
    cmbOffset = AddComboBox(chargePumpBox, chargePumpGrid, OFS_n, currentPlaceholders, wxT("OFS [µA]"));
    AddComboBox(chargePumpBox, chargePumpGrid, LD_VCT_n, MakeChoices({ "600", "700", "800", "900" }), "LD_VCT [mV]");
    AddSpinCtrl(chargePumpBox, chargePumpGrid, ICT_CP_n, "ICT_CP");

    wxStaticBoxSizer* vcoSizer = addBox("VCO");
    wxWindow* vcoBox = vcoSizer->GetStaticBox();
    wxFlexGridSizer* vcoGrid = addGrid(vcoSizer);
    AddSpinCtrl(vcoBox, vcoGrid, VCO_FREQ_n, "VCO_FREQ");
    AddComboBox(vcoBox, vcoGrid, VDIV_SWVDD_n, MakeChoices({ "600", "800", "1000", "1200" }), "VDIV_SWVDD [mV]");
    AddComboBox(vcoBox, vcoGrid, VCO_SEL_n, MakeChoices({ "External", "Core 1", "Core 2", "Core 3" }), "VCO_SEL");
    AddSpinCtrl(vcoBox, vcoGrid, VCO_AMP_n, "VCO_AMP");
    AddCheckBox(vcoBox, vcoSizer, SPDUP_VCO_n, "SPDUP_VCO");
    AddCheckBox(vcoBox, vcoSizer, VCO_AAC_EN_n, "VCO_AAC_EN");

    wxStaticBoxSizer* fastLockSizer = addBox("Fast Lock");
    wxWindow* fastLockBox = fastLockSizer->GetStaticBox();
    wxFlexGridSizer* fastLockGrid = addGrid(fastLockSizer);
    AddComboBox(fastLockBox, fastLockGrid, FLOCK_R3_n, R3Values, wxT("R3 [kΩ]"));
    AddComboBox(fastLockBox, fastLockGrid, FLOCK_R2_n, R2Values, wxT("R2 [kΩ]"));
    AddComboBox(fastLockBox, fastLockGrid, FLOCK_C3_n, C3Values, "C3 [pF]");
    AddComboBox(fastLockBox, fastLockGrid, FLOCK_C2_n, C2Values, "C2 [pF]");
    AddComboBox(fastLockBox, fastLockGrid, FLOCK_C1_n, C1Values, "C1 [pF]");
    cmbFastLockPulse = AddComboBox(fastLockBox, fastLockGrid, FLOCK_PULSE_n, currentPlaceholders, wxT("PULSE [µA]"));
    cmbFastLockOffset = AddComboBox(fastLockBox, fastLockGrid, FLOCK_OFS_n, currentPlaceholders, wxT("OFS [µA]"));
    AddCheckBox(fastLockBox, fastLockSizer, FLOCK_VCO_SPDUP_n, "VCO_SPDUP");
    wxBoxSizer* fastLockTimeSizer = new wxBoxSizer(wxHORIZONTAL);
    AddSpinCtrl(fastLockBox, fastLockTimeSizer, FLOCK_N_n, "FLOCK_N");
    txtFastLockTime = new wxStaticText(fastLockBox, wxID_ANY, "0.00");
    fastLockTimeSizer->Add(txtFastLockTime, 0, wxALL | wxALIGN_CENTER_VERTICAL, 2);
    AddLabel(fastLockBox, fastLockTimeSizer, wxT("[µs]"), wxALL | wxALIGN_CENTER_VERTICAL);
    fastLockSizer->Add(fastLockTimeSizer);
    wxStaticBoxSizer* fastLockOutputsSizer = new wxStaticBoxSizer(wxHORIZONTAL, fastLockBox, "LO Distr. Enable Ch.");
    for (int output = 0; output < LMS8001::LO_OUTPUT_COUNT; ++output)
    {
        AddCheckBox(fastLockOutputsSizer->GetStaticBox(),
            fastLockOutputsSizer,
            *FAST_LOCK_LO_OUTPUT_ENABLE[output],
            wxString::Format("%c", 'A' + output));
    }
    fastLockSizer->Add(fastLockOutputsSizer, 0, wxEXPAND);

    wxStaticBoxSizer* loopFilterSizer = addBox("LPF Configuration");
    wxWindow* loopFilterBox = loopFilterSizer->GetStaticBox();
    wxFlexGridSizer* loopFilterGrid = addGrid(loopFilterSizer);
    AddComboBox(loopFilterBox, loopFilterGrid, R3_n, R3Values, wxT("R3 [kΩ]"));
    AddComboBox(loopFilterBox, loopFilterGrid, R2_n, R2Values, wxT("R2 [kΩ]"));
    AddComboBox(loopFilterBox, loopFilterGrid, C3_n, C3Values, "C3 [pF]");
    AddComboBox(loopFilterBox, loopFilterGrid, C2_n, C2Values, "C2 [pF]");
    AddComboBox(loopFilterBox, loopFilterGrid, C1_n, C1Values, "C1 [pF]");
    AddComboBox(loopFilterBox, loopFilterGrid, VTUNE_VCT_n, MakeChoices({ "300", "600", "750", "900" }), "VTUNE_VCT [mV]");
    AddCheckBox(loopFilterBox, loopFilterSizer, LPFSW_n, "LPFSW");

    wxStaticBoxSizer* feedForwardSizer = addBox("Feed-forward divider");
    wxWindow* feedForwardBox = feedForwardSizer->GetStaticBox();
    AddComboBox(feedForwardBox, feedForwardSizer, FF_MOD_n, feedForwardModuli, "FF_MOD");
    chkFeedForwardDebug = new wxCheckBox(feedForwardBox, wxID_ANY, "Enable debug");
    chkFeedForwardDebug->Bind(wxEVT_CHECKBOX, &lms8001_pnlPLLProfiles_view::OnFeedForwardDebug, this);
    feedForwardSizer->Add(chkFeedForwardDebug, 0, wxALL, 1);
    wxStaticBoxSizer* feedForwardDebugSizer = new wxStaticBoxSizer(wxVERTICAL, feedForwardBox, "Debug");
    wxWindow* feedForwardDebugBox = feedForwardDebugSizer->GetStaticBox();
    chkFeedForwardDivSel = AddCheckBox(feedForwardDebugBox, feedForwardDebugSizer, FFDIV_SEL_n, "FFDIV_SEL");
    chkFeedForwardDivSel->Disable();
    cmbFeedForwardCoreModulus = AddComboBox(feedForwardDebugBox, feedForwardDebugSizer, FFCORE_MOD_n, feedForwardModuli, "Modulus");
    cmbFeedForwardCoreModulus->Disable();
    feedForwardSizer->Add(feedForwardDebugSizer, 0, wxEXPAND | wxALL, 2);

    wxStaticBoxSizer* sigmaDeltaSizer = addBox("Sigma-Delta Modulator");
    wxWindow* sigmaDeltaBox = sigmaDeltaSizer->GetStaticBox();
    AddCheckBox(sigmaDeltaBox, sigmaDeltaSizer, INTMOD_EN_n, "INTMOD_EN");
    AddCheckBox(sigmaDeltaBox, sigmaDeltaSizer, DITHER_EN_n, "DITHER_EN");
    AddCheckBox(sigmaDeltaBox, sigmaDeltaSizer, SEL_SDMCLK_n, "SEL_SDMCLK");
    AddCheckBox(sigmaDeltaBox, sigmaDeltaSizer, REV_SDMCLK_n, "REV_SDMCLK");
    wxFlexGridSizer* sigmaDeltaGrid = addGrid(sigmaDeltaSizer);
    AddSpinCtrl(sigmaDeltaBox, sigmaDeltaGrid, INTMOD_n, "INTMOD");
    AddSpinCtrl(sigmaDeltaBox, sigmaDeltaGrid, FRACMODL_n, "FRACMODL");
    AddSpinCtrl(sigmaDeltaBox, sigmaDeltaGrid, FRACMODH_n, "FRACMODH");

    wxStaticBoxSizer* loDistSizer = addBox("LO Distribution");
    wxWindow* loDistBox = loDistSizer->GetStaticBox();
    wxFlexGridSizer* loDistGrid = new wxFlexGridSizer(0, 5, 0, 0);
    for (const char* header : { "", "EN", "Div by:\n0 - /2\n1 - /1", "Phase", "f [GHz]" })
        AddLabel(loDistBox, loDistGrid, header, wxALL | wxALIGN_CENTER_HORIZONTAL);
    for (int output = 0; output < LMS8001::LO_OUTPUT_COUNT; ++output)
    {
        LOOutputControls& controls = mLOOutputs[output];
        AddLabel(loDistBox, loDistGrid, wxString::Format("Ch. %c", 'A' + output), wxALL | wxALIGN_CENTER_VERTICAL);
        AddCheckBox(loDistBox, loDistGrid, *LO_OUTPUT_ENABLE[output], wxEmptyString);
        controls.divideBy1 = AddCheckBox(loDistBox, loDistGrid, *LO_OUTPUT_DIV1[output], wxEmptyString);
        controls.phase = AddComboBox(loDistBox, loDistGrid, *LO_OUTPUT_PHASE[output], MakeChoices({ "0", "90", "180", "270" }));
        controls.frequency = new wxStaticText(loDistBox, wxID_ANY, "0.0000");
        loDistGrid->Add(controls.frequency, 0, wxALL | wxALIGN_CENTER_VERTICAL, 2);
    }
    loDistSizer->Add(loDistGrid, 0, wxEXPAND);

    return sizer;
}

wxSizer* lms8001_pnlPLLProfiles_view::CreateTuning()
{
    wxStaticBoxSizer* sizer = new wxStaticBoxSizer(wxVERTICAL, this, "Tuning");
    wxWindow* tuningBox = sizer->GetStaticBox();
    const wxSize textSize(90, -1);
    auto addText = [&](wxWindow* parent, wxSizer* grid, const wxString& label, const wxString& value, const wxString& tooltip) {
        AddLabel(parent, grid, label, wxALL | wxALIGN_CENTER_VERTICAL);
        wxTextCtrl* textCtrl = new wxTextCtrl(parent, wxID_ANY, value, wxDefaultPosition, textSize);
        textCtrl->SetToolTip(tooltip);
        grid->Add(textCtrl, 0, wxALL, 2);
        return textCtrl;
    };

    wxFlexGridSizer* refClockGrid = new wxFlexGridSizer(0, 2, 0, 0);
    txtRefClock = addText(tuningBox, refClockGrid, "Ref. Clock [MHz]", "40.00", "Reference clock frequency [MHz]");
    txtRefClock->Bind(wxEVT_TEXT, &lms8001_pnlPLLProfiles_view::OnRefClockChange, this);
    sizer->Add(refClockGrid, 0, wxEXPAND | wxALL, 2);

    wxStaticBoxSizer* simpleTuneSizer = new wxStaticBoxSizer(wxVERTICAL, tuningBox, "Simple Tune");
    wxWindow* simpleTuneBox = simpleTuneSizer->GetStaticBox();
    wxFlexGridSizer* simpleTuneGrid = new wxFlexGridSizer(0, 2, 0, 0);
    txtVCOFrequency = addText(simpleTuneBox, simpleTuneGrid, "VCO Freq. [GHz]", "1.2", "VCO frequency [GHz]");
    simpleTuneSizer->Add(simpleTuneGrid, 0, wxEXPAND);
    wxButton* btnTune = new wxButton(simpleTuneBox, wxID_ANY, "Simple Tune");
    btnTune->Bind(wxEVT_BUTTON, &lms8001_pnlPLLProfiles_view::OnTune, this);
    simpleTuneSizer->Add(btnTune, 0, wxALL | wxALIGN_RIGHT, 2);
    sizer->Add(simpleTuneSizer, 0, wxEXPAND | wxALL, 2);

    wxStaticBoxSizer* smartTuneSizer = new wxStaticBoxSizer(wxVERTICAL, tuningBox, "Smart Tune");
    wxWindow* smartTuneBox = smartTuneSizer->GetStaticBox();
    wxFlexGridSizer* smartTuneGrid = new wxFlexGridSizer(0, 2, 0, 0);
    txtLOFrequency = addText(smartTuneBox, smartTuneGrid, "LO Freq. [GHz]", "4.5", "LO frequency [GHz]");
    txtLoopBW = addText(smartTuneBox, smartTuneGrid, "Loop BW [kHz]", "300", "PLL loop bandwidth");
    txtPhaseMargin = addText(smartTuneBox, smartTuneGrid, wxT("Phase Margin [°]"), "50", "PLL phase margin");
    txtBWEF = addText(smartTuneBox, smartTuneGrid, "BWEF", "2", "Bandwidth extension factor in fast lock mode");
    smartTuneSizer->Add(smartTuneGrid, 0, wxEXPAND);
    chkGenerateIQ = new wxCheckBox(smartTuneBox, wxID_ANY, "Generate IQ");
    chkGenerateIQ->SetToolTip("Generate quadrature in LO distribution");
    smartTuneSizer->Add(chkGenerateIQ, 0, wxALL, 2);
    wxButton* btnSmartTune = new wxButton(smartTuneBox, wxID_ANY, "Smart Tune");
    btnSmartTune->Bind(wxEVT_BUTTON, &lms8001_pnlPLLProfiles_view::OnSmartTune, this);
    smartTuneSizer->Add(btnSmartTune, 0, wxALL | wxALIGN_RIGHT, 2);
    sizer->Add(smartTuneSizer, 0, wxEXPAND | wxALL, 2);

    return sizer;
}

void lms8001_pnlPLLProfiles_view::UpdateGUI()
{
    if (chip == nullptr)
        return;
    wxWindowUpdateLocker noUpdates(this);
    ILMS8001Tab::UpdateGUI();
    txtRefClock->ChangeValue(wxString::Format("%.4f", chip->GetReferenceClock_MHz()));
    txtVCOFrequency->ChangeValue(wxString::Format("%.4f", chip->GetVCOFrequency(mProfile) / 1e9));
    UpdateDerivedValues();
}

void lms8001_pnlPLLProfiles_view::UpdateDerivedValues()
{
    if (chip == nullptr)
        return;
    SetLabelIfChanged(txtPLLFrequency, wxString::Format("%.4f", chip->GetPLLFrequency(mProfile) / 1e9));
    for (int output = 0; output < LMS8001::LO_OUTPUT_COUNT; ++output)
    {
        LOOutputControls& controls = mLOOutputs[output];
        SetLabelIfChanged(controls.frequency, wxString::Format("%.4f", chip->GetLOOutputFrequency(output, mProfile) / 1e9));
        // Without the divide by 2 there is no quadrature
        SetItems(controls.phase,
            controls.divideBy1->GetValue() ? MakeChoices({ "0", "0", "180", "180" }) : MakeChoices({ "0", "90", "180", "270" }));
    }
    SetLabelIfChanged(txtFastLockTime, wxString::Format("%.2f", chip->GetFastLockTime(mProfile) * 1e6));

    const uint8_t ictCP = ReadParam(ICT_CP_n);
    wxArrayString pulseCurrents;
    wxArrayString offsetCurrents;
    for (int code = 0; code < 64; ++code)
    {
        pulseCurrents.push_back(wxString::Format("%.2f", LMS8001::ChargePumpPulseCurrent_uA(ictCP, code)));
        offsetCurrents.push_back(wxString::Format("%.2f", LMS8001::ChargePumpOffsetCurrent_uA(ictCP, code)));
    }
    SetItems(cmbPulse, pulseCurrents);
    SetItems(cmbFastLockPulse, pulseCurrents);
    SetItems(cmbOffset, offsetCurrents);
    SetItems(cmbFastLockOffset, offsetCurrents);
}

void lms8001_pnlPLLProfiles_view::OnParameterWritten(const LMS8Parameter& param)
{
    if (param == FF_MOD_n)
    {
        // The divider core follows the modulus, unless it is debugged
        chip->SetFeedForwardDivider(ReadParam(FF_MOD_n), mProfile, !chkFeedForwardDebug->GetValue());
        UpdateGUI();
        return;
    }
    for (int output = 0; output < LMS8001::LO_OUTPUT_COUNT; ++output)
    {
        if (param == *LO_OUTPUT_DIV1[output])
        {
            chip->SetLOOutputDivideBy2(output, !mLOOutputs[output].divideBy1->GetValue(), mProfile);
            UpdateGUI();
            return;
        }
    }
    UpdateDerivedValues();
}

void lms8001_pnlPLLProfiles_view::OnSwitchProfile(wxCommandEvent& event)
{
    mProfile = rgrProfile->GetSelection();
    UpdateGUI();
}

void lms8001_pnlPLLProfiles_view::OnFeedForwardDebug(wxCommandEvent& event)
{
    const bool debug = chkFeedForwardDebug->GetValue();
    chkFeedForwardDivSel->Enable(debug);
    cmbFeedForwardCoreModulus->Enable(debug);
    if (!debug && chip)
    {
        chip->SetFeedForwardDivider(ReadParam(FF_MOD_n), mProfile);
        UpdateGUI();
    }
}

void lms8001_pnlPLLProfiles_view::OnRefClockChange(wxCommandEvent& event)
{
    double refClock_MHz;
    if (chip == nullptr || !txtRefClock->GetValue().ToDouble(&refClock_MHz) || refClock_MHz <= 0)
        return;
    chip->SetReferenceClock_MHz(refClock_MHz);
    UpdateDerivedValues();
}

void lms8001_pnlPLLProfiles_view::OnTune(wxCommandEvent& event)
{
    double frequency_GHz;
    if (chip == nullptr || !ParsePositive(txtVCOFrequency, "VCO Freq.", frequency_GHz))
        return;
    chip->TuneVCO(frequency_GHz * 1e9, mProfile);
    UpdateGUI();
}

void lms8001_pnlPLLProfiles_view::OnSmartTune(wxCommandEvent& event)
{
    if (chip == nullptr)
        return;
    double frequency_GHz;
    double loopBW_kHz;
    double phaseMargin;
    double bwef;
    if (!ParsePositive(txtLOFrequency, "LO Freq.", frequency_GHz) || !ParsePositive(txtLoopBW, "Loop BW", loopBW_kHz) ||
        !ParsePositive(txtPhaseMargin, "Phase Margin", phaseMargin) ||
        !ParsePositive(txtBWEF, "Bandwidth Extension Factor (BWEF)", bwef))
        return;

    chip->SmartTune(frequency_GHz * 1e9, loopBW_kHz * 1e3, phaseMargin, bwef, chkGenerateIQ->GetValue(), mProfile);
    UpdateGUI();
}
