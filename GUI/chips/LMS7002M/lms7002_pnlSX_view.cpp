#include "lms7002_pnlSX_view.h"

#include <wx/checkbox.h>
#include <wx/msgdlg.h>
#include <wx/sizer.h>
#include <wx/spinctrl.h>
#include <wx/statbox.h>
#include <wx/stattext.h>
#include <wx/textctrl.h>
#include <wx/textdlg.h>
#include <wx/wupdlock.h>

#include "events.h"
#include "numericSlider.h"
#include "limesuiteng/LMS7002M.h"
#include "limesuiteng/Logger.h"

using namespace lime;

lms7002_pnlSX_view::lms7002_pnlSX_view(wxWindow* parent, wxWindowID id, TRXDir direction)
    : ILMS7002MTab(parent, id)
    , direction(direction)
{
    wxFlexGridSizer* mainSizer = new wxFlexGridSizer(0, 3, 5, 5);

    wxFlexGridSizer* leftSizer = new wxFlexGridSizer(0, 1, 5, 5);
    wxStaticBoxSizer* powerSizer = new wxStaticBoxSizer(wxVERTICAL, this, "Power down controls");
    wxWindow* powerBox = powerSizer->GetStaticBox();
    AddCheckBox(powerBox, powerSizer, LMS7002MCSR::PD_FBDIV, "Feedback divider block");
    if (direction == TRXDir::Tx)
        AddCheckBox(powerBox, powerSizer, LMS7002MCSR::PD_LOCH_T2RBUF, "LO buffer from SXT to SXR");
    AddCheckBox(powerBox, powerSizer, LMS7002MCSR::PD_CP, "Charge pump");
    AddCheckBox(powerBox, powerSizer, LMS7002MCSR::PD_FDIV, "Forward frequency divider");
    AddCheckBox(powerBox, powerSizer, LMS7002MCSR::PD_SDM, "SDM");
    AddCheckBox(powerBox, powerSizer, LMS7002MCSR::PD_VCO_COMP, "VCO comparator");
    AddCheckBox(powerBox, powerSizer, LMS7002MCSR::PD_VCO, "VCO");
    AddCheckBox(powerBox, powerSizer, LMS7002MCSR::EN_G, "Enable SXR/SXT module");
    wxStaticBoxSizer* directSizer = new wxStaticBoxSizer(wxHORIZONTAL, powerBox, "Direct control");
    AddCheckBox(directSizer->GetStaticBox(), directSizer, LMS7002MCSR::EN_DIR_SXRSXT, "Direct control of PDs and ENs");
    powerSizer->Add(directSizer, 0, wxALL, 5);
    leftSizer->Add(powerSizer, 1, wxEXPAND, 5);

    wxStaticBoxSizer* controlsSizer = new wxStaticBoxSizer(wxVERTICAL, this, "SXT/SXR controls");
    wxWindow* controlsBox = controlsSizer->GetStaticBox();
    AddCheckBox(controlsBox, controlsSizer, LMS7002MCSR::RESET_N, "Reset SX");
    AddCheckBox(controlsBox, controlsSizer, LMS7002MCSR::SPDUP_VCO, "Bypass noise filter resistor");
    AddCheckBox(controlsBox, controlsSizer, LMS7002MCSR::BYPLDO_VCO, "Bypass SX LDO");
    AddCheckBox(controlsBox, controlsSizer, LMS7002MCSR::EN_COARSEPLL, "Enable coarse tuning");
    AddCheckBox(controlsBox, controlsSizer, LMS7002MCSR::CURLIM_VCO, "Enable current limit");
    AddCheckBox(controlsBox, controlsSizer, LMS7002MCSR::REVPH_PFD, "Reverse pulses of PFD");
    AddCheckBox(controlsBox, controlsSizer, LMS7002MCSR::EN_INTONLY_SDM, "Enable INTEGER_N mode");
    AddCheckBox(controlsBox, controlsSizer, LMS7002MCSR::EN_SDM_CLK, "Enable SDM clock");
    AddCheckBox(controlsBox, controlsSizer, LMS7002MCSR::REV_SDMCLK, "Reverse SDM clock");
    AddCheckBox(controlsBox, controlsSizer, LMS7002MCSR::SX_DITHER_EN, "Enable dithering in SDM");
    leftSizer->Add(controlsSizer, 0, wxEXPAND, 5);
    mainSizer->Add(leftSizer, 1, wxALIGN_TOP, 5);

    wxFlexGridSizer* rightSizer = new wxFlexGridSizer(0, 1, 5, 5);
    rightSizer->AddGrowableCol(0);
    wxFlexGridSizer* testGrid = new wxFlexGridSizer(0, 2, 5, 5);
    testGrid->AddGrowableCol(1);
    AddComboBox(this,
        testGrid,
        LMS7002MCSR::TST_SX,
        MakeChoices({ "TST disabled",
            "TST[0]=VCO/20 clk*; TST[1]=VCO/40 clk*; TSTA=Hi Z",
            "TST[0]=SDM clk; TST[1]=FBD output; TSTA=Vtune@60kOhm",
            "TST[0]=Ref clk; TST[1]=FBD output; TSTA=Vtune@10kOhm",
            "TST[0]=Hi Z; TST[1]=Hi Z; TSTA=Hi Z",
            "TST[0]=CP Down offset; TST[1]=CP Up offset; TSTA=Hi Z",
            "TST[0]=Hi Z; TST[1]=Hi Z; TSTA=Vtune@60kOhm",
            "TST[0]=Hi Z; TST[1]=Hi Z; TSTA=Vtune@10kOhm" }),
        "Test mode of SX");
    rightSizer->Add(testGrid, 0, wxEXPAND, 5);

    wxFlexGridSizer* pllRow = new wxFlexGridSizer(0, 5, 5, 5);
    wxStaticBoxSizer* divisionSizer = new wxStaticBoxSizer(wxHORIZONTAL, this, "Division ratio");
    wxWindow* divisionBox = divisionSizer->GetStaticBox();
    wxFlexGridSizer* divisionGrid = new wxFlexGridSizer(0, 2, 0, 5);
    divisionGrid->AddGrowableCol(1);
    AddSpinCtrl(divisionBox, divisionGrid, LMS7002MCSR::PW_DIV2_LOCH, "Trim duty cycle of DIV2 LOCH");
    AddSpinCtrl(divisionBox, divisionGrid, LMS7002MCSR::PW_DIV4_LOCH, "Trim duty cycle of DIV4 LOCH");
    divisionSizer->Add(divisionGrid, 1, wxEXPAND, 0);
    pllRow->Add(divisionSizer, 1, wxEXPAND, 5);

    wxStaticBoxSizer* loopFilterSizer = new wxStaticBoxSizer(wxHORIZONTAL, this, "PLL loop filter");
    wxWindow* loopFilterBox = loopFilterSizer->GetStaticBox();
    wxFlexGridSizer* loopFilterGrid = new wxFlexGridSizer(0, 2, 0, 5);
    AddComboBox(loopFilterBox,
        loopFilterGrid,
        LMS7002MCSR::CP2_PLL,
        MakeChoices(16, [](int i) { return wxString::Format("%.3f pF", (i * 6 * 387.0) / 1000.0); }),
        "CP2");
    AddComboBox(loopFilterBox,
        loopFilterGrid,
        LMS7002MCSR::CP3_PLL,
        MakeChoices(16, [](int i) { return wxString::Format("%.3f pF", (i * 6 * 980.0) / 1000.0); }),
        "CP3");
    AddComboBox(loopFilterBox,
        loopFilterGrid,
        LMS7002MCSR::CZ,
        MakeChoices(16, [](int i) { return wxString::Format("%.3f pF", i * 8 * 5.88); }),
        "CZ");
    loopFilterSizer->Add(loopFilterGrid, 1, wxEXPAND, 5);
    pllRow->Add(loopFilterSizer, 1, wxEXPAND, 5);

    AddRadioBox(this, pllRow, LMS7002MCSR::SEL_VCO, "Active VCO", MakeChoices({ "VCOL", "VCOM", "VCOH" }));

    wxStaticBoxSizer* frequencySizer = new wxStaticBoxSizer(wxVERTICAL, this, "Frequency, MHz");
    wxWindow* frequencyBox = frequencySizer->GetStaticBox();
    txtFrequency = new wxTextCtrl(frequencyBox, wxID_ANY, "2140", wxDefaultPosition, wxSize(140, -1));
    frequencySizer->Add(txtFrequency, 0, wxEXPAND, 5);
    AddButton(frequencyBox, frequencySizer, "Calculate", &lms7002_pnlSX_view::OnCalculate);
    AddButton(frequencyBox, frequencySizer, "Tune", &lms7002_pnlSX_view::OnTune);
    pllRow->Add(frequencySizer, 0, wxEXPAND, 5);

    if (direction == TRXDir::Rx)
    {
        wxStaticBoxSizer* spurSizer = new wxStaticBoxSizer(wxVERTICAL, this, "Receiver Ref Clk \nSpur Cancellation");
        wxWindow* spurBox = spurSizer->GetStaticBox();
        chkEnableRefSpurCancellation = new wxCheckBox(spurBox, wxID_ANY, "Enable");
        chkEnableRefSpurCancellation->Bind(
            wxEVT_CHECKBOX, [this](wxCommandEvent&) { txtRefSpurBW->Enable(chkEnableRefSpurCancellation->IsChecked()); });
        spurSizer->Add(chkEnableRefSpurCancellation, 0, 0, 5);
        AddLabel(spurBox, spurSizer, "RF Bandwidth (MHz):");
        txtRefSpurBW = new wxTextCtrl(spurBox, wxID_ANY, "5");
        txtRefSpurBW->Enable(false);
        spurSizer->Add(txtRefSpurBW, 0, wxEXPAND | wxALL, 5);
        pllRow->Add(spurSizer, 0, wxEXPAND, 5);
    }
    else
    {
        chkEnableRefSpurCancellation = nullptr;
        txtRefSpurBW = nullptr;
    }
    rightSizer->Add(pllRow, 1, wxEXPAND, 5);

    wxStaticBoxSizer* frequencyControlsSizer = new wxStaticBoxSizer(wxVERTICAL, this, "Frequency Controls");
    wxWindow* frequencyControlsBox = frequencyControlsSizer->GetStaticBox();
    wxFlexGridSizer* valuesRow = new wxFlexGridSizer(0, 2, 5, 5);
    valuesRow->AddGrowableCol(0);
    wxStaticBoxSizer* valuesSizer = new wxStaticBoxSizer(wxVERTICAL, frequencyControlsBox, "Calculated Values for Fractional Mode");
    wxWindow* valuesBox = valuesSizer->GetStaticBox();
    wxFlexGridSizer* valuesGrid = new wxFlexGridSizer(0, 4, 5, 5);
    valuesGrid->AddGrowableCol(1);
    valuesGrid->AddGrowableCol(3);
    AddSpinCtrl(valuesBox, valuesGrid, LMS7002MCSR::INT_SDM, "N Integer:");
    AddLabel(valuesBox, valuesGrid, "N Fractional:");
    // the fractional part spans two registers
    spinFRAC_SDM =
        new wxSpinCtrl(valuesBox, wxID_ANY, wxEmptyString, wxDefaultPosition, wxDefaultSize, wxSP_ARROW_KEYS, 0, 0xFFFFF);
    spinFRAC_SDM->Bind(wxEVT_SPINCTRL, &lms7002_pnlSX_view::OnFractionalChange, this);
    valuesGrid->Add(spinFRAC_SDM, 0, wxALL | wxEXPAND, 1);
    AddLabel(valuesBox, valuesGrid, "Output Freq, MHz:");
    lblRealOutFrequency = AddLabel(valuesBox, valuesGrid, "???");
    // LO = VCO / 2^(DIV_LOCH + 1), DIV_LOCH value 7 is not allowed
    AddSpinCtrl(valuesBox, valuesGrid, LMS7002MCSR::DIV_LOCH, "Divider: 2^(1+N), N:")->SetRange(0, 6);
    AddButton(valuesBox, valuesGrid, "Reference clock (MHz):", &lms7002_pnlSX_view::OnChangeRefClk);
    lblRefClk_MHz = AddLabel(valuesBox, valuesGrid, "???");
    AddCheckBox(valuesBox, valuesGrid, LMS7002MCSR::EN_DIV2_DIVPROG, "DIV2 prescaler");
    chkAutoRetune = new wxCheckBox(valuesBox, wxID_ANY, "Retune on change");
    valuesGrid->Add(chkAutoRetune, 0, wxALL | wxALIGN_CENTER_VERTICAL, 1);
    valuesSizer->Add(valuesGrid, 0, wxEXPAND | wxALL, 5);
    valuesRow->Add(valuesSizer, 0, wxLEFT | wxEXPAND, 5);

    wxStaticBoxSizer* comparatorSizer = new wxStaticBoxSizer(wxVERTICAL, frequencyControlsBox, "VCO Comparators");
    wxWindow* comparatorBox = comparatorSizer->GetStaticBox();
    wxFlexGridSizer* comparatorGrid = new wxFlexGridSizer(0, 4, 0, 5);
    AddLabel(comparatorBox, comparatorGrid, "High:");
    lblVCO_CMPHO = AddLabel(comparatorBox, comparatorGrid, "???");
    AddLabel(comparatorBox, comparatorGrid, "Low:");
    lblVCO_CMPLO = AddLabel(comparatorBox, comparatorGrid, "???");
    comparatorSizer->Add(comparatorGrid, 1, wxALIGN_CENTER_HORIZONTAL, 5);
    AddButton(comparatorBox, comparatorSizer, "Read", &lms7002_pnlSX_view::OnReadComparators);
    valuesRow->Add(comparatorSizer, 1, wxEXPAND, 5);
    frequencyControlsSizer->Add(valuesRow, 0, wxEXPAND, 5);

    wxFlexGridSizer* vcoGrid = new wxFlexGridSizer(0, 2, 5, 5);
    vcoGrid->AddGrowableCol(1);
    AddSlider(frequencyControlsBox, vcoGrid, LMS7002MCSR::CSW_VCO, "CSW_VCO");
    AddSlider(frequencyControlsBox, vcoGrid, LMS7002MCSR::ICT_VCO, "Scales VCO bias current");
    AddComboBox(frequencyControlsBox,
        vcoGrid,
        LMS7002MCSR::VDIV_VCO,
        MakeChoices(256,
            [](int i) {
                const double vcoSupplyVoltage = 1.72;
                return wxString::Format("%.4f V", vcoSupplyVoltage * (29.1 / (29.1 + 233.0 / (i + 2))));
            }),
        "LDO output voltage");
    frequencyControlsSizer->Add(vcoGrid, 0, wxEXPAND, 5);
    rightSizer->Add(frequencyControlsSizer, 1, wxEXPAND, 5);

    wxFlexGridSizer* chargePumpGrid = new wxFlexGridSizer(0, 4, 0, 5);
    chargePumpGrid->AddGrowableCol(1);
    AddComboBox(this,
        chargePumpGrid,
        LMS7002MCSR::IPULSE_CP,
        MakeChoices(64, [](int i) { return wxString::Format("%.3f uA", 2.312 * i); }),
        "Scales pulse current of charge pump");
    AddComboBox(this, chargePumpGrid, LMS7002MCSR::SEL_SDMCLK, MakeChoices({ "CLK_DIV", "CLK_REF" }), "Feedback divider for SDM");
    AddComboBox(this,
        chargePumpGrid,
        LMS7002MCSR::RSEL_LDO_VCO,
        MakeChoices(32, [](int i) { return i <= 6 ? wxString("1.6 V") : wxString::Format("%.3f V", 0.000060 * 180000.0 / i); }),
        "Reference voltage");
    AddComboBox(this,
        chargePumpGrid,
        LMS7002MCSR::IOFFSET_CP,
        MakeChoices(64, [](int i) { return wxString::Format("%.3f uA", 0.243 * i); }),
        "Scales offset of charge pump");
    rightSizer->Add(chargePumpGrid, 0, wxEXPAND, 0);

    wxFlexGridSizer* r3Grid = new wxFlexGridSizer(0, 2, 0, 5);
    AddComboBox(this,
        r3Grid,
        LMS7002MCSR::RZ_CTRL,
        MakeChoices({ "Rzero = 20 kOhm", "Rzero = 8 kOhm", "Rzero = 4 kOhm", "LPF resistors are in bypass mode (<100 Ohm)" }),
        "PLL LPF zero resistor:");
    AddComboBox(this,
        r3Grid,
        LMS7002MCSR::CMPLO_CTRL_SX,
        MakeChoices({ "Low threshold is set to 0.18V", "Low threshold is set to 0.1V" }),
        "CMPLO_CTRL:");
    rightSizer->Add(r3Grid, 1, wxEXPAND, 5);
    mainSizer->Add(rightSizer, 1, wxALIGN_TOP, 5);

    SetSizerAndFit(mainSizer);
    UpdateTooltips();
}

void lms7002_pnlSX_view::OnParameterWritten(LMS7002MCSR param)
{
    switch (param)
    {
    case LMS7002MCSR::CSW_VCO: // for convenience refresh the comparator values
        ReadComparators();
        break;
    case LMS7002MCSR::INT_SDM:
    case LMS7002MCSR::DIV_LOCH:
    case LMS7002MCSR::EN_DIV2_DIVPROG:
        OnPLLChanged();
        break;
    default:
        break;
    }
}

void lms7002_pnlSX_view::OnFractionalChange(wxSpinEvent& event)
{
    if (chip == nullptr)
        return;
    const uint32_t value = spinFRAC_SDM->GetValue();
    WriteParam(LMS7002MCSR::FRAC_SDM_LSB, value & 0xFFFF);
    WriteParam(LMS7002MCSR::FRAC_SDM_MSB, (value >> 16) & 0xF);
    OnPLLChanged();
}

void lms7002_pnlSX_view::OnPLLChanged()
{
    lblRealOutFrequency->SetLabel(FormatMHz(chip->GetFrequencySX(direction)));
    if (chkAutoRetune->IsChecked())
    {
        wxCommandEvent event;
        OnTune(event);
    }
    else
        ReadComparators();
}

void lms7002_pnlSX_view::OnReadComparators(wxCommandEvent& event)
{
    ReadComparators();
}

void lms7002_pnlSX_view::ReadComparators()
{
    const uint16_t high = ReadParam(LMS7002MCSR::VCO_CMPHO, true);
    lblVCO_CMPHO->SetLabel(std::to_string(high));
    lblVCO_CMPHO->SetBackgroundColour(high == 1 ? *wxGREEN : *wxRED);

    const uint16_t low = ReadParam(LMS7002MCSR::VCO_CMPLO, true);
    lblVCO_CMPLO->SetLabel(std::to_string(low));
    lblVCO_CMPLO->SetBackgroundColour(low == 0 ? *wxGREEN : *wxRED);
}

void lms7002_pnlSX_view::OnChangeRefClk(wxCommandEvent& event)
{
    wxTextEntryDialog dialog(this, _("Enter reference clock, MHz"), _("Reference clock"));
    dialog.SetTextValidator(wxFILTER_NUMERIC);
    dialog.SetValue(std::to_string(chip->GetReferenceClk_SX(direction) / 1e6));
    if (dialog.ShowModal() != wxID_OK)
        return;

    double refClkMHz = 0;
    dialog.GetValue().ToDouble(&refClkMHz);
    if (refClkMHz == 0)
        return;

    double frequencyMHz = 0;
    txtFrequency->GetValue().ToDouble(&frequencyMHz);
    chip->SetReferenceClk_SX(direction, refClkMHz * 1e6);
    if (chip->SetFrequencySX(direction, frequencyMHz * 1e6) != OpStatus::Success)
        wxMessageBox(_("Set SX frequency failed"));
    UpdateGUI();
}

void lms7002_pnlSX_view::OnCalculate(wxCommandEvent& event)
{
    double frequencyMHz = 0;
    txtFrequency->GetValue().ToDouble(&frequencyMHz);

    OpStatus status;
    if (chkEnableRefSpurCancellation && chkEnableRefSpurCancellation->IsChecked())
    {
        double bandwidthMHz = 0;
        txtRefSpurBW->GetValue().ToDouble(&bandwidthMHz);
        status = chip->SetFrequencySXWithSpurCancellation(direction, frequencyMHz * 1e6, bandwidthMHz * 1e6);
    }
    else
        status = chip->SetFrequencySX(direction, frequencyMHz * 1e6);

    if (status != OpStatus::Success)
        wxMessageBox(_("Set SX frequency failed"));
    else
    {
        wxCommandEvent logMessage(LOG_MESSAGE);
        logMessage.SetInt(static_cast<int>(lime::LogLevel::Info));
        logMessage.SetString(wxString::Format("%s frequency set to %f MHz", direction == TRXDir::Rx ? "SXR" : "SXT", frequencyMHz));
        wxPostEvent(this, logMessage);
    }
    UpdateGUI();
}

void lms7002_pnlSX_view::OnTune(wxCommandEvent& event)
{
    if (chip->TuneVCO(direction == TRXDir::Tx ? LMS7002M::VCO_Module::VCO_SXT : LMS7002M::VCO_Module::VCO_SXR) != OpStatus::Success)
        wxMessageBox(_("SX VCO Tune Failed"));
    UpdateGUI();
}

void lms7002_pnlSX_view::UpdateGUI()
{
    if (chip == nullptr)
        return;
    wxWindowUpdateLocker noUpdates(this);
    ILMS7002MTab::UpdateGUI();

    lblRefClk_MHz->SetLabel(wxString::Format("%.3f", chip->GetReferenceClk_SX(direction) / 1e6));
    const double frequency = chip->GetFrequencySX(direction);
    lblRealOutFrequency->SetLabel(FormatMHz(frequency));
    txtFrequency->SetValue(FormatMHz(frequency)); // not rounded, so that Calculate gives the same frequency again
    spinFRAC_SDM->SetValue(ReadParam(LMS7002MCSR::FRAC_SDM_MSB) << 16 | ReadParam(LMS7002MCSR::FRAC_SDM_LSB));
    ReadComparators();
}
