#include "lms7002_pnlCLKGEN_view.h"

#include <algorithm>

#include <wx/checkbox.h>
#include <wx/combobox.h>
#include <wx/msgdlg.h>
#include <wx/sizer.h>
#include <wx/spinctrl.h>
#include <wx/statbox.h>
#include <wx/stattext.h>
#include <wx/textctrl.h>
#include <wx/wupdlock.h>

#include "events.h"
#include "numericSlider.h"
#include "limesuiteng/LMS7002M.h"
#include "limesuiteng/Logger.h"

using namespace lime;

lms7002_pnlCLKGEN_view::lms7002_pnlCLKGEN_view(wxWindow* parent, wxWindowID id, const wxPoint& pos, const wxSize& size, long style)
    : ILMS7002MTab(parent, id, pos, size, style)
{
    wxFlexGridSizer* mainSizer = new wxFlexGridSizer(0, 3, 5, 5);

    wxFlexGridSizer* leftSizer = new wxFlexGridSizer(0, 1, 0, 5);
    wxStaticBoxSizer* powerSizer = new wxStaticBoxSizer(wxVERTICAL, this, "Power down controls");
    wxWindow* powerBox = powerSizer->GetStaticBox();
    AddCheckBox(powerBox, powerSizer, LMS7002MCSR::PD_CP_CGEN, "Charge pump");
    AddCheckBox(powerBox, powerSizer, LMS7002MCSR::PD_FDIV_FB_CGEN, "Feedback frequency divider");
    AddCheckBox(powerBox, powerSizer, LMS7002MCSR::PD_FDIV_O_CGEN, "Frequency divider");
    AddCheckBox(powerBox, powerSizer, LMS7002MCSR::PD_SDM_CGEN, "SDM");
    AddCheckBox(powerBox, powerSizer, LMS7002MCSR::PD_VCO_CGEN, "VCO");
    AddCheckBox(powerBox, powerSizer, LMS7002MCSR::PD_VCO_COMP_CGEN, "VCO comparator");
    AddCheckBox(powerBox, powerSizer, LMS7002MCSR::EN_G_CGEN, "Enable CLKGEN module");
    leftSizer->Add(powerSizer, 1, wxEXPAND, 5);

    wxStaticBoxSizer* ungroupedSizer = new wxStaticBoxSizer(wxVERTICAL, this, "UNGROUPED");
    wxWindow* ungroupedBox = ungroupedSizer->GetStaticBox();
    AddCheckBox(ungroupedBox, ungroupedSizer, LMS7002MCSR::SPDUP_VCO_CGEN, "Bypass noise filter resistor");
    AddCheckBox(ungroupedBox, ungroupedSizer, LMS7002MCSR::RESET_N_CGEN, "Pulse used in start-up to reset");
    AddCheckBox(ungroupedBox, ungroupedSizer, LMS7002MCSR::EN_COARSE_CKLGEN, "Enable coarse tuning block");
    AddCheckBox(ungroupedBox, ungroupedSizer, LMS7002MCSR::EN_INTONLY_SDM_CGEN, "Enable INTEGER-N mode");
    AddCheckBox(ungroupedBox, ungroupedSizer, LMS7002MCSR::EN_SDM_CLK_CGEN, "Enable SDM clock");
    AddCheckBox(ungroupedBox, ungroupedSizer, LMS7002MCSR::REV_SDMCLK_CGEN, "Reverse SDM clock");
    AddCheckBox(ungroupedBox, ungroupedSizer, LMS7002MCSR::SX_DITHER_EN_CGEN, "Enable dithering in SDM");
    AddCheckBox(ungroupedBox, ungroupedSizer, LMS7002MCSR::REV_CLKDAC_CGEN, "Invert DAC F_CLKL");
    AddCheckBox(ungroupedBox, ungroupedSizer, LMS7002MCSR::REV_CLKADC_CGEN, "Invert ADC F_CLKL");
    AddCheckBox(ungroupedBox, ungroupedSizer, LMS7002MCSR::REVPH_PFD_CGEN, "REVPH_PFD_CGEN");
    AddCheckBox(ungroupedBox, ungroupedSizer, LMS7002MCSR::COARSE_START_CGEN, "Signal coarse tuning algorithm");
    leftSizer->Add(ungroupedSizer, 1, wxEXPAND, 5);
    AddRadioBox(this, leftSizer, LMS7002MCSR::SEL_SDMCLK_CGEN, "Output for SDM", MakeChoices({ "Feedback divider", "Fref" }));
    mainSizer->Add(leftSizer, 1, wxEXPAND, 5);

    wxFlexGridSizer* rightSizer = new wxFlexGridSizer(0, 1, 5, 5);
    wxFlexGridSizer* testGrid = new wxFlexGridSizer(0, 2, 0, 5);
    testGrid->AddGrowableCol(1);
    AddComboBox(this,
        testGrid,
        LMS7002MCSR::TST_CGEN,
        MakeChoices({ "TST disabled",
            "TST[0]=ADC clk; TST[1]=DAC clk; TSTA=Hi Z",
            "TST[0]=SDM clk; TST[1]=FBD output; TSTA=Vtune@60kOhm",
            "TST[0]=Ref clk; TST[1]=FBD output; TSTA=Vtune@10kOhm",
            "TST[0]=Hi Z; TST[1]=Hi Z; TSTA=Hi Z",
            "TST[0]=CP Down offset; TST[1]=CP Up offset; TSTA=Hi Z",
            "TST[0]=Hi Z; TST[1]=Hi Z; TSTA=Vtune@60kOhm",
            "TST[0]=Hi Z; TST[1]=Hi Z; TSTA=Vtune@10kOhm" }),
        "Test mode of SX");
    rightSizer->Add(testGrid, 1, wxEXPAND, 5);

    wxFlexGridSizer* frequencyRow = new wxFlexGridSizer(0, 3, 0, 5);
    frequencyRow->AddGrowableCol(2);
    wxStaticBoxSizer* loopFilterSizer = new wxStaticBoxSizer(wxHORIZONTAL, this, "PLL loop filter");
    wxWindow* loopFilterBox = loopFilterSizer->GetStaticBox();
    wxFlexGridSizer* loopFilterGrid = new wxFlexGridSizer(0, 2, 0, 5);
    AddComboBox(loopFilterBox,
        loopFilterGrid,
        LMS7002MCSR::CP2_CGEN,
        MakeChoices(16, [](int i) { return wxString::Format("%.3f pF", (i * 6 * 63.2) / 1000.0); }),
        "CP2");
    AddComboBox(loopFilterBox,
        loopFilterGrid,
        LMS7002MCSR::CP3_CGEN,
        MakeChoices(16, [](int i) { return wxString::Format("%.3f pF", (i * 248.0) / 1000.0); }),
        "CP3");
    AddComboBox(loopFilterBox,
        loopFilterGrid,
        LMS7002MCSR::CZ_CGEN,
        MakeChoices(16, [](int i) { return wxString::Format("%.0f pF", (i * 8 * 365.0) / 1000.0); }),
        "CZ");
    loopFilterSizer->Add(loopFilterGrid, 0, wxEXPAND | wxALL, 5);
    frequencyRow->Add(loopFilterSizer, 1, wxEXPAND, 5);

    wxBoxSizer* clockSizer = new wxBoxSizer(wxVERTICAL);
    AddRadioBox(this, clockSizer, LMS7002MCSR::EN_ADCCLKH_CLKGN, "FCLKH to", MakeChoices({ "ADC", "DAC" }), 2);
    wxStaticBoxSizer* tspSizer = new wxStaticBoxSizer(wxVERTICAL, this, "TSP frequency");
    wxFlexGridSizer* tspGrid = new wxFlexGridSizer(0, 2, 0, 5);
    AddLabel(tspSizer->GetStaticBox(), tspGrid, "RxTSP (MHz):");
    lblRxTSPfreq = AddLabel(tspSizer->GetStaticBox(), tspGrid, "??????");
    AddLabel(tspSizer->GetStaticBox(), tspGrid, "TxTSP (MHz):");
    lblTxTSPfreq = AddLabel(tspSizer->GetStaticBox(), tspGrid, "??????");
    tspSizer->Add(tspGrid, 1, wxEXPAND | wxALL, 5);
    clockSizer->Add(tspSizer, 1, wxEXPAND, 5);
    frequencyRow->Add(clockSizer, 1, wxEXPAND, 5);

    wxStaticBoxSizer* frequencySizer = new wxStaticBoxSizer(wxVERTICAL, this, "Frequency controls");
    wxWindow* frequencyBox = frequencySizer->GetStaticBox();
    wxFlexGridSizer* frequencyGrid = new wxFlexGridSizer(0, 3, 0, 10);
    frequencyGrid->AddGrowableCol(0);
    frequencyGrid->AddGrowableCol(2);
    AddLabel(frequencyBox, frequencyGrid, "CLK_H (MHz):");
    AddLabel(frequencyBox, frequencyGrid, "CLKH_OV_CLKL");
    AddLabel(frequencyBox, frequencyGrid, "CLK_L (MHz):");
    txtFrequency = new wxTextCtrl(frequencyBox, wxID_ANY, wxEmptyString, wxDefaultPosition, wxSize(48, -1));
    frequencyGrid->Add(txtFrequency, 1, wxEXPAND, 5);
    cmbCLKH_OV_CLKL_CGEN =
        AddComboBox(frequencyBox, frequencyGrid, LMS7002MCSR::CLKH_OV_CLKL_CGEN, MakeChoices({ "1", "2", "4", "8" }));
    txtFrequencyCLKL = new wxTextCtrl(frequencyBox, wxID_ANY, "0", wxDefaultPosition, wxSize(48, -1), wxTE_READONLY);
    txtFrequencyCLKL->Enable(false);
    frequencyGrid->Add(txtFrequencyCLKL, 1, wxEXPAND, 5);
    frequencySizer->Add(frequencyGrid, 0, wxEXPAND, 5);
    wxBoxSizer* buttonSizer = new wxBoxSizer(wxHORIZONTAL);
    AddButton(frequencyBox, buttonSizer, "Calculate", &lms7002_pnlCLKGEN_view::OnCalculate);
    AddButton(frequencyBox, buttonSizer, "Tune", &lms7002_pnlCLKGEN_view::OnTune);
    frequencySizer->Add(buttonSizer, 0, wxALIGN_CENTER_HORIZONTAL, 5);
    frequencyRow->Add(frequencySizer, 1, wxEXPAND, 5);
    rightSizer->Add(frequencyRow, 1, wxEXPAND, 5);

    wxFlexGridSizer* pllRow = new wxFlexGridSizer(0, 3, 5, 5);
    pllRow->AddGrowableCol(0);
    pllRow->AddGrowableCol(1);
    pllRow->AddGrowableCol(2);
    wxStaticBoxSizer* pllSizer = new wxStaticBoxSizer(wxVERTICAL, this, "Calculated Values for Fractional Mode");
    wxWindow* pllBox = pllSizer->GetStaticBox();
    wxFlexGridSizer* pllGrid = new wxFlexGridSizer(0, 4, 5, 10);
    AddLabel(pllBox, pllGrid, "Ref. clock (MHz):");
    lblRefClk_MHz = AddLabel(pllBox, pllGrid, "???");
    lblRefClk_MHz->SetMinSize(wxSize(64, -1));
    AddLabel(pllBox, pllGrid, "Output (MHz):");
    lblRealOutFrequency = AddLabel(pllBox, pllGrid, "???");
    AddSpinCtrl(pllBox, pllGrid, LMS7002MCSR::INT_SDM_CGEN, "Integer:");
    AddLabel(pllBox, pllGrid, "N Fractional:");
    // the fractional part spans two registers
    spinFRAC_SDM_CGEN =
        new wxSpinCtrl(pllBox, wxID_ANY, wxEmptyString, wxDefaultPosition, wxDefaultSize, wxSP_ARROW_KEYS, 0, 0xFFFFF);
    spinFRAC_SDM_CGEN->Bind(wxEVT_SPINCTRL, &lms7002_pnlCLKGEN_view::OnFractionalChange, this);
    pllGrid->Add(spinFRAC_SDM_CGEN, 0, wxALL | wxEXPAND, 1);
    AddSpinCtrl(pllBox, pllGrid, LMS7002MCSR::DIV_OUTCH_CGEN, "Divider: 2*");
    chkAutoRetune = new wxCheckBox(pllBox, wxID_ANY, "Retune on change");
    pllGrid->Add(chkAutoRetune, 0, wxALL | wxALIGN_CENTER_VERTICAL, 1);
    pllSizer->Add(pllGrid, 1, wxALL | wxEXPAND, 5);
    pllRow->Add(pllSizer, 1, wxEXPAND, 5);

    wxStaticBoxSizer* comparatorSizer = new wxStaticBoxSizer(wxVERTICAL, this, "VCO Comparators");
    wxWindow* comparatorBox = comparatorSizer->GetStaticBox();
    wxFlexGridSizer* comparatorGrid = new wxFlexGridSizer(0, 2, 0, 5);
    AddLabel(comparatorBox, comparatorGrid, "High:");
    lblVCO_CMPHO_CGEN = AddLabel(comparatorBox, comparatorGrid, "???");
    AddLabel(comparatorBox, comparatorGrid, "Low:");
    lblVCO_CMPLO_CGEN = AddLabel(comparatorBox, comparatorGrid, "???");
    comparatorSizer->Add(comparatorGrid, 1, wxEXPAND | wxALL, 5);
    AddButton(comparatorBox, comparatorSizer, "Read", &lms7002_pnlCLKGEN_view::OnReadComparators);
    pllRow->Add(comparatorSizer, 1, wxEXPAND, 5);

    wxStaticBoxSizer* coarseSizer = new wxStaticBoxSizer(wxVERTICAL, this, "Coarse comparator");
    wxWindow* coarseBox = coarseSizer->GetStaticBox();
    wxFlexGridSizer* coarseGrid = new wxFlexGridSizer(0, 2, 0, 5);
    AddLabel(coarseBox, coarseGrid, "STEPDONE:");
    lblCOARSE_STEPDONE_CGEN = AddLabel(coarseBox, coarseGrid, "???");
    AddLabel(coarseBox, coarseGrid, "COMPO:");
    lblCOARSEPLL_COMPO_CGEN = AddLabel(coarseBox, coarseGrid, "???");
    coarseSizer->Add(coarseGrid, 0, wxEXPAND | wxALL, 5);
    AddButton(coarseBox, coarseSizer, "Read", &lms7002_pnlCLKGEN_view::OnReadCoarseComparator);
    pllRow->Add(coarseSizer, 1, wxEXPAND, 5);
    rightSizer->Add(pllRow, 1, wxEXPAND, 5);

    wxStaticBoxSizer* vcoSizer = new wxStaticBoxSizer(wxHORIZONTAL, this, "VCO");
    wxFlexGridSizer* vcoGrid = new wxFlexGridSizer(0, 2, 0, 5);
    vcoGrid->AddGrowableCol(1);
    AddSlider(vcoSizer->GetStaticBox(), vcoGrid, LMS7002MCSR::CSW_VCO_CGEN, "CSW_VCO_CGEN");
    AddSlider(vcoSizer->GetStaticBox(), vcoGrid, LMS7002MCSR::ICT_VCO_CGEN, "Scales VCO bias current");
    vcoSizer->Add(vcoGrid, 1, wxEXPAND, 0);
    rightSizer->Add(vcoSizer, 1, wxEXPAND, 5);

    wxStaticBoxSizer* chargePumpSizer = new wxStaticBoxSizer(wxHORIZONTAL, this, "Charge pump scales");
    wxFlexGridSizer* chargePumpGrid = new wxFlexGridSizer(0, 2, 0, 5);
    chargePumpGrid->AddGrowableCol(1);
    AddSlider(chargePumpSizer->GetStaticBox(), chargePumpGrid, LMS7002MCSR::IOFFSET_CP_CGEN, "Offset current");
    AddSlider(chargePumpSizer->GetStaticBox(), chargePumpGrid, LMS7002MCSR::IPULSE_CP_CGEN, "Pulse current");
    chargePumpSizer->Add(chargePumpGrid, 1, wxEXPAND, 0);
    rightSizer->Add(chargePumpSizer, 1, wxEXPAND, 5);

    wxFlexGridSizer* comparatorThresholdGrid = new wxFlexGridSizer(0, 2, 0, 5);
    AddComboBox(this,
        comparatorThresholdGrid,
        LMS7002MCSR::CMPLO_CTRL_CGEN,
        MakeChoices({ "Low threshold is set to 0.18V", "Low threshold is set to 0.1V" }),
        "CMPLO_CTRL:");
    rightSizer->Add(comparatorThresholdGrid, 1, wxEXPAND, 5);
    mainSizer->Add(rightSizer, 1, wxEXPAND, 5);

    SetSizerAndFit(mainSizer);
    UpdateTooltips();
}

void lms7002_pnlCLKGEN_view::OnParameterWritten(LMS7002MCSR param)
{
    switch (param)
    {
    case LMS7002MCSR::EN_ADCCLKH_CLKGN:
        UpdateInterfaceFrequencies();
        break;
    case LMS7002MCSR::CSW_VCO_CGEN:
        ReadComparators();
        break;
    case LMS7002MCSR::CLKH_OV_CLKL_CGEN:
        UpdateInterfaceFrequencies();
        UpdateCLKL();
        break;
    case LMS7002MCSR::INT_SDM_CGEN:
    case LMS7002MCSR::DIV_OUTCH_CGEN:
        OnPLLChanged();
        break;
    default:
        break;
    }
}

void lms7002_pnlCLKGEN_view::OnFractionalChange(wxSpinEvent& event)
{
    if (chip == nullptr)
        return;
    const uint32_t value = spinFRAC_SDM_CGEN->GetValue();
    WriteParam(LMS7002MCSR::FRAC_SDM_CGEN_LSB, value & 0xFFFF);
    WriteParam(LMS7002MCSR::FRAC_SDM_CGEN_MSB, (value >> 16) & 0xF);
    OnPLLChanged();
}

void lms7002_pnlCLKGEN_view::OnPLLChanged()
{
    lblRealOutFrequency->SetLabel(std::to_string(chip->GetFrequencyCGEN() / 1e6));
    if (chkAutoRetune->IsChecked())
    {
        wxCommandEvent event;
        OnTune(event);
    }
    else
        ReadComparators();
}

void lms7002_pnlCLKGEN_view::OnCalculate(wxCommandEvent& event)
{
    double freqMHz = 0;
    txtFrequency->GetValue().ToDouble(&freqMHz);
    chip->Modify_SPI_Reg_bits(LMS7002MCSR::MAC, 1, true);
    const int interpolation = chip->Get_SPI_Reg_bits(LMS7002MCSR::HBI_OVR_TXTSP);
    const int decimation = chip->Get_SPI_Reg_bits(LMS7002MCSR::HBD_OVR_RXTSP);
    const bool success = chip->SetInterfaceFrequency(freqMHz * 1e6, interpolation, decimation) == OpStatus::Success;
    UpdateGUI();
    if (!success)
    {
        wxMessageBox(_("CLKGEN: failed to set interface frequency"));
        return;
    }

    wxCommandEvent frequencyChanged(CGEN_FREQUENCY_CHANGED);
    wxPostEvent(this, frequencyChanged);
    wxCommandEvent logMessage(LOG_MESSAGE);
    logMessage.SetString(_("CGEN frequency set to ") + lblRealOutFrequency->GetLabel() + _(" MHz"));
    logMessage.SetInt(static_cast<int>(lime::LogLevel::Info));
    wxPostEvent(this, logMessage);
}

void lms7002_pnlCLKGEN_view::OnTune(wxCommandEvent& event)
{
    chip->Modify_SPI_Reg_bits(LMS7002MCSR::MAC, 1, true);
    if (chip->TuneVCO(lime::LMS7002M::VCO_Module::VCO_CGEN) != OpStatus::Success)
    {
        wxMessageBox(_("CLKGEN VCO Tune failed"));
        return;
    }
    UpdateGUI();
}

void lms7002_pnlCLKGEN_view::UpdateGUI()
{
    if (chip == nullptr)
        return;
    wxWindowUpdateLocker noUpdates(this);
    ILMS7002MTab::UpdateGUI();
    ReadComparators();
    UpdateInterfaceFrequencies();

    const double frequency = chip->GetFrequencyCGEN();
    lblRealOutFrequency->SetLabel(std::to_string(frequency / 1e6));
    txtFrequency->SetValue(wxString::Format("%.3f", frequency / 1e6));
    UpdateCLKL();
    lblRefClk_MHz->SetLabel(wxString::Format("%.3f", chip->GetReferenceClk_SX(TRXDir::Rx) / 1e6));
    spinFRAC_SDM_CGEN->SetValue(ReadParam(LMS7002MCSR::FRAC_SDM_CGEN_MSB) << 16 | ReadParam(LMS7002MCSR::FRAC_SDM_CGEN_LSB));
}

void lms7002_pnlCLKGEN_view::UpdateInterfaceFrequencies()
{
    lblRxTSPfreq->SetLabel(wxString::Format("%.3f", chip->GetReferenceClk_TSP(TRXDir::Rx) / 1e6));
    lblTxTSPfreq->SetLabel(wxString::Format("%.3f", chip->GetReferenceClk_TSP(TRXDir::Tx) / 1e6));
}

void lms7002_pnlCLKGEN_view::OnReadComparators(wxCommandEvent& event)
{
    ReadComparators();
}

void lms7002_pnlCLKGEN_view::ReadComparators()
{
    const uint16_t high = ReadParam(LMS7002MCSR::VCO_CMPHO_CGEN, true);
    lblVCO_CMPHO_CGEN->SetLabel(std::to_string(high));
    lblVCO_CMPHO_CGEN->SetBackgroundColour(high == 1 ? *wxGREEN : *wxRED);

    const uint16_t low = ReadParam(LMS7002MCSR::VCO_CMPLO_CGEN, true);
    lblVCO_CMPLO_CGEN->SetLabel(std::to_string(low));
    lblVCO_CMPLO_CGEN->SetBackgroundColour(low == 0 ? *wxGREEN : *wxRED);
}

void lms7002_pnlCLKGEN_view::OnReadCoarseComparator(wxCommandEvent& event)
{
    lblCOARSE_STEPDONE_CGEN->SetLabel(std::to_string(ReadParam(LMS7002MCSR::COARSE_STEPDONE, true)));
    lblCOARSEPLL_COMPO_CGEN->SetLabel(std::to_string(ReadParam(LMS7002MCSR::COARSEPLL_COMPO_CGEN, true)));
}

void lms7002_pnlCLKGEN_view::UpdateCLKL()
{
    double clkhFrequency = 0;
    txtFrequency->GetValue().ToDouble(&clkhFrequency);
    const int divider = 1 << std::max(cmbCLKH_OV_CLKL_CGEN->GetSelection(), 0);
    txtFrequencyCLKL->SetValue(wxString::Format("%.3f", clkhFrequency / divider));
}
