#include "lms7002_pnlTSP_view.h"

#include <cmath>

#include <wx/checkbox.h>
#include <wx/combobox.h>
#include <wx/msgdlg.h>
#include <wx/radiobut.h>
#include <wx/sizer.h>
#include <wx/statbox.h>
#include <wx/stattext.h>
#include <wx/textctrl.h>
#include <wx/wupdlock.h>

#include "lms7002_dlgGFIR_Coefficients.h"
#include "numericSlider.h"
#include "limesuiteng/LMS7002M.h"

using namespace lime;

namespace {
constexpr int ncoCount = 16;
constexpr uint8_t phaseCorrectorBits = 12;
constexpr uint8_t txDCCorrectorBits = 8;

// Choice index to CMIX_GAIN value, the R3 gain bit is the lowest bit of the index
const uint16_t cmixGainValues[] = { 2, 2, 0, 0, 1 };

const lms7002_pnlTSP_view::Parameters txParameters = {
    LMS7002MCSR::EN_TXTSP,
    LMS7002MCSR::DC_BYP_TXTSP,
    LMS7002MCSR::GC_BYP_TXTSP,
    LMS7002MCSR::PH_BYP_TXTSP,
    LMS7002MCSR::CMIX_BYP_TXTSP,
    { LMS7002MCSR::GFIR1_BYP_TXTSP, LMS7002MCSR::GFIR2_BYP_TXTSP, LMS7002MCSR::GFIR3_BYP_TXTSP },
    LMS7002MCSR::BSTART_TXTSP,
    LMS7002MCSR::MODE_TX,
    LMS7002MCSR::SEL_TX,
    LMS7002MCSR::DTHBIT_TX,
    LMS7002MCSR::TSGSWAPIQ_TXTSP,
    LMS7002MCSR::TSGFCW_TXTSP,
    LMS7002MCSR::TSGMODE_TXTSP,
    LMS7002MCSR::INSEL_TXTSP,
    LMS7002MCSR::TSGFC_TXTSP,
    LMS7002MCSR::CMIX_SC_TXTSP,
    LMS7002MCSR::CMIX_GAIN_TXTSP,
    LMS7002MCSR::CMIX_GAIN_TXTSP_R3,
    LMS7002MCSR::HBI_OVR_TXTSP,
    { LMS7002MCSR::GFIR1_L_TXTSP, LMS7002MCSR::GFIR2_L_TXTSP, LMS7002MCSR::GFIR3_L_TXTSP },
    { LMS7002MCSR::GFIR1_N_TXTSP, LMS7002MCSR::GFIR2_N_TXTSP, LMS7002MCSR::GFIR3_N_TXTSP },
    LMS7002MCSR::IQCORR_TXTSP,
    LMS7002MCSR::GCORRI_TXTSP,
    LMS7002MCSR::GCORRQ_TXTSP,
    LMS7002MCSR::DC_REG_TXTSP,
    LMS7002MCSR::TSGDCLDI_TXTSP,
    LMS7002MCSR::TSGDCLDQ_TXTSP,
};

const lms7002_pnlTSP_view::Parameters rxParameters = {
    LMS7002MCSR::EN_RXTSP,
    LMS7002MCSR::DC_BYP_RXTSP,
    LMS7002MCSR::GC_BYP_RXTSP,
    LMS7002MCSR::PH_BYP_RXTSP,
    LMS7002MCSR::CMIX_BYP_RXTSP,
    { LMS7002MCSR::GFIR1_BYP_RXTSP, LMS7002MCSR::GFIR2_BYP_RXTSP, LMS7002MCSR::GFIR3_BYP_RXTSP },
    LMS7002MCSR::BSTART_RXTSP,
    LMS7002MCSR::MODE_RX,
    LMS7002MCSR::SEL_RX,
    LMS7002MCSR::DTHBIT_RX,
    LMS7002MCSR::TSGSWAPIQ_RXTSP,
    LMS7002MCSR::TSGFCW_RXTSP,
    LMS7002MCSR::TSGMODE_RXTSP,
    LMS7002MCSR::INSEL_RXTSP,
    LMS7002MCSR::TSGFC_RXTSP,
    LMS7002MCSR::CMIX_SC_RXTSP,
    LMS7002MCSR::CMIX_GAIN_RXTSP,
    LMS7002MCSR::CMIX_GAIN_RXTSP_R3,
    LMS7002MCSR::HBD_OVR_RXTSP,
    { LMS7002MCSR::GFIR1_L_RXTSP, LMS7002MCSR::GFIR2_L_RXTSP, LMS7002MCSR::GFIR3_L_RXTSP },
    { LMS7002MCSR::GFIR1_N_RXTSP, LMS7002MCSR::GFIR2_N_RXTSP, LMS7002MCSR::GFIR3_N_RXTSP },
    LMS7002MCSR::IQCORR_RXTSP,
    LMS7002MCSR::GCORRI_RXTSP,
    LMS7002MCSR::GCORRQ_RXTSP,
    LMS7002MCSR::DC_REG_RXTSP,
    LMS7002MCSR::TSGDCLDI_RXTSP,
    LMS7002MCSR::TSGDCLDQ_RXTSP,
};

wxString PhaseAngle(int phaseCorrector)
{
    return wxString::Format("%.3f", std::atan(phaseCorrector / 2048.0) * 180 / M_PI);
}
} // namespace

const lms7002_pnlTSP_view::Parameters& lms7002_pnlTSP_view::GetParameters(TRXDir direction)
{
    return direction == TRXDir::Tx ? txParameters : rxParameters;
}

lms7002_pnlTSP_view::lms7002_pnlTSP_view(wxWindow* parent, wxWindowID id, TRXDir direction)
    : ILMS7002MTab(parent, id)
    , direction(direction)
    , params(GetParameters(direction))
    , chkCAPSEL_ADC(nullptr)
    , lblADCI(nullptr)
    , lblADCQ(nullptr)
    , lblRSSI(nullptr)
{
    const bool tx = direction == TRXDir::Tx;
    wxFlexGridSizer* mainSizer = new wxFlexGridSizer(0, 3, 5, 5);

    // Enable, bypasses, BIST and RSSI
    wxFlexGridSizer* leftSizer = new wxFlexGridSizer(0, 1, 5, 5);
    AddCheckBox(this, leftSizer, params.enable, tx ? "Enable TxTSP" : "Enable RxTSP");
    wxStaticBoxSizer* bypassSizer = new wxStaticBoxSizer(wxVERTICAL, this, "Bypass");
    wxWindow* bypassBox = bypassSizer->GetStaticBox();
    AddCheckBox(bypassBox, bypassSizer, params.bypassDC, "DC corrector");
    if (!tx)
        mMaskRevision1Controls.push_back(AddCheckBox(bypassBox, bypassSizer, LMS7002MCSR::DCLOOP_STOP, "DC tracking loop"));
    AddCheckBox(bypassBox, bypassSizer, params.bypassGain, "Gain corrector");
    AddCheckBox(bypassBox, bypassSizer, params.bypassPhase, "Phase corrector");
    AddCheckBox(bypassBox, bypassSizer, params.bypassCMIX, "CMIX");
    if (tx)
        AddCheckBox(bypassBox, bypassSizer, LMS7002MCSR::ISINC_BYP_TXTSP, "ISINC");
    else
        AddCheckBox(bypassBox, bypassSizer, LMS7002MCSR::AGC_BYP_RXTSP, "AGC");
    for (int i = 0; i < 3; ++i)
        AddCheckBox(bypassBox, bypassSizer, params.bypassGFIR[i], wxString::Format("GFIR%i", i + 1));
    leftSizer->Add(bypassSizer, 0, wxEXPAND, 0);

    wxStaticBoxSizer* bistSizer = new wxStaticBoxSizer(wxVERTICAL, this, "BIST");
    wxWindow* bistBox = bistSizer->GetStaticBox();
    AddCheckBox(bistBox, bistSizer, params.startBIST, "Start BIST");
    wxFlexGridSizer* bistGrid = new wxFlexGridSizer(0, 2, 2, 5);
    bistGrid->AddGrowableCol(1);
    // the TxTSP has one state for both channels
    AddLabel(bistBox, bistGrid, tx ? "State:" : "State I:");
    lblBISTStateI = AddLabel(bistBox, bistGrid, "?");
    AddLabel(bistBox, bistGrid, "Signature I:");
    lblBISTSignatureI = AddLabel(bistBox, bistGrid, "?????????");
    if (!tx)
    {
        AddLabel(bistBox, bistGrid, "State Q:");
        lblBISTStateQ = AddLabel(bistBox, bistGrid, "?");
    }
    else
        lblBISTStateQ = nullptr;
    AddLabel(bistBox, bistGrid, "Signature Q:");
    lblBISTSignatureQ = AddLabel(bistBox, bistGrid, "?????????");
    bistSizer->Add(bistGrid, 0, wxEXPAND, 0);
    AddButton(bistBox, bistSizer, "Read BIST", &lms7002_pnlTSP_view::OnReadBIST);
    leftSizer->Add(bistSizer, 0, wxEXPAND, 0);

    if (!tx)
    {
        wxStaticBoxSizer* rssiSizer = new wxStaticBoxSizer(wxVERTICAL, this, "RSSI");
        wxWindow* rssiBox = rssiSizer->GetStaticBox();
        wxFlexGridSizer* rssiGrid = new wxFlexGridSizer(0, 2, 0, 5);
        rssiGrid->AddGrowableCol(1);
        AddLabel(rssiBox, rssiGrid, "ADCI:");
        lblADCI = AddLabel(rssiBox, rssiGrid, "???");
        AddLabel(rssiBox, rssiGrid, "ADCQ:");
        lblADCQ = AddLabel(rssiBox, rssiGrid, "???");
        AddLabel(rssiBox, rssiGrid, "RSSI:");
        lblRSSI = AddLabel(rssiBox, rssiGrid, "???");
        chkCAPSEL_ADC = AddCheckBox(rssiBox, rssiGrid, LMS7002MCSR::CAPSEL_ADC, "CAPSEL_ADC");
        AddButton(rssiBox, rssiGrid, "Read", &lms7002_pnlTSP_view::OnReadRSSI);
        rssiSizer->Add(rssiGrid, 0, wxEXPAND, 0);
        leftSizer->Add(rssiSizer, 0, wxEXPAND, 0);
    }
    mainSizer->Add(leftSizer, 0, 0, 0);

    // NCO
    wxStaticBoxSizer* ncoSizer = new wxStaticBoxSizer(wxHORIZONTAL, this, "NCO");
    wxWindow* ncoBox = ncoSizer->GetStaticBox();
    wxFlexGridSizer* ncoGrid = new wxFlexGridSizer(0, 3, 0, 5);
    ncoGrid->AddSpacer(0);
    lblNCOColumn1 = AddLabel(ncoBox, ncoGrid, "FCW (MHz)");
    lblNCOColumn2 = AddLabel(ncoBox, ncoGrid, "Angle (Deg)");
    for (int i = 0; i < ncoCount; ++i)
    {
        wxRadioButton* selection =
            new wxRadioButton(ncoBox, wxID_ANY, wxEmptyString, wxDefaultPosition, wxDefaultSize, i == 0 ? wxRB_GROUP : 0);
        selection->Bind(wxEVT_RADIOBUTTON, &lms7002_pnlTSP_view::OnNCOSelectionChange, this);
        ncoGrid->Add(selection, 0, wxLEFT | wxALIGN_CENTER_VERTICAL, 5);
        ncoSelections.push_back(selection);

        wxTextCtrl* input = new wxTextCtrl(ncoBox, wxID_ANY);
        input->SetMaxLength(10);
        ncoGrid->Add(input, 0, 0, 0);
        ncoInputs.push_back(input);

        ncoAngles.push_back(AddLabel(ncoBox, ncoGrid, "0.0000"));
    }
    ncoSizer->Add(ncoGrid, 0, 0, 0);

    wxFlexGridSizer* ncoControls = new wxFlexGridSizer(0, 1, 5, 0);
    wxFlexGridSizer* refClkGrid = new wxFlexGridSizer(0, 2, 5, 5);
    AddLabel(ncoBox, refClkGrid, "RefClk (MHz):");
    lblRefClk = AddLabel(ncoBox, refClkGrid, "30.72");
    ncoControls->Add(refClkGrid, 0, 0, 0);
    AddButton(ncoBox, ncoControls, "Upload NCO", &lms7002_pnlTSP_view::OnUploadNCO);
    rgrNCOMode = AddRadioBox(ncoBox, ncoControls, params.ncoMode, "Mode", MakeChoices({ "FCW", "PHO" }), 2);
    wxFlexGridSizer* additionalGrid = new wxFlexGridSizer(0, 2, 5, 5);
    additionalGrid->AddGrowableCol(1);
    lblNCOAdditional = AddLabel(ncoBox, additionalGrid, "FCW (MHz):");
    txtNCOAdditional = new wxTextCtrl(ncoBox, wxID_ANY);
    txtNCOAdditional->SetMaxLength(10);
    txtNCOAdditional->Bind(wxEVT_TEXT, &lms7002_pnlTSP_view::OnNCOAdditionalChange, this);
    txtNCOAdditional->Bind(wxEVT_MOUSEWHEEL, &lms7002_pnlTSP_view::OnNCOAdditionalMouseWheel, this);
    additionalGrid->Add(txtNCOAdditional, 1, wxEXPAND, 0);
    ncoControls->Add(additionalGrid, 0, wxEXPAND, 0);
    wxFlexGridSizer* ditherGrid = new wxFlexGridSizer(0, 2, 5, 5);
    ditherGrid->AddGrowableCol(1);
    AddComboBox(ncoBox, ditherGrid, params.ditherBits, NumberChoices(params.ditherBits), "Bits to dither:");
    ncoControls->Add(ditherGrid, 0, wxEXPAND, 0);

    wxStaticBoxSizer* testSignalSizer = new wxStaticBoxSizer(wxVERTICAL, ncoBox, "TSG");
    wxWindow* testSignalBox = testSignalSizer->GetStaticBox();
    AddCheckBox(testSignalBox, testSignalSizer, params.swapTestSignalIQ, "Swap I and Q\n signal sources from TSG");
    wxFlexGridSizer* testSignalGrid = new wxFlexGridSizer(0, 2, 5, 5);
    AddRadioBox(testSignalBox,
        testSignalGrid,
        params.testSignalFrequency,
        "TSGFCW",
        MakeChoices({ "TSP clk/8", "TSP clk/4" }),
        1,
        wxRA_SPECIFY_COLS,
        ValueList({ 1, 2 }));
    AddRadioBox(testSignalBox, testSignalGrid, params.testSignalMode, "TSGMODE", MakeChoices({ "NCO", "DC source" }));
    AddRadioBox(testSignalBox,
        testSignalGrid,
        params.inputSource,
        "Input source",
        tx ? MakeChoices({ "LML output", "Test signal" }) : MakeChoices({ "ADC", "Test signal" }));
    AddRadioBox(testSignalBox, testSignalGrid, params.testSignalAmplitude, "TSGFC", MakeChoices({ "-6 dB", "Full scale" }));
    testSignalSizer->Add(testSignalGrid, 0, 0, 0);
    ncoControls->Add(testSignalSizer, 0, 0, 0);

    if (!tx)
    {
        wxStaticBoxSizer* dcAverageSizer = new wxStaticBoxSizer(wxVERTICAL, ncoBox, "DC avg. window size:");
        AddComboBox(dcAverageSizer->GetStaticBox(), dcAverageSizer, LMS7002MCSR::DCCORR_AVG_RXTSP, MakeChoices(7, [](int i) {
            return wxString::Format("2^%i", i + 12);
        }));
        ncoControls->Add(dcAverageSizer, 0, wxEXPAND, 0);
    }
    ncoSizer->Add(ncoControls, 0, 0, 0);
    mainSizer->Add(ncoSizer, 0, 0, 0);

    // DC source, CMIX, filters and correctors
    wxFlexGridSizer* rightSizer = new wxFlexGridSizer(0, 1, 5, 5);
    wxFlexGridSizer* topRow = new wxFlexGridSizer(0, 3, 0, 5);
    topRow->AddGrowableCol(1);
    wxBoxSizer* dcSourceSizer = new wxBoxSizer(wxVERTICAL);
    wxBoxSizer* dcRegisterSizer = new wxBoxSizer(wxHORIZONTAL);
    AddLabel(this, dcRegisterSizer, "DC_REG:");
    txtDCRegister = new wxTextCtrl(this, wxID_ANY, "ffff");
    dcRegisterSizer->Add(txtDCRegister, 0, 0, 0);
    dcSourceSizer->Add(dcRegisterSizer, 0, 0, 0);
    wxButton* loadDCIButton = new wxButton(this, wxID_ANY, "Load to DC I");
    loadDCIButton->Bind(wxEVT_BUTTON, [this](wxCommandEvent&) { OnLoadDC(params.loadDCI); });
    dcSourceSizer->Add(loadDCIButton, 0, wxALL, 1);
    wxButton* loadDCQButton = new wxButton(this, wxID_ANY, "Load to DC Q");
    loadDCQButton->Bind(wxEVT_BUTTON, [this](wxCommandEvent&) { OnLoadDC(params.loadDCQ); });
    dcSourceSizer->Add(loadDCQButton, 0, wxALL, 1);
    topRow->Add(dcSourceSizer, 0, 0, 0);

    wxStaticBoxSizer* cmixSizer = new wxStaticBoxSizer(wxVERTICAL, this, "CMIX");
    wxWindow* cmixBox = cmixSizer->GetStaticBox();
    AddComboBox(cmixBox, cmixSizer, params.cmixDirection, MakeChoices({ "Upconvert", "Downconvert" }));
    wxFlexGridSizer* cmixGainGrid = new wxFlexGridSizer(0, 2, 0, 0);
    cmixGainGrid->AddGrowableCol(1);
    AddLabel(cmixBox, cmixGainGrid, "Gain:");
    cmbCMIXGain = new wxComboBox(cmixBox, wxID_ANY, wxEmptyString, wxDefaultPosition, wxDefaultSize, 0, nullptr, wxCB_READONLY);
    cmbCMIXGain->Bind(wxEVT_COMBOBOX, &lms7002_pnlTSP_view::OnCMIXGainChange, this);
    cmixGainGrid->Add(cmbCMIXGain, 0, wxEXPAND, 0);
    cmixSizer->Add(cmixGainGrid, 0, wxEXPAND, 0);
    topRow->Add(cmixSizer, 0, wxEXPAND, 0);

    wxStaticBoxSizer* rateSizer = new wxStaticBoxSizer(wxVERTICAL, this, tx ? "Interpolation" : "Decimation");
    wxWindow* rateBox = rateSizer->GetStaticBox();
    wxFlexGridSizer* rateGrid = new wxFlexGridSizer(0, 2, 0, 0);
    rateGrid->AddGrowableCol(1);
    AddComboBox(rateBox,
        rateGrid,
        params.halfBandRatio,
        MakeChoices({ "2^1", "2^2", "2^3", "2^4", "2^5", "Bypass" }),
        tx ? "HBI ratio:" : "HBD ratio:",
        ValueList({ 0, 1, 2, 3, 4, 7 }));
    if (!tx)
        mMaskRevision1Controls.push_back(AddComboBox(rateBox,
            rateGrid,
            LMS7002MCSR::HBD_DLY,
            MakeChoices({ "No delay", "1 sample", "2 samples", "3 samples", "4 samples" }),
            "Delay line:"));
    rateSizer->Add(rateGrid, 0, wxEXPAND, 0);
    topRow->Add(rateSizer, 0, wxEXPAND, 0);
    rightSizer->Add(topRow, 0, wxEXPAND, 0);

    wxStaticBoxSizer* gfirSizer = new wxStaticBoxSizer(wxVERTICAL, this, "GFIR");
    wxWindow* gfirBox = gfirSizer->GetStaticBox();
    wxBoxSizer* gfirRow = new wxBoxSizer(wxHORIZONTAL);
    for (uint8_t i = 0; i < 3; ++i)
    {
        wxStaticBoxSizer* filterSizer = new wxStaticBoxSizer(wxVERTICAL, gfirBox, wxString::Format("GFIR%i", i + 1));
        wxWindow* filterBox = filterSizer->GetStaticBox();
        wxFlexGridSizer* filterGrid = new wxFlexGridSizer(0, 2, 0, 5);
        filterGrid->AddGrowableCol(1);
        AddComboBox(filterBox, filterGrid, params.gfirLength[i], NumberChoices(params.gfirLength[i]), "Length:");
        AddSpinCtrl(filterBox, filterGrid, params.gfirClockRatio[i], "Clk ratio:");
        filterSizer->Add(filterGrid, 0, wxEXPAND, 0);
        wxButton* coefficientsButton = new wxButton(filterBox, wxID_ANY, "Coefficients");
        coefficientsButton->Bind(wxEVT_BUTTON, [this, i](wxCommandEvent&) { OnGFIRCoefficients(i); });
        filterSizer->Add(coefficientsButton, 0, wxALL, 1);
        gfirRow->Add(filterSizer, 0, wxRIGHT, 5);
    }
    gfirSizer->Add(gfirRow, 0, 0, 0);
    wxStaticBoxSizer* lpfSizer = new wxStaticBoxSizer(wxVERTICAL, gfirBox, "Configure GFIRs as LPF");
    wxWindow* lpfBox = lpfSizer->GetStaticBox();
    wxFlexGridSizer* lpfGrid = new wxFlexGridSizer(0, 3, 0, 5);
    AddLabel(lpfBox, lpfGrid, "Bandwidth (MHz):");
    txtLPFBandwidth = new wxTextCtrl(lpfBox, wxID_ANY, "0");
    txtLPFBandwidth->SetMaxLength(8);
    lpfGrid->Add(txtLPFBandwidth, 0, wxALIGN_CENTER_VERTICAL, 0);
    AddButton(lpfBox, lpfGrid, "Set", &lms7002_pnlTSP_view::OnSetLPF);
    AddLabel(lpfBox, lpfGrid, "Sample rate:");
    lblSampleRate = AddLabel(lpfBox, lpfGrid, "0 MHz");
    lpfSizer->Add(lpfGrid, 0, 0, 0);
    gfirSizer->Add(lpfSizer, 0, 0, 0);
    rightSizer->Add(gfirSizer, 0, 0, 0);

    wxFlexGridSizer* correctorSizer = new wxFlexGridSizer(0, tx ? 1 : 2, 5, 5);
    correctorSizer->AddGrowableCol(0);
    wxStaticBoxSizer* phaseSizer = new wxStaticBoxSizer(wxVERTICAL, this, "Phase Corr");
    wxWindow* phaseBox = phaseSizer->GetStaticBox();
    const int phaseLimit = 1 << (phaseCorrectorBits - 1);
    AddSlider(phaseBox,
        phaseSizer,
        params.phaseCorrector,
        wxEmptyString,
        -phaseLimit,
        phaseLimit - 1,
        TwosComplement(phaseCorrectorBits));
    wxBoxSizer* angleSizer = new wxBoxSizer(wxHORIZONTAL);
    AddLabel(phaseBox, angleSizer, "Alpha (Deg):");
    lblPhaseAlpha = AddLabel(phaseBox, angleSizer, "0");
    phaseSizer->Add(angleSizer, 0, 0, 0);
    correctorSizer->Add(phaseSizer, 0, wxEXPAND, 0);

    wxStaticBoxSizer* gainSizer = new wxStaticBoxSizer(wxVERTICAL, this, "Gain Corrector");
    wxFlexGridSizer* gainGrid = new wxFlexGridSizer(0, 2, 0, 5);
    gainGrid->AddGrowableCol(1);
    AddSlider(gainSizer->GetStaticBox(), gainGrid, params.gainCorrectorI, "I:");
    AddSlider(gainSizer->GetStaticBox(), gainGrid, params.gainCorrectorQ, "Q:");
    gainSizer->Add(gainGrid, 0, wxEXPAND, 0);
    correctorSizer->Add(gainSizer, 0, wxEXPAND, 0);

    if (tx)
    {
        wxStaticBoxSizer* dcSizer = new wxStaticBoxSizer(wxVERTICAL, this, "DC Corrector");
        wxFlexGridSizer* dcGrid = new wxFlexGridSizer(0, 2, 0, 5);
        dcGrid->AddGrowableCol(1);
        const int dcLimit = 1 << (txDCCorrectorBits - 1);
        for (LMS7002MCSR param : { LMS7002MCSR::DCCORRI_TXTSP, LMS7002MCSR::DCCORRQ_TXTSP })
            AddSlider(dcSizer->GetStaticBox(),
                dcGrid,
                param,
                param == LMS7002MCSR::DCCORRI_TXTSP ? "I:" : "Q:",
                -dcLimit,
                dcLimit - 1,
                TwosComplement(txDCCorrectorBits));
        dcSizer->Add(dcGrid, 0, wxEXPAND, 0);
        correctorSizer->Add(dcSizer, 0, wxEXPAND, 0);
    }
    rightSizer->Add(correctorSizer, 0, wxEXPAND, 0);

    if (!tx)
    {
        wxStaticBoxSizer* agcSizer = new wxStaticBoxSizer(wxVERTICAL, this, "AGC");
        wxWindow* agcBox = agcSizer->GetStaticBox();
        wxFlexGridSizer* agcGrid = new wxFlexGridSizer(0, 2, 0, 5);
        agcGrid->AddGrowableCol(1);
        AddComboBox(agcBox, agcGrid, LMS7002MCSR::AGC_MODE_RXTSP, MakeChoices({ "AGC", "RSSI", "Bypass" }), "Mode:");
        AddComboBox(agcBox,
            agcGrid,
            LMS7002MCSR::AGC_AVG_RXTSP,
            MakeChoices(8, [](int i) { return wxString::Format("2^%i", i + 7); }),
            "Window size:");
        AddSlider(agcBox, agcGrid, LMS7002MCSR::AGC_K_RXTSP, "Loop gain:", 0, (1 << 18) - 1);
        AddSlider(agcBox, agcGrid, LMS7002MCSR::AGC_ADESIRED_RXTSP, "Output level:");
        agcSizer->Add(agcGrid, 0, wxEXPAND, 0);
        rightSizer->Add(agcSizer, 0, wxEXPAND, 0);
    }
    mainSizer->Add(rightSizer, 0, 0, 0);

    SetSizerAndFit(mainSizer);
    UpdateTooltips();
}

void lms7002_pnlTSP_view::Initialize(LMS7002M* pControl)
{
    ILMS7002MTab::Initialize(pControl);
    if (pControl == nullptr)
        return;
    // the -3 and +3 dB gains need the R3 gain bit
    const bool maskRevision1 = ReadParam(LMS7002MCSR::MASK) != 0;
    cmbCMIXGain->Set(
        MakeChoices({ "-6 dB", maskRevision1 ? "-3 dB" : "-6 dB", "0 dB", maskRevision1 ? "+3 dB" : "+6 dB", "+6 dB" }));
}

void lms7002_pnlTSP_view::UpdateGUI()
{
    if (chip == nullptr)
        return;
    wxWindowUpdateLocker noUpdates(this);
    ILMS7002MTab::UpdateGUI();

    lblRefClk->SetLabel(wxString::Format("%3.3f", chip->GetReferenceClk_TSP(direction) / 1e6));
    lblSampleRate->SetLabel(wxString::Format("%3.3f MHz", chip->GetSampleRate(direction) / 1e6));
    UpdatePhaseAngle();

    ncoSelections[ReadParam(params.ncoSelection) % ncoCount]->SetValue(true);
    UpdateNCOInputs();

    const uint16_t cmixGain = ReadParam(params.cmixGain);
    int cmixGainIndex = 0;
    for (size_t i = 0; i < std::size(cmixGainValues); ++i)
        if (cmixGainValues[i] == cmixGain)
        {
            cmixGainIndex = i;
            break;
        }
    if (ReadParam(params.cmixGainR3) && cmixGainIndex + 1 < static_cast<int>(cmbCMIXGain->GetCount()))
        cmixGainIndex |= 1;
    cmbCMIXGain->SetSelection(cmixGainIndex);

    WarnIfChannelBDisabled();
}

void lms7002_pnlTSP_view::OnParameterWritten(LMS7002MCSR param)
{
    if (param == params.ncoMode)
        UpdateNCOInputs();
    else if (param == params.phaseCorrector)
        UpdatePhaseAngle();
}

void lms7002_pnlTSP_view::UpdatePhaseAngle()
{
    lblPhaseAlpha->SetLabel(PhaseAngle(TwosComplement(phaseCorrectorBits).toControl(ReadParam(params.phaseCorrector))));
}

void lms7002_pnlTSP_view::OnCMIXGainChange(wxCommandEvent& event)
{
    const int index = cmbCMIXGain->GetSelection();
    if (index < 0 || index >= static_cast<int>(std::size(cmixGainValues)))
        return;
    WriteParam(params.cmixGainR3, index % 2);
    WriteParam(params.cmixGain, cmixGainValues[index]);
}

void lms7002_pnlTSP_view::OnNCOSelectionChange(wxCommandEvent& event)
{
    for (size_t i = 0; i < ncoSelections.size(); ++i)
        if (event.GetEventObject() == ncoSelections[i])
        {
            WriteParam(params.ncoSelection, i);
            return;
        }
}

void lms7002_pnlTSP_view::OnUploadNCO(wxCommandEvent& event)
{
    const bool phaseMode = rgrNCOMode->GetSelection() == 1;
    WriteParam(params.ncoMode, phaseMode);

    double values[ncoCount];
    for (int i = 0; i < ncoCount; ++i)
    {
        values[i] = 0;
        ncoInputs[i]->GetValue().ToDouble(&values[i]);
    }
    double additional = 0;
    txtNCOAdditional->GetValue().ToDouble(&additional);
    if (phaseMode)
        chip->SetNCOPhases(direction, values, ncoCount, additional);
    else
    {
        for (double& frequency : values)
            frequency *= 1e6;
        chip->SetNCOFrequencies(direction, values, ncoCount, additional);
    }
    UpdateGUI(); // the API changes the NCO selection
}

void lms7002_pnlTSP_view::UpdateNCOInputs()
{
    // ChangeValue does not send text events, so the shown values are not written back
    if (rgrNCOMode->GetSelection() == 0) // FCW mode
    {
        double phaseOffset = 0;
        const auto frequencies = chip->GetNCOFrequencies(direction, &phaseOffset);
        for (size_t i = 0; i < ncoInputs.size() && i < frequencies.size(); ++i)
            ncoInputs[i]->ChangeValue(wxString::Format("%.6f", frequencies[i] / 1e6));
        txtNCOAdditional->ChangeValue(wxString::Format("%.3f", phaseOffset));
        lblNCOAdditional->SetLabel("PHO (deg)");
        lblNCOColumn1->SetLabel("FCW (MHz)");
        lblNCOColumn2->SetLabel("PHO (deg)");
    }
    else // PHO mode
    {
        double frequency = 0;
        const auto angles = chip->GetNCOPhases(direction, &frequency);
        for (size_t i = 0; i < ncoInputs.size() && i < angles.size(); ++i)
            ncoInputs[i]->ChangeValue(wxString::Format("%.3f", angles[i]));
        txtNCOAdditional->ChangeValue(wxString::Format("%.6f", frequency / 1e6));
        lblNCOAdditional->SetLabel("FCW (MHz)");
        lblNCOColumn1->SetLabel("PHO (deg)");
        lblNCOColumn2->SetLabel("FCW (MHz)");
    }
    UpdateNCOAngles();
}

void lms7002_pnlTSP_view::UpdateNCOAngles()
{
    // the second column shows the value shared by all NCOs: the phase offset or the frequency
    double value = 0;
    txtNCOAdditional->GetValue().ToDouble(&value);
    for (wxStaticText* angle : ncoAngles)
        angle->SetLabel(wxString::Format("%3.3f", value));
}

void lms7002_pnlTSP_view::OnNCOAdditionalChange(wxCommandEvent& event)
{
    // write the phase offset or frequency on every change, to ease tuning it in measurements
    double value = 0;
    txtNCOAdditional->GetValue().ToDouble(&value);
    if (rgrNCOMode->GetSelection() == 0)
        chip->SetNCOPhaseOffsetForMode0(direction, value);
    else
        chip->SetNCOFrequency(direction, 0, value * 1e6);
    UpdateNCOAngles();
}

void lms7002_pnlTSP_view::OnNCOAdditionalMouseWheel(wxMouseEvent& event)
{
    double value = 0;
    txtNCOAdditional->GetValue().ToDouble(&value);
    value += event.GetWheelRotation() / event.GetWheelDelta() * 0.1;
    txtNCOAdditional->SetValue(wxString::Format("%.1f", value > 0 ? value : 0));
}

void lms7002_pnlTSP_view::OnLoadDC(LMS7002MCSR loadParam)
{
    long value = 0;
    txtDCRegister->GetValue().ToLong(&value, 16);
    WriteParam(params.dcRegister, value);
    WriteParam(loadParam, 0);
    WriteParam(loadParam, 1);
    WriteParam(loadParam, 0);
}

void lms7002_pnlTSP_view::OnGFIRCoefficients(uint8_t gfirIndex)
{
    lms7002_dlgGFIR_Coefficients dialog(this, wxID_ANY, wxString::Format("GFIR%i Coefficients", gfirIndex + 1));
    if (dialog.ReadCoefficients(direction, gfirIndex, chip) >= 0 && dialog.ShowModal() == wxID_OK)
        dialog.WriteCoefficients(direction, gfirIndex, chip);
    UpdateGUI();
}

void lms7002_pnlTSP_view::OnSetLPF(wxCommandEvent& event)
{
    double bandwidthMHz = 0;
    txtLPFBandwidth->GetValue().ToDouble(&bandwidthMHz);
    const LMS7002M::Channel channel = mChannel == 0 ? LMS7002M::Channel::ChA : LMS7002M::Channel::ChB;
    if (chip->SetGFIRFilter(direction, channel, true, bandwidthMHz * 1e6) != OpStatus::Success)
        wxMessageBox(_("GFIR configuration failed"), _("Error"));
    UpdateGUI();
}

uint32_t lms7002_pnlTSP_view::CaptureRx(uint16_t captureSelection)
{
    WriteParam(LMS7002MCSR::CAPSEL, captureSelection);
    WriteParam(LMS7002MCSR::CAPTURE, 0);
    WriteParam(LMS7002MCSR::CAPTURE, 1);
    WriteParam(LMS7002MCSR::CAPTURE, 0);
    return static_cast<uint32_t>(chip->SPI_read(0x040F, true)) << 16 | chip->SPI_read(0x040E, true);
}

void lms7002_pnlTSP_view::OnReadBIST(wxCommandEvent& event)
{
    if (direction == TRXDir::Tx)
    {
        const uint16_t state = ReadParam(LMS7002MCSR::BSTATE_TXTSP, true);
        lblBISTStateI->SetLabel(std::to_string(state));
        lblBISTSignatureI->SetLabel(wxString::Format("0x%06X", ReadWideParam(LMS7002MCSR::BSIGI_TXTSP)));
        lblBISTSignatureQ->SetLabel(wxString::Format("0x%06X", ReadWideParam(LMS7002MCSR::BSIGQ_TXTSP)));
        return;
    }

    // the state is in bit 0, the signature in the 23 bits above it
    const uint32_t bistI = CaptureRx(2);
    lblBISTSignatureI->SetLabel(wxString::Format("0x%06X", (bistI >> 1) & 0x7FFFFF));
    lblBISTStateI->SetLabel(wxString::Format("0x%X", bistI & 0x1));
    const uint32_t bistQ = CaptureRx(3);
    lblBISTSignatureQ->SetLabel(wxString::Format("0x%06X", (bistQ >> 1) & 0x7FFFFF));
    lblBISTStateQ->SetLabel(wxString::Format("0x%X", bistQ & 0x1));
}

void lms7002_pnlTSP_view::OnReadRSSI(wxCommandEvent& event)
{
    const uint32_t adc = CaptureRx(1);
    const uint16_t adcI = adc & 0xFFFF;
    const uint16_t adcQ = adc >> 16;
    if (chkCAPSEL_ADC->GetValue())
    {
        lblADCI->SetLabel(wxString::Format("0x%04X", adcI));
        lblADCQ->SetLabel(wxString::Format("0x%04X", adcQ));
        lblRSSI->SetLabel(" ----- ");
        return;
    }
    lblADCI->SetLabel(wxString::Format("0x%03X", adcI & 0x3FF));
    lblADCQ->SetLabel(wxString::Format("0x%03X", adcQ & 0x3FF));
    // the RSSI is in the 2 low bits of the first register and the second register
    const uint32_t rssi = CaptureRx(0);
    lblRSSI->SetLabel(wxString::Format("0x%05X", ((rssi & 0x3) | (rssi >> 16) << 2) & 0x3FFFF));
}
