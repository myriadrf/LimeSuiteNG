#include "lms7002_pnlTRF_view.h"

#include <wx/checkbox.h>
#include <wx/sizer.h>
#include <wx/statbox.h>

using namespace lime;

lms7002_pnlTRF_view::lms7002_pnlTRF_view(wxWindow* parent, wxWindowID id, const wxPoint& pos, const wxSize& size, long style)
    : ILMS7002MTab(parent, id, pos, size, style)
{
    wxFlexGridSizer* mainSizer = new wxFlexGridSizer(0, 2, 5, 5);
    wxFlexGridSizer* leftSizer = new wxFlexGridSizer(0, 1, 5, 5);

    wxStaticBoxSizer* powerSizer = new wxStaticBoxSizer(wxVERTICAL, this, "Power down controls");
    wxWindow* powerBox = powerSizer->GetStaticBox();
    AddCheckBox(powerBox, powerSizer, LMS7002MCSR::PD_PDET_TRF, "Power detector");
    AddCheckBox(powerBox, powerSizer, LMS7002MCSR::PD_TLOBUF_TRF, "TX LO buffer");
    AddCheckBox(powerBox, powerSizer, LMS7002MCSR::PD_TXPAD_TRF, "TXPAD");
    AddCheckBox(powerBox, powerSizer, LMS7002MCSR::EN_G_TRF, "Enable TRF module");
    wxStaticBoxSizer* directSizer = new wxStaticBoxSizer(wxHORIZONTAL, powerBox, "Direct control");
    AddCheckBox(directSizer->GetStaticBox(), directSizer, LMS7002MCSR::EN_DIR_TRF, "Direct control of PDs and ENs");
    powerSizer->Add(directSizer, 0, wxALL, 5);
    leftSizer->Add(powerSizer, 0, wxEXPAND, 5);

    wxStaticBoxSizer* detectorSizer = new wxStaticBoxSizer(wxVERTICAL, this, "Power detector");
    wxFlexGridSizer* detectorGrid = new wxFlexGridSizer(0, 2, 0, 5);
    detectorGrid->AddGrowableCol(1);
    AddComboBox(detectorSizer->GetStaticBox(),
        detectorGrid,
        LMS7002MCSR::LOADR_PDET_TRF,
        MakeChoices({ "R_DIFF 5K||2.5K||1.25K", "R_DIFF 5K||1.25K", "R_DIFF 5K||2.5K", "R_DIFF 5K" }),
        "Resistive load");
    detectorSizer->Add(detectorGrid, 0, wxEXPAND, 0);
    leftSizer->Add(detectorSizer, 0, wxEXPAND, 5);

    wxStaticBoxSizer* biasSizer = new wxStaticBoxSizer(wxVERTICAL, this, "Bias current");
    wxFlexGridSizer* biasGrid = new wxFlexGridSizer(0, 2, 0, 5);
    biasGrid->AddGrowableCol(1);
    const double nominalBiasCurrent = 20; // uA
    AddComboBox(biasSizer->GetStaticBox(),
        biasGrid,
        LMS7002MCSR::ICT_LIN_TXPAD_TRF,
        MakeChoices(32, [=](int i) { return wxString::Format("%.1f uA", nominalBiasCurrent * (i / 12.0)); }),
        "Linearization section");
    AddComboBox(biasSizer->GetStaticBox(),
        biasGrid,
        LMS7002MCSR::ICT_MAIN_TXPAD_TRF,
        NumberChoices(LMS7002MCSR::ICT_MAIN_TXPAD_TRF),
        "Main gm section");
    biasSizer->Add(biasGrid, 0, wxEXPAND, 0);
    leftSizer->Add(biasSizer, 0, wxEXPAND, 5);

    wxStaticBoxSizer* dutySizer = new wxStaticBoxSizer(wxVERTICAL, this, "Trim duty cycle");
    wxFlexGridSizer* dutyGrid = new wxFlexGridSizer(0, 2, 0, 0);
    dutyGrid->AddGrowableCol(1);
    AddComboBox(dutySizer->GetStaticBox(), dutyGrid, LMS7002MCSR::CDC_I_TRF, NumberChoices(LMS7002MCSR::CDC_I_TRF), "I channel:");
    AddComboBox(dutySizer->GetStaticBox(), dutyGrid, LMS7002MCSR::CDC_Q_TRF, NumberChoices(LMS7002MCSR::CDC_Q_TRF), "Q channel:");
    dutySizer->Add(dutyGrid, 1, wxEXPAND, 5);
    leftSizer->Add(dutySizer, 0, wxEXPAND, 5);

    AddRadioBox(this,
        leftSizer,
        LMS7002MCSR::GCAS_GNDREF_TXPAD_TRF,
        "TXPAD cascode transistor gate bias",
        MakeChoices({ "VDD", "GNDS" }),
        2);
    mainSizer->Add(leftSizer, 1, wxALIGN_TOP, 5);

    wxFlexGridSizer* rightGrid = new wxFlexGridSizer(0, 2, 0, 5);
    chkEN_NEXTTX_TRF = AddCheckBox(this, rightGrid, LMS7002MCSR::EN_NEXTTX_TRF, "Enable Tx MIMO mode");
    AddCheckBox(this, rightGrid, LMS7002MCSR::EN_LOOPB_TXPAD_TRF, "Enable TXPAD loopback path");
    AddOneOfComboBox(this,
        rightGrid,
        { LMS7002MCSR::SEL_BAND1_TRF, LMS7002MCSR::SEL_BAND2_TRF },
        MakeChoices({ "Band1", "Band2", "Disable" }),
        "TXFE output selection");
    AddComboBox(this,
        rightGrid,
        LMS7002MCSR::EN_LOWBWLOMX_TMX_TRF,
        MakeChoices({ "High band - bias resistor 3K", "Low band -bias resistor 30K" }),
        "EN_LOWBWLOMX_TMX_TRF");
    AddComboBox(this,
        rightGrid,
        LMS7002MCSR::EN_AMPHF_PDET_TRF,
        MakeChoices({ "-10 db", "7 db", "25 db" }),
        "TXPAD power detector preamplifier gain",
        ValueList({ 0, 1, 3 }));
    AddComboBox(
        this, rightGrid, LMS7002MCSR::F_TXPAD_TRF, NumberChoices(LMS7002MCSR::F_TXPAD_TRF), "Switched capacitor at TXPAD output");
    AddComboBox(this,
        rightGrid,
        LMS7002MCSR::L_LOOPB_TXPAD_TRF,
        MakeChoices({ "0 dB", "13.9 dB", "20.8 dB", "24 dB" }),
        "Loss of the loopback path at the TX side");
    mDirectGainControls.push_back(AddComboBox(this,
        rightGrid,
        LMS7002MCSR::LOSS_LIN_TXPAD_TRF,
        NumberChoices(LMS7002MCSR::LOSS_LIN_TXPAD_TRF),
        "TXPAD linearizing part gain"));
    mDirectGainControls.push_back(AddComboBox(
        this, rightGrid, LMS7002MCSR::LOSS_MAIN_TXPAD_TRF, NumberChoices(LMS7002MCSR::LOSS_MAIN_TXPAD_TRF), "TXPAD gain control"));
    AddComboBox(this,
        rightGrid,
        LMS7002MCSR::VGCAS_TXPAD_TRF,
        NumberChoices(LMS7002MCSR::VGCAS_TXPAD_TRF),
        "Bias voltage at gate of TXPAD cascade");
    AddComboBox(
        this, rightGrid, LMS7002MCSR::LOBIASN_TXM_TRF, NumberChoices(LMS7002MCSR::LOBIASN_TXM_TRF), "Bias at gate of mixer NMOS");
    AddComboBox(
        this, rightGrid, LMS7002MCSR::LOBIASP_TXX_TRF, NumberChoices(LMS7002MCSR::LOBIASP_TXX_TRF), "Bias at gate of mixer PMOS");
    mainSizer->Add(rightGrid, 0, 0, 0);

    SetSizerAndFit(mainSizer);
    UpdateTooltips();
}

void lms7002_pnlTRF_view::UpdateGUI()
{
    ILMS7002MTab::UpdateGUI();
    // the MIMO daisy chain buffer exists only in channel A
    chkEN_NEXTTX_TRF->Show((mChannel & 1) == 0);
}
