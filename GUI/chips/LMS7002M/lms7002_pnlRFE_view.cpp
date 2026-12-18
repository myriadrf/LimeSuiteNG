#include "lms7002_pnlRFE_view.h"

#include <wx/checkbox.h>
#include <wx/sizer.h>
#include <wx/statbox.h>

#include "numericSlider.h"

using namespace lime;

lms7002_pnlRFE_view::lms7002_pnlRFE_view(wxWindow* parent, wxWindowID id, const wxPoint& pos, const wxSize& size, long style)
    : ILMS7002MTab(parent, id, pos, size, style)
{
    wxFlexGridSizer* mainSizer = new wxFlexGridSizer(0, 3, 0, 5);

    // power downs and input shorts
    wxFlexGridSizer* leftSizer = new wxFlexGridSizer(0, 1, 5, 0);
    wxStaticBoxSizer* powerSizer = new wxStaticBoxSizer(wxVERTICAL, this, "Power down controls");
    wxWindow* powerBox = powerSizer->GetStaticBox();
    AddCheckBox(powerBox, powerSizer, LMS7002MCSR::PD_LNA_RFE, "LNA_RFE");
    AddCheckBox(powerBox, powerSizer, LMS7002MCSR::PD_RLOOPB_1_RFE, "Loopback 1");
    AddCheckBox(powerBox, powerSizer, LMS7002MCSR::PD_RLOOPB_2_RFE, "Loopback 2");
    AddCheckBox(powerBox, powerSizer, LMS7002MCSR::PD_MXLOBUF_RFE, "Mixer LO buffer");
    AddCheckBox(powerBox, powerSizer, LMS7002MCSR::PD_QGEN_RFE, "Quadrature LO generator");
    AddCheckBox(powerBox, powerSizer, LMS7002MCSR::PD_RSSI_RFE, "RSSI");
    AddCheckBox(powerBox, powerSizer, LMS7002MCSR::PD_TIA_RFE, "TIA");
    AddCheckBox(powerBox, powerSizer, LMS7002MCSR::EN_G_RFE, "Enable RFE module");
    wxStaticBoxSizer* directSizer = new wxStaticBoxSizer(wxHORIZONTAL, powerBox, "Direct control");
    AddCheckBox(directSizer->GetStaticBox(), directSizer, LMS7002MCSR::EN_DIR_RFE, "Direct control of PDs and ENs");
    powerSizer->Add(directSizer, 0, wxALL, 5);
    leftSizer->Add(powerSizer, 1, wxEXPAND, 5);

    wxStaticBoxSizer* shortingSizer = new wxStaticBoxSizer(wxVERTICAL, this, "Input shorting switches");
    wxWindow* shortingBox = shortingSizer->GetStaticBox();
    AddCheckBox(shortingBox, shortingSizer, LMS7002MCSR::EN_INSHSW_LB1_RFE, "input of loopback 1");
    AddCheckBox(shortingBox, shortingSizer, LMS7002MCSR::EN_INSHSW_LB2_RFE, "input of loopback 2");
    AddCheckBox(shortingBox, shortingSizer, LMS7002MCSR::EN_INSHSW_L_RFE, "input of LNAL");
    AddCheckBox(shortingBox, shortingSizer, LMS7002MCSR::EN_INSHSW_W_RFE, "input of LNAW");
    leftSizer->Add(shortingSizer, 1, wxEXPAND, 5);
    mainSizer->Add(leftSizer, 0, wxEXPAND, 5);

    wxFlexGridSizer* middleSizer = new wxFlexGridSizer(0, 1, 5, 5);
    wxFlexGridSizer* pathGrid = new wxFlexGridSizer(0, 2, 0, 5);
    AddComboBox(this,
        pathGrid,
        LMS7002MCSR::SEL_PATH_RFE,
        MakeChoices({ "No path active", "LNAH", "LNAL", "LNAW" }),
        "Active path to the RXFE");
    AddComboBox(this,
        pathGrid,
        LMS7002MCSR::CAP_RXMXO_RFE,
        MakeChoices(32, [](int i) { return wxString::Format("%i fF", (i + 1) * 80); }),
        "Decoupling cap at output of RX mixer");
    AddComboBox(this,
        pathGrid,
        LMS7002MCSR::CGSIN_LNA_RFE,
        NumberChoices(LMS7002MCSR::CGSIN_LNA_RFE),
        "Controls cap parallel with the LNA input");
    AddComboBox(this,
        pathGrid,
        LMS7002MCSR::RCOMP_TIA_RFE,
        NumberChoices(LMS7002MCSR::RCOMP_TIA_RFE),
        "Compensation resistor of TIA opamp");
    AddComboBox(this,
        pathGrid,
        LMS7002MCSR::RFB_TIA_RFE,
        NumberChoices(LMS7002MCSR::RFB_TIA_RFE),
        "Sets feedback resistor to nominal value");
    chkEN_NEXTRX_RFE = AddCheckBox(this, pathGrid, LMS7002MCSR::EN_NEXTRX_RFE, "Enable Rx MIMO mode");
    middleSizer->Add(pathGrid, 0, wxEXPAND, 0);

    wxStaticBoxSizer* currentSizer = new wxStaticBoxSizer(wxVERTICAL, this, "Current control");
    wxFlexGridSizer* currentGrid = new wxFlexGridSizer(0, 2, 0, 5);
    currentGrid->AddGrowableCol(1);
    const double nominalLnaCurrent = 500; // uA
    AddComboBox(currentSizer->GetStaticBox(),
        currentGrid,
        LMS7002MCSR::ICT_LNACMO_RFE,
        NumberChoices(LMS7002MCSR::ICT_LNACMO_RFE),
        "LNA output common mode voltage");
    AddComboBox(currentSizer->GetStaticBox(),
        currentGrid,
        LMS7002MCSR::ICT_LNA_RFE,
        MakeChoices(32, [=](int i) { return wxString::Format("%.1f uA", nominalLnaCurrent * (i / 12.0)); }),
        "LNA core");
    currentSizer->Add(currentGrid, 0, wxEXPAND, 0);
    middleSizer->Add(currentSizer, 1, wxEXPAND, 5);

    wxStaticBoxSizer* dcSizer = new wxStaticBoxSizer(wxVERTICAL, this, "DC");
    wxWindow* dcBox = dcSizer->GetStaticBox();
    wxFlexGridSizer* dcGrid = new wxFlexGridSizer(0, 2, 0, 5);
    dcGrid->AddGrowableCol(1);
    AddSlider(dcBox, dcGrid, LMS7002MCSR::DCOFFI_RFE, "Offset I", -63, 63, SignMagnitude(6));
    AddSlider(dcBox, dcGrid, LMS7002MCSR::DCOFFQ_RFE, "Offset Q", -63, 63, SignMagnitude(6));
    const double thresholdVoltage = 0.440; // V
    AddComboBox(dcBox,
        dcGrid,
        LMS7002MCSR::ICT_LODC_RFE,
        MakeChoices(32, [=](int i) { return wxString::Format("%.3f V", thresholdVoltage + 3500 * 0.000020 * (i / 12.0)); }),
        "Mixer LO signal");
    dcGrid->AddSpacer(0);
    AddCheckBox(dcBox, dcGrid, LMS7002MCSR::EN_DCOFF_RXFE_RFE, "Enable DC offset");
    dcSizer->Add(dcGrid, 0, wxEXPAND, 0);
    middleSizer->Add(dcSizer, 1, wxEXPAND, 5);
    mainSizer->Add(middleSizer, 1, wxEXPAND, 5);

    wxFlexGridSizer* rightSizer = new wxFlexGridSizer(0, 1, 5, 0);
    wxStaticBoxSizer* capacitorSizer = new wxStaticBoxSizer(wxVERTICAL, this, "Capacitor controls");
    wxFlexGridSizer* capacitorGrid = new wxFlexGridSizer(0, 2, 0, 5);
    capacitorGrid->AddGrowableCol(1);
    AddComboBox(capacitorSizer->GetStaticBox(),
        capacitorGrid,
        LMS7002MCSR::CCOMP_TIA_RFE,
        NumberChoices(LMS7002MCSR::CCOMP_TIA_RFE),
        "Compensation TIA");
    AddSlider(capacitorSizer->GetStaticBox(), capacitorGrid, LMS7002MCSR::CFB_TIA_RFE, "Feedback TIA");
    capacitorSizer->Add(capacitorGrid, 0, wxEXPAND, 0);
    rightSizer->Add(capacitorSizer, 0, wxEXPAND, 5);

    wxStaticBoxSizer* gainSizer = new wxStaticBoxSizer(wxVERTICAL, this, "Gain controls");
    wxWindow* gainBox = gainSizer->GetStaticBox();
    wxFlexGridSizer* gainGrid = new wxFlexGridSizer(0, 2, 0, 5);
    gainGrid->AddGrowableCol(0);
    mDirectGainControls.push_back(AddComboBox(gainBox, gainGrid, LMS7002MCSR::G_LNA_RFE, LnaGainChoices(), "LNA", LnaGainValues()));
    AddComboBox(gainBox,
        gainGrid,
        LMS7002MCSR::G_RXLOOPB_RFE,
        MakeChoices({ "Gmax-40",
            "Gmax-24",
            "Gmax-17",
            "Gmax-14",
            "Gmax-11",
            "Gmax-9",
            "Gmax-7.5",
            "Gmax-6.2",
            "Gmax-5",
            "Gmax-4",
            "Gmax-3",
            "Gmax-2.4",
            "Gmax-1.6",
            "Gmax-1",
            "Gmax-0.5",
            "Gmax" }),
        "Loopback");
    mDirectGainControls.push_back(AddComboBox(gainBox, gainGrid, LMS7002MCSR::G_TIA_RFE, TiaGainChoices(), "TIA", TiaGainValues()));
    gainSizer->Add(gainGrid, 0, 0, 0);
    rightSizer->Add(gainSizer, 1, wxEXPAND, 5);

    wxStaticBoxSizer* referenceSizer = new wxStaticBoxSizer(wxVERTICAL, this, "Reference current");
    wxWindow* referenceBox = referenceSizer->GetStaticBox();
    wxFlexGridSizer* referenceGrid = new wxFlexGridSizer(0, 2, 0, 5);
    referenceGrid->AddGrowableCol(1);
    const double nominalSupplyCurrent = 1.80; // uA
    AddComboBox(referenceBox,
        referenceGrid,
        LMS7002MCSR::ICT_LOOPB_RFE,
        MakeChoices(32, [=](int i) { return wxString::Format("%.3f uA", nominalSupplyCurrent * (i / 12.0)); }),
        "Loopback amplifier");
    AddSlider(referenceBox, referenceGrid, LMS7002MCSR::ICT_TIAMAIN_RFE, "TIA 1st stage");
    AddSlider(referenceBox, referenceGrid, LMS7002MCSR::ICT_TIAOUT_RFE, "TIA 2nd stage");
    referenceSizer->Add(referenceGrid, 0, wxEXPAND, 0);
    rightSizer->Add(referenceSizer, 0, wxEXPAND, 5);

    wxStaticBoxSizer* dutySizer = new wxStaticBoxSizer(wxVERTICAL, this, "Trim duty cycle");
    wxFlexGridSizer* dutyGrid = new wxFlexGridSizer(0, 2, 0, 0);
    dutyGrid->AddGrowableCol(0);
    dutyGrid->AddGrowableCol(1);
    AddComboBox(dutySizer->GetStaticBox(), dutyGrid, LMS7002MCSR::CDC_I_RFE, NumberChoices(LMS7002MCSR::CDC_I_RFE), "I channel:");
    AddComboBox(dutySizer->GetStaticBox(), dutyGrid, LMS7002MCSR::CDC_Q_RFE, NumberChoices(LMS7002MCSR::CDC_Q_RFE), "Q channel:");
    dutySizer->Add(dutyGrid, 1, wxEXPAND, 5);
    rightSizer->Add(dutySizer, 0, wxEXPAND, 5);
    mainSizer->Add(rightSizer, 1, wxEXPAND, 5);

    SetSizerAndFit(mainSizer);
    UpdateTooltips();
}

void lms7002_pnlRFE_view::UpdateGUI()
{
    ILMS7002MTab::UpdateGUI();
    // the MIMO daisy chain buffer exists only in channel A
    chkEN_NEXTRX_RFE->Show((mChannel & 1) == 0);
}
