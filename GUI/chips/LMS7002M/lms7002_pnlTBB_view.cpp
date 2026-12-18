#include "lms7002_pnlTBB_view.h"

#include <wx/msgdlg.h>
#include <wx/sizer.h>
#include <wx/statbox.h>
#include <wx/textctrl.h>

#include "numericSlider.h"
#include "limesuiteng/LMS7002M.h"

using namespace lime;

lms7002_pnlTBB_view::lms7002_pnlTBB_view(wxWindow* parent, wxWindowID id, const wxPoint& pos, const wxSize& size, long style)
    : ILMS7002MTab(parent, id, pos, size, style)
{
    wxFlexGridSizer* mainSizer = new wxFlexGridSizer(0, 2, 5, 5);

    wxStaticBoxSizer* powerSizer = new wxStaticBoxSizer(wxVERTICAL, this, "Power down controls");
    wxWindow* powerBox = powerSizer->GetStaticBox();
    AddCheckBox(powerBox, powerSizer, LMS7002MCSR::PD_LPFH_TBB, "LPFH_TBB biquad");
    AddCheckBox(powerBox, powerSizer, LMS7002MCSR::PD_LPFIAMP_TBB, "LPFIAMP_TBB front-end current amp");
    AddCheckBox(powerBox, powerSizer, LMS7002MCSR::PD_LPFLAD_TBB, "LPFLAD_TBB low pass ladder filter");
    AddCheckBox(powerBox, powerSizer, LMS7002MCSR::PD_LPFS5_TBB, "LPFS5_TBB low pass real-pole filter");
    AddCheckBox(powerBox, powerSizer, LMS7002MCSR::EN_G_TBB, "Enable TBB module");
    wxStaticBoxSizer* directSizer = new wxStaticBoxSizer(wxHORIZONTAL, powerBox, "Direct control");
    AddCheckBox(directSizer->GetStaticBox(), directSizer, LMS7002MCSR::EN_DIR_TBB, "Direct control of PDs and ENs");
    powerSizer->Add(directSizer, 0, wxLEFT, 5);
    mainSizer->Add(powerSizer, 0, wxEXPAND, 0);

    wxFlexGridSizer* controlsSizer = new wxFlexGridSizer(0, 1, 5, 5);
    controlsSizer->AddGrowableCol(0);
    wxFlexGridSizer* controlsGrid = new wxFlexGridSizer(0, 2, 0, 5);
    controlsGrid->AddGrowableCol(1);
    AddCheckBox(this, controlsGrid, LMS7002MCSR::BYPLADDER_TBB, "Bypass LPF ladder of TBB");
    controlsGrid->AddSpacer(0);
    mMaskRevision1Controls.push_back(
        AddCheckBox(this, controlsGrid, LMS7002MCSR::R5_LPF_BYP_TBB, "Bypass LPFS5 filter capacitor banks"));
    controlsGrid->AddSpacer(0);
    AddComboBox(this,
        controlsGrid,
        LMS7002MCSR::LOOPB_TBB,
        MakeChoices({ "Disabled",
            "DAC current output",
            "LPFLAD ladder output",
            "TBB output",
            "DAC current output (IQ swap)",
            "LPFLAD ladder output (IQ swap)",
            "TBB output (IQ swap)" }),
        "Tx BB loopback");
    AddComboBox(this,
        controlsGrid,
        LMS7002MCSR::TSTIN_TBB,
        MakeChoices({ "Disabled", "to High-band filter", "to Low-band filter", "to current amplifier" }),
        "Enable Tx IQ analog input");
    mDirectGainControls.push_back(AddSlider(this, controlsGrid, LMS7002MCSR::CG_IAMP_TBB, "Frontend gain"));
    controlsSizer->Add(controlsGrid, 0, wxEXPAND, 5);

    wxStaticBoxSizer* biasSizer = new wxStaticBoxSizer(wxVERTICAL, this, "Reference bias current");
    wxFlexGridSizer* biasGrid = new wxFlexGridSizer(0, 2, 0, 5);
    biasGrid->AddGrowableCol(1);
    AddSlider(biasSizer->GetStaticBox(), biasGrid, LMS7002MCSR::ICT_IAMP_FRP_TBB, "IAMP main bias current sources");
    AddSlider(biasSizer->GetStaticBox(), biasGrid, LMS7002MCSR::ICT_IAMP_GG_FRP_TBB, "IAMP cascade transistors gate voltage");
    biasSizer->Add(biasGrid, 1, wxEXPAND, 5);
    controlsSizer->Add(biasSizer, 1, wxEXPAND, 5);
    mainSizer->Add(controlsSizer, 1, wxEXPAND, 5);

    struct {
        LMS7002MCSR param;
        const char* label;
    } const opampControls[] = {
        { LMS7002MCSR::ICT_LPFS5_F_TBB, "Output stage bias current low band real pole filter" },
        { LMS7002MCSR::ICT_LPFS5_PT_TBB, "Input stage bias current of low band real pole filter" },
        { LMS7002MCSR::ICT_LPF_H_PT_TBB, "Input stage bias reference current of high band low pass filter" },
        { LMS7002MCSR::ICT_LPFH_F_TBB, "Output stage bias reference current of high band low pass filter" },
        { LMS7002MCSR::ICT_LPFLAD_F_TBB, "Output stage bias reference of low band ladder filter" },
        { LMS7002MCSR::ICT_LPFLAD_PT_TBB, "Input stage bias reference of low band ladder filter" },
    };
    wxStaticBoxSizer* opampSizer = new wxStaticBoxSizer(wxVERTICAL, this, "Operational amplifier");
    wxFlexGridSizer* opampGrid = new wxFlexGridSizer(0, 2, 0, 5);
    opampGrid->AddGrowableCol(1);
    for (const auto& control : opampControls)
        AddComboBox(opampSizer->GetStaticBox(), opampGrid, control.param, NumberChoices(control.param), control.label);
    opampSizer->Add(opampGrid, 0, wxEXPAND, 0);
    mainSizer->Add(opampSizer, 0, wxEXPAND, 0);

    wxStaticBoxSizer* resistorSizer = new wxStaticBoxSizer(wxVERTICAL, this, "TxLPF resistor banks");
    wxWindow* resistorBox = resistorSizer->GetStaticBox();
    wxFlexGridSizer* resistorGrid = new wxFlexGridSizer(0, 2, 0, 5);
    resistorGrid->AddGrowableCol(1);
    AddSlider(resistorBox, resistorGrid, LMS7002MCSR::RCAL_LPFH_TBB, "LPFH equivalent resistance stage");
    AddSlider(resistorBox, resistorGrid, LMS7002MCSR::RCAL_LPFLAD_TBB, "LPFLAD equivalent resistance stage");
    AddSlider(resistorBox, resistorGrid, LMS7002MCSR::RCAL_LPFS5_TBB, "LPFS5 equivalent resistance stage");
    AddSlider(resistorBox, resistorGrid, LMS7002MCSR::CCAL_LPFLAD_TBB, "Common control signal for all TBB filters");
    resistorSizer->Add(resistorGrid, 0, wxEXPAND, 0);
    mainSizer->Add(resistorSizer, 0, wxALL, 0);

    wxStaticBoxSizer* filterSizer = new wxStaticBoxSizer(wxHORIZONTAL, this, "Tx Filters");
    wxWindow* filterBox = filterSizer->GetStaticBox();
    AddLabel(filterBox, filterSizer, "RF bandwidth (MHz)");
    txtBandwidthMHz = new wxTextCtrl(filterBox, wxID_ANY, "56");
    txtBandwidthMHz->SetMaxLength(10);
    filterSizer->Add(txtBandwidthMHz, 0, wxALL | wxALIGN_CENTER_VERTICAL, 1);
    AddButton(filterBox, filterSizer, "TUNE", &lms7002_pnlTBB_view::OnTuneFilter);
    AddButton(filterBox, filterSizer, "Tune Gain", &lms7002_pnlTBB_view::OnTuneTxGain);
    mainSizer->Add(filterSizer, 1, wxEXPAND, 5);

    SetSizerAndFit(mainSizer);
    UpdateTooltips();
}

void lms7002_pnlTBB_view::UpdateGUI()
{
    ILMS7002MTab::UpdateGUI();
    if (chip)
        WarnIfChannelBDisabled();
}

void lms7002_pnlTBB_view::OnTuneFilter(wxCommandEvent& event)
{
    double bandwidthMHz = 0;
    txtBandwidthMHz->GetValue().ToDouble(&bandwidthMHz);
    if (chip->SetTxLPF(bandwidthMHz * 1e6, false) != OpStatus::Success)
        wxMessageBox(_("Error setting Tx filter"));
    UpdateGUI();
}

void lms7002_pnlTBB_view::OnTuneTxGain(wxCommandEvent& event)
{
    if (chip->CalibrateTxGain() != OpStatus::Success)
    {
        wxMessageBox(_("Tx gain calibration failed"));
        return;
    }
    UpdateGUI();
}
