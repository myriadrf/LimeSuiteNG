#include "lms7002_pnlRBB_view.h"

#include <wx/msgdlg.h>
#include <wx/sizer.h>
#include <wx/statbox.h>
#include <wx/textctrl.h>

#include "numericSlider.h"
#include "limesuiteng/LMS7002M.h"

using namespace lime;

lms7002_pnlRBB_view::lms7002_pnlRBB_view(wxWindow* parent, wxWindowID id, const wxPoint& pos, const wxSize& size, long style)
    : ILMS7002MTab(parent, id, pos, size, style)
{
    wxFlexGridSizer* mainSizer = new wxFlexGridSizer(0, 2, 5, 5);

    wxStaticBoxSizer* powerSizer = new wxStaticBoxSizer(wxVERTICAL, this, "Power down controls");
    wxWindow* powerBox = powerSizer->GetStaticBox();
    AddCheckBox(powerBox, powerSizer, LMS7002MCSR::PD_LPFH_RBB, "LPFH block");
    AddCheckBox(powerBox, powerSizer, LMS7002MCSR::PD_LPFL_RBB, "LPFL block");
    AddCheckBox(powerBox, powerSizer, LMS7002MCSR::PD_PGA_RBB, "PGA block");
    AddCheckBox(powerBox, powerSizer, LMS7002MCSR::EN_G_RBB, "Enable RBB module");
    wxStaticBoxSizer* directSizer = new wxStaticBoxSizer(wxVERTICAL, powerBox, "Direct control");
    AddCheckBox(directSizer->GetStaticBox(), directSizer, LMS7002MCSR::EN_DIR_RBB, "Direct control of PDs and ENs");
    powerSizer->Add(directSizer, 0, wxALL, 5);
    mainSizer->Add(powerSizer, 0, wxEXPAND, 5);

    wxBoxSizer* pgaSizer = new wxBoxSizer(wxVERTICAL);
    wxFlexGridSizer* pgaGrid = new wxFlexGridSizer(0, 2, 0, 5);
    pgaGrid->AddGrowableCol(1);
    AddOneOfComboBox(this,
        pgaGrid,
        { LMS7002MCSR::EN_LB_LPFH_RBB, LMS7002MCSR::EN_LB_LPFL_RBB },
        MakeChoices({ "LPFH & RBB", "LPFL & RBB", "Disabled" }),
        "BB loopback to RXLPF");
    AddComboBox(this,
        pgaGrid,
        LMS7002MCSR::INPUT_CTL_PGA_RBB,
        MakeChoices({ "LPFL_RBB", "LPFH_RBB", "LPF bypass", "Loopback from TX", "Loopback path from peak detector" }),
        "PGA input connected to");
    mDirectGainControls.push_back(AddComboBox(this, pgaGrid, LMS7002MCSR::G_PGA_RBB, PgaGainChoices(), "PGA gain"));
    mDirectGainControls.push_back(AddSlider(this, pgaGrid, LMS7002MCSR::C_CTL_PGA_RBB, "PGA Feedback capacitor"));
    pgaSizer->Add(pgaGrid, 0, wxEXPAND, 0);
    AddRadioBox(this, pgaSizer, LMS7002MCSR::OSW_PGA_RBB, "PGA output connected to", MakeChoices({ "ADC", "Output pads" }), 2);
    mainSizer->Add(pgaSizer, 1, wxEXPAND, 5);

    wxStaticBoxSizer* lpfSizer = new wxStaticBoxSizer(wxVERTICAL, this, "RXLPF RC time constant");
    wxWindow* lpfBox = lpfSizer->GetStaticBox();
    wxFlexGridSizer* lpfGrid = new wxFlexGridSizer(0, 2, 0, 5);
    AddComboBox(lpfBox, lpfGrid, LMS7002MCSR::R_CTL_LPF_RBB, NumberChoices(LMS7002MCSR::R_CTL_LPF_RBB), "Resistance");
    AddSlider(lpfBox, lpfGrid, LMS7002MCSR::C_CTL_LPFH_RBB, "LPFH capacitance value");
    AddSlider(lpfBox, lpfGrid, LMS7002MCSR::C_CTL_LPFL_RBB, "LPFL capacitance value");
    lpfSizer->Add(lpfGrid, 0, 0, 0);

    wxStaticBoxSizer* filterSizer = new wxStaticBoxSizer(wxHORIZONTAL, lpfBox, "Rx Filters");
    wxWindow* filterBox = filterSizer->GetStaticBox();
    AddLabel(filterBox, filterSizer, "RF bandwidth (MHz)");
    txtBandwidthMHz = new wxTextCtrl(filterBox, wxID_ANY, "10");
    txtBandwidthMHz->SetMaxLength(10);
    filterSizer->Add(txtBandwidthMHz, 0, wxALL | wxALIGN_CENTER_VERTICAL, 1);
    AddButton(filterBox, filterSizer, "TUNE", &lms7002_pnlRBB_view::OnTuneFilter);
    lpfSizer->Add(filterSizer, 1, wxEXPAND, 5);
    mainSizer->Add(lpfSizer, 0, wxALIGN_TOP, 0);

    wxStaticBoxSizer* opampSizer = new wxStaticBoxSizer(wxVERTICAL, this, "Operational amplifier");
    wxWindow* opampBox = opampSizer->GetStaticBox();
    wxFlexGridSizer* opampGrid = new wxFlexGridSizer(0, 2, 0, 5);
    opampGrid->AddGrowableCol(1);
    AddComboBox(opampBox,
        opampGrid,
        LMS7002MCSR::RCC_CTL_LPFH_RBB,
        NumberChoices(LMS7002MCSR::RCC_CTL_LPFH_RBB),
        "LPFH stability passive compensation");
    AddComboBox(opampBox,
        opampGrid,
        LMS7002MCSR::RCC_CTL_LPFL_RBB,
        MakeChoices({ "when rxMode is 1.4 MHz", "when 3 MHz", "when 5 MHz", "when 10 MHz", "when 15 MHz", "when 20 MHz" }),
        "LPFL stability passive compensation");
    AddComboBox(opampBox,
        opampGrid,
        LMS7002MCSR::ICT_LPF_IN_RBB,
        NumberChoices(LMS7002MCSR::ICT_LPF_IN_RBB),
        "Input stage reference bias current (RBB_LPF)");
    AddComboBox(opampBox,
        opampGrid,
        LMS7002MCSR::ICT_LPF_OUT_RBB,
        NumberChoices(LMS7002MCSR::ICT_LPF_OUT_RBB),
        "Output stage reference bias current (RBB_LPF)");
    AddComboBox(opampBox,
        opampGrid,
        LMS7002MCSR::ICT_PGA_OUT_RBB,
        NumberChoices(LMS7002MCSR::ICT_PGA_OUT_RBB),
        "Output stage reference bias current (PGA)");
    AddComboBox(opampBox,
        opampGrid,
        LMS7002MCSR::ICT_PGA_IN_RBB,
        NumberChoices(LMS7002MCSR::ICT_PGA_IN_RBB),
        "Input stage reference bias current (PGA)");
    AddComboBox(opampBox,
        opampGrid,
        LMS7002MCSR::RCC_CTL_PGA_RBB,
        NumberChoices(LMS7002MCSR::RCC_CTL_PGA_RBB),
        "PGA stability passive compensation");
    opampSizer->Add(opampGrid, 0, wxEXPAND, 0);
    mainSizer->Add(opampSizer, 0, wxEXPAND, 0);

    SetSizerAndFit(mainSizer);
    UpdateTooltips();
}

void lms7002_pnlRBB_view::UpdateGUI()
{
    ILMS7002MTab::UpdateGUI();
    if (chip)
        WarnIfChannelBDisabled();
}

void lms7002_pnlRBB_view::OnTuneFilter(wxCommandEvent& event)
{
    double bandwidthMHz = 0;
    txtBandwidthMHz->GetValue().ToDouble(&bandwidthMHz);
    if (chip->SetRxLPF(bandwidthMHz * 1e6) != OpStatus::Success)
        wxMessageBox(_("Error setting Rx Filter"), _("Error"));
    UpdateGUI();
}
