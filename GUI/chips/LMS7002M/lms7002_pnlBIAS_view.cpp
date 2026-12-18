#include "lms7002_pnlBIAS_view.h"

#include <wx/sizer.h>
#include <wx/statbox.h>

#include "limesuiteng/LMS7002M.h"

using namespace lime;

lms7002_pnlBIAS_view::lms7002_pnlBIAS_view(wxWindow* parent, wxWindowID id, const wxPoint& pos, const wxSize& size, long style)
    : ILMS7002MTab(parent, id, pos, size, style)
{
    wxFlexGridSizer* mainSizer = new wxFlexGridSizer(0, 2, 0, 5);

    wxStaticBoxSizer* powerSizer = new wxStaticBoxSizer(wxVERTICAL, this, "Power down controls");
    wxWindow* powerBox = powerSizer->GetStaticBox();
    AddCheckBox(powerBox, powerSizer, LMS7002MCSR::PD_FRP_BIAS, "Fix/RP block");
    AddCheckBox(powerBox, powerSizer, LMS7002MCSR::PD_F_BIAS, "Fix");
    AddCheckBox(powerBox, powerSizer, LMS7002MCSR::PD_PTRP_BIAS, "PTAT/RP block");
    AddCheckBox(powerBox, powerSizer, LMS7002MCSR::PD_PT_BIAS, "PTAT block");
    AddCheckBox(powerBox, powerSizer, LMS7002MCSR::PD_BIAS_MASTER, "Power down all block");
    mainSizer->Add(powerSizer, 0, 0, 0);

    wxFlexGridSizer* controlsSizer = new wxFlexGridSizer(0, 2, 0, 5);
    AddComboBox(this,
        controlsSizer,
        LMS7002MCSR::MUX_BIAS_OUT,
        MakeChoices({ "NO test mode",
            "vr_ext_bak and vr_cal_ref=600mV passed to ADC input MUX",
            "BIAS_TOP test outputs will be connected to ADC channel 1 input",
            "RSSI 1 output will be connected to ADC 1 input" }),
        "BIAS_TOP test mode");
    AddComboBox(this, controlsSizer, LMS7002MCSR::RP_CALIB_BIAS, NumberChoices(LMS7002MCSR::RP_CALIB_BIAS), "RP_CALIB_BIAS");
    AddButton(this, controlsSizer, "Calibrate RP_BIAS", &lms7002_pnlBIAS_view::OnCalibrateRP_BIAS);
    mainSizer->Add(controlsSizer, 0, 0, 0);

    SetSizerAndFit(mainSizer);
    UpdateTooltips();
}

void lms7002_pnlBIAS_view::OnCalibrateRP_BIAS(wxCommandEvent& event)
{
    chip->CalibrateRP_BIAS();
    UpdateGUI();
}
