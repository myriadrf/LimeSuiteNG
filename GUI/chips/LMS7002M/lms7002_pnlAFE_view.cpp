#include "lms7002_pnlAFE_view.h"

#include <wx/combobox.h>
#include <wx/sizer.h>
#include <wx/statbox.h>

using namespace lime;

lms7002_pnlAFE_view::lms7002_pnlAFE_view(wxWindow* parent, wxWindowID id, const wxPoint& pos, const wxSize& size, long style)
    : ILMS7002MTab(parent, id, pos, size, style)
{
    wxFlexGridSizer* mainSizer = new wxFlexGridSizer(0, 2, 0, 5);

    wxStaticBoxSizer* powerSizer = new wxStaticBoxSizer(wxVERTICAL, this, "Power down controls");
    wxWindow* powerBox = powerSizer->GetStaticBox();
    AddCheckBox(powerBox, powerSizer, LMS7002MCSR::PD_AFE, "AFE current mirror in BIAS_TOP");
    AddCheckBox(powerBox, powerSizer, LMS7002MCSR::PD_RX_AFE1, "ADC ch. 1");
    AddCheckBox(powerBox, powerSizer, LMS7002MCSR::PD_RX_AFE2, "ADC ch. 2");
    AddCheckBox(powerBox, powerSizer, LMS7002MCSR::PD_TX_AFE1, "DAC ch. 1");
    AddCheckBox(powerBox, powerSizer, LMS7002MCSR::PD_TX_AFE2, "DAC ch. 2");
    AddCheckBox(powerBox, powerSizer, LMS7002MCSR::EN_G_AFE, "Enable AFE module");
    mainSizer->Add(powerSizer, 0, wxALL | wxALIGN_CENTER_VERTICAL, 0);

    wxFlexGridSizer* controlsSizer = new wxFlexGridSizer(0, 2, 0, 5);
    AddComboBox(this,
        controlsSizer,
        LMS7002MCSR::ISEL_DAC_AFE,
        MakeChoices(8, [](int i) { return wxString::Format("%i uA", 325 + i * 75); }), // nominal 625 uA
        "Peak current of DAC");
    AddComboBox(this,
        controlsSizer,
        LMS7002MCSR::MUX_AFE_1,
        MakeChoices({ "PGA output is connected to ADC input",
            "pdet_1 is connected to ADC ch. 1",
            "BIAS_TOP test outputs will be connected to ADC ch.1 input",
            "RSSI 1 output will be connected to ADC 1 input" }),
        "MUX input of ADC ch. 1");
    AddComboBox(this,
        controlsSizer,
        LMS7002MCSR::MUX_AFE_2,
        MakeChoices({ "PGA output is connected to ADC input",
            "pdet_2 is connected to ADC channel 2",
            "RSSI 1 output will be connected to ADC 2 input",
            "RSSI 2 output will be connected to ADC 2 input" }),
        "MUX input of ADC ch. 2");
    controlsSizer->AddSpacer(0);
    AddRadioBox(this,
        controlsSizer,
        LMS7002MCSR::MODE_INTERLEAVE_AFE,
        "Time interleave two ADCs into one ADC",
        MakeChoices({ "Two ADCs", "Interleaved" }),
        2);
    mainSizer->Add(controlsSizer, 0, wxALL, 0);

    SetSizerAndFit(mainSizer);
    UpdateTooltips();
}
