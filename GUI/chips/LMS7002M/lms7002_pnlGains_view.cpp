#include "lms7002_pnlGains_view.h"

#include <wx/checkbox.h>
#include <wx/sizer.h>
#include <wx/statbox.h>

#include "numericSlider.h"

using namespace lime;

lms7002_pnlGains_view::lms7002_pnlGains_view(wxWindow* parent, wxWindowID id, const wxPoint& pos, const wxSize& size, long style)
    : ILMS7002MTab(parent, id, pos, size, style)
{
    wxFlexGridSizer* mainSizer = new wxFlexGridSizer(0, 3, 5, 5);
    mainSizer->AddGrowableCol(2);

    chkTRX_GAIN_SRC = AddCheckBox(this, mainSizer, LMS7002MCSR::TRX_GAIN_SRC, "Alternative TRX gain source");
    mMaskRevision1Controls.push_back(chkTRX_GAIN_SRC);
    mainSizer->AddSpacer(0);
    mainSizer->AddSpacer(0);

    wxStaticBoxSizer* rxSizer = new wxStaticBoxSizer(wxHORIZONTAL, this, "Receiver");
    wxWindow* rxBox = rxSizer->GetStaticBox();
    wxFlexGridSizer* rxGrid = new wxFlexGridSizer(0, 2, 0, 5);
    rxGrid->AddGrowableCol(0);
    mGainControls.push_back(AddComboBox(rxBox, rxGrid, LMS7002MCSR::G_LNA_RFE_R3, LnaGainChoices(), "LNA", LnaGainValues()));
    mGainControls.push_back(AddComboBox(rxBox, rxGrid, LMS7002MCSR::G_TIA_RFE_R3, TiaGainChoices(), "TIA", TiaGainValues()));
    mGainControls.push_back(AddComboBox(rxBox, rxGrid, LMS7002MCSR::G_PGA_RBB_R3, PgaGainChoices(), "PGA gain"));
    mGainControls.push_back(AddSlider(rxBox, rxGrid, LMS7002MCSR::C_CTL_PGA_RBB_R3, "PGA Feedback capacitor"));
    rxSizer->Add(rxGrid, 1, 0, 5);
    mainSizer->Add(rxSizer, 1, 0, 5);

    wxStaticBoxSizer* txSizer = new wxStaticBoxSizer(wxHORIZONTAL, this, "Transmitter");
    wxWindow* txBox = txSizer->GetStaticBox();
    wxFlexGridSizer* txGrid = new wxFlexGridSizer(0, 2, 0, 5);
    mGainControls.push_back(AddComboBox(txBox,
        txGrid,
        LMS7002MCSR::LOSS_LIN_TXPAD_R3,
        NumberChoices(LMS7002MCSR::LOSS_LIN_TXPAD_R3),
        "TXPAD linearizing part gain"));
    mGainControls.push_back(AddComboBox(
        txBox, txGrid, LMS7002MCSR::LOSS_MAIN_TXPAD_R3, NumberChoices(LMS7002MCSR::LOSS_MAIN_TXPAD_R3), "TXPAD gain control"));
    mGainControls.push_back(AddSlider(txBox, txGrid, LMS7002MCSR::CG_IAMP_TBB_R3, "Frontend gain"));
    txSizer->Add(txGrid, 1, 0, 5);
    mainSizer->Add(txSizer, 1, 0, 5);

    SetSizerAndFit(mainSizer);
    UpdateTooltips();
}

void lms7002_pnlGains_view::UpdateGUI()
{
    ILMS7002MTab::UpdateGUI();
    EnableGainControls();
}

void lms7002_pnlGains_view::OnParameterWritten(LMS7002MCSR param)
{
    if (param == LMS7002MCSR::TRX_GAIN_SRC)
        EnableGainControls();
}

void lms7002_pnlGains_view::EnableGainControls()
{
    for (wxWindow* control : mGainControls)
        control->Enable(chkTRX_GAIN_SRC->GetValue());
}
