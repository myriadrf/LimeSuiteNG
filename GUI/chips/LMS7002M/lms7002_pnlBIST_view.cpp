#include "lms7002_pnlBIST_view.h"

#include <wx/sizer.h>
#include <wx/statbox.h>
#include <wx/stattext.h>

using namespace lime;

lms7002_pnlBIST_view::lms7002_pnlBIST_view(wxWindow* parent, wxWindowID id, const wxPoint& pos, const wxSize& size, long style)
    : ILMS7002MTab(parent, id, pos, size, style)
{
    wxBoxSizer* mainSizer = new wxBoxSizer(wxHORIZONTAL);
    wxStaticBoxSizer* bistSizer = new wxStaticBoxSizer(wxVERTICAL, this, "BIST");
    wxWindow* bistBox = bistSizer->GetStaticBox();
    wxFlexGridSizer* grid = new wxFlexGridSizer(0, 2, 2, 10);

    AddCheckBox(bistBox, grid, LMS7002MCSR::BENC, "Enable CGEN BIST");
    AddCheckBox(bistBox, grid, LMS7002MCSR::EN_SDM_TSTO_CGEN, "Enable SDM_TSTO_CGEN outputs");
    AddCheckBox(bistBox, grid, LMS7002MCSR::BENR, "Enable SXR BIST");
    AddCheckBox(bistBox, grid, LMS7002MCSR::EN_SDM_TSTO_SXR, "Enable SDM_TSTO_SXR outputs");
    AddCheckBox(bistBox, grid, LMS7002MCSR::BENT, "Enable SXT BIST");
    AddCheckBox(bistBox, grid, LMS7002MCSR::EN_SDM_TSTO_SXT, "Enable SDM_TSTO_SXT outputs");
    AddCheckBox(bistBox, grid, LMS7002MCSR::BSTART, "Start SDM BIST");
    grid->AddSpacer(0);

    const auto addResult = [&](const wxString& label) {
        AddLabel(bistBox, grid, label);
        return AddLabel(bistBox, grid, "???");
    };
    lblBSTATE = addResult("BIST state");
    lblBSIGT = addResult("BIST signature (Transmitter)");
    lblBSIGR = addResult("BIST signature (Receiver)");
    lblBSIGC = addResult("BIST signature (CGEN)");
    AddButton(bistBox, grid, "Read BIST", &lms7002_pnlBIST_view::OnReadSignature);

    bistSizer->Add(grid, 0, 0, 0);
    mainSizer->Add(bistSizer, 0, 0, 0);
    SetSizerAndFit(mainSizer);
    UpdateTooltips();
}

void lms7002_pnlBIST_view::OnReadSignature(wxCommandEvent& event)
{
    lblBSIGC->SetLabel(wxString::Format("0x%06X", ReadWideParam(LMS7002MCSR::BSIGC)));
    lblBSIGR->SetLabel(wxString::Format("0x%06X", ReadWideParam(LMS7002MCSR::BSIGR)));
    lblBSIGT->SetLabel(wxString::Format("0x%06X", ReadWideParam(LMS7002MCSR::BSIGT)));
    lblBSTATE->SetLabel(wxString::Format("0x%X", ReadParam(LMS7002MCSR::BSTATE, true)));
}
