#include "lms7002_pnlXBUF_view.h"

#include <wx/sizer.h>
#include <wx/statbox.h>

using namespace lime;

lms7002_pnlXBUF_view::lms7002_pnlXBUF_view(wxWindow* parent, wxWindowID id, const wxPoint& pos, const wxSize& size, long style)
    : ILMS7002MTab(parent, id, pos, size, style)
{
    wxFlexGridSizer* mainSizer = new wxFlexGridSizer(0, 2, 0, 0);

    wxStaticBoxSizer* powerSizer = new wxStaticBoxSizer(wxVERTICAL, this, "Power down controls");
    wxWindow* powerBox = powerSizer->GetStaticBox();
    AddCheckBox(powerBox, powerSizer, LMS7002MCSR::PD_XBUF_RX, "Power down Rx");
    AddCheckBox(powerBox, powerSizer, LMS7002MCSR::PD_XBUF_TX, "Power down Tx");
    AddCheckBox(powerBox, powerSizer, LMS7002MCSR::EN_G_XBUF, "Enable XBUF module");
    mainSizer->Add(powerSizer, 0, wxALL, 0);

    wxBoxSizer* controlsSizer = new wxBoxSizer(wxVERTICAL);
    AddCheckBox(this, controlsSizer, LMS7002MCSR::SLFB_XBUF_RX, "Rx Enable biasing the input's DC voltage");
    AddCheckBox(this, controlsSizer, LMS7002MCSR::SLFB_XBUF_TX, "Tx Enable biasing the input's DC voltage");
    AddCheckBox(this, controlsSizer, LMS7002MCSR::BYP_XBUF_RX, "Shorts the Input 3.3 V buffer in XBUF RX");
    AddCheckBox(this, controlsSizer, LMS7002MCSR::BYP_XBUF_TX, "Shorts the Input 3.3 V buffer in XBUF TX");
    AddCheckBox(this, controlsSizer, LMS7002MCSR::EN_OUT2_XBUF_TX, "EN_OUT2_XBUF_TX");
    AddCheckBox(this, controlsSizer, LMS7002MCSR::EN_TBUFIN_XBUF_RX, "EN_TBUFIN_XBUF_RX");
    mainSizer->Add(controlsSizer, 1, wxALL | wxALIGN_CENTER_VERTICAL, 5);

    SetSizerAndFit(mainSizer);
    UpdateTooltips();
}
