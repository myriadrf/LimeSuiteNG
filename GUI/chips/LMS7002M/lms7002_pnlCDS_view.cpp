#include "lms7002_pnlCDS_view.h"

#include <wx/sizer.h>
#include <wx/statbox.h>

using namespace lime;

lms7002_pnlCDS_view::lms7002_pnlCDS_view(wxWindow* parent, wxWindowID id, const wxPoint& pos, const wxSize& size, long style)
    : ILMS7002MTab(parent, id, pos, size, style)
{
    struct ClockControls {
        const char* name;
        LMS7002MCSR inversion;
        LMS7002MCSR delay;
        bool rx;
    };
    const ClockControls clocks[] = {
        { "TX TSP B", LMS7002MCSR::CDSN_TXBTSP, LMS7002MCSR::CDS_TXBTSP, false },
        { "TX TSP A", LMS7002MCSR::CDSN_TXATSP, LMS7002MCSR::CDS_TXATSP, false },
        { "RX TSP B", LMS7002MCSR::CDSN_RXBTSP, LMS7002MCSR::CDS_RXBTSP, true },
        { "RX TSP A", LMS7002MCSR::CDSN_RXATSP, LMS7002MCSR::CDS_RXATSP, true },
        { "TX LML B", LMS7002MCSR::CDSN_TXBLML, LMS7002MCSR::CDS_TXBLML, false },
        { "TX LML A", LMS7002MCSR::CDSN_TXALML, LMS7002MCSR::CDS_TXALML, false },
        { "RX LML B", LMS7002MCSR::CDSN_RXBLML, LMS7002MCSR::CDS_RXBLML, true },
        { "RX LML A", LMS7002MCSR::CDSN_RXALML, LMS7002MCSR::CDS_RXALML, true },
        { "MCLK2", LMS7002MCSR::CDSN_MCLK2, LMS7002MCSR::CDS_MCLK2, false },
        { "MCLK1", LMS7002MCSR::CDSN_MCLK1, LMS7002MCSR::CDS_MCLK1, false },
    };
    const wxArrayString txDelays = MakeChoices({ "400 ps", "500 ps", "600 ps", "700 ps" });
    const wxArrayString rxDelays = MakeChoices({ "200 ps", "500 ps", "800 ps", "1100 ps" });

    wxFlexGridSizer* mainSizer = new wxFlexGridSizer(0, 2, 5, 5);

    wxStaticBoxSizer* inversionSizer = new wxStaticBoxSizer(wxVERTICAL, this, "Clock inversion");
    wxStaticBoxSizer* delaySizer = new wxStaticBoxSizer(wxVERTICAL, this, "Clock delay");
    wxFlexGridSizer* delayGrid = new wxFlexGridSizer(0, 5, 5, 5);
    for (const ClockControls& clock : clocks)
    {
        AddCheckBox(inversionSizer->GetStaticBox(), inversionSizer, clock.inversion, clock.name);
        AddRadioBox(delaySizer->GetStaticBox(), delayGrid, clock.delay, clock.name, clock.rx ? rxDelays : txDelays);
    }
    delaySizer->Add(delayGrid, 0, 0, 0);
    mainSizer->Add(inversionSizer, 0, wxEXPAND, 0);
    mainSizer->Add(delaySizer, 0, 0, 0);

    SetSizerAndFit(mainSizer);
    UpdateTooltips();
}
