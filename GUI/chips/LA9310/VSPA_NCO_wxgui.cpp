#include "VSPA_NCO_wxgui.h"

#include <algorithm>

#include <wx/sizer.h>
#include <wx/stattext.h>
#include <wx/wupdlock.h>

#include "SOC_GUIFactory.h"
#include "limesuiteng/IRFChannel.h"
#include "limesuiteng/IRFSOC.h"
#include "limesuiteng/SDRDevice.h"
#include "widgets/NCOPanel.h"

using namespace lime;

static bool vspa_nco_gui_isRegistered = RegisterToFactory<SOC_GUIFactory, &VSPA_NCO_wxgui::Create>("VSPA_NCO");

ISOCPanel* VSPA_NCO_wxgui::Create(wxWindow* parent, wxWindowID id)
{
    return new VSPA_NCO_wxgui(parent, id);
}

VSPA_NCO_wxgui::VSPA_NCO_wxgui(wxWindow* parent, wxWindowID id, const wxPoint& pos, const wxSize& size, long style)
    : ISOCPanel(parent, id, pos, size, style)
    , device(nullptr)
{
    wxBoxSizer* mainSizer = new wxBoxSizer(wxVERTICAL);

    mainSizer->Add(new wxStaticText(this,
                       wxID_ANY,
                       "Shifts the spectrum at the ADC/DAC sample rate, a positive frequency shifts it up.\n"
                       "Changes apply immediately, also while streaming."),
        0,
        wxALL,
        5);

    lblUnavailable = new wxStaticText(this, wxID_ANY, "The loaded VSPA firmware does not have NCOs, it has to be updated.");
    lblUnavailable->Hide();
    mainSizer->Add(lblUnavailable, 0, wxALL, 5);

    ncoSizer = new wxBoxSizer(wxHORIZONTAL);
    mainSizer->Add(ncoSizer, 0, 0, 0);

    // the sample rate, the main page's NCO column and the loaded firmware can change while another page is selected
    Bind(wxEVT_SHOW, &VSPA_NCO_wxgui::OnShow, this);

    SetSizer(mainSizer);
    Layout();
    mainSizer->Fit(this);
}

bool VSPA_NCO_wxgui::Initialize(lime::SDRDevice* dev)
{
    device = dev;
    UpdateGUI();
    return device != nullptr;
}

bool VSPA_NCO_wxgui::Initialize(void* soc)
{
    return Initialize(reinterpret_cast<lime::SDRDevice*>(soc));
}

void VSPA_NCO_wxgui::UpdateGUI()
{
    wxWindowUpdateLocker noUpdates(this);

    struct Entry {
        INCO* nco;
        wxString title;
    };
    std::vector<Entry> ncos;
    IRFSOC* soc = device ? device->GetRFSOC(0) : nullptr;
    for (TRXDir dir : { TRXDir::Rx, TRXDir::Tx })
    {
        const wxString dirName = dir == TRXDir::Rx ? "Rx" : "Tx";
        for (uint8_t ch = 0; soc && ch < soc->GetChannelCount(dir); ++ch)
        {
            IRFChannel* channel = soc->GetChannel(dir, ch);
            INCO* nco = channel ? channel->GetNCO() : nullptr;
            if (!nco)
                continue;
            // the VSPA has a single Tx channel, both Tx channels of the RF SoC use its NCO
            auto same = std::find_if(ncos.begin(), ncos.end(), [nco](const Entry& entry) { return entry.nco == nco; });
            if (same != ncos.end())
                same->title += wxString::Format("/%c", 'A' + ch);
            else
                ncos.push_back({ nco, wxString::Format("%s %c", dirName, 'A' + ch) });
        }
    }

    if (ncos.size() != panels.size())
    {
        ncoSizer->Clear(true);
        panels.clear();
        for (const Entry& entry : ncos)
        {
            NCOPanel* panel = new NCOPanel(this, wxID_ANY, entry.title + " NCO");
            panel->ShowPhase(false); // the phase follows from the timestamps, it has no offset
            panel->Initialize(entry.nco);
            ncoSizer->Add(panel, 0, wxALL, 5);
            panels.push_back(panel);
        }
    }
    else
    {
        for (NCOPanel* panel : panels)
            panel->UpdateGUI();
    }

    lblUnavailable->Show(device && ncos.empty());
    Layout();
    GetSizer()->Fit(this);
    if (GetParent())
        GetParent()->Layout();
}

void VSPA_NCO_wxgui::OnShow(wxShowEvent& event)
{
    if (event.IsShown() && device)
        UpdateGUI();
    event.Skip();
}
