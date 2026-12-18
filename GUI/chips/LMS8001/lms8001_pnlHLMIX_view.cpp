#include "lms8001_pnlHLMIX_view.h"

#include <wx/notebook.h>
#include <wx/sizer.h>
#include <wx/statbox.h>

#include "chips/LMS8001/LMS8001_parameters.h"

using namespace lime;

lms8001_pnlHLMIX_view::lms8001_pnlHLMIX_view(wxWindow* parent, wxWindowID id, const wxPoint& pos, const wxSize& size, long style)
    : ILMS8001Tab(parent, id, pos, size, style)
{
    mChannelSpecific = true;
    wxBoxSizer* mainSizer = new wxBoxSizer(wxVERTICAL);

    wxNotebook* programNotebook = new wxNotebook(this, wxID_ANY);
    for (int program = 0; program <= PROGRAM_COUNT; ++program)
        AddProgramPage(programNotebook, program);
    mainSizer->Add(programNotebook, 0, wxALL, 2);

    wxStaticBoxSizer* muxSizer = new wxStaticBoxSizer(wxHORIZONTAL, this, "MUX Control");
    AddMuxControl(muxSizer->GetStaticBox(), muxSizer, "Configuration", "HLMIXx_CONFIG", 2);
    AddMuxControl(muxSizer->GetStaticBox(), muxSizer, "Loss", "HLMIXx_LOSS", 2);
    mainSizer->Add(muxSizer, 0, wxALL, 2);

    SetSizerAndFit(mainSizer);
    UpdateTooltips();
}

void lms8001_pnlHLMIX_view::AddProgramPage(wxNotebook* notebook, int program)
{
    const bool readback = program == PROGRAM_COUNT;
    const std::string suffix = readback ? "_RB" : std::to_string(program);
    auto param = [&suffix](const std::string& name) -> const LMS8Parameter& { return Param("HLMIXx_" + name + suffix); };

    wxPanel* page = new wxPanel(notebook);
    wxBoxSizer* pageSizer = new wxBoxSizer(wxHORIZONTAL);

    wxStaticBoxSizer* configSizer = new wxStaticBoxSizer(wxVERTICAL, page, "Configuration");
    wxWindow* configBox = configSizer->GetStaticBox();
    AddSpinCtrl(configBox, configSizer, param("VGCAS"), "LO bias voltage");
    AddSpinCtrl(configBox, configSizer, param("ICT_BIAS"), "Bias current control");
    AddCheckBox(configBox, configSizer, param("BIAS_PD"), "BIAS_PD");
    AddCheckBox(configBox, configSizer, param("LOBUF_PD"), "LOBUF_PD");
    pageSizer->Add(configSizer, 0, wxEXPAND | wxALL, 2);

    wxStaticBoxSizer* lossSizer = new wxStaticBoxSizer(wxVERTICAL, page, "Loss");
    AddSpinCtrl(lossSizer->GetStaticBox(), lossSizer, param("MIXLOSS"), "Loss control");
    pageSizer->Add(lossSizer, 0, wxEXPAND | wxALL, 2);

    page->SetSizer(pageSizer);
    if (readback)
    {
        page->Disable(); // the readback shows the active program, it can't be written
        notebook->AddPage(page, "Readback");
    }
    else
        notebook->AddPage(page, wxString::Format("Prog. %i", program), program == 0);
}
