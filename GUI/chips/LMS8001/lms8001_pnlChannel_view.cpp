#include "lms8001_pnlChannel_view.h"

#include <wx/checkbox.h>
#include <wx/msgdlg.h>
#include <wx/notebook.h>
#include <wx/sizer.h>
#include <wx/spinctrl.h>
#include <wx/statbox.h>

#include "chips/LMS8001/LMS8001_parameters.h"

using namespace lime;

lms8001_pnlChannel_view::lms8001_pnlChannel_view(
    wxWindow* parent, wxWindowID id, const wxPoint& pos, const wxSize& size, long style)
    : ILMS8001Tab(parent, id, pos, size, style)
{
    mChannelSpecific = true;
    wxBoxSizer* mainSizer = new wxBoxSizer(wxVERTICAL);
    wxBoxSizer* topSizer = new wxBoxSizer(wxHORIZONTAL);

    wxStaticBoxSizer* paCurrentSizer = new wxStaticBoxSizer(wxVERTICAL, this, "HFPAD Reference Current");
    wxWindow* paCurrentBox = paCurrentSizer->GetStaticBox();
    AddCheckBox(paCurrentBox, paCurrentSizer, CHx_PA_ILIN2X, "Double LIN ref. current");
    wxFlexGridSizer* paCurrentGrid = new wxFlexGridSizer(0, 2, 0, 0);
    AddSpinCtrl(paCurrentBox, paCurrentGrid, CHx_PA_ICT_LIN, "LIN");
    AddSpinCtrl(paCurrentBox, paCurrentGrid, CHx_PA_ICT_MAIN, "MAIN");
    paCurrentSizer->Add(paCurrentGrid, 0, wxEXPAND);
    topSizer->Add(paCurrentSizer, 0, wxEXPAND | wxALL, 2);

    wxNotebook* programNotebook = new wxNotebook(this, wxID_ANY);
    for (int program = 0; program <= PROGRAM_COUNT; ++program)
        AddProgramPage(programNotebook, program);
    topSizer->Add(programNotebook, 0, wxEXPAND | wxALL, 2);
    mainSizer->Add(topSizer, 0, wxEXPAND);

    wxStaticBoxSizer* muxSizer = new wxStaticBoxSizer(wxHORIZONTAL, this, "MUX Control");
    AddMuxControl(muxSizer->GetStaticBox(), muxSizer, "Power-down", "CHx_PD", 2);
    AddMuxControl(muxSizer->GetStaticBox(), muxSizer, "LNA", "CHx_LNA", 2);
    AddMuxControl(muxSizer->GetStaticBox(), muxSizer, "PA", "CHx_PA", 2);
    mainSizer->Add(muxSizer, 0, wxEXPAND | wxALL, 2);

    SetSizerAndFit(mainSizer);
    UpdateTooltips();
}

void lms8001_pnlChannel_view::AddProgramPage(wxNotebook* notebook, int program)
{
    const bool readback = program == PROGRAM_COUNT;
    const std::string suffix = readback ? "_RB" : std::to_string(program);
    auto param = [&suffix](const std::string& name) -> const LMS8Parameter& { return Param("CHx_" + name + suffix); };

    wxPanel* page = new wxPanel(notebook);
    wxBoxSizer* pageSizer = new wxBoxSizer(wxHORIZONTAL);

    wxStaticBoxSizer* powerDownSizer = new wxStaticBoxSizer(wxVERTICAL, page, "Power-down");
    wxWindow* powerDownBox = powerDownSizer->GetStaticBox();
    AddCheckBox(powerDownBox, powerDownSizer, param("LNA_PD"), "LNA_PD");
    AddCheckBox(powerDownBox, powerDownSizer, param("MIXB_LOBUFF_PD"), "MIXB_PD");
    AddCheckBox(powerDownBox, powerDownSizer, param("MIXA_LOBUFF_PD"), "MIXA_PD");
    AddCheckBox(powerDownBox, powerDownSizer, param("PA_R50_EN"), "PA_R50");
    wxCheckBox* paBypass = AddCheckBox(powerDownBox, powerDownSizer, param("PA_BYPASS"), "PA_BYPASS");
    wxCheckBox* paPowerDown = AddCheckBox(powerDownBox, powerDownSizer, param("PA_PD"), "PA_PD");
    pageSizer->Add(powerDownSizer, 0, wxEXPAND | wxALL, 2);

    wxStaticBoxSizer* lnaSizer = new wxStaticBoxSizer(wxVERTICAL, page, "LNA");
    wxWindow* lnaBox = lnaSizer->GetStaticBox();
    AddSpinCtrl(lnaBox, lnaSizer, param("LNA_ICT_LIN"), "LIN ref. current");
    AddSpinCtrl(lnaBox, lnaSizer, param("LNA_ICT_MAIN"), "MAIN ref. current");
    AddSpinCtrl(lnaBox, lnaSizer, param("LNA_CGSCTRL"), "Cgs additional");
    AddSpinCtrl(lnaBox, lnaSizer, param("LNA_GCTRL"), "Gain control");
    pageSizer->Add(lnaSizer, 0, wxEXPAND | wxALL, 2);

    wxStaticBoxSizer* paSizer = new wxStaticBoxSizer(wxVERTICAL, page, "PA");
    AddSpinCtrl(paSizer->GetStaticBox(), paSizer, param("PA_LIN_LOSS"), "LIN gain control");
    AddSpinCtrl(paSizer->GetStaticBox(), paSizer, param("PA_MAIN_LOSS"), "MAIN gain control");
    pageSizer->Add(paSizer, 0, wxEXPAND | wxALL, 2);

    page->SetSizer(pageSizer);
    if (readback)
    {
        page->Disable(); // the readback shows the active program, it can't be written
        notebook->AddPage(page, "Readback");
        return;
    }

    // The PA must not be enabled and bypassed at the same time.
    // Handlers bound later run first, so the check runs before the parameter is written.
    for (wxCheckBox* checkBox : { paBypass, paPowerDown })
        checkBox->Bind(wxEVT_CHECKBOX, &lms8001_pnlChannel_view::OnPowerAmplifierChange, this);
    mPowerAmplifier[program] = { paPowerDown, paBypass };
    notebook->AddPage(page, wxString::Format("Program %i", program), program == 0);
}

void lms8001_pnlChannel_view::OnPowerAmplifierChange(wxCommandEvent& event)
{
    for (const PowerAmplifierControls& pa : mPowerAmplifier)
    {
        if (event.GetEventObject() != pa.powerDown && event.GetEventObject() != pa.bypass)
            continue;
        if (!pa.powerDown->GetValue() && pa.bypass->GetValue())
        {
            wxMessageBox("It is not allowed to have Power Amplifier enabled and bypassed at the same time!", "ERROR!");
            // Undo the change
            if (event.GetEventObject() == pa.powerDown)
                pa.powerDown->SetValue(true);
            else
                pa.bypass->SetValue(false);
            return;
        }
    }
    event.Skip(); // write the parameter
}
