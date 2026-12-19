#include "lms7002_pnlLDO_view.h"

#include <wx/combobox.h>
#include <wx/notebook.h>
#include <wx/sizer.h>
#include <wx/spinctrl.h>
#include <wx/statbox.h>
#include <wx/stattext.h>

#include "chips/LMS7002M/LMS7002MCSR_Data.h"

using namespace lime;

namespace {

/// @brief The controls of one LDO
struct LDOControls {
    LMS7002MCSR shortNoiseFilter;
    LMS7002MCSR loadDependentBias;
    LMS7002MCSR outputVoltage;
};

// NOLINTNEXTLINE(cppcoreguidelines-macro-usage)
#define LDO(name) \
    { \
        LMS7002MCSR::SPDUP_LDO_##name, LMS7002MCSR::EN_LOADIMP_LDO_##name, LMS7002MCSR::RDIV_##name \
    }
const LDOControls ldos[] = {
    LDO(TBB),
    LDO(TIA12),
    LDO(TIA14),
    LDO(TLOB),
    LDO(TPAD),
    LDO(TXBUF),
    LDO(VCOGN),
    LDO(DIVSXR),
    LDO(DIVSXT),
    LDO(AFE),
    LDO(CPGN),
    LDO(VCOSXR),
    LDO(VCOSXT),
    LDO(DIG),
    LDO(DIGGN),
    LDO(DIGSXR),
    LDO(DIGSXT),
    LDO(DIVGN),
    LDO(CPSXR),
    LDO(CPSXT),
    LDO(LNA12),
    LDO(LNA14),
    LDO(MXRFE),
    LDO(RBB),
    LDO(RXBUF),
    LDO(SPIBUF),
    LDO(DIGIp2),
    LDO(DIGIp1),
};
#undef LDO

/// @brief A group of LDO power controls
struct PowerGroup {
    const char* title;
    std::vector<LMS7002MCSR> params;
};

const PowerGroup powerGroups[] = {
    { "CLKGEN", { LMS7002MCSR::EN_LDO_DIVGN, LMS7002MCSR::EN_LDO_DIGGN, LMS7002MCSR::EN_LDO_CPGN, LMS7002MCSR::EN_LDO_VCOGN } },
    { "RX RF", { LMS7002MCSR::EN_LDO_MXRFE, LMS7002MCSR::EN_LDO_LNA14, LMS7002MCSR::EN_LDO_LNA12, LMS7002MCSR::EN_LDO_TIA14 } },
    { "SX TX", { LMS7002MCSR::EN_LDO_DIVSXT, LMS7002MCSR::EN_LDO_DIGSXT, LMS7002MCSR::EN_LDO_CPSXT, LMS7002MCSR::EN_LDO_VCOSXT } },
    { "SX RX", { LMS7002MCSR::EN_LDO_DIVSXR, LMS7002MCSR::EN_LDO_DIGSXR, LMS7002MCSR::EN_LDO_CPSXR, LMS7002MCSR::EN_LDO_VCOSXR } },
    { "Digital Blocks", { LMS7002MCSR::PD_LDO_DIGIp1, LMS7002MCSR::PD_LDO_DIGIp2 } },
    { "XBUF", { LMS7002MCSR::EN_LDO_TXBUF, LMS7002MCSR::EN_LDO_RXBUF } },
    { "Tx RF", { LMS7002MCSR::EN_LDO_TPAD, LMS7002MCSR::EN_LDO_TLOB } },
    { "SPI Buffer to analog blocks", { LMS7002MCSR::PD_LDO_SPIBUF } },
    { "AFE", { LMS7002MCSR::EN_LDO_AFE } },
    { "Tx BB", { LMS7002MCSR::EN_LDO_TBB } },
    { "Rx RBB", { LMS7002MCSR::EN_LDO_RBB } },
    { "Rx RF+ Rx RBB", { LMS7002MCSR::EN_LDO_TIA12 } },
    { "Misc", { LMS7002MCSR::EN_LDO_DIG } },
};

wxString ParamName(LMS7002MCSR param)
{
    return GetRegister(param).name;
}

/// @brief The output voltage an LDO's RDIV register value sets
wxString OutputVoltage(uint16_t rdiv)
{
    return wxString::Format("%.3f V", (860.0 + 3.92 * rdiv) / 1000.0);
}

} // namespace

lms7002_pnlLDO_view::lms7002_pnlLDO_view(wxWindow* parent, wxWindowID id, const wxPoint& pos, const wxSize& size, long style)
    : ILMS7002MTab(parent, id, pos, size, style)
{
    wxNotebook* notebook = new wxNotebook(this, wxID_ANY);

    // Bias && Noise filter page
    wxPanel* biasPage = new wxPanel(notebook, wxID_ANY);
    wxBoxSizer* biasPageSizer = new wxBoxSizer(wxVERTICAL);

    wxStaticBoxSizer* powerSizer = new wxStaticBoxSizer(wxVERTICAL, biasPage, "Power controls");
    wxWindow* powerBox = powerSizer->GetStaticBox();
    wxFlexGridSizer* powerGrid = new wxFlexGridSizer(0, 7, 2, 5);
    AddCheckBox(powerBox, powerGrid, LMS7002MCSR::EN_G_LDOP, "Enable LDO digital module");
    AddCheckBox(powerBox, powerGrid, LMS7002MCSR::EN_G_LDO, "Enable LDO analog module");
    for (int i = 0; i < 5; ++i)
        powerGrid->AddSpacer(0);
    for (const PowerGroup& group : powerGroups)
    {
        wxStaticBoxSizer* groupSizer = new wxStaticBoxSizer(wxVERTICAL, powerBox, group.title);
        for (LMS7002MCSR param : group.params)
            AddCheckBox(groupSizer->GetStaticBox(), groupSizer, param, ParamName(param));
        if (group.params.front() == LMS7002MCSR::PD_LDO_SPIBUF)
        {
            wxFlexGridSizer* sinkGrid = new wxFlexGridSizer(0, 2, 0, 5);
            mMaskRevision1Controls.push_back(AddComboBox(groupSizer->GetStaticBox(),
                sinkGrid,
                LMS7002MCSR::ISINK_SPIBUFF,
                MakeChoices({ "Off", "10 kOhm", "2.5 kOhm", "2 kOhm", "625 Ohm", "588 Ohm", "500 Ohm", "476 Ohm" }),
                "ISINK_SPI_BUFF"));
            groupSizer->Add(sinkGrid, 1, wxEXPAND, 5);
        }
        powerGrid->Add(groupSizer, 1, wxEXPAND, 5);
    }
    powerSizer->Add(powerGrid, 0, wxALL, 0);
    biasPageSizer->Add(powerSizer, 0, wxLEFT, 5);

    wxBoxSizer* ldoSizer = new wxBoxSizer(wxHORIZONTAL);
    wxStaticBoxSizer* noiseFilterSizer = new wxStaticBoxSizer(wxVERTICAL, biasPage, "Short noise filter resistor");
    wxFlexGridSizer* noiseFilterGrid = new wxFlexGridSizer(0, 3, 0, 0);
    wxStaticBoxSizer* biasSizer = new wxStaticBoxSizer(wxVERTICAL, biasPage, "Bias");
    wxFlexGridSizer* biasGrid = new wxFlexGridSizer(0, 3, 0, 0);
    for (const LDOControls& ldo : ldos)
    {
        AddCheckBox(noiseFilterSizer->GetStaticBox(), noiseFilterGrid, ldo.shortNoiseFilter, ParamName(ldo.shortNoiseFilter));
        AddCheckBox(biasSizer->GetStaticBox(), biasGrid, ldo.loadDependentBias, ParamName(ldo.loadDependentBias));
    }
    noiseFilterSizer->Add(noiseFilterGrid, 0, wxEXPAND, 0);
    biasSizer->Add(biasGrid, 0, wxEXPAND, 0);
    ldoSizer->Add(noiseFilterSizer, 1, wxLEFT | wxEXPAND, 5);
    ldoSizer->Add(biasSizer, 1, wxLEFT | wxEXPAND, 5);
    biasPageSizer->Add(ldoSizer, 1, wxEXPAND, 5);
    biasPage->SetSizerAndFit(biasPageSizer);
    notebook->AddPage(biasPage, "Bias && Noise filter", true);

    // Output Voltage page: a spin control sets the RDIV value, the text next to it shows the voltage.
    // (Combo boxes listing all 256 voltages took most of the time building the panel.)
    wxPanel* voltagePage = new wxPanel(notebook, wxID_ANY);
    wxFlexGridSizer* voltageGrid = new wxFlexGridSizer(0, 6, 0, 5);
    for (const LDOControls& ldo : ldos)
    {
        AddSpinCtrl(voltagePage, voltageGrid, ldo.outputVoltage, ParamName(ldo.outputVoltage));
        wxStaticText* voltage = new wxStaticText(voltagePage, wxID_ANY, OutputVoltage(GetRegister(ldo.outputVoltage).defaultValue));
        voltageGrid->Add(voltage, 0, wxRIGHT | wxALIGN_CENTER_VERTICAL, 15);
        mVoltageTexts[ldo.outputVoltage] = voltage;
    }
    voltagePage->SetSizerAndFit(voltageGrid);
    notebook->AddPage(voltagePage, "Output Voltage", false);

    wxBoxSizer* mainSizer = new wxBoxSizer(wxVERTICAL);
    mainSizer->Add(notebook, 1, wxEXPAND, 5);
    SetSizerAndFit(mainSizer);
    UpdateTooltips();
}

void lms7002_pnlLDO_view::UpdateGUI()
{
    ILMS7002MTab::UpdateGUI();
    if (chip == nullptr)
        return;
    for (const auto& [param, text] : mVoltageTexts)
        UpdateVoltageText(param, text);
}

void lms7002_pnlLDO_view::OnParameterWritten(LMS7002MCSR param)
{
    if (auto text = mVoltageTexts.find(param); text != mVoltageTexts.end())
        UpdateVoltageText(param, text->second);
}

void lms7002_pnlLDO_view::UpdateVoltageText(LMS7002MCSR param, wxStaticText* text)
{
    text->SetLabel(OutputVoltage(ReadParam(param)));
}
