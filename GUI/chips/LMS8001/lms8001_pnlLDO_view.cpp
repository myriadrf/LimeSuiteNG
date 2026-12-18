#include "lms8001_pnlLDO_view.h"

#include <wx/sizer.h>
#include <wx/statbox.h>

#include "chips/LMS8001/LMS8001_parameters.h"

using namespace lime;

namespace {
// The blocks that have an LDO of their own
const char* const LDO_NAMES[] = {
    "LOBUFA", "LOBUFB", "LOBUFC", "LOBUFD", "HFLNAA", "HFLNAB", "HFLNAC", "HFLNAD", "CLK_BUF", "PLL_DIV", "PLL_CP", "DIG_CORE"
};
} // namespace

lms8001_pnlLDO_view::lms8001_pnlLDO_view(wxWindow* parent, wxWindowID id, const wxPoint& pos, const wxSize& size, long style)
    : ILMS8001Tab(parent, id, pos, size, style)
{
    wxFlexGridSizer* mainSizer = new wxFlexGridSizer(0, 4, 0, 0);

    // Adds a box of check boxes, labeled with their parameter names
    auto addCheckBoxGroup = [this](wxWindow* parent, wxSizer* sizer, const wxString& title, const std::vector<std::string>& names) {
        wxStaticBoxSizer* groupSizer = new wxStaticBoxSizer(wxVERTICAL, parent, title);
        for (const std::string& name : names)
            AddCheckBox(groupSizer->GetStaticBox(), groupSizer, Param(name), name);
        sizer->Add(groupSizer, 0, wxEXPAND | wxALL, 2);
    };
    auto ldoNames = [](const std::string& prefix) {
        std::vector<std::string> names;
        for (const char* ldo : LDO_NAMES)
            names.push_back(prefix + ldo);
        return names;
    };

    wxStaticBoxSizer* powerSizer = new wxStaticBoxSizer(wxVERTICAL, this, "Power Controls");
    addCheckBoxGroup(
        powerSizer->GetStaticBox(), powerSizer, "Bias", { "PD_FRP_BIAS", "PD_F_BIAS", "PD_PTRP_BIAS", "PD_PT_BIAS", "PD_BIAS" });
    addCheckBoxGroup(
        powerSizer->GetStaticBox(), powerSizer, "LOBUF", { "EN_LDO_LOBUFA", "EN_LDO_LOBUFB", "EN_LDO_LOBUFC", "EN_LDO_LOBUFD" });
    addCheckBoxGroup(
        powerSizer->GetStaticBox(), powerSizer, "LNA", { "EN_LDO_HFLNAA", "EN_LDO_HFLNAB", "EN_LDO_HFLNAC", "EN_LDO_HFLNAD" });
    addCheckBoxGroup(powerSizer->GetStaticBox(), powerSizer, "PLL", { "EN_LDO_CLK_BUF", "EN_LDO_PLL_DIV", "EN_LDO_PLL_CP" });
    addCheckBoxGroup(powerSizer->GetStaticBox(), powerSizer, "Digital core", { "PD_LDO_DIG_CORE" });
    mainSizer->Add(powerSizer, 0, wxEXPAND | wxALL, 2);

    wxBoxSizer* ldoSizer = new wxBoxSizer(wxVERTICAL);
    addCheckBoxGroup(this, ldoSizer, "Short noise filter resistor", ldoNames("SPDUP_LDO_"));
    addCheckBoxGroup(this, ldoSizer, "Bias", ldoNames("EN_LOADIMP_LDO_"));
    mainSizer->Add(ldoSizer, 0, wxEXPAND);

    wxArrayString voltages;
    for (int i = 0; i < 256; ++i)
        voltages.push_back(wxString::Format("%.3f V", (860.0 + 3.92 * i) / 1000.0));
    wxStaticBoxSizer* voltageSizer = new wxStaticBoxSizer(wxVERTICAL, this, "Output Voltage");
    wxFlexGridSizer* voltageGrid = new wxFlexGridSizer(0, 2, 0, 0);
    for (const std::string& name : ldoNames("RDIV_"))
        AddComboBox(voltageSizer->GetStaticBox(), voltageGrid, Param(name), voltages, name);
    voltageSizer->Add(voltageGrid, 0, wxEXPAND);
    mainSizer->Add(voltageSizer, 0, wxEXPAND | wxALL, 2);

    wxStaticBoxSizer* calibrationSizer = new wxStaticBoxSizer(wxVERTICAL, this, "Calibration rppolywo");
    wxWindow* calibrationBox = calibrationSizer->GetStaticBox();
    AddCheckBox(calibrationBox, calibrationSizer, PD_CALIB_COMP, "PD_CALIB_COMP");
    AddCheckBox(calibrationBox, calibrationSizer, RP_CALIB_COMP, "RP_CALIB_COMP");
    AddSpinCtrl(calibrationBox, calibrationSizer, RP_CALIB_BIAS, "Code");
    mainSizer->Add(calibrationSizer, 0, wxEXPAND | wxALL, 2);

    SetSizerAndFit(mainSizer);
    UpdateTooltips();
}
