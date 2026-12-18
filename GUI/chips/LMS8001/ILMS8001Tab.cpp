#include "ILMS8001Tab.h"

#include <stdexcept>

#include <wx/checkbox.h>
#include <wx/combobox.h>
#include <wx/notebook.h>
#include <wx/radiobox.h>
#include <wx/sizer.h>
#include <wx/spinctrl.h>
#include <wx/statbox.h>
#include <wx/stattext.h>
#include <wx/tooltip.h>
#include <wx/wupdlock.h>

#include "chips/LMS8001/LMS8001.h"
#include "limesuiteng/Logger.h"

using namespace lime;
using namespace std::literals::string_literals;

/// @brief Centers vertically, unless the sizer is a vertical box sizer, where wxWidgets refuses vertical alignment
static int CenterVertical(wxSizer* sizer)
{
    auto boxSizer = dynamic_cast<wxBoxSizer*>(sizer);
    return boxSizer && boxSizer->GetOrientation() == wxVERTICAL ? 0 : wxALIGN_CENTER_VERTICAL;
}

ILMS8001Tab::ILMS8001Tab(wxWindow* parent, wxWindowID id, const wxPoint& pos, const wxSize& size, long style)
    : wxPanel(parent, id, pos, size, style)
    , chip(nullptr)
    , mChannel(0)
    , mProfile(0)
    , mChannelSpecific(false)
{
}

void ILMS8001Tab::Initialize(LMS8001* pControl)
{
    chip = pControl;
}

const LMS8Parameter& ILMS8001Tab::Param(const std::string& name)
{
    const LMS8Parameter* param = LMS8001::FindParameter(name);
    if (!param)
        throw std::logic_error("LMS8001 parameter "s + name + " does not exist"s);
    return *param;
}

wxArrayString ILMS8001Tab::MakeChoices(std::initializer_list<const char*> items)
{
    wxArrayString choices;
    for (const char* item : items)
        choices.push_back(item);
    return choices;
}

void ILMS8001Tab::BindParameter(wxWindow* control, const LMS8Parameter& param)
{
    mControlParameters[control] = param;
}

wxCheckBox* ILMS8001Tab::AddCheckBox(wxWindow* parent, wxSizer* sizer, const LMS8Parameter& param, const wxString& label)
{
    wxCheckBox* checkBox = new wxCheckBox(parent, wxID_ANY, label);
    sizer->Add(checkBox, 0, wxALL | CenterVertical(sizer), 1);
    checkBox->Bind(wxEVT_CHECKBOX, &ILMS8001Tab::OnParameterChange, this);
    BindParameter(checkBox, param);
    return checkBox;
}

wxComboBox* ILMS8001Tab::AddComboBox(
    wxWindow* parent, wxSizer* sizer, const LMS8Parameter& param, const wxArrayString& choices, const wxString& label)
{
    if (!label.empty())
        AddLabel(parent, sizer, label, wxALL | CenterVertical(sizer));
    wxComboBox* comboBox =
        new wxComboBox(parent, wxID_ANY, wxEmptyString, wxDefaultPosition, wxDefaultSize, choices, wxCB_READONLY);
    sizer->Add(comboBox, 0, wxALL, 1);
    comboBox->Bind(wxEVT_COMBOBOX, &ILMS8001Tab::OnParameterChange, this);
    BindParameter(comboBox, param);
    return comboBox;
}

wxSpinCtrl* ILMS8001Tab::AddSpinCtrl(wxWindow* parent, wxSizer* sizer, const LMS8Parameter& param, const wxString& label)
{
    if (!label.empty())
        AddLabel(parent, sizer, label, wxALL | CenterVertical(sizer));
    const int maxValue = (1 << (param.msb - param.lsb + 1)) - 1;
    wxSpinCtrl* spinCtrl = new wxSpinCtrl(parent,
        wxID_ANY,
        wxEmptyString,
        wxDefaultPosition,
        wxDefaultSize,
        wxSP_ARROW_KEYS | wxTE_PROCESS_ENTER,
        0,
        maxValue,
        param.defaultValue);
    sizer->Add(spinCtrl, 0, wxALL, 1);
    spinCtrl->Bind(wxEVT_SPINCTRL, &ILMS8001Tab::OnParameterChange, this);
    spinCtrl->Bind(wxEVT_TEXT_ENTER, &ILMS8001Tab::OnParameterChange, this);
    BindParameter(spinCtrl, param);
    return spinCtrl;
}

wxRadioBox* ILMS8001Tab::AddRadioBox(wxWindow* parent,
    wxSizer* sizer,
    const LMS8Parameter& param,
    const wxString& title,
    const wxArrayString& choices,
    int majorDimension,
    long style)
{
    wxRadioBox* radioBox =
        new wxRadioBox(parent, wxID_ANY, title, wxDefaultPosition, wxDefaultSize, choices, majorDimension, style);
    sizer->Add(radioBox, 0, wxALL | wxEXPAND, 1);
    radioBox->Bind(wxEVT_RADIOBOX, &ILMS8001Tab::OnParameterChange, this);
    BindParameter(radioBox, param);
    return radioBox;
}

wxStaticText* ILMS8001Tab::AddValueText(wxWindow* parent, wxSizer* sizer, const LMS8Parameter& param, const wxString& label)
{
    if (!label.empty())
        AddLabel(parent, sizer, label, wxALL | CenterVertical(sizer));
    wxStaticText* text = new wxStaticText(parent, wxID_ANY, "?");
    sizer->Add(text, 0, wxALL, 2);
    BindParameter(text, param);
    return text;
}

void ILMS8001Tab::AddLabel(wxWindow* parent, wxSizer* sizer, const wxString& text, int flags, int border)
{
    sizer->Add(new wxStaticText(parent, wxID_ANY, text), 0, flags, border);
}

ILMS8001Tab::MuxControls ILMS8001Tab::AddMuxControl(
    wxWindow* parent, wxSizer* sizer, const wxString& title, const std::string& prefix, int bitCount)
{
    constexpr int GPIO_COUNT = 9;
    MuxControls controls;

    wxStaticBoxSizer* muxSizer = new wxStaticBoxSizer(wxVERTICAL, parent, title);
    wxWindow* box = muxSizer->GetStaticBox();

    controls.notebook = new wxNotebook(box, wxID_ANY);
    for (int bit = 0; bit < bitCount; ++bit)
    {
        const std::string selectPrefix = prefix + "_SEL" + std::to_string(bit);
        wxPanel* page = new wxPanel(controls.notebook);
        wxBoxSizer* pageSizer = new wxBoxSizer(wxVERTICAL);

        wxBoxSizer* modeSizer = new wxBoxSizer(wxHORIZONTAL);
        AddCheckBox(page, modeSizer, Param(selectPrefix + "_INTERNAL"), "INTERNAL");
        AddCheckBox(page, modeSizer, Param(selectPrefix + "_INVERT"), "INVERT");
        pageSizer->Add(modeSizer, 0, wxALL, 2);

        // GPIO numbers above their mask check boxes
        wxStaticBoxSizer* maskSizer = new wxStaticBoxSizer(wxVERTICAL, page, "GPIO Mask");
        wxFlexGridSizer* maskGrid = new wxFlexGridSizer(2, GPIO_COUNT, 0, 4);
        for (int gpio = 0; gpio < GPIO_COUNT; ++gpio)
            AddLabel(maskSizer->GetStaticBox(), maskGrid, wxString::Format("%i", gpio), wxALIGN_CENTER_HORIZONTAL, 0);
        for (int gpio = 0; gpio < GPIO_COUNT; ++gpio)
            AddCheckBox(maskSizer->GetStaticBox(), maskGrid, Param(selectPrefix + "_MASK" + std::to_string(gpio)), wxEmptyString);
        maskSizer->Add(maskGrid, 0, wxALL, 2);
        pageSizer->Add(maskSizer, 0, wxEXPAND | wxALL, 2);

        page->SetSizer(pageSizer);
        controls.notebook->AddPage(page, wxString::Format("Bit %i", bit), bit == 0);
    }
    muxSizer->Add(controls.notebook, 0, wxEXPAND | wxALL, 2);

    wxStaticBoxSizer* internalSizer = new wxStaticBoxSizer(wxHORIZONTAL, box, "Internal");
    for (int bit = 0; bit < bitCount; ++bit)
    {
        const LMS8Parameter& param = Param(prefix + "_INT_SEL" + std::to_string(bit));
        controls.internalBits.push_back(
            AddCheckBox(internalSizer->GetStaticBox(), internalSizer, param, wxString::Format("Bit %i", bit)));
    }
    muxSizer->Add(internalSizer, 0, wxEXPAND | wxALL, 2);

    sizer->Add(muxSizer, 0, wxEXPAND | wxALL, 2);
    return controls;
}

void ILMS8001Tab::UpdateTooltips()
{
#if wxUSE_TOOLTIPS
    for (const auto& [control, param] : mControlParameters)
    {
        wxString tooltip = wxString::From8BitData(param.tooltip);
        if (!tooltip.empty())
            tooltip += "\n";
        if (param.msb == param.lsb)
            tooltip += wxString::Format("0x%.4X[%i] ", param.address, param.lsb);
        else
            tooltip += wxString::Format("0x%.4X[%i:%i] ", param.address, param.msb, param.lsb);
        control->SetToolTip(tooltip + wxString::From8BitData(param.name));
    }
#endif
}

void ILMS8001Tab::UpdateGUI()
{
    if (chip == nullptr)
        return;
    // RAII, so the panel is thawed also when a register read throws
    wxWindowUpdateLocker noUpdates(this);

    for (const auto& [control, param] : mControlParameters)
    {
        const uint16_t value = ReadParam(param);
        if (auto checkBox = dynamic_cast<wxCheckBox*>(control))
            checkBox->SetValue(value);
        else if (auto comboBox = dynamic_cast<wxComboBox*>(control))
            comboBox->SetSelection(value < comboBox->GetCount() ? value : 0);
        else if (auto radioBox = dynamic_cast<wxRadioBox*>(control))
        {
            if (value < radioBox->GetCount())
                radioBox->SetSelection(value);
        }
        else if (auto spinCtrl = dynamic_cast<wxSpinCtrl*>(control))
            spinCtrl->SetValue(value);
        else if (auto text = dynamic_cast<wxStaticText*>(control))
            text->SetLabel(wxString::Format("%i", value));
    }
}

void ILMS8001Tab::OnParameterChange(wxCommandEvent& event)
{
    if (chip == nullptr)
        return;
    wxWindow* control = dynamic_cast<wxWindow*>(event.GetEventObject());
    auto iter = mControlParameters.find(control);
    if (iter == mControlParameters.end())
    {
        lime::error("LMS8001 GUI: control (ID = "s + std::to_string(event.GetId()) + ") has no assigned parameter"s);
        return;
    }

    int value;
    if (auto checkBox = dynamic_cast<wxCheckBox*>(control))
        value = checkBox->GetValue();
    else if (auto comboBox = dynamic_cast<wxComboBox*>(control))
        value = comboBox->GetSelection();
    else if (auto radioBox = dynamic_cast<wxRadioBox*>(control))
        value = radioBox->GetSelection();
    else if (auto spinCtrl = dynamic_cast<wxSpinCtrl*>(control))
        value = spinCtrl->GetValue();
    else
        return;
    if (value < 0) // nothing selected
        return;

    WriteParam(iter->second, value);
    OnParameterWritten(iter->second);
}

void ILMS8001Tab::WriteParam(const LMS8Parameter& param, uint16_t value)
{
    chip->Modify_SPI_Reg_bits(param, value, true, mChannel, mProfile);
}

uint16_t ILMS8001Tab::ReadParam(const LMS8Parameter& param)
{
    return chip->Get_SPI_Reg_bits(param, true, mChannel, mProfile);
}
