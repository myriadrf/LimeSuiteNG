#include "ILMS7002MTab.h"

#include <cstdlib>

#include <wx/checkbox.h>
#include <wx/combobox.h>
#include <wx/msgdlg.h>
#include <wx/radiobox.h>
#include <wx/radiobut.h>
#include <wx/sizer.h>
#include <wx/spinctrl.h>
#include <wx/stattext.h>
#include <wx/tooltip.h>
#include <wx/wupdlock.h>

#include "numericSlider.h"
#include "chips/LMS7002M/LMS7002MCSR_Data.h"
#include "limesuiteng/LMS7002M.h"
#include "limesuiteng/Logger.h"

using namespace lime;
using namespace std::literals::string_literals;

/// @brief Centers vertically, unless the sizer is a vertical box sizer, where wxWidgets refuses vertical alignment
static int CenterVertical(wxSizer* sizer)
{
    auto boxSizer = dynamic_cast<wxBoxSizer*>(sizer);
    return boxSizer && boxSizer->GetOrientation() == wxVERTICAL ? 0 : wxALIGN_CENTER_VERTICAL;
}

/// @brief Fills a grid cell with an input control, centers it vertically in other sizers
static int InputFlags(wxSizer* sizer)
{
    return dynamic_cast<wxFlexGridSizer*>(sizer) ? wxEXPAND : CenterVertical(sizer);
}

static int ParameterMaxValue(LMS7002MCSR param)
{
    const LMS7002MCSR_Data::CSRegister& reg = GetRegister(param);
    return (1 << (reg.msb - reg.lsb + 1)) - 1;
}

ILMS7002MTab::ILMS7002MTab(wxWindow* parent, wxWindowID id, const wxPoint& pos, const wxSize& size, long style)
    : wxPanel(parent, id, pos, size, style)
    , chip(nullptr)
    , mChannel(0)
{
}

void ILMS7002MTab::Initialize(LMS7002M* pControl)
{
    chip = pControl;
    if (chip == nullptr || mMaskRevision1Controls.empty())
        return;
    const bool maskRevision1 = ReadParam(LMS7002MCSR::MASK) != 0;
    for (wxWindow* control : mMaskRevision1Controls)
        control->Enable(maskRevision1);
}

ILMS7002MTab::ValueMapping ILMS7002MTab::ValueList(const std::vector<uint16_t>& registerValues)
{
    ValueMapping mapping;
    mapping.toControl = [registerValues](uint16_t value) {
        for (size_t i = 0; i < registerValues.size(); ++i)
            if (registerValues[i] == value)
                return static_cast<int>(i);
        return 0;
    };
    mapping.toRegister = [registerValues](
                             int index) { return index < static_cast<int>(registerValues.size()) ? registerValues[index] : 0; };
    return mapping;
}

ILMS7002MTab::ValueMapping ILMS7002MTab::SignMagnitude(uint8_t magnitudeBits)
{
    const uint16_t signBit = 1 << magnitudeBits;
    ValueMapping mapping;
    mapping.toControl = [signBit](uint16_t value) {
        const int magnitude = value & (signBit - 1);
        return value & signBit ? -magnitude : magnitude;
    };
    mapping.toRegister = [signBit](int value) {
        const uint16_t magnitude = std::abs(value) & (signBit - 1);
        return static_cast<uint16_t>(value < 0 ? magnitude | signBit : magnitude);
    };
    return mapping;
}

ILMS7002MTab::ValueMapping ILMS7002MTab::TwosComplement(uint8_t bits)
{
    const int signBit = 1 << (bits - 1);
    ValueMapping mapping;
    mapping.toControl = [signBit](uint16_t value) {
        const int masked = value & (2 * signBit - 1);
        return masked & signBit ? masked - 2 * signBit : masked;
    };
    mapping.toRegister = [signBit](int value) { return static_cast<uint16_t>(value & (2 * signBit - 1)); };
    return mapping;
}

wxArrayString ILMS7002MTab::MakeChoices(std::initializer_list<const char*> items)
{
    wxArrayString choices;
    for (const char* item : items)
        choices.push_back(item);
    return choices;
}

wxArrayString ILMS7002MTab::MakeChoices(int count, const std::function<wxString(int)>& label)
{
    wxArrayString choices;
    for (int i = 0; i < count; ++i)
        choices.push_back(label(i));
    return choices;
}

wxArrayString ILMS7002MTab::NumberChoices(int count, int first)
{
    return MakeChoices(count, [first](int i) { return wxString::Format("%i", first + i); });
}

wxArrayString ILMS7002MTab::NumberChoices(LMS7002MCSR param)
{
    return NumberChoices(ParameterMaxValue(param) + 1);
}

wxArrayString ILMS7002MTab::LnaGainChoices()
{
    return MakeChoices({ "Gmax-30",
        "Gmax-27",
        "Gmax-24",
        "Gmax-21",
        "Gmax-18",
        "Gmax-15",
        "Gmax-12",
        "Gmax-9",
        "Gmax-6",
        "Gmax-5",
        "Gmax-4",
        "Gmax-3",
        "Gmax-2",
        "Gmax-1",
        "Gmax" });
}

ILMS7002MTab::ValueMapping ILMS7002MTab::LnaGainValues()
{
    return ValueList({ 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15 });
}

wxArrayString ILMS7002MTab::TiaGainChoices()
{
    return MakeChoices({ "Gmax-12", "Gmax-3", "Gmax" });
}

ILMS7002MTab::ValueMapping ILMS7002MTab::TiaGainValues()
{
    return ValueList({ 1, 2, 3 });
}

wxArrayString ILMS7002MTab::PgaGainChoices()
{
    return MakeChoices(32, [](int i) { return wxString::Format("%i dB", i - 12); });
}

void ILMS7002MTab::BindParameter(wxWindow* control, LMS7002MCSR param, const ValueMapping& mapping)
{
    mBindings[control] = Binding{ param, mapping };
    if (dynamic_cast<wxCheckBox*>(control))
        control->Bind(wxEVT_CHECKBOX, &ILMS7002MTab::OnParameterChange, this);
    else if (dynamic_cast<wxComboBox*>(control))
        control->Bind(wxEVT_COMBOBOX, &ILMS7002MTab::OnParameterChange, this);
    else if (dynamic_cast<wxRadioBox*>(control))
        control->Bind(wxEVT_RADIOBOX, &ILMS7002MTab::OnParameterChange, this);
    else if (dynamic_cast<wxRadioButton*>(control))
        control->Bind(wxEVT_RADIOBUTTON, &ILMS7002MTab::OnParameterChange, this);
    else if (dynamic_cast<NumericSlider*>(control))
        control->Bind(wxEVT_SPINCTRL, &ILMS7002MTab::OnParameterChange, this);
    else if (dynamic_cast<wxSpinCtrl*>(control))
    {
        control->Bind(wxEVT_SPINCTRL, &ILMS7002MTab::OnParameterChange, this);
        control->Bind(wxEVT_TEXT_ENTER, &ILMS7002MTab::OnParameterChange, this);
    }
}

wxCheckBox* ILMS7002MTab::AddCheckBox(wxWindow* parent, wxSizer* sizer, LMS7002MCSR param, const wxString& label)
{
    wxCheckBox* checkBox = new wxCheckBox(parent, wxID_ANY, label);
    sizer->Add(checkBox, 0, wxALL | CenterVertical(sizer), 1);
    BindParameter(checkBox, param);
    return checkBox;
}

wxComboBox* ILMS7002MTab::AddComboBox(wxWindow* parent,
    wxSizer* sizer,
    LMS7002MCSR param,
    const wxArrayString& choices,
    const wxString& label,
    const ValueMapping& mapping)
{
    if (!label.empty())
        AddLabel(parent, sizer, label);
    wxComboBox* comboBox =
        new wxComboBox(parent, wxID_ANY, wxEmptyString, wxDefaultPosition, wxDefaultSize, choices, wxCB_READONLY);
    sizer->Add(comboBox, 0, wxALL | InputFlags(sizer), 1);
    BindParameter(comboBox, param, mapping);
    return comboBox;
}

NumericSlider* ILMS7002MTab::AddSlider(wxWindow* parent, wxSizer* sizer, LMS7002MCSR param, const wxString& label)
{
    return AddSlider(parent, sizer, param, label, 0, ParameterMaxValue(param));
}

NumericSlider* ILMS7002MTab::AddSlider(wxWindow* parent,
    wxSizer* sizer,
    LMS7002MCSR param,
    const wxString& label,
    int minValue,
    int maxValue,
    const ValueMapping& mapping)
{
    if (!label.empty())
        AddLabel(parent, sizer, label);
    NumericSlider* slider =
        new NumericSlider(parent, wxID_ANY, wxEmptyString, wxDefaultPosition, wxDefaultSize, wxSP_ARROW_KEYS, minValue, maxValue);
    sizer->Add(slider, 0, wxALL | InputFlags(sizer), 1);
    BindParameter(slider, param, mapping);
    return slider;
}

wxSpinCtrl* ILMS7002MTab::AddSpinCtrl(wxWindow* parent, wxSizer* sizer, LMS7002MCSR param, const wxString& label)
{
    if (!label.empty())
        AddLabel(parent, sizer, label);
    wxSpinCtrl* spinCtrl = new wxSpinCtrl(parent,
        wxID_ANY,
        wxEmptyString,
        wxDefaultPosition,
        wxDefaultSize,
        wxSP_ARROW_KEYS | wxTE_PROCESS_ENTER,
        0,
        ParameterMaxValue(param),
        GetRegister(param).defaultValue);
    sizer->Add(spinCtrl, 0, wxALL | InputFlags(sizer), 1);
    BindParameter(spinCtrl, param);
    return spinCtrl;
}

wxComboBox* ILMS7002MTab::AddOneOfComboBox(
    wxWindow* parent, wxSizer* sizer, const std::vector<LMS7002MCSR>& params, const wxArrayString& choices, const wxString& label)
{
    if (!label.empty())
        AddLabel(parent, sizer, label);
    wxComboBox* comboBox =
        new wxComboBox(parent, wxID_ANY, wxEmptyString, wxDefaultPosition, wxDefaultSize, choices, wxCB_READONLY);
    sizer->Add(comboBox, 0, wxALL | InputFlags(sizer), 1);
    comboBox->Bind(wxEVT_COMBOBOX, &ILMS7002MTab::OnOneOfChange, this);
    mOneOfBindings[comboBox] = params;
#if wxUSE_TOOLTIPS
    wxString tooltip;
    for (LMS7002MCSR param : params)
    {
        const LMS7002MCSR_Data::CSRegister& reg = GetRegister(param);
        if (!tooltip.empty())
            tooltip += "\n";
        tooltip += wxString::Format("0x%.4X[%i] %s", reg.address, reg.lsb, reg.name);
    }
    comboBox->SetToolTip(tooltip);
#endif
    return comboBox;
}

wxRadioBox* ILMS7002MTab::AddRadioBox(wxWindow* parent,
    wxSizer* sizer,
    LMS7002MCSR param,
    const wxString& title,
    const wxArrayString& choices,
    int majorDimension,
    long style,
    const ValueMapping& mapping)
{
    wxRadioBox* radioBox =
        new wxRadioBox(parent, wxID_ANY, title, wxDefaultPosition, wxDefaultSize, choices, majorDimension, style);
    sizer->Add(radioBox, 0, wxALL | wxEXPAND, 1);
    BindParameter(radioBox, param, mapping);
    return radioBox;
}

wxStaticText* ILMS7002MTab::AddValueText(wxWindow* parent, wxSizer* sizer, LMS7002MCSR param, const wxString& label)
{
    if (!label.empty())
        AddLabel(parent, sizer, label);
    wxStaticText* text = new wxStaticText(parent, wxID_ANY, "?");
    sizer->Add(text, 0, wxALL | CenterVertical(sizer), 1);
    BindParameter(text, param);
    return text;
}

wxStaticText* ILMS7002MTab::AddLabel(wxWindow* parent, wxSizer* sizer, const wxString& text)
{
    wxStaticText* label = new wxStaticText(parent, wxID_ANY, text);
    sizer->Add(label, 0, wxALL | CenterVertical(sizer), 1);
    return label;
}

wxString ILMS7002MTab::FormatMHz(double frequency_Hz)
{
    return wxString::Format("%.9f", frequency_Hz / 1e6);
}

void ILMS7002MTab::UpdateTooltips()
{
#if wxUSE_TOOLTIPS
    for (const auto& [control, binding] : mBindings)
    {
        const LMS7002MCSR_Data::CSRegister& reg = GetRegister(binding.param);
        wxString tooltip = wxString::From8BitData(reg.tooltip);
        if (!tooltip.empty())
            tooltip += "\n";
        if (reg.msb == reg.lsb)
            tooltip += wxString::Format("0x%.4X[%i] ", reg.address, reg.lsb);
        else
            tooltip += wxString::Format("0x%.4X[%i:%i] ", reg.address, reg.msb, reg.lsb);
        tooltip += wxString::From8BitData(reg.name);
        // SetToolTip is not virtual, NumericSlider sets it on its parts
        if (auto slider = dynamic_cast<NumericSlider*>(control))
            slider->SetToolTip(tooltip);
        else
            control->SetToolTip(tooltip);
    }
#endif
}

void ILMS7002MTab::UpdateGUI()
{
    if (chip == nullptr)
        return;
    // RAII, so the panel is thawed also when a register read throws
    wxWindowUpdateLocker noUpdates(this);
    SelectChannel();

    for (const auto& [control, binding] : mBindings)
    {
        const int value = ReadControlValue(binding);
        if (auto checkBox = dynamic_cast<wxCheckBox*>(control))
            checkBox->SetValue(value);
        else if (auto comboBox = dynamic_cast<wxComboBox*>(control))
            comboBox->SetSelection(value >= 0 && value < static_cast<int>(comboBox->GetCount()) ? value : 0);
        else if (auto radioBox = dynamic_cast<wxRadioBox*>(control))
        {
            if (value >= 0 && value < static_cast<int>(radioBox->GetCount()))
                radioBox->SetSelection(value);
        }
        else if (auto radioButton = dynamic_cast<wxRadioButton*>(control))
            radioButton->SetValue(value);
        else if (auto slider = dynamic_cast<NumericSlider*>(control))
            slider->SetValue(value);
        else if (auto spinCtrl = dynamic_cast<wxSpinCtrl*>(control))
            spinCtrl->SetValue(value);
        else if (auto text = dynamic_cast<wxStaticText*>(control))
            text->SetLabel(wxString::Format("%i", value));
    }

    for (const auto& [comboBox, params] : mOneOfBindings)
    {
        int selection = params.size(); // none set
        for (size_t i = 0; i < params.size(); ++i)
        {
            if (chip->Get_SPI_Reg_bits(params[i], true) == 0)
                continue;
            // more than one set is not a choice of the combo box
            selection = selection == static_cast<int>(params.size()) ? i : wxNOT_FOUND;
        }
        comboBox->SetSelection(selection);
    }

    if (!mDirectGainControls.empty())
    {
        const bool directGains = ReadParam(LMS7002MCSR::TRX_GAIN_SRC) == 0;
        for (wxWindow* control : mDirectGainControls)
            control->Enable(directGains);
    }
}

bool ILMS7002MTab::IsWide(LMS7002MCSR param)
{
    return GetRegister(param).msb > 15;
}

int ILMS7002MTab::ReadControlValue(const Binding& binding)
{
    if (IsWide(binding.param))
        return ReadWideParam(binding.param);
    const uint16_t registerValue = chip->Get_SPI_Reg_bits(binding.param, true);
    return binding.mapping.toControl ? binding.mapping.toControl(registerValue) : registerValue;
}

void ILMS7002MTab::OnOneOfChange(wxCommandEvent& event)
{
    if (chip == nullptr)
        return;
    wxComboBox* comboBox = dynamic_cast<wxComboBox*>(event.GetEventObject());
    auto iter = mOneOfBindings.find(comboBox);
    if (iter == mOneOfBindings.end())
        return;
    const int selection = comboBox->GetSelection();
    for (size_t i = 0; i < iter->second.size(); ++i)
        WriteParam(iter->second[i], static_cast<int>(i) == selection);
}

void ILMS7002MTab::WarnIfChannelBDisabled()
{
    if ((mChannel & 1) == 0 || ReadParam(LMS7002MCSR::MIMO_SISO) == 0)
        return;
    // shown after the update, the panel is frozen until then
    CallAfter([] { wxMessageBox(_("MIMO channel B is disabled"), _("Warning")); });
}

void ILMS7002MTab::OnParameterChange(wxCommandEvent& event)
{
    if (chip == nullptr)
        return;
    wxWindow* control = dynamic_cast<wxWindow*>(event.GetEventObject());
    auto iter = mBindings.find(control);
    if (iter == mBindings.end())
    {
        lime::error("LMS7002M GUI: control (ID = "s + std::to_string(event.GetId()) + ") has no assigned parameter"s);
        return;
    }

    int value;
    if (auto checkBox = dynamic_cast<wxCheckBox*>(control))
        value = checkBox->GetValue();
    else if (auto comboBox = dynamic_cast<wxComboBox*>(control))
        value = comboBox->GetSelection();
    else if (auto radioBox = dynamic_cast<wxRadioBox*>(control))
        value = radioBox->GetSelection();
    else if (auto radioButton = dynamic_cast<wxRadioButton*>(control))
        value = radioButton->GetValue();
    else if (dynamic_cast<NumericSlider*>(control))
        value = event.GetInt(); // the slider posts its new value
    else if (auto spinCtrl = dynamic_cast<wxSpinCtrl*>(control))
        value = spinCtrl->GetValue();
    else
        return;

    const Binding& binding = iter->second;
    if (IsWide(binding.param))
        WriteWideParam(binding.param, value);
    else if (binding.mapping.toRegister)
        WriteParam(binding.param, binding.mapping.toRegister(value));
    else
    {
        if (value < 0) // nothing selected
            return;
        WriteParam(binding.param, value);
    }
    OnParameterWritten(binding.param);
}

void ILMS7002MTab::SelectChannel()
{
    chip->SetActiveChannel(mChannel == 0 ? LMS7002M::Channel::ChA : LMS7002M::Channel::ChB);
}

void ILMS7002MTab::WriteParam(LMS7002MCSR param, uint16_t value)
{
    SelectChannel();
    chip->Modify_SPI_Reg_bits(param, value);
}

uint16_t ILMS7002MTab::ReadParam(LMS7002MCSR param, bool fromChip)
{
    SelectChannel();
    return chip->Get_SPI_Reg_bits(param, fromChip);
}

uint32_t ILMS7002MTab::ReadWideParam(LMS7002MCSR param)
{
    const LMS7002MCSR_Data::CSRegister& reg = GetRegister(param);
    SelectChannel();
    const uint32_t value = static_cast<uint32_t>(chip->SPI_read(reg.address + 1, true)) << 16 | chip->SPI_read(reg.address, true);
    return (value & (~0ull >> (63 - reg.msb))) >> reg.lsb;
}

void ILMS7002MTab::WriteWideParam(LMS7002MCSR param, uint32_t value)
{
    const LMS7002MCSR_Data::CSRegister& reg = GetRegister(param);
    SelectChannel();
    chip->Modify_SPI_Reg_bits(reg.address, 15, reg.lsb, value);
    chip->Modify_SPI_Reg_bits(reg.address + 1, reg.msb - 16, 0, value >> (16 - reg.lsb));
}
