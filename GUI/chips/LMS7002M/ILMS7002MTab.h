#pragma once

#include <wx/panel.h>
#include <wx/arrstr.h>
#include <wx/radiobox.h>
#include <cstdint>
#include <functional>
#include <initializer_list>
#include <map>
#include <vector>

#include "commonWxForwardDeclarations.h"
#include "limesuiteng/LMS7002MCSR.h"

class wxSizer;

namespace lime {
class LMS7002M;
}

/** @brief Base of the LMS7002M panel tabs.
    The tab's controls are bound to chip parameters with the Add... builders or BindParameter():
    changing a control writes its parameter, UpdateGUI() reads all of them back from the chip.
*/
class ILMS7002MTab : public wxPanel
{
  public:
    ILMS7002MTab(wxWindow* parent,
        wxWindowID id = wxID_ANY,
        const wxPoint& pos = wxDefaultPosition,
        const wxSize& size = wxDefaultSize,
        long style = wxTAB_TRAVERSAL);
    virtual void Initialize(lime::LMS7002M* pControl);
    virtual void UpdateGUI();
    void SetChannel(uint8_t channel) { mChannel = channel; }

  protected:
    /// @brief Conversion between a parameter's register value and the value its control shows
    struct ValueMapping {
        std::function<int(uint16_t)> toControl;
        std::function<uint16_t(int)> toRegister;
    };
    /// @brief The control's selection index i stands for the register value registerValues[i]
    static ValueMapping ValueList(const std::vector<uint16_t>& registerValues);
    /// @brief The register holds a sign bit above magnitudeBits of magnitude
    static ValueMapping SignMagnitude(uint8_t magnitudeBits);
    /// @brief The register holds a two's complement number of the given width
    static ValueMapping TwosComplement(uint8_t bits);

    static wxArrayString MakeChoices(std::initializer_list<const char*> items);
    /// @brief Choices labeled by the given function for the indexes 0 to count-1
    static wxArrayString MakeChoices(int count, const std::function<wxString(int)>& label);
    /// @brief Choices with the numbers first to first+count-1
    static wxArrayString NumberChoices(int count, int first = 0);
    /// @brief Choices with the numbers of all values of the parameter
    static wxArrayString NumberChoices(lime::LMS7002MCSR param);

    // Gain choices shared by the tabs, with their register values
    static wxArrayString LnaGainChoices();
    static ValueMapping LnaGainValues();
    static wxArrayString TiaGainChoices();
    static ValueMapping TiaGainValues();
    static wxArrayString PgaGainChoices();

    // The builders create a control on the parent, add it to the sizer and bind it to the parameter.
    // A non-empty label is added as text in front of the control.
    wxCheckBox* AddCheckBox(wxWindow* parent, wxSizer* sizer, lime::LMS7002MCSR param, const wxString& label);
    wxComboBox* AddComboBox(wxWindow* parent,
        wxSizer* sizer,
        lime::LMS7002MCSR param,
        const wxArrayString& choices,
        const wxString& label = wxEmptyString,
        const ValueMapping& mapping = {});
    /// @brief Adds a slider covering all values of the parameter
    NumericSlider* AddSlider(wxWindow* parent, wxSizer* sizer, lime::LMS7002MCSR param, const wxString& label = wxEmptyString);
    NumericSlider* AddSlider(wxWindow* parent,
        wxSizer* sizer,
        lime::LMS7002MCSR param,
        const wxString& label,
        int minValue,
        int maxValue,
        const ValueMapping& mapping = {});
    /// @brief Adds a spin control covering all values of the parameter
    wxSpinCtrl* AddSpinCtrl(wxWindow* parent, wxSizer* sizer, lime::LMS7002MCSR param, const wxString& label = wxEmptyString);
    /** @brief Adds a combo box that selects which one of the parameters is set
        Choice i sets params[i] and clears the others, the last choice clears all of them.
    */
    wxComboBox* AddOneOfComboBox(wxWindow* parent,
        wxSizer* sizer,
        const std::vector<lime::LMS7002MCSR>& params,
        const wxArrayString& choices,
        const wxString& label);
    wxRadioBox* AddRadioBox(wxWindow* parent,
        wxSizer* sizer,
        lime::LMS7002MCSR param,
        const wxString& title,
        const wxArrayString& choices,
        int majorDimension = 1,
        long style = wxRA_SPECIFY_COLS,
        const ValueMapping& mapping = {});
    /// @brief Adds text that shows the parameter's value
    wxStaticText* AddValueText(wxWindow* parent, wxSizer* sizer, lime::LMS7002MCSR param, const wxString& label);
    static wxStaticText* AddLabel(wxWindow* parent, wxSizer* sizer, const wxString& text);
    /// @brief The frequency in MHz with mHz resolution, finer than the PLL steps
    static wxString FormatMHz(double frequency_Hz);
    /// @brief Adds a button calling the handler when clicked
    template<class Tab>
    wxButton* AddButton(wxWindow* parent, wxSizer* sizer, const wxString& label, void (Tab::*handler)(wxCommandEvent&));

    /// @brief Binds a control created by the tab to the parameter, the control's changes are then written to it
    void BindParameter(wxWindow* control, lime::LMS7002MCSR param, const ValueMapping& mapping = {});

    /// @brief Sets the parameter descriptions as the tooltips of the bound controls, call when all controls are added
    void UpdateTooltips();

    /// @brief Shows a warning when the tab shows channel B and MIMO is disabled
    void WarnIfChannelBDisabled();

    void OnParameterChange(wxCommandEvent& event);
    /// @brief Called after a control has written its parameter to the chip
    virtual void OnParameterWritten(lime::LMS7002MCSR param) {}

    void WriteParam(lime::LMS7002MCSR param, uint16_t value);
    /// @brief Reads the parameter of the tab's channel, by default from the register cache
    uint16_t ReadParam(lime::LMS7002MCSR param, bool fromChip = false);
    /// @brief Reads a parameter that spans two registers (msb above 15) from the chip
    uint32_t ReadWideParam(lime::LMS7002MCSR param);
    /// @brief Writes a parameter that spans two registers (msb above 15)
    void WriteWideParam(lime::LMS7002MCSR param, uint32_t value);
    void SelectChannel();

    lime::LMS7002M* chip;
    uint8_t mChannel;
    /// Controls of the gains that TRX_GAIN_SRC replaces by the _R3 gain parameters, UpdateGUI() disables them then
    std::vector<wxWindow*> mDirectGainControls;
    /// Controls of parameters that exist from chip mask revision 1 on, Initialize() disables them in older chips
    std::vector<wxWindow*> mMaskRevision1Controls;

  private:
    struct Binding {
        lime::LMS7002MCSR param;
        ValueMapping mapping;
    };

    void OnOneOfChange(wxCommandEvent& event);
    static bool IsWide(lime::LMS7002MCSR param);
    int ReadControlValue(const Binding& binding);

    std::map<wxWindow*, Binding> mBindings;
    std::map<wxComboBox*, std::vector<lime::LMS7002MCSR>> mOneOfBindings;
};

#include <wx/button.h>
#include <wx/sizer.h>

template<class Tab>
wxButton* ILMS7002MTab::AddButton(wxWindow* parent, wxSizer* sizer, const wxString& label, void (Tab::*handler)(wxCommandEvent&))
{
    wxButton* button = new wxButton(parent, wxID_ANY, label);
    sizer->Add(button, 0, wxALL, 1);
    button->Bind(wxEVT_BUTTON, handler, static_cast<Tab*>(this));
    return button;
}
