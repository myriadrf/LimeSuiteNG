#pragma once

#include <wx/panel.h>
#include <wx/arrstr.h>
#include <wx/radiobox.h>
#include <cstdint>
#include <initializer_list>
#include <map>
#include <string>
#include <vector>

#include "commonWxForwardDeclarations.h"
#include "chips/LMS8001/LMS8001_parameters.h"

class wxNotebook;
class wxSizer;

namespace lime {
class LMS8001;
} // namespace lime

/** @brief Base of the LMS8001 panel tabs.
    The tab's controls are bound to chip parameters with the Add... builders:
    changing a control writes its parameter, UpdateGUI() reads all of them back from the chip.
*/
class ILMS8001Tab : public wxPanel
{
  public:
    ILMS8001Tab(wxWindow* parent,
        wxWindowID id = wxID_ANY,
        const wxPoint& pos = wxDefaultPosition,
        const wxSize& size = wxDefaultSize,
        long style = wxTAB_TRAVERSAL);
    virtual void Initialize(lime::LMS8001* pControl);
    virtual void UpdateGUI();
    void SetChannel(uint8_t channel) { mChannel = channel; }
    /// @brief Whether the tab shows the registers of the selected channel
    bool IsChannelSpecific() const { return mChannelSpecific; }

  protected:
    /// @brief The controls of a select multiplexer: a notebook page per select bit, and the internal select bits
    struct MuxControls {
        wxNotebook* notebook;
        std::vector<wxCheckBox*> internalBits;
    };

    /// @brief Returns the parameter with the given name, throws when there is none
    static const lime::LMS8Parameter& Param(const std::string& name);
    static wxArrayString MakeChoices(std::initializer_list<const char*> items);

    // The builders create a control on the parent, add it to the sizer and bind it to the parameter.
    // A non-empty label is added as text in front of the control.
    wxCheckBox* AddCheckBox(wxWindow* parent, wxSizer* sizer, const lime::LMS8Parameter& param, const wxString& label);
    wxComboBox* AddComboBox(wxWindow* parent,
        wxSizer* sizer,
        const lime::LMS8Parameter& param,
        const wxArrayString& choices,
        const wxString& label = wxEmptyString);
    wxSpinCtrl* AddSpinCtrl(
        wxWindow* parent, wxSizer* sizer, const lime::LMS8Parameter& param, const wxString& label = wxEmptyString);
    wxRadioBox* AddRadioBox(wxWindow* parent,
        wxSizer* sizer,
        const lime::LMS8Parameter& param,
        const wxString& title,
        const wxArrayString& choices,
        int majorDimension = 1,
        long style = wxRA_SPECIFY_COLS);
    /// @brief Adds text that shows the parameter's value
    wxStaticText* AddValueText(wxWindow* parent, wxSizer* sizer, const lime::LMS8Parameter& param, const wxString& label);
    static void AddLabel(wxWindow* parent, wxSizer* sizer, const wxString& text, int flags = wxALL, int border = 2);

    /** @brief Adds the controls of a select multiplexer
        @param prefix Parameter name prefix, e.g. "CHx_PD" for CHx_PD_SEL<bit>_*, CHx_PD_INT_SEL<bit>
    */
    MuxControls AddMuxControl(wxWindow* parent, wxSizer* sizer, const wxString& title, const std::string& prefix, int bitCount);

    /// @brief Sets the parameter descriptions as the tooltips of the bound controls, call when all controls are added
    void UpdateTooltips();

    void OnParameterChange(wxCommandEvent& event);
    /// @brief Called after a control has written its parameter to the chip
    virtual void OnParameterWritten(const lime::LMS8Parameter& param) {}

    void WriteParam(const lime::LMS8Parameter& param, uint16_t value);
    uint16_t ReadParam(const lime::LMS8Parameter& param);

    lime::LMS8001* chip;
    std::map<wxWindow*, lime::LMS8Parameter> mControlParameters;
    uint8_t mChannel;
    uint8_t mProfile;
    bool mChannelSpecific;

  private:
    void BindParameter(wxWindow* control, const lime::LMS8Parameter& param);
};
