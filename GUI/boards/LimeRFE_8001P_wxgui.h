#pragma once

#include "ISOCPanel.h"
#include "limesuiteng/OpStatus.h"

#include <array>
#include <cstdint>

namespace lime {
class LimeRFE_8001P;
} // namespace lime

class wxButton;
class wxCheckBox;
class wxChoice;
class wxStaticText;

/** @brief Device tree panel of the LimeRFE-8001P board (device tree class LimeRFE_8001P::DeviceTreeClass). */
class LimeRFE_8001P_wxgui : public ISOCPanel
{
  public:
    static ISOCPanel* Create(wxWindow* parent, wxWindowID id);
    LimeRFE_8001P_wxgui(wxWindow* parent,
        wxWindowID id,
        const wxPoint& pos = wxDefaultPosition,
        const wxSize& size = wxDefaultSize,
        long style = 0);
    bool Initialize(lime::LimeRFE_8001P* board);
    bool Initialize(void* soc) override;
    void UpdateGUI() override;

  private:
    /// @brief Controls of one channel.
    struct ChannelControls {
        wxCheckBox* lnaEnable;
        wxCheckBox* pdaEnable;
        wxCheckBox* daA_EN;
        wxCheckBox* daB_EN;
        wxChoice* daA_B_CTRL;
        wxCheckBox* bypassAmp;
        wxCheckBox* disableAmp;
        wxChoice* txrx;
        wxChoice* txAttenuation;
        wxChoice* orxAttenuation;
        wxCheckBox* lms8001_RESETn;
        wxCheckBox* sc1905_RESETn;
        wxCheckBox* lms8001_SSENn;
        wxCheckBox* sc1905_SSENn;
    };

    wxWindow* CreateBoardPage(wxWindow* parent);

    // Board page
    void OnBoardControlChanged(wxCommandEvent& event);
    void OnApply(wxCommandEvent& event);
    void OnRead(wxCommandEvent& event);
    void OnReset(wxCommandEvent& event);
    void OnLoadConfig(wxCommandEvent& event);
    void OnSaveConfig(wxCommandEvent& event);
    void OnLMS8001Enable(wxCommandEvent& event);
    void OnLMS8001Disable(wxCommandEvent& event);
    void ReadBoardState();
    void SetApplied(bool applied);

    bool Check(lime::OpStatus status, const wxString& what);

    lime::LimeRFE_8001P* board;

    // Board page
    wxStaticText* lblInfo;
    std::array<ChannelControls, 2> channels;
    wxChoice* cmbActiveChannel;
    wxCheckBox* chkEXT_PLL_SSENn;
    wxCheckBox* chkSPI_2_MCU_DIR_OUT_in;
    wxButton* btnApply;
};
