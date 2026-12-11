#pragma once

#include "ISOCPanel.h"
#include "limesuiteng/OpStatus.h"

#include <wx/timer.h>

#include <array>
#include <cstdint>

namespace lime {
class LimeRFE_8001P;
} // namespace lime

class wxButton;
class wxCheckBox;
class wxChoice;
class wxStaticText;
class wxTextCtrl;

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
    ~LimeRFE_8001P_wxgui() override;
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
    wxWindow* CreateSC1905Page(wxWindow* parent);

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

    // SC1905 page
    bool SelectSC1905Channel();
    void UpdateSC1905(bool full);
    void OnSC1905Refresh(wxCommandEvent& event);
    void OnSC1905AutoRefresh(wxCommandEvent& event);
    void OnTimer(wxTimerEvent& event);
    void OnSC1905Reset(wxCommandEvent& event);
    void OnSC1905FrequencyRangeChanged(wxCommandEvent& event);
    void OnSC1905ApplyFrequency(wxCommandEvent& event);
    void OnSC1905DutyCycleFeedback(wxCommandEvent& event);
    void OnSC1905AdaptationState(wxCommandEvent& event);
    void OnSC1905CorrectionEnable(wxCommandEvent& event);
    void OnSC1905ClearWarnings(wxCommandEvent& event);
    void OnSC1905GuardBand(wxCommandEvent& event);
    void OnSC1905CalibrateRFIN(wxCommandEvent& event);
    void OnSC1905CalibrateRFFB(wxCommandEvent& event);
    void OnSC1905SetOffsets(wxCommandEvent& event);
    void OnSC1905SetMaxPowerA(wxCommandEvent& event);
    void OnSC1905SetMaxPowerB(wxCommandEvent& event);
    void OnSC1905ClearMaxPower(wxCommandEvent& event);
    void OnSC1905EEPROMRead(wxCommandEvent& event);
    void OnSC1905EEPROMWrite(wxCommandEvent& event);
    void SC1905SetMaxPower(bool frequencyB);
    bool SC1905WriteOffset(uint16_t eepromAddress, double offset_dB);
    bool SC1905Write(uint16_t address, uint8_t value, bool eeprom = false);

    bool Check(lime::OpStatus status, const wxString& what);

    lime::LimeRFE_8001P* board;
    bool mBusy; ///< a board access is in progress, the refresh timer skips its turn

    // Board page
    wxStaticText* lblInfo;
    std::array<ChannelControls, 2> channels;
    wxChoice* cmbActiveChannel;
    wxCheckBox* chkEXT_PLL_SSENn;
    wxCheckBox* chkSPI_2_MCU_DIR_OUT_in;
    wxButton* btnApply;

    // SC1905 page
    wxChoice* cmbSC1905Channel;
    wxChoice* cmbRefreshRate;
    wxTextCtrl* txtProduct;
    wxTextCtrl* txtFirmware;
    wxTextCtrl* txtFrequencyRange;
    wxTextCtrl* txtOperationMode;
    wxTextCtrl* txtMinFrequency;
    wxTextCtrl* txtMaxFrequency;
    wxTextCtrl* txtDutyCycleFeedback;
    wxTextCtrl* txtStatus;
    wxTextCtrl* txtCenterFrequency;
    wxTextCtrl* txtBandwidth;
    wxTextCtrl* txtErrorCode;
    wxTextCtrl* txtWarningCode;
    wxTextCtrl* txtRFIN_AGC;
    wxTextCtrl* txtRFFB_AGC;
    wxTextCtrl* txtRFIN_PMU;
    wxTextCtrl* txtRFIN_Offset;
    wxTextCtrl* txtRFIN_Power;
    wxTextCtrl* txtRFFB_PMU;
    wxTextCtrl* txtRFFB_Offset;
    wxTextCtrl* txtRFFB_Power;
    wxChoice* cmbFrequencyRange;
    wxTextCtrl* txtSetMinFrequency;
    wxTextCtrl* txtSetMaxFrequency;
    wxChoice* cmbDutyCycleFeedback;
    wxChoice* cmbAdaptationState;
    wxChoice* cmbCorrectionEnable;
    wxChoice* cmbGuardBand;
    wxTextCtrl* txtCalibrateRFIN;
    wxTextCtrl* txtCalibrateRFFB;
    wxTextCtrl* txtEEPROMAddress;
    wxChoice* cmbEEPROMType;
    wxTextCtrl* txtEEPROMValue;

    wxTimer refreshTimer;
};
