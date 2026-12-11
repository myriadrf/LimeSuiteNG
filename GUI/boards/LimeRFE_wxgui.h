#pragma once

#include "ISOCPanel.h"
#include "boards/LimeRFE/LimeRFE.h"

#include <wx/timer.h>

#include <vector>

class wxButton;
class wxCheckBox;
class wxChoice;
class wxStaticText;
class wxTextCtrl;
class wxToggleButton;
class wxWindow;

/** @brief Device tree panel of the original LimeRFE board (device tree class LimeRFE::DeviceTreeClass). */
class LimeRFE_wxgui : public ISOCPanel
{
  public:
    static ISOCPanel* Create(wxWindow* parent, wxWindowID id);
    LimeRFE_wxgui(wxWindow* parent,
        wxWindowID id,
        const wxPoint& pos = wxDefaultPosition,
        const wxSize& size = wxDefaultSize,
        long style = 0);
    ~LimeRFE_wxgui() override;
    bool Initialize(lime::LimeRFE* board);
    bool Initialize(void* soc) override;
    void UpdateGUI() override;

  private:
    /// @brief The channel, port controls of RX or TX.
    struct PathControls {
        wxChoice* group;
        wxChoice* channel;
        wxChoice* port;
        std::vector<lime::LimeRFE::Channel> channels; ///< the channel choice's items
        std::vector<lime::LimeRFE::Port> ports; ///< the port choice's items
    };

    wxWindow* CreateConfigurationBox(wxWindow* parent);
    wxWindow* CreateModeBox(wxWindow* parent);
    wxWindow* CreatePowerMeterBox(wxWindow* parent);
    wxWindow* CreateMiscBox(wxWindow* parent);

    // Configuration
    void FillChannels(PathControls& path, lime::LimeRFE::ChannelGroup group, lime::LimeRFE::Channel select);
    void FillPorts(PathControls& path, bool tx, lime::LimeRFE::Port select);
    lime::LimeRFE::Channel SelectedChannel(const PathControls& path) const;
    lime::LimeRFE::Port SelectedPort(const PathControls& path) const;
    lime::LimeRFE::BoardState GUIToState() const;
    void StateToGUI(const lime::LimeRFE::BoardState& state);
    /// @brief Applies the dependencies between the controls and the board state to the form.
    void UpdateForm();
    void ShowMode(lime::LimeRFE::Mode mode);
    void ReadBoardState();

    void OnGroupChanged(wxCommandEvent& event);
    void OnControlChanged(wxCommandEvent& event);
    void OnConfigure(wxCommandEvent& event);
    void OnRead(wxCommandEvent& event);
    void OnReset(wxCommandEvent& event);
    void OnLoadConfig(wxCommandEvent& event);
    void OnSaveConfig(wxCommandEvent& event);

    // Mode
    void OnModeToggled(wxCommandEvent& event);

    // Power meter
    void UpdatePowerMeter();
    void OnPowerMeterRead(wxCommandEvent& event);
    void OnAutoRefresh(wxCommandEvent& event);
    void OnTimer(wxTimerEvent& event);
    void OnCalibrate(wxCommandEvent& event);
    void ShowCalibration();
    void StopAutoRefresh();

    // Fan, GPIO
    void OnFan(wxCommandEvent& event);
    void OnGPIODirection(wxCommandEvent& event);
    void OnGPIOSet(wxCommandEvent& event);
    void OnGPIOGet(wxCommandEvent& event);
    uint8_t SelectedGPIOPin() const;

    bool Check(lime::OpStatus status, const wxString& what);

    lime::LimeRFE* board;
    bool mBusy; ///< a board access is in progress, the refresh timer skips its turn
    bool mApplied; ///< mAppliedState holds the board's configuration
    lime::LimeRFE::BoardState mAppliedState;

    wxStaticText* lblInfo;

    // Configuration
    PathControls rx;
    PathControls tx;
    wxCheckBox* chkTXSameAsRX;
    wxCheckBox* chkNotch;
    wxChoice* cmbAttenuation;
    wxCheckBox* chkSWREnable;
    wxChoice* cmbSWRSource;
    wxButton* btnConfigure;

    // Mode
    wxToggleButton* tglRX;
    wxToggleButton* tglTX;
    wxStaticText* lblMode;

    // Power meter
    wxWindow* pnlPowerMeter;
    wxChoice* cmbRefreshRate;
    wxTextCtrl* txtPowerADC;
    wxTextCtrl* txtReflectionADC;
    wxTextCtrl* txtPower_dBm;
    wxTextCtrl* txtPower_W;
    wxTextCtrl* txtReturnLoss;
    wxTextCtrl* txtGamma;
    wxTextCtrl* txtSWR;
    wxTextCtrl* txtTemperature;
    wxTextCtrl* txtCalPower;
    wxTextCtrl* txtCalReturnLoss;
    wxStaticText* lblCalibration;

    // Fan, GPIO
    wxCheckBox* chkFan;
    wxChoice* cmbGPIOPin;
    wxChoice* cmbGPIODirection;
    wxCheckBox* chkGPIOValue;

    wxTimer refreshTimer;
};
