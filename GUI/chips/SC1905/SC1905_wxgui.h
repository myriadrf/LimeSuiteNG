#pragma once

#include "ISOCPanel.h"
#include "limesuiteng/OpStatus.h"

#include <wx/timer.h>

namespace lime {
class SC1905;
} // namespace lime

class wxChoice;
class wxTextCtrl;

/** @brief Device tree panel of the SC1905 RFPAL (device tree class SC1905::DeviceTreeClass). */
class SC1905_wxgui : public ISOCPanel
{
  public:
    static ISOCPanel* Create(wxWindow* parent, wxWindowID id);
    SC1905_wxgui(wxWindow* parent,
        wxWindowID id,
        const wxPoint& pos = wxDefaultPosition,
        const wxSize& size = wxDefaultSize,
        long style = 0);
    ~SC1905_wxgui() override;
    bool Initialize(lime::SC1905* chip);
    bool Initialize(void* soc) override;
    void UpdateGUI() override;

  private:
    void Update(bool full);
    void OnRefresh(wxCommandEvent& event);
    void OnAutoRefresh(wxCommandEvent& event);
    void OnTimer(wxTimerEvent& event);
    void OnReset(wxCommandEvent& event);
    void OnFrequencyRangeChanged(wxCommandEvent& event);
    void OnApplyFrequency(wxCommandEvent& event);
    void OnDutyCycleFeedback(wxCommandEvent& event);
    void OnAdaptationState(wxCommandEvent& event);
    void OnCorrectionEnable(wxCommandEvent& event);
    void OnClearWarnings(wxCommandEvent& event);
    void OnGuardBand(wxCommandEvent& event);
    void OnCalibrateRFIN(wxCommandEvent& event);
    void OnCalibrateRFFB(wxCommandEvent& event);
    void OnSetOffsets(wxCommandEvent& event);
    void OnSetMaxPowerA(wxCommandEvent& event);
    void OnSetMaxPowerB(wxCommandEvent& event);
    void OnClearMaxPower(wxCommandEvent& event);
    void OnEEPROMRead(wxCommandEvent& event);
    void OnEEPROMWrite(wxCommandEvent& event);
    void SetMaxPower(bool frequencyB);
    void Calibrate(bool rfin);
    bool Write(uint16_t address, uint8_t value, bool eeprom = false);
    void StopAutoRefresh();

    bool Check(lime::OpStatus status, const wxString& what);

    lime::SC1905* chip;
    bool mBusy; ///< a chip access is in progress, the refresh timer skips its turn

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
