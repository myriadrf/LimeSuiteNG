#ifndef __lms7002_pnlTSP_view__
#define __lms7002_pnlTSP_view__

#include "ILMS7002MTab.h"
#include "limesuiteng/types.h"

class wxRadioButton;

/** @brief The TxTSP or RxTSP tab
    The two signal processors have mostly the same controls, the parameters of the given direction are shown.
*/
class lms7002_pnlTSP_view : public ILMS7002MTab
{
  public:
    lms7002_pnlTSP_view(wxWindow* parent, wxWindowID id, lime::TRXDir direction);
    void Initialize(lime::LMS7002M* pControl) override;
    void UpdateGUI() override;

    /// @brief The parameters that both signal processors have
    struct Parameters {
        lime::LMS7002MCSR enable;
        lime::LMS7002MCSR bypassDC;
        lime::LMS7002MCSR bypassGain;
        lime::LMS7002MCSR bypassPhase;
        lime::LMS7002MCSR bypassCMIX;
        lime::LMS7002MCSR bypassGFIR[3];
        lime::LMS7002MCSR startBIST;
        lime::LMS7002MCSR ncoMode;
        lime::LMS7002MCSR ncoSelection;
        lime::LMS7002MCSR ditherBits;
        lime::LMS7002MCSR swapTestSignalIQ;
        lime::LMS7002MCSR testSignalFrequency;
        lime::LMS7002MCSR testSignalMode;
        lime::LMS7002MCSR inputSource;
        lime::LMS7002MCSR testSignalAmplitude;
        lime::LMS7002MCSR cmixDirection;
        lime::LMS7002MCSR cmixGain;
        lime::LMS7002MCSR cmixGainR3;
        lime::LMS7002MCSR halfBandRatio;
        lime::LMS7002MCSR gfirLength[3];
        lime::LMS7002MCSR gfirClockRatio[3];
        lime::LMS7002MCSR phaseCorrector;
        lime::LMS7002MCSR gainCorrectorI;
        lime::LMS7002MCSR gainCorrectorQ;
        lime::LMS7002MCSR dcRegister;
        lime::LMS7002MCSR loadDCI;
        lime::LMS7002MCSR loadDCQ;
    };
    static const Parameters& GetParameters(lime::TRXDir direction);

  protected:
    void OnParameterWritten(lime::LMS7002MCSR param) override;
    void OnNCOSelectionChange(wxCommandEvent& event);
    void OnNCOAdditionalChange(wxCommandEvent& event);
    void OnNCOAdditionalMouseWheel(wxMouseEvent& event);
    void OnUploadNCO(wxCommandEvent& event);
    void OnCMIXGainChange(wxCommandEvent& event);
    void OnLoadDC(lime::LMS7002MCSR loadParam);
    void OnGFIRCoefficients(uint8_t gfirIndex);
    void OnSetLPF(wxCommandEvent& event);
    void OnReadBIST(wxCommandEvent& event);
    void OnReadRSSI(wxCommandEvent& event);
    void UpdateNCOInputs();
    void UpdateNCOAngles();
    void UpdatePhaseAngle();
    /// @brief Captures a value of the RxTSP, returns the two capture registers
    uint32_t CaptureRx(uint16_t captureSelection);

    const lime::TRXDir direction;
    const Parameters& params;

    std::vector<wxRadioButton*> ncoSelections;
    std::vector<wxTextCtrl*> ncoInputs;
    std::vector<wxStaticText*> ncoAngles;
    wxRadioBox* rgrNCOMode;
    wxStaticText* lblNCOColumn1;
    wxStaticText* lblNCOColumn2;
    wxStaticText* lblNCOAdditional;
    wxTextCtrl* txtNCOAdditional;
    wxStaticText* lblRefClk;
    wxStaticText* lblSampleRate;
    wxStaticText* lblPhaseAlpha;
    wxComboBox* cmbCMIXGain;
    wxTextCtrl* txtDCRegister;
    wxTextCtrl* txtLPFBandwidth;

    // BIST results
    wxStaticText* lblBISTStateI;
    wxStaticText* lblBISTStateQ;
    wxStaticText* lblBISTSignatureI;
    wxStaticText* lblBISTSignatureQ;

    // Rx only
    wxCheckBox* chkCAPSEL_ADC;
    wxStaticText* lblADCI;
    wxStaticText* lblADCQ;
    wxStaticText* lblRSSI;
};

#endif // __lms7002_pnlTSP_view__
