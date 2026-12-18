#ifndef __lms7002_pnlR3__
#define __lms7002_pnlR3__

#include "ILMS7002MTab.h"

/// @brief Controls of the registers added in chip mask revision 1
class lms7002_pnlR3_view : public ILMS7002MTab
{
  public:
    lms7002_pnlR3_view(wxWindow* parent,
        wxWindowID id = wxID_ANY,
        const wxPoint& pos = wxDefaultPosition,
        const wxSize& size = wxDefaultSize,
        long style = wxTAB_TRAVERSAL);
    void Initialize(lime::LMS7002M* pControl) override;
    void UpdateGUI() override;

  protected:
    /// @brief A slider of an analog DC offset, written and read through its register's strobes
    struct AnalogDCControl {
        NumericSlider* slider;
        uint16_t address;
        uint8_t magnitudeBits;
    };

    void OnRead(wxCommandEvent& event);
    void OnWriteAnalogDC(wxCommandEvent& event);
    void OnCalibrateAnalogRSSI(wxCommandEvent& event);
    int ReadAnalogDC(const AnalogDCControl& control);

    std::vector<AnalogDCControl> mAnalogDCControls;
};

#endif // __lms7002_pnlR3__
