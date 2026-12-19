#ifndef __lms7002_pnlLDO_view__
#define __lms7002_pnlLDO_view__

#include <map>

#include "ILMS7002MTab.h"

class lms7002_pnlLDO_view : public ILMS7002MTab
{
  public:
    lms7002_pnlLDO_view(wxWindow* parent,
        wxWindowID id = wxID_ANY,
        const wxPoint& pos = wxDefaultPosition,
        const wxSize& size = wxDefaultSize,
        long style = wxTAB_TRAVERSAL);
    void UpdateGUI() override;

  protected:
    void OnParameterWritten(lime::LMS7002MCSR param) override;

  private:
    void UpdateVoltageText(lime::LMS7002MCSR param, wxStaticText* text);

    /// The texts showing the output voltages of the LDOs' RDIV parameters
    std::map<lime::LMS7002MCSR, wxStaticText*> mVoltageTexts;
};

#endif // __lms7002_pnlLDO_view__
