#ifndef __lms8001_pnlConfig_view__
#define __lms8001_pnlConfig_view__

#include "ILMS8001Tab.h"

class lms8001_pnlConfig_view : public ILMS8001Tab
{
  public:
    lms8001_pnlConfig_view(wxWindow* parent,
        wxWindowID id = wxID_ANY,
        const wxPoint& pos = wxDefaultPosition,
        const wxSize& size = wxDefaultSize,
        long style = wxTAB_TRAVERSAL);

    void UpdateGUI() override;

  protected:
    void OnMeasureTemperature(wxCommandEvent& event);
    void OnCalibrateTemperature(wxCommandEvent& event);
    void UpdateTemperature();

    wxStaticText* txtTemperatureCode;
    wxStaticText* txtTemperature;
};

#endif // __lms8001_pnlConfig_view__
