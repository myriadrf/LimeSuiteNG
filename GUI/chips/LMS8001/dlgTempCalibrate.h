#ifndef __LMS8dlgTempCalibrate__
#define __LMS8dlgTempCalibrate__

#include <wx/dialog.h>

class wxStaticText;
class wxTextCtrl;

namespace lime {
class LMS8001;
}

/// @brief Calibrates the LMS8001 temperature sensor offset from a sensor code read at a known temperature
class lms8_dlgTempCalibrate : public wxDialog
{
  public:
    lms8_dlgTempCalibrate(wxWindow* parent, lime::LMS8001* chip);

  protected:
    void OnCalibrate(wxCommandEvent& event);
    void OnReset(wxCommandEvent& event);
    void UpdateOffset();

    wxTextCtrl* txtCode;
    wxTextCtrl* txtTemperature;
    wxStaticText* txtOffset;

    lime::LMS8001* chip;
};

#endif // __LMS8dlgTempCalibrate__
