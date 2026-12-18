#ifndef __lms8001_pnlChannel_view__
#define __lms8001_pnlChannel_view__

#include "ILMS8001Tab.h"

class lms8001_pnlChannel_view : public ILMS8001Tab
{
  public:
    lms8001_pnlChannel_view(wxWindow* parent,
        wxWindowID id = wxID_ANY,
        const wxPoint& pos = wxDefaultPosition,
        const wxSize& size = wxDefaultSize,
        long style = wxTAB_TRAVERSAL);

  protected:
    static constexpr int PROGRAM_COUNT = 4;

    /// @brief Adds the page of a channel program, or of the readback when program is PROGRAM_COUNT
    void AddProgramPage(wxNotebook* notebook, int program);
    void OnPowerAmplifierChange(wxCommandEvent& event);

    struct PowerAmplifierControls {
        wxCheckBox* powerDown;
        wxCheckBox* bypass;
    };
    PowerAmplifierControls mPowerAmplifier[PROGRAM_COUNT];
};

#endif // __lms8001_pnlChannel_view__
