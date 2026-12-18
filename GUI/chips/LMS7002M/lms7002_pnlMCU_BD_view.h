#ifndef __lms7002_pnlMCU_BD_view__
#define __lms7002_pnlMCU_BD_view__

#include <functional>
#include <thread>

#include "ILMS7002MTab.h"

class wxGauge;
class wxThreadEvent;

namespace lime {
class MCU_BD;
}

/// @brief Programming, testing and debugging of the chip's MCU
class lms7002_pnlMCU_BD_view : public ILMS7002MTab
{
  public:
    lms7002_pnlMCU_BD_view(wxWindow* parent, wxWindowID id);
    ~lms7002_pnlMCU_BD_view();
    void Initialize(lime::LMS7002M* pControl) override;

  protected:
    void OnLoadHex(wxCommandEvent& event);
    void OnResetClick(wxCommandEvent& event);
    void OnStartProgramming(wxCommandEvent& event);
    void OnRunTest(wxCommandEvent& event);
    void OnRunProductionTest(wxCommandEvent& event);
    void OnDebugModeClick(wxCommandEvent& event);
    void OnRunInstructions(wxCommandEvent& event);
    void OnResetPC(wxCommandEvent& event);
    void OnViewSFRs(wxCommandEvent& event);
    void OnViewIRAM(wxCommandEvent& event);
    void OnEraseIRAM(wxCommandEvent& event);
    void OnClockDividerSelect(wxCommandEvent& event);
    void OnRegisterReadWrite(wxCommandEvent& event);
    void OnWorkerEvent(wxThreadEvent& event);

    /// @brief Runs the work in a thread, the tab is disabled until it finishes and onFinished gets its result
    void StartWorker(std::function<int()> work, std::function<void(int result)> onFinished);
    void EnableDebugControls(bool enable);

    lime::MCU_BD* mcu;
    std::thread mWorkerThread;
    bool mWorkerRunning;
    std::function<void(int result)> mOnWorkerFinished;

    // MCU mode bits of the programming mode
    int mMode0;
    int mMode1;
    bool mDebugMode;

    wxCheckBox* chkReset;
    wxRadioBox* rgrProgrammingMode;
    wxButton* btnStartProgramming;
    wxTextCtrl* txtTestNumber;
    wxCheckBox* chkDebugMode;
    std::vector<wxWindow*> mDebugControls;
    wxTextCtrl* txtInstructionCount;
    wxStaticText* lblPCValue;
    wxChoice* cmbClockDivider;
    wxChoice* cmbRegisterAddress;
    wxRadioButton* rbRegisterWrite;
    wxTextCtrl* txtRegisterValue;
    wxStaticText* lblReadResult;
    wxGauge* progressBar;
    wxStaticText* lblProgramCodeFile;
    wxStaticText* lblTestResultsFile;
};

#endif // __lms7002_pnlMCU_BD_view__
