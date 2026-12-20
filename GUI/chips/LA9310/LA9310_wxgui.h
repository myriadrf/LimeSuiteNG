#pragma once

#include <iostream>
#include <memory>
#include <unordered_map>
#include <vector>

#include "ISOCPanel.h"

namespace lime {
class LA9310_IQStreamer;
} // namespace lime

class DCCorrectorsPanel;
class wxFlexGridSizer;
class QECPanel;
class ToneGeneratorPanel;

class LA9310_wxgui : public ISOCPanel
{
  public:
    static ISOCPanel* Create(wxWindow* parent, wxWindowID id);
    LA9310_wxgui(wxWindow* parent,
        wxWindowID id,
        const wxPoint& pos = wxDefaultPosition,
        const wxSize& size = wxDefaultSize,
        long style = 0);
    ~LA9310_wxgui();
    bool Initialize(lime::LA9310_IQStreamer* soc);
    bool Initialize(void* soc) override;
    void UpdateGUI() override;

  private:
    /// Builds a QEC panel for every VSPA channel the firmware has
    void BuildQECPanels();
    /// Reads the corrections of all QEC panels back from the device
    void ReadQEC();
    wxFlexGridSizer* qecSizer;
    std::vector<std::unique_ptr<QECPanel>> rxqecpanels;
    std::vector<std::unique_ptr<QECPanel>> txqecpanels;

    wxSpinCtrl* spinTxToneBin;
    wxCheckBox* chkTxToneGenerator;
    std::unique_ptr<ToneGeneratorPanel> txtonepanel;

    void onTxToneGeneratorClick(wxCommandEvent& event);

    wxCheckBox* chkDAC_IQ;
    wxCheckBox* chkPA_EN;
    wxCheckBox* chkRF_SW_TDD;
    wxCheckBox* chkTXRX0;
    wxCheckBox* chkTXRX1;
    wxCheckBox* chkLNA1_EN;
    void onPhytimer(wxCommandEvent& event);
    void onLoopback(wxCommandEvent& event);
    void onPPSDO(wxCommandEvent& event);

    wxCheckBox* chkAXIQLoopback;
    wxCheckBox* chkPPSDO;

    lime::LA9310_IQStreamer* iqstreamer;
    std::unordered_map<wxCheckBox*, uint16_t> timer_map;
};
