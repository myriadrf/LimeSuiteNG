#pragma once

#include <vector>

#include "ISOCPanel.h"

namespace lime {
class SDRDevice;
} // namespace lime

class NCOPanel;
class wxBoxSizer;
class wxShowEvent;
class wxStaticText;

/** @brief Device tree panel of the NCOs in the VSPA firmware, which shift the spectrum of the Rx and Tx streams.

    The device tree class is "VSPA_NCO", the module is the lime::SDRDevice.
*/
class VSPA_NCO_wxgui : public ISOCPanel
{
  public:
    static ISOCPanel* Create(wxWindow* parent, wxWindowID id);
    VSPA_NCO_wxgui(wxWindow* parent,
        wxWindowID id,
        const wxPoint& pos = wxDefaultPosition,
        const wxSize& size = wxDefaultSize,
        long style = 0);
    bool Initialize(lime::SDRDevice* device);
    bool Initialize(void* soc) override;
    /// @brief Reads the NCOs back from the device, and finds out again which ones the loaded firmware has.
    void UpdateGUI() override;

  private:
    void OnShow(wxShowEvent& event);

    lime::SDRDevice* device;
    wxStaticText* lblUnavailable;
    wxBoxSizer* ncoSizer;
    std::vector<NCOPanel*> panels;
};
