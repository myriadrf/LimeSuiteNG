#pragma once

#include "limesuiteng/IRxAGC.h"

#include "m4_commands.h"

#include <functional>
#include <memory>
#include <optional>

namespace lime {

class LA9310_FW_Impl;

/// Rx AGC implemented by the LA9310 M4 firmware: peaks measured by the AXIQ, LNA and PGA gains of the LMS7002M.
class RxAGC_LA9310 : public IRxAGC
{
  public:
    /// @param isTDD Whether Rx and Tx share the frequency now, see SetTxHold(). Asked whenever the AGC is configured, the
    /// frequencies may have been set by another program.
    RxAGC_LA9310(std::shared_ptr<LA9310_FW_Impl> fw, std::function<bool()> isTDD);

    OpStatus Configure(const Config& config) override;
    OpStatus Enable(uint8_t channel, bool enable) override;
    OpStatus GetStatus(uint8_t channel, Status& status) override;

    /// @brief Turns the AGC of all channels off. Does nothing with firmware that does not have it.
    OpStatus DisableAll();

    /// @brief Whether to ignore what is received during Tx bursts, for TDD. Does nothing with firmware that does not have
    /// the AGC.
    OpStatus SetTxHold(bool hold);

    /// @brief Turns the AGC off for the lifetime of the object, e.g. for a calibration, which sets the gains itself.
    /// The AGC starts again from the gain set by the host.
    class Pause
    {
      public:
        explicit Pause(RxAGC_LA9310& agc);
        ~Pause();
        Pause(const Pause&) = delete;
        Pause& operator=(const Pause&) = delete;

      private:
        RxAGC_LA9310& agc;
        rx_agc_config_payload config{}; ///< channels 0: was not on
    };

    /// @return The firmware's request for the settings, with the AGC off.
    static rx_agc_config_payload ToPayload(const Config& config);

  private:
    /// The settings to turn the AGC on with, channels are the ones that are on now.
    OpStatus GetCurrentConfig(rx_agc_config_payload& config);
    OpStatus Send(const rx_agc_config_payload& config);

    std::shared_ptr<LA9310_FW_Impl> fw;
    std::function<bool()> mIsTDD;
    std::optional<Config> mConfig; ///< Set by Configure(), otherwise the device's or the defaults are used
};

} // namespace lime
