/* -*- c++ -*- */
/*
 * Copyright 2024 Lime Microsystems Lts <info@limemicro.com>.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#ifndef INCLUDED_LIMESUITENG_SDRDEVICE_SINK_IMPL_H
#define INCLUDED_LIMESUITENG_SDRDEVICE_SINK_IMPL_H

#include <gnuradio/limesuiteng/sdrdevice_sink.h>

#include <memory>

#include "sdrdevice_block_base.h"

namespace gr {
namespace limesuiteng {

class sdrdevice_manager;
struct sdrdevice_context;

class sdrdevice_sink_impl : public sdrdevice_sink, public sdrdevice_block_base
{
public:
    sdrdevice_sink_impl(const std::string& alias,
                        const std::string& deviceHandleHint,
                        uint32_t chipIndex,
                        const std::vector<int>& channelIndexes,
                        const std::string& dataFormat,
                        const std::string& linkFormat,
                        double sampleRate,
                        int rf_oversampling);
    virtual ~sdrdevice_sink_impl();

    bool start() override;
    bool stop() override;

    int work(int noutput_items,
             gr_vector_const_void_star& input_items,
             gr_vector_void_star& output_items) override;

    void set_config_file(const std::string& file_path) override;
    double set_lo_frequency(double frequencyHz) override;
    double set_lpf_bandwidth(double bandwidthHz) override;
    double set_gfir_bandwidth(double bandwidthHz) override;
    bool set_antenna(const std::string& antenna_name) override;
    double set_gain_generic(double gain_dB) override;
    double set_nco_frequency(double frequency_offset_Hz) override;
    void set_calibration_enable(int flags) override;

private:
    double streamSampleRate;
    /// True if the current burst was started at a tx_time timestamp, all following
    /// chunks of the burst are then scheduled contiguously after it.
    bool timedBurst;
    /// Timestamp (in samples) of the next sample within a timed burst.
    uint64_t nextTimestamp;
    bool firstWork;
};

} // namespace limesuiteng
} // namespace gr

#endif /* INCLUDED_LIMESUITENG_SDRDEVICE_SINK_IMPL_H */
