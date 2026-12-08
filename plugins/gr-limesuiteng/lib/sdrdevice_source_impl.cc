/* -*- c++ -*- */
/*
 * Copyright 2024 Lime Microsystems Lts <info@limemicro.com>.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "sdrdevice_source_impl.h"
#include <gnuradio/io_signature.h>

#include "sdrdevice_manager.h"

#include <chrono>
#include <cmath>
#include <limits>
#include <sstream>
#include <thread>

#include "limesuiteng/Logger.h"
#include "limesuiteng/RFSOCDescriptor.h"
#include "limesuiteng/RFStream.h"
#include "limesuiteng/SDRConfig.h"
#include "limesuiteng/SDRDescriptor.h"
#include "limesuiteng/SDRDevice.h"
#include "limesuiteng/StreamConfig.h"
#include "limesuiteng/StreamMeta.h"
#include "limesuiteng/complex.h"

#include <pmt/pmt.h>

using namespace lime;

namespace {
const pmt::pmt_t RX_TIME_KEY = pmt::string_to_symbol("rx_time");
const pmt::pmt_t RX_RATE_KEY = pmt::string_to_symbol("rx_rate");
const pmt::pmt_t RX_FREQ_KEY = pmt::string_to_symbol("rx_freq");
} // namespace

static int GetDataFormatTypeSize(const std::string& formatname)
{
    if (formatname == "complex16_t")
        return sizeof(lime::complex16_t);
    else if (formatname == "complex32f_t")
        return sizeof(lime::complex32f_t);
    else
        return sizeof(lime::complex32f_t);
}

namespace gr {
namespace limesuiteng {

sdrdevice_source::sptr sdrdevice_source::make(const std::string& alias,
                                              const std::string& deviceHandleHint,
                                              uint32_t chipIndex,
                                              const std::vector<int>& channelIndexes,
                                              const std::string& dataFormat,
                                              const std::string& linkFormat,
                                              double sampleRate,
                                              int rf_oversampling)
{
    return gnuradio::make_block_sptr<sdrdevice_source_impl>(alias,
                                                            deviceHandleHint,
                                                            chipIndex,
                                                            channelIndexes,
                                                            dataFormat,
                                                            linkFormat,
                                                            sampleRate,
                                                            rf_oversampling);
}

sdrdevice_source_impl::sdrdevice_source_impl(const std::string& alias,
                                             const std::string& deviceHandleHint,
                                             uint32_t chipIndex,
                                             const std::vector<int>& channelIndexes,
                                             const std::string& dataFormat,
                                             const std::string& linkFormat,
                                             double sampleRate,
                                             int rf_oversampling)
    : gr::sync_block(
          (alias.empty() ? fmt::format("sdrdevice_source[{:s}]", deviceHandleHint.c_str())
                         : alias),
          gr::io_signature::make(0, 0, 0),
          // work() fills one buffer per configured channel, so the flowgraph has to
          // connect exactly that many. Accepting fewer indexed output_items past its end
          gr::io_signature::make(channelIndexes.size() /* min outputs */,
                                 channelIndexes.size() /*max outputs */,
                                 GetDataFormatTypeSize(dataFormat))),
      sdrdevice_block_base(TRXDir::Rx,
                           alias,
                           deviceHandleHint,
                           chipIndex,
                           channelIndexes,
                           dataFormat,
                           linkFormat,
                           sampleRate,
                           rf_oversampling,
                           d_logger,
                           d_debug_logger),
      streamSampleRate(sampleRate),
      expectedTimestamp(0),
      needTimeTag(true)
{
}

sdrdevice_source_impl::~sdrdevice_source_impl()
{
    GR_LOG_DEBUG(d_debug_logger, __func__);
}

bool sdrdevice_source_impl::start()
{
    needTimeTag = true;
    return sdrdevice_block_base::start();
}

bool sdrdevice_source_impl::stop() { return sdrdevice_block_base::stop(); }

int sdrdevice_source_impl::work(int noutput_items,
                                gr_vector_const_void_star& input_items,
                                gr_vector_void_star& output_items)
{
    if (!canWork) {
        GR_LOG_DEBUG(d_debug_logger, "WORK_DONE");
        return gr::block::work_return_t::WORK_DONE;
    }

    assert(devContext);
    assert(devContext->stream);

    // start actual data streaming only when work starts, stream is shared by Rx/Tx
    // so start should be done once from either of them.
    if (!devContext->streamIsActive.exchange(true)) {
        StartRFStreaming();
    }

    if (needTimeTag)
        streamSampleRate = GetStreamSampleRate();

    StreamRxMeta meta{};
    int samplesRead;
    const size_t chCount = devContext->streamCfg.channels.at(direction).size();

    if (devContext->streamCfg.format == lime::DataFormat::I16) {
        lime::complex16_t* samples[8];
        for (size_t i = 0; i < chCount; ++i)
            samples[i] = static_cast<lime::complex16_t*>(output_items[i]);
        samplesRead = devContext->stream->Receive(&samples[0], noutput_items, &meta);
    } else {
        lime::complex32f_t* samples[8];
        for (size_t i = 0; i < chCount; ++i)
            samples[i] = static_cast<lime::complex32f_t*>(output_items[i]);
        samplesRead = devContext->stream->Receive(&samples[0], noutput_items, &meta);
    }

    if (samplesRead != noutput_items)
        GR_LOG_WARN(d_logger,
                    fmt::format("StreamRx {:d}/{:d}", samplesRead, noutput_items));

    if (samplesRead > 0 && meta.hasTimestamp) {
        const uint64_t timestamp = meta.timestamp.GetTicks();
        const bool discontinuity = !needTimeTag && timestamp != expectedTimestamp;
        if (discontinuity)
            GR_LOG_DEBUG(
                d_debug_logger,
                fmt::format("Rx timestamp discontinuity: expected {:d}, got {:d}",
                            expectedTimestamp,
                            timestamp));

        if (needTimeTag || discontinuity || loFrequencyChanged.exchange(false))
            AddTimeTags(meta.timestamp);

        needTimeTag = false;
        expectedTimestamp = timestamp + samplesRead;
    }

    return samplesRead;
}

void sdrdevice_source_impl::AddTimeTags(const lime::Timespec& timestamp)
{
    // Timespec fractional part is not guaranteed to be normalized, so split it here
    // into whole and fractional seconds, as expected by the rx_time tag convention.
    const double frac = timestamp.GetFracSeconds();
    const double fracWhole = std::floor(frac);
    const int64_t seconds = timestamp.GetSeconds() + static_cast<int64_t>(fracWhole);
    const uint64_t fullSeconds = static_cast<uint64_t>(std::max<int64_t>(0, seconds));
    const double fracSeconds = frac - fracWhole;

    const pmt::pmt_t timeValue =
        pmt::make_tuple(pmt::from_uint64(fullSeconds), pmt::from_double(fracSeconds));
    const pmt::pmt_t rateValue = pmt::from_double(streamSampleRate);
    const pmt::pmt_t freqValue = pmt::from_double(loFrequency.load());

    const size_t chCount = devContext->streamCfg.channels.at(direction).size();
    for (size_t i = 0; i < chCount; ++i) {
        const uint64_t offset = nitems_written(i);
        add_item_tag(i, offset, RX_TIME_KEY, timeValue, alias_pmt());
        add_item_tag(i, offset, RX_RATE_KEY, rateValue, alias_pmt());
        add_item_tag(i, offset, RX_FREQ_KEY, freqValue, alias_pmt());
    }
}

void sdrdevice_source_impl::set_config_file(const std::string& file_path)
{
    sdrdevice_block_base::set_config_file(file_path);
}

double sdrdevice_source_impl::set_lo_frequency(double frequencyHz)
{
    return sdrdevice_block_base::set_lo_frequency(frequencyHz);
}

double sdrdevice_source_impl::set_lpf_bandwidth(double bandwidthHz)
{
    return sdrdevice_block_base::set_lpf_bandwidth(bandwidthHz);
}

double sdrdevice_source_impl::set_gfir_bandwidth(double bandwidthHz)
{
    return sdrdevice_block_base::set_gfir_bandwidth(bandwidthHz);
}

bool sdrdevice_source_impl::set_antenna(const std::string& antenna_name)
{
    return sdrdevice_block_base::set_antenna(antenna_name);
}

double sdrdevice_source_impl::set_gain_generic(double gain_dB)
{
    return sdrdevice_block_base::set_gain_generic(gain_dB);
}

double sdrdevice_source_impl::set_gain(int type, double gain_value)
{
    return sdrdevice_block_base::set_gain(static_cast<lime::eGainTypes>(type),
                                          gain_value);
}

double sdrdevice_source_impl::set_nco_frequency(double frequency_offset_Hz)
{
    return sdrdevice_block_base::set_nco_frequency(frequency_offset_Hz);
}

void sdrdevice_source_impl::set_calibration_enable(int flags)
{
    sdrdevice_block_base::set_calibration_enable(flags);
}

} /* namespace limesuiteng */
} /* namespace gr */
