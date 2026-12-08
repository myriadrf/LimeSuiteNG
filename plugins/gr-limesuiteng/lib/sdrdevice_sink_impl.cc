/* -*- c++ -*- */
/*
 * Copyright 2024 Lime Microsystems Lts <info@limemicro.com>.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "sdrdevice_sink_impl.h"
#include <gnuradio/io_signature.h>

#include "sdrdevice_manager.h"

#include <algorithm>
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
const pmt::pmt_t TX_TIME_KEY = pmt::string_to_symbol("tx_time");
const pmt::pmt_t TX_SOB_KEY = pmt::string_to_symbol("tx_sob");
const pmt::pmt_t TX_EOB_KEY = pmt::string_to_symbol("tx_eob");

/// @brief Converts tx_time tag value to sample count timestamp.
/// @param value tuple of (uint64 full seconds, double fractional seconds), or a single
/// real number of seconds.
/// @param sampleRate stream sample rate
/// @param[out] timestamp converted timestamp in samples
/// @return true if value is valid
bool TxTimeToTimestamp(const pmt::pmt_t& value, double sampleRate, uint64_t& timestamp)
{
    uint64_t fullSeconds = 0;
    double fracSeconds = 0;
    if (pmt::is_tuple(value) && pmt::length(value) == 2) {
        const pmt::pmt_t full = pmt::tuple_ref(value, 0);
        const pmt::pmt_t frac = pmt::tuple_ref(value, 1);
        if (!pmt::is_integer(full) && !pmt::is_uint64(full))
            return false;
        if (pmt::is_integer(full) && pmt::to_long(full) < 0)
            return false;
        if (!pmt::is_real(frac) && !pmt::is_integer(frac))
            return false;
        fullSeconds = pmt::to_uint64(full);
        fracSeconds = pmt::to_double(frac);
    } else if (pmt::is_real(value) || pmt::is_integer(value) || pmt::is_uint64(value)) {
        const double seconds = pmt::to_double(value);
        if (seconds < 0)
            return false;
        fullSeconds = static_cast<uint64_t>(seconds);
        fracSeconds = seconds - fullSeconds;
    } else
        return false;

    if (fracSeconds < 0)
        return false;

    const int64_t fullTicks = std::llround(fullSeconds * sampleRate);
    const int64_t fracTicks = std::llround(fracSeconds * sampleRate);
    timestamp = static_cast<uint64_t>(fullTicks + fracTicks);
    return true;
}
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

sdrdevice_sink::sptr sdrdevice_sink::make(const std::string& alias,
                                          const std::string& deviceHandleHint,
                                          uint32_t chipIndex,
                                          const std::vector<int>& channelIndexes,
                                          const std::string& dataFormat,
                                          const std::string& linkFormat,
                                          double sampleRate,
                                          int rf_oversampling)
{
    return gnuradio::make_block_sptr<sdrdevice_sink_impl>(alias,
                                                          deviceHandleHint,
                                                          chipIndex,
                                                          channelIndexes,
                                                          dataFormat,
                                                          linkFormat,
                                                          sampleRate,
                                                          rf_oversampling);
}

sdrdevice_sink_impl::sdrdevice_sink_impl(const std::string& alias,
                                         const std::string& deviceHandleHint,
                                         uint32_t chipIndex,
                                         const std::vector<int>& channelIndexes,
                                         const std::string& dataFormat,
                                         const std::string& linkFormat,
                                         double sampleRate,
                                         int rf_oversampling)
    : gr::sync_block((alias.empty()
                          ? fmt::format("sdrdevice_sink[{:s}]", deviceHandleHint.c_str())
                          : alias),
                     // work() reads one buffer per configured channel, so the flowgraph
                     // has to connect exactly that many. Accepting fewer indexed
                     // input_items past its end
                     gr::io_signature::make(channelIndexes.size() /* min inputs */,
                                            channelIndexes.size() /*max inputs */,
                                            GetDataFormatTypeSize(dataFormat)),
                     gr::io_signature::make(0, 0, 0)),
      sdrdevice_block_base(TRXDir::Tx,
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
      timedBurst(false),
      nextTimestamp(0),
      firstWork(true)
{
    // GNU radio can start feeding Sink Work() with 1 sample chunks, somehow that makes
    // the gnu radio boost thread to die. Setting the output granularity seems to
    // workaround that.
}

sdrdevice_sink_impl::~sdrdevice_sink_impl() { GR_LOG_DEBUG(d_debug_logger, __func__); }

bool sdrdevice_sink_impl::start()
{
    timedBurst = false;
    nextTimestamp = 0;
    firstWork = true;
    return sdrdevice_block_base::start();
}

bool sdrdevice_sink_impl::stop() { return sdrdevice_block_base::stop(); }

int sdrdevice_sink_impl::work(int noutput_items,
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

    if (firstWork) {
        streamSampleRate = GetStreamSampleRate();
        firstWork = false;
    }

    // Process burst control tags. Tags that are not on the first sample limit this
    // chunk, so that they would be at the start of the next work() call, except
    // tx_eob which marks the last sample of the burst, so it's included in the chunk.
    const uint64_t firstItem = nitems_read(0);
    std::vector<gr::tag_t> tags;
    get_tags_in_range(tags, 0, firstItem, firstItem + noutput_items);
    std::sort(tags.begin(), tags.end(), gr::tag_t::offset_compare);

    bool hasTxTime = false;
    uint64_t txTimestamp = 0;
    bool endOfBurst = false;
    for (const gr::tag_t& tag : tags) {
        const bool isTime = pmt::eqv(tag.key, TX_TIME_KEY);
        const bool isSob = pmt::eqv(tag.key, TX_SOB_KEY);
        const bool isEob = pmt::eqv(tag.key, TX_EOB_KEY);
        if (!isTime && !isSob && !isEob)
            continue;

        const int relativeOffset = static_cast<int>(tag.offset - firstItem);
        if (relativeOffset >= noutput_items)
            break; // past the end of the already shortened chunk

        if (isEob) {
            noutput_items = relativeOffset + 1;
            endOfBurst = true;
            continue; // other tags on the same sample still have to be processed
        }

        if (relativeOffset > 0) {
            // send everything up to the tag, it will be first sample in next work().
            // If tx_eob is also on this sample, it's handled in next work() as well.
            noutput_items = relativeOffset;
            endOfBurst = false;
            break;
        }

        if (isSob)
            continue; // burst without tx_time is sent as soon as possible

        if (TxTimeToTimestamp(tag.value, streamSampleRate, txTimestamp))
            hasTxTime = true;
        else
            GR_LOG_WARN(d_logger, "Ignoring tx_time tag with invalid value");
    }

    StreamTxMeta meta;
    meta.timestamp = lime::Timespec(0l);
    meta.hasTimestamp = false;
    meta.flags = endOfBurst ? StreamTxMeta::EndOfBurst : 0;

    if (hasTxTime) {
        // timed burst lasts until tx_eob
        timedBurst = true;
        nextTimestamp = txTimestamp;
    }

    if (timedBurst) {
        meta.timestamp =
            lime::Timespec(0, static_cast<int64_t>(nextTimestamp), streamSampleRate);
        meta.hasTimestamp = true;
    }

    int samplesSent;
    const size_t chCount = devContext->streamCfg.channels.at(direction).size();

    if (devContext->streamCfg.format == lime::DataFormat::I16) {
        const lime::complex16_t* samples[8];
        for (size_t i = 0; i < chCount; ++i)
            samples[i] = static_cast<const lime::complex16_t*>(input_items[i]);
        samplesSent = devContext->stream->Transmit(&samples[0], noutput_items, &meta);
    } else {
        const lime::complex32f_t* samples[8];
        for (size_t i = 0; i < chCount; ++i)
            samples[i] = static_cast<const lime::complex32f_t*>(input_items[i]);
        samplesSent = devContext->stream->Transmit(&samples[0], noutput_items, &meta);
    }

    if (samplesSent != noutput_items)
        GR_LOG_WARN(d_logger,
                    fmt::format("StreamTx {:d}/{:d}", samplesSent, noutput_items));

    if (timedBurst)
        nextTimestamp += samplesSent;

    // if not everything was sent, the tx_eob tag will be encountered again
    if (endOfBurst && samplesSent == noutput_items)
        timedBurst = false;

    return samplesSent;
}

void sdrdevice_sink_impl::set_config_file(const std::string& file_path)
{
    sdrdevice_block_base::set_config_file(file_path);
}

double sdrdevice_sink_impl::set_lo_frequency(double frequencyHz)
{
    return sdrdevice_block_base::set_lo_frequency(frequencyHz);
}

double sdrdevice_sink_impl::set_lpf_bandwidth(double bandwidthHz)
{
    return sdrdevice_block_base::set_lpf_bandwidth(bandwidthHz);
}

double sdrdevice_sink_impl::set_gfir_bandwidth(double bandwidthHz)
{
    return sdrdevice_block_base::set_gfir_bandwidth(bandwidthHz);
}

bool sdrdevice_sink_impl::set_antenna(const std::string& antenna_name)
{
    return sdrdevice_block_base::set_antenna(antenna_name);
}

double sdrdevice_sink_impl::set_gain_generic(double gain_dB)
{
    return sdrdevice_block_base::set_gain_generic(gain_dB);
}

double sdrdevice_sink_impl::set_nco_frequency(double frequency_offset_Hz)
{
    return sdrdevice_block_base::set_nco_frequency(frequency_offset_Hz);
}

void sdrdevice_sink_impl::set_calibration_enable(int flags)
{
    sdrdevice_block_base::set_calibration_enable(flags);
}

} /* namespace limesuiteng */
} /* namespace gr */
