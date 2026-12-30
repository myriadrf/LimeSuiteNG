// SPDX-License-Identifier: BSD-3-Clause
// Copyright 2026 Lime Microsystems

#ifndef IQPLAYER_COMMANDS_H
#define IQPLAYER_COMMANDS_H

#include <stdint.h>

typedef enum {
    MBOX_OPC_EMPTY_0, // 0x0
    MBOX_OPC_SINGLE_TONE_TX, // 0x1
    MBOX_OPC_SINGLE_TONE_RX, // 0x2
    MBOX_OPC_DCOC, // 0x3
    MBOX_OPC_BW_CAL, // 0x4
    MBOX_OPC_IQ_MOD_TX, // 0x5
    MBOX_OPC_IQ_MOD_RX, // 0x6
    MBOX_OPC_MSI, // 0x7
    MBOX_OPC_EMPTY_3, // 0x8, was IQ_CORR: QEC is written through VSPA_CHANNEL_RX/TX_QEC_ARRAY
    MBOX_OPC_EMPTY_1, // 0x9
    MBOX_OPC_EMPTY_2, // 0xA
    MBOX_OPC_TX_DCO_CORR, // 0xB
    MBOX_OPC_OVERLAY_BASE, // 0xC
    MBOX_OPC_RX_CHAN_SELECT, // 0xD, older firmware only: replaced by VSPA_MMAP_HOST_CONFIG
    MBOX_OPC_RX_DCO_CORR, // 0xE
    MBOX_OPC_GET_STATS_COUNT, // 0xF
    MBOX_OPC_DONE_SWRESET, // 0x10
    MBOX_OPC_PROXY_OFFSET, // 0x11, older firmware only: replaced by VSPA_MMAP_HOST_CONFIG

    MBOX_OPC_TX_AXIQ, // 0x12
    MBOX_OPC_TX_PTR_RST, // 0x13

    MBOX_OPC_TX_HOST_FIFO_CONFIG,
    MBOX_OPC_EMPTY_4, // was TX_CONFIGURE, // oversampling is written through VSPA_CHANNEL_RX/TX_CONFIG_ARRAY
    MBOX_OPC_TX_CONTROL,
    MBOX_OPC_TX_BURST_LENGTH,

    MBOX_OPC_RX_HOST_FIFO_CONFIG,
    MBOX_OPC_EMPTY_5, // was RX_CONFIGURE
    MBOX_OPC_RX_CONTROL,
    MBOX_OPC_RX_BURST_LENGTH,
    MBOX_OPC_RX_PREPARE,

    MBOX_OPC_GET_FEATURES_MAP,
    MBOX_OPC_TX_DMA_SUBMIT,
    MBOX_OPC_RX_DMA_SUBMIT,
    MBOX_OPC_RX_FFT,
    MBOX_OPC_ADC_CAPTURE,

    MBOX_OPC_STREAM_START,
    MBOX_OPC_TRACE_RESET,
    MBOX_OPC_SET_SAMPLE_FORMAT, // older firmware only: replaced by VSPA_MMAP_HOST_CONFIG
    MBOX_OPC_EMPTY_6, // was RX_GET_CONFIG
    MBOX_OPC_EMPTY_7, // was TX_GET_CONFIG
    MBOX_OPC_TX_CHAN_SELECT, // older firmware only: replaced by VSPA_MMAP_HOST_CONFIG
} mbox_opc_e;

// Samples format of the host DMA data stream, vspa_pipe_config_t::sample_format
typedef enum {
    IQ_SAMPLE_FORMAT_I16,
    IQ_SAMPLE_FORMAT_I12,
} iq_sample_format_e;

#endif // IQPLAYER_COMMANDS_H
