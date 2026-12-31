#ifndef LIME_M4_COMMANDS_H
#define LIME_M4_COMMANDS_H

#include "gps_data.h"

enum M4_Command {
    // 0 is no command, so that a cleared descriptor does nothing. 7..8 are free.
    LIME_M4_EEPROM_RELOAD =
        1, // rereads the data the firmware keeps from the EEPROM (VCO CSW models, serial number for GET_INFO), after the host changed it. Takes ~40 ms
    LIME_M4_SPI_SPEED = 2, // sets and reads the LMS7002M SPI speed and sample point, for testing; spi_speed_payload
    LIME_M4_I2C_SPEED = 3, // sets and reads the I2C bus speed, for testing; i2c_speed_payload
    LIME_M4_UART_SPEED = 4, // sets and reads the GPS UART baud rate, for testing; uart_speed_payload
    LIME_M4_SET_FREQUENCY_SX = 5, // tunes an LMS7002M synthesizer (SXR/SXT) on the M4; sx_frequency_payload
    LIME_M4_LMS7002M_POLL = 6, // writes LMS7002M registers, then records the changes of one, for testing; lms7002m_poll_payload

    LIME_M4_EMPTY = 9,
    LIME_M4_LMS64C_PACKET,
    // data[0]: DCS_CLK whole Hz, data[1]/data[2]: ADC/DAC half rate masks.
    // data[1] also has the fraction of Hz, in units of 2^-20 Hz, in bits [31:12] (LIME_M4_SYSTEM_CLOCK_FRAC_SHIFT).
    // Older firmware ignores these bits, older hosts write 0.
    LIME_M4_SET_SYSTEM_CLOCK_FREQUENCY,
    LIME_M4_GET_REFERENCE_CLOCK_FREQUENCY,
    LIME_M4_SET_REFERENCE_CLOCK_FREQUENCY,
    LIME_M4_BOOTLOADER,
    LIME_M4_HEARTHBEAT,

    LIME_M4_HARDWARE_COUNTER_GET,
    LIME_M4_HARDWARE_COUNTER_RESET,
    LIME_M4_DIGITAL_LOOPBACK,

    LIME_M4_TX_SET_OVERSAMPLE, // 19, unused
    LIME_M4_RX_SET_OVERSAMPLE, // unused
    LIME_M4_GET_FEATURES, // unused, the host finds the host interface through its table (la9310_host_if.h)
    LIME_M4_DMA,
    LIME_M4_IQSTREAM_CTRL, // unused
    LIME_M4_RX_CHANNEL_SELECT, // unused
    LIME_M4_RX_GET_OVERSAMPLE, // unused
    LIME_M4_TX_GET_OVERSAMPLE, // unused
    LIME_M4_PPSDO_CTRL,
    LIME_M4_GPS_GET_STATUS,
    LIME_M4_GPS_SEND,
    LIME_M4_PPSDO_GET_STATUS,
    LIME_M4_PPSDO_CONFIG,
    LIME_M4_OTP_GET_LOCK_STATUS, // probes the EEPROM identification page lock, takes a few hundred microseconds
    LIME_M4_RX_AGC_CONFIG, // turns the Rx AGC on or off; rx_agc_config_payload
    LIME_M4_RX_AGC_GET_STATUS, // rx_agc_status_payload
};

// EEPROM (M24512, 64 KiB) layout. The boot image starts at 0 and must end below the board data.
// Board data:
//   0xFC00 LMS7002M VCO CSW prediction models, all of them in one block with a single CRC, format defined by
//          lms7002m_vco_csw_models_pack(). Models that are not stored, or all of them if the block is not valid (e.g.
//          erased), select the built-in defaults.
//   0xFFFE XO DAC value, 16 bits, host byte order
#define LIMESDR_MICRO_EEPROM_BOARD_DATA_ADDRESS 0xFC00
#define LIMESDR_MICRO_EEPROM_VCO_CSW_MODELS_ADDRESS 0xFC00
#define LIMESDR_MICRO_EEPROM_VCO_CSW_MODELS_SIZE 370 // LMS7002M_VCO_CSW_MODELS_SIZE
#define LIMESDR_MICRO_EEPROM_XO_DAC_ADDRESS 0xFFFE

struct tx_dac_allowed_payload {
    uint64_t vspa_cmd;
};

struct tx_band_switch_payload {
    uint32_t tx_rf_switch_control;
};

struct ppsdo_control_payload {
    uint32_t enable;
};

// LIME_M4_PPSDO_CONFIG request
struct ppsdo_config_payload {
    uint32_t tolerance_ppb; // frequency error tolerated by each measurement window, 0 for firmware defaults
};

// Same values as ppsdo_tune_state_t
enum ppsdo_tune_state_payload {
    PPSDO_TUNE_STATE_COARSE_MIN,
    PPSDO_TUNE_STATE_COARSE_MAX,
    PPSDO_TUNE_STATE_COARSE_DONE,
    PPSDO_TUNE_STATE_FINE,
    PPSDO_TUNE_STATE_IDLE,
};

// LIME_M4_PPSDO_CTRL, LIME_M4_PPSDO_GET_STATUS and LIME_M4_PPSDO_CONFIG response
struct ppsdo_status_payload {
    uint32_t result; // lime_Result
    uint32_t enabled;
    uint32_t tune_state; // ppsdo_tune_state_payload
    uint32_t xo_dac_value;
    int32_t error_1s; // measured minus expected clock ticks of the last completed window
    int32_t error_10s;
    int32_t error_100s;
    int32_t tolerance_1s; // clock ticks
    int32_t tolerance_10s;
    int32_t tolerance_100s;
    uint32_t accuracy; // number of windows (1s, 10s, 100s) in tolerance while fine tuning, 0..3
    uint32_t pps_active;
    uint32_t clock_hz; // frequency of the clock counted between PPS pulses
};

// GPS payloads, sized to fit la9310_sw_cmd_desc.data (128 bytes)
enum gps_link_state_payload {
    GPS_LINK_STATE_IDLE,
    GPS_LINK_STATE_DETECTING,
    GPS_LINK_STATE_FAIL, // no baud rate worked
    GPS_LINK_STATE_RUNNING,
};

// Index into gps_status_payload.data.satellites_in_view
enum gps_system_payload {
    GPS_SYSTEM_UNKNOWN,
    GPS_SYSTEM_GPS,
    GPS_SYSTEM_GLONASS,
    GPS_SYSTEM_GALILEO,
    GPS_SYSTEM_BEIDOU,
    GPS_SYSTEM_QZSS,
    GPS_SYSTEM_COMBINED,
    GPS_SYSTEM_COUNT_PAYLOAD = 8
};

// LIME_M4_GPS_GET_STATUS response
struct gps_status_payload {
    uint32_t result; // lime_Result
    uint32_t link_state; // gps_link_state_payload
    uint32_t baudrate; // detected UART baud rate, 0 if not detected

    gps_data_aggregate_t data; // data.valid holds the GPS_DATA_VALID_* flags
    gps_stats_t stats;
};

#define GPS_SEND_MAX_TEXT 120

// LIME_M4_GPS_SEND request: sentence body without '$' and checksum, e.g. "PMTK161,0", NUL terminated.
// The response is a uint32_t lime_Result.
struct gps_send_payload {
    char body[GPS_SEND_MAX_TEXT];
};

// LIME_M4_OTP_GET_LOCK_STATUS response
struct otp_lock_status_payload {
    uint32_t result; // lime_Result
    uint32_t locked; // 1 if the OTP (EEPROM identification page) is permanently write protected, valid on success
};

// LIME_M4_EEPROM_RELOAD response
struct eeprom_reload_payload {
    uint32_t result; // lime_Result
    uint32_t vco_csw_models; // bit per enum lms7002m_vco_csw_model_id: 1 loaded from the EEPROM, 0 built-in default
};

#define LIME_M4_SYSTEM_CLOCK_FRAC_SHIFT 12

// LIME_M4_SET_FREQUENCY_SX request. Tunes the synthesizer with lms7002m_set_frequency_sx_q20() and the
// firmware's VCO CSW models (from the EEPROM, or the built-in defaults), then enables the SX TDD mode if the other
// synthesizer is within 20 Hz of the frequency and disables it otherwise, the same as the host's SetFrequency().
// Uses the firmware's reference clock (LIME_M4_SET_REFERENCE_CLOCK_FREQUENCY). Restores the LMS7002M MAC.
struct sx_frequency_payload {
    uint32_t is_tx; // 0 SXR, 1 SXT
    uint32_t frequency_frac; // fraction of Hz in units of 2^-20 Hz, [0:2^20). Older firmware accepts only 0 (InvalidValue)
    uint64_t frequency_hz; // whole Hz
};

// LIME_M4_SET_FREQUENCY_SX response
struct sx_frequency_status_payload {
    uint32_t result; // lime_Result
    uint32_t sel_vco; // SEL_VCO after tuning: 0 VCOL, 1 VCOM, 2 VCOH
    uint32_t csw_vco; // CSW_VCO after tuning
    uint32_t tdd; // 1 if the SX TDD mode got enabled
    uint32_t tune_cycles; // M4 core clock cycles of the synthesizer tuning
    uint32_t total_cycles; // M4 core clock cycles of the whole command, without the readback of this response
    uint32_t core_clock_hz; // M4 core clock (half of the LA9310 platform clock)
    uint32_t spi_frames; // LMS7002M SPI accesses of the tuning
    uint32_t spi_cycles; // M4 core clock cycles spent in them
    uint32_t sleep_cycles; // M4 core clock cycles spent in the driver's delays (settling times)
};

#define LMS7002M_POLL_MAX_WRITES 16
#define LMS7002M_POLL_MAX_CHANGES 12
#define LMS7002M_POLL_MAX_DURATION_US 10000

// LIME_M4_LMS7002M_POLL request, for measuring settling times (e.g. the VCO comparators). Writes the frames back to
// back, each with its own chip select, then reads poll_address continuously for duration_us. The firmware does nothing
// else meanwhile.
struct lms7002m_poll_payload {
    uint32_t write_count; // at most LMS7002M_POLL_MAX_WRITES
    uint32_t frames[LMS7002M_POLL_MAX_WRITES]; // LMS7002M SPI frames: bit 31 set (write), address 30:16, data 15:0
    uint16_t poll_address;
    uint16_t poll_mask; // bits of the polled register that are compared and recorded
    uint32_t duration_us; // at most LMS7002M_POLL_MAX_DURATION_US
};

// LIME_M4_LMS7002M_POLL response. Times are M4 core clock cycles from the end of the last written frame (when the
// shadowed registers take effect) to the end of the read.
struct lms7002m_poll_status_payload {
    uint32_t result; // lime_Result
    uint32_t core_clock_hz;
    uint32_t reads;
    uint32_t changes; // number of reads with a value that differs from the previous read, also the ones not stored
    uint32_t last_change_cycles; // time of the last change, 0 if none
    uint32_t reserved;
    struct {
        uint32_t cycles;
        uint32_t value; // masked
    } sample[LMS7002M_POLL_MAX_CHANGES]; // the first read, then the first changes
};

// LIME_M4_SPI_SPEED, LIME_M4_I2C_SPEED and LIME_M4_UART_SPEED request field values
#define LIME_M4_BUS_KEEP 0 // leave the setting as it is
#define LIME_M4_BUS_DEFAULT 0xFFFFFFFF // back to the firmware default
// The bus settings stay until changed again or the firmware restarts, also over sample rate changes.

// LMS7002M SPI MISO sampling, spi_speed_payload.sample
enum spi_speed_sample {
    SPI_SPEED_SAMPLE_KEEP = LIME_M4_BUS_KEEP,
    SPI_SPEED_SAMPLE_CLASSIC = 1, // classic transfer format, sample on the SCK edge (firmware default)
    SPI_SPEED_SAMPLE_MODIFIED_0 = 2, // modified transfer format (DSPI MCR[MTFE]), sample point 0 (SMPL_PT)
    SPI_SPEED_SAMPLE_MODIFIED_1 = 3, // sample point 1 module clock later
    SPI_SPEED_SAMPLE_MODIFIED_2 = 4, // sample point 2 module clocks later
};

// LIME_M4_SPI_SPEED request. Each field is LIME_M4_BUS_KEEP, LIME_M4_BUS_DEFAULT or a value.
// The speed is an upper limit: SCK is the fastest speed the DSPI divider can make that is not above it.
// The LMS7002M CGEN retuning of a sample rate change always runs at the default settings.
struct spi_speed_payload {
    uint32_t hz; // LMS7002M SPI SCK, 100 kHz to 50 MHz
    uint32_t sample; // enum spi_speed_sample
};

// LIME_M4_SPI_SPEED response, the settings after the request. Nothing is changed if the result is not success.
struct spi_speed_status_payload {
    uint32_t result; // lime_Result
    uint32_t hz; // actual SCK
    uint32_t requested_hz;
    uint32_t input_hz; // DSPI module clock
    uint32_t sample; // enum spi_speed_sample
};

// LIME_M4_I2C_SPEED request, LIME_M4_BUS_KEEP, LIME_M4_BUS_DEFAULT or a value.
// The speed is an upper limit: SCL is the fastest speed the I2C divider can make that is not above it.
struct i2c_speed_payload {
    uint32_t hz; // I2C SCL, 10 kHz to 1 MHz, and at least the I2C module clock / 15360 (16 kHz at 245.76 MHz)
};

// LIME_M4_I2C_SPEED response, the settings after the request. Nothing is changed if the result is not success.
struct i2c_speed_status_payload {
    uint32_t result; // lime_Result
    uint32_t hz; // actual SCL
    uint32_t requested_hz;
    uint32_t input_hz; // I2C module clock
};

// LIME_M4_UART_SPEED request: the baud rate of the UART to the GPS module, LIME_M4_BUS_KEEP, LIME_M4_BUS_DEFAULT or a
// rate. A rate is sent to the module (PMTK251), then the UART switches to it and the link is detected again, trying
// that rate first (also when the link is lost later). LIME_M4_BUS_DEFAULT sends the module back to its default rate
// (PMTK251,0) and detects it among the usual rates (9600, 115200).
// Changing the rate needs a running link (lime_Result_NotConnected otherwise). The module takes 4800, 9600, 14400,
// 19200, 38400, 57600, 115200, 230400, 460800 and 921600 (lime_Result_InvalidValue otherwise), and the UART clock
// must make the rate within 3% (lime_Result_OutOfRange otherwise).
struct uart_speed_payload {
    uint32_t baudrate;
};

// LIME_M4_UART_SPEED response, the settings after the request. Nothing is changed if the result is not success.
// The link detection runs after the command: link_state is GPS_LINK_DETECTING then, LIME_M4_GPS_GET_STATUS shows
// the detected rate.
struct uart_speed_status_payload {
    uint32_t result; // lime_Result
    uint32_t baudrate; // rate the UART is set to, 0 if none yet
    uint32_t actual_baudrate; // what the UART divider makes of it
    uint32_t requested_baudrate; // rate the link detection tries first, 0 if none
    uint32_t input_hz; // UART module clock
    uint32_t link_state; // gps_link_state_t
};

// LIME_M4_RX_AGC_CONFIG and LIME_M4_RX_AGC_GET_STATUS: automatic Rx gain control, run by the M4.
// The AXIQ measures the highest absolute I or Q value of the ADC samples in a window. After each window the M4 sets the
// LMS7002M's LNA and PGA gains with one write of the alternative gain register 0x0126 (TRX_GAIN_SRC = 1):
// - peak >= high_dbfs: the gain is lowered right away, to bring the peak to target_dbfs
// - peak < low_dbfs in decay_windows windows in a row: the gain is raised towards target_dbfs
// The TIA gain is not changed. Channels are measured only while they stream, and keep their gain otherwise.
// While the AGC is on for any channel, the firmware copies the host's writes of the normal gain registers (Tx gains, TIA,
// and the Rx gains of a channel without AGC) to the alternative ones, so they keep working. Rx gains that the host sets
// for a channel with AGC take effect when its AGC is turned off.
#define RX_AGC_CHANNEL_COUNT 2 // LMS7002M channels A and B, VSPA channels RX0 and RX1
#define RX_AGC_GAIN_MIN_DB (-12) // LNA + PGA gain
#define RX_AGC_GAIN_MAX_DB 49
#define RX_AGC_PEAK_MIN_DBFS (-63) // lowest level that is told apart
#define RX_AGC_WINDOW_MIN_US 10
#define RX_AGC_WINDOW_MAX_US 20000
#define RX_AGC_SETTLE_MAX_US 1000

// LIME_M4_RX_AGC_CONFIG request, the response is rx_agc_status_payload. Nothing is changed if the result is not success.
struct rx_agc_config_payload {
    uint32_t channels; // bit per channel: 0 A, 1 B. 0 turns the AGC off, the other fields are not used then
    int32_t target_dbfs; // low_dbfs < target_dbfs < high_dbfs
    int32_t high_dbfs; // at most -1
    int32_t low_dbfs; // at least RX_AGC_PEAK_MIN_DBFS
    int32_t gain_min_db; // LNA + PGA gain, RX_AGC_GAIN_MIN_DB to RX_AGC_GAIN_MAX_DB
    int32_t gain_max_db;
    uint32_t window_us; // measurement window
    uint32_t settle_us; // not measured after a gain change
    uint32_t decay_windows; // at least 1
    uint32_t tx_hold; // not 0: ignore windows during Tx bursts (TDD). Not for continuous Tx, which would stop the AGC
};

struct rx_agc_channel_status_payload {
    int32_t gain_db; // LNA + PGA gain, valid while the AGC is on for the channel
    uint32_t gain_reg; // LMS7002M 0x0126 value
    uint32_t peak; // highest |I| or |Q| of the last window, 32768 is full scale
    uint32_t gain_changes; // since the AGC was turned on
    uint32_t overloads; // windows with a clipped peak
};

struct rx_agc_status_payload {
    uint32_t result; // lime_Result
    struct rx_agc_config_payload config; // the one in use
    uint32_t windows; // measured since the AGC was turned on, for any channel
    uint32_t spi_errors;
    struct rx_agc_channel_status_payload channel[RX_AGC_CHANNEL_COUNT];
};

#endif
