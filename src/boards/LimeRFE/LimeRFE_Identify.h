#ifndef LIME_LIMERFE_IDENTIFY_H
#define LIME_LIMERFE_IDENTIFY_H

#include "limesuiteng/config.h"
#include "limesuiteng/OpStatus.h"

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace lime {

class ILimeRFE_Comms;

/// @brief The products of the LimeRFE family.
enum class LimeRFE_Product : uint8_t {
    Unknown,
    LimeRFE, ///< The original LimeRFE (ATmega328P MCU, FT232R USB serial)
    LimeRFE_8001P, ///< LimeRFE-8001P (RP2040 MCU, USB CDC serial)
};

LIME_API std::string_view ToString(LimeRFE_Product product);

/// @brief What a board answered to identification.
struct LimeRFE_Identity {
    LimeRFE_Product product{ LimeRFE_Product::Unknown };
    uint8_t firmwareVersion{};
    uint8_t hardwareVersion{};
    uint8_t status1{};
    uint8_t status2{};
};

/** @brief Finds out which LimeRFE family board is on the link.

  The products share the 16 byte command packet framing and the HELLO command, but not their command codes.
  The LimeRFE-8001P takes any command byte from 0x80 up as the start of a 64 byte LMS64C packet, and all of
  the LimeRFE's commands are in that range. So identification sends the LimeRFE-8001P GET_INFO (0x11) first,
  which the LimeRFE answers with zeros as an unknown command, and the LimeRFE GET_INFO (0xE1) only if the
  board is not a LimeRFE-8001P.

  Over a serial link the link is synchronized with HELLO first.

  @param comms The link to the board.
  @param[out] identity The product and its GET_INFO answer.
  @return OpStatus::Success if a board answered. The product is LimeRFE_Product::Unknown when the answers fit
  no known product. An error if nothing answered.
 */
LIME_API OpStatus IdentifyLimeRFE(ILimeRFE_Comms& comms, LimeRFE_Identity& identity);

/** @brief Identifies the board on the link and checks that it is the expected product, logging the outcome.
  @param where The link's description for the log, for example the port path.
  @return OpStatus::Success if the expected product answered, OpStatus::NotSupported if another product answered,
  or the error of the identification.
 */
LIME_API OpStatus ProbeLimeRFE(
    ILimeRFE_Comms& comms, LimeRFE_Product expected, const std::string& where, LimeRFE_Identity& identity);

/// @brief A USB serial port that a LimeRFE family board may be connected to.
struct LimeRFE_SerialPort {
    std::string path; ///< For example /dev/ttyACM0 (Linux) or COM3 (Windows)
    std::string serial; ///< USB serial number, can be empty
    /// @brief The product the USB IDs point to. The LimeRFE's FT232R has the converter's generic IDs, so such a port
    /// may be any FT232R device and has to be identified before it is used.
    LimeRFE_Product product{ LimeRFE_Product::Unknown };
};

/// @brief Lists the USB serial ports with the USB IDs of a LimeRFE family board, without opening them.
/// Implemented on Linux and Windows, elsewhere the list is empty (see SerialPort::ListUSB()).
LIME_API std::vector<LimeRFE_SerialPort> ListLimeRFESerialPorts();

/// @brief Finds the serial port at a path among ListLimeRFESerialPorts(), without opening it.
/// Symbolic links such as /dev/serial/by-id/... are followed, on Windows COM3 and \\.\COM3 are the same port.
/// @param[out] port The port, with the path that ListLimeRFESerialPorts() gives (/dev/tty<X>, COM<N>).
/// @return Whether the port has the USB IDs of a LimeRFE family board.
LIME_API bool FindLimeRFESerialPort(const std::string& path, LimeRFE_SerialPort& port);

/// @brief The product that the USB IDs of a serial port point to, LimeRFE_Product::Unknown if the port is not one of
/// ListLimeRFESerialPorts() (or is not a USB serial port). Symbolic links such as /dev/serial/by-id/... are followed.
LIME_API LimeRFE_Product GetLimeRFESerialPortProduct(const std::string& path);

/** @brief The product on a serial port the user named: from its USB IDs if they point to a product, otherwise by
  opening the port and identifying the board.
  @return LimeRFE_Product::Unknown if the port can't be opened or no known product answers.
 */
LIME_API LimeRFE_Product GetLimeRFESerialPortProductOrIdentify(const std::string& path);

} // namespace lime

#endif // LIME_LIMERFE_IDENTIFY_H
