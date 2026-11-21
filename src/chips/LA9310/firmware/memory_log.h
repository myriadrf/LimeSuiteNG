#ifndef LIME_M4_MEMORY_LOG_H
#define LIME_M4_MEMORY_LOG_H

#include "limesuiteng/OpStatus.h"

#include <cstdint>
#include <memory>
#include <string>

namespace lime {

class LA9310_PCIe;

/// The M4 firmware's in-memory log ring buffer, found through the host interface table (LA9310_HIF_MEMORY_LOG).
/// The layout must match struct MemoryLog in the M4 firmware's src/log.h.
struct MemoryLog_hif {
    uint32_t buffer_addr; ///< M4 address of the ring buffer
    uint32_t buffer_size;
    uint32_t produced; ///< firmware's write position in the buffer
    uint32_t host_consumed; ///< host's read position in the buffer
    uint32_t log_level; ///< firmware's runtime log level, LA9310_LOG_LEVEL_*
};

/// Reads the M4 firmware's memory log.
class LA9310_MemoryLog
{
  public:
    explicit LA9310_MemoryLog(std::shared_ptr<LA9310_PCIe> port);

    /// @brief Reads the messages logged since the previous read, by any host process, and marks them as read.
    /// @param log The messages, appended to the string.
    /// @return NotSupported if the running firmware doesn't have a memory log.
    OpStatus Read(std::string& log);

  private:
    std::shared_ptr<LA9310_PCIe> port;
};

} // namespace lime

#endif
