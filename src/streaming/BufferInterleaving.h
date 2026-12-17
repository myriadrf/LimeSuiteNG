#ifndef LIME_BUFFER_INTERLEAVING_H
#define LIME_BUFFER_INTERLEAVING_H

#include "limesuiteng/types.h"
#include <span>

#include "utilities/MDSpan.h"
#include "samplesConversion.h"

namespace lime {

/// @brief Structure defining how to convert the samples data.
struct DataConversion {
    DataFormat srcFormat; ///< The format to convert from.
    DataFormat destFormat; ///< The format to convert to.
    uint8_t channelCount; ///< The amount of channels the data has.
};

int Deinterleave(void* const* dest, const uint8_t* buffer, uint32_t length, const DataConversion& fmt);
int Interleave(uint8_t* dest, const void* const* src, uint32_t count, const DataConversion& fmt);

template<class DestT, class SrcT> int InterleaveT(std::span<DestT, std::dynamic_extent> dest, MDSpan<SrcT> src)
{
    auto datain = src.data();
    size_t d = 0;
    for (size_t s = 0; s < src.extent(0); ++s)
    {
        for (size_t c = 0; c < src.size(); ++c)
            Rescale(dest[d++], datain[c][s]);
    }

    return sizeof(DestT) * src.size() * src.extent(0);
}

template<class SrcT, class DestT> int DeinterleaveT(std::span<SrcT, std::dynamic_extent> src, MDSpan<DestT> dest)
{
    size_t s = 0;
    auto dataout = dest.data();
    assert(dataout[0] != nullptr);
    assert(src.size_bytes() != 0);
    assert(src.size_bytes() % sizeof(SrcT) == 0);
    assert(dest.size() > 0);
    assert(dest.extent(0) * sizeof(DestT) >= src.size_bytes() / sizeof(SrcT) / dest.size());

    size_t samplesOutCount = std::min(src.size_bytes() / sizeof(SrcT) / dest.size(), dest.extent(0));
    for (size_t d = 0; d < samplesOutCount; ++d)
    {
        for (size_t c = 0; c < dest.size(); ++c)
        {
            Rescale(dataout[c][d], src[s]);
            ++s;
        }
    }

    return s / dest.size();
}

} // namespace lime

#endif