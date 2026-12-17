#pragma once

#include <assert.h>
#include <string.h>
#include <vector>

namespace lime {

static constexpr size_t TillEnd = -1;
template<class T> struct MDSpan {
    std::vector<T*> rows;
    size_t length;

    MDSpan()
        : length(0)
    {
        rows.resize(1);
        memset(rows.data(), 0, rows.size() * sizeof(rows[0]));
    }

  public:
    MDSpan(const T* ptr, size_t length, uint32_t channels)
        : length(length)
    {
        assert(ptr);
        assert(channels > 0);
        rows.resize(channels);
        memset(rows.data(), 0, rows.size() * sizeof(rows[0]));
        for (uint32_t i = 0; i < channels; ++i)
        {
            const void* addr = &ptr[i * length];
            memcpy(&rows[i], &addr, sizeof(T*));
        }
    }

    MDSpan(const T* const* ptrs, size_t length, uint32_t channels)
        : length(length)
    {
        assert(ptrs);
        assert(ptrs[0]);
        assert(channels > 0);
        rows.resize(channels);
        memset(rows.data(), 0, rows.size() * sizeof(rows[0]));
        memcpy(rows.data(), ptrs, sizeof(rows[0]) * channels);
    }

    MDSpan<T> subspan(size_t index, size_t length) const
    {
        MDSpan<T> offset;
        offset.rows.resize(rows.size());
        if (length == TillEnd)
            offset.length = this->length - index;
        else
            offset.length = length;

        assert(offset.length <= this->length - index);

        for (uint32_t i = 0; i < rows.size(); ++i)
            offset.rows[i] = &this->rows[i][index];
        return offset;
    }

    T* const* data() const { return rows.data(); }

    size_t size() const { return rows.size(); }
    size_t extent(size_t i) const { return length; }
};

} // namespace lime
