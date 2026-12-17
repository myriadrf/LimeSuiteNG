#pragma once

#include <vector>

template<class T> class fixed_size_queue
{
  public:
    fixed_size_queue() = delete;

    fixed_size_queue(size_t capacity)
        : head(0)
        , count(0)
        , mCapacity(capacity)
    {
        storage.resize(mCapacity);
    }

    T& front()
    {
        return storage[head];
    }

    T& back() { return storage[(head + count) % mCapacity]; }

    bool empty() const
    {
        return count == 0;
    }

    size_t size() const
    {
        return count;
    }

    size_t capacity() const { return mCapacity; }

    bool push(const T& val)
    {
        if (count < mCapacity)
        {
            storage[(head + count) % mCapacity] = val;
            ++count;
            return true;
        }
        return false;
    }

    void pop()
    {
        if (count > 0)
        {
            head = (head + 1) % mCapacity;
            --count;
        }
    }

  private:
    std::vector<T> storage;
    std::size_t head;
    std::size_t count;
    std::size_t mCapacity;
};
