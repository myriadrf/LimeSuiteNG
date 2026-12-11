#include "limesuiteng/DeviceRegistry.h"
#include "limesuiteng/DeviceHandle.h"
#include "limesuiteng/SDRDevice.h"
#include "limesuiteng/Logger.h"
#include <mutex>
#include <map>
#include <memory>
#include <iostream>

using namespace lime;
using namespace std::literals::string_literals;

static std::mutex gRegistryMutex;
static std::map<std::string, DeviceRegistryEntry*> registryEntries;

void __loadBoardSupport();

/*******************************************************************
 * Registry implementation
 ******************************************************************/
std::vector<DeviceHandle> DeviceRegistry::enumerate()
{
    return enumerate(DeviceHandle());
}

std::vector<DeviceHandle> DeviceRegistry::enumerate(const DeviceHandle& hint)
{
    __loadBoardSupport();
    std::lock_guard<std::mutex> lock(gRegistryMutex);

    std::vector<DeviceHandle> results;
    for (const auto& entry : registryEntries)
    {
        for (auto handle : entry.second->enumerate(hint))
            results.push_back(handle);
    }
    return results;
}

std::vector<DeviceHandle> DeviceRegistry::identify(const DeviceHandle& hint)
{
    if (hint.addr.empty())
        return {};

    __loadBoardSupport();
    std::lock_guard<std::mutex> lock(gRegistryMutex);

    std::vector<DeviceHandle> results;
    for (const auto& entry : registryEntries)
    {
        for (auto handle : entry.second->identify(hint))
            results.push_back(handle);
    }
    return results;
}

SDRDevice* DeviceRegistry::makeDevice(const DeviceHandle& handle)
{
    __loadBoardSupport();
    std::lock_guard<std::mutex> lock(gRegistryMutex);

    // An address that an entry recognizes without communicating with the device goes to that entry alone
    if (!handle.addr.empty())
    {
        for (const auto& entry : registryEntries)
        {
            const auto identified = entry.second->identify(handle);
            if (identified.empty())
                continue;

            // Everything the handle asks for is known already, no need to enumerate
            if (identified.front().IsEqualIgnoringEmpty(handle))
            {
                lime::debug("DeviceRegistry: %s identified %s", entry.first.c_str(), identified.front().Serialize().c_str());
                return entry.second->make(identified.front());
            }

            // Fields such as the serial number, or a probed board's name, need communication: let only this entry check them
            const auto r = entry.second->enumerate(handle);
            if (r.empty())
                return nullptr;
            return entry.second->make(r.front());
        }
    }

    //use the identifier as a hint to perform a discovery
    //only identifiers from the discovery function itself is used in the factory
    for (const auto& entry : registryEntries)
    {
        const auto r = entry.second->enumerate(handle);
        if (r.empty())
            continue;

        auto realHandle = r.front(); //just pick the first
        return entry.second->make(realHandle);
    }

    return nullptr;
}

void DeviceRegistry::freeDevice(SDRDevice* device)
{
    //some client code may end up freeing a null connection
    if (device == nullptr)
        return;

    std::lock_guard<std::mutex> lock(gRegistryMutex);

    delete device;
}

std::vector<std::string> DeviceRegistry::moduleNames(void)
{
    __loadBoardSupport();
    std::vector<std::string> names;
    std::lock_guard<std::mutex> lock(gRegistryMutex);
    for (const auto& entry : registryEntries)
        names.push_back(entry.first);
    return names;
}

/*******************************************************************
 * Entry implementation
 ******************************************************************/
DeviceRegistryEntry::DeviceRegistryEntry(const std::string& name)
    : _name(name)
{
    std::lock_guard<std::mutex> lock(gRegistryMutex);
    registryEntries[_name] = this;
    lime::debug("DeviceRegistry Added: "s + _name);
}

std::vector<DeviceHandle> DeviceRegistryEntry::identify(const DeviceHandle&)
{
    return {};
}

DeviceRegistryEntry::~DeviceRegistryEntry(void)
{
    std::lock_guard<std::mutex> lock(gRegistryMutex);
    registryEntries.erase(_name);
    lime::debug("DeviceRegistry Removed: "s + _name);
}
