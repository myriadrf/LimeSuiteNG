#ifndef LIME_DEVICES_REGISTRY_H
#define LIME_DEVICES_REGISTRY_H

/**
@file limesuiteng/DeviceRegistry.h
@author Lime Microsystems
@brief Defines SDR device registry class and its static functions used to discover and register SDR devices
*/

#include <string>
#include <vector>

#include "limesuiteng/config.h"

namespace lime {

class SDRDevice;
class DeviceHandle;

/*!
 * The connection registry provides a way to register
 * discovery methods and factories for known device boards,
 * and to query and instantiate available connections to them.
 */
class LIME_API DeviceRegistry
{
  public:
    /*!
     * Discovery identifiers that can be used to create a connection.
     * \return A list of handles which can be used to make a connection
     */
    static std::vector<DeviceHandle> enumerate();

    /*!
     * Discovery identifiers that can be used to create a connection.
     * The hint may contain a connection type, serial number, IP address, etc.
     * \param hint An optional connection handle with some fields filled-in
     * \return A list of handles which can be used to make a connection
     */
    static std::vector<DeviceHandle> enumerate(const DeviceHandle& hint);

    /*!
     * Identify the device at the hint's address without communicating with it,
     * using only what the operating system tells about it (such as the vendor and product IDs
     * of a /dev node), and without enumerating any other device.
     * Fields that are only known by communicating with the device (such as the serial number,
     * or the name of a device that has to be probed) are left empty.
     * \param hint A connection handle with the addr field filled-in, e.g. "addr=/dev/limepcie0"
     * \return The handles of the registry entries that serve the device (at most one), empty if none
     */
    static std::vector<DeviceHandle> identify(const DeviceHandle& hint);

    /*!
     * Create a connection from an identifying handle.
     * If an entry identifies the device at handle.addr (see identify()), the connection is made
     * by that entry alone, otherwise the handle is used as a hint to enumerate the devices.
     * Returns a null pointer when no factories are available.
     * \param handle A connection handle with fields filled-in
     * \return A pointer to a connection instance (or null)
     */
    static SDRDevice* makeDevice(const DeviceHandle& handle);

    /*!
     * Free an connection created by makeDevice().
     * \param conn The connection to free.
     */
    static void freeDevice(SDRDevice* conn);

    /*!
     * Get a list of available registry entry modules by name.
     * \return The list of available registry modules.
     */
    static std::vector<std::string> moduleNames(void);
};

/*******************************************************************
 * This section below is the registry API for devices.
 * The registry API is intended for device developers.
 ******************************************************************/
/*!
 * Create an overloaded instance of a DeviceRegistryEntry
 * to register discovery and factory functions into the system.
 * The DeviceRegistryEntry should be created prior to
 * discovering and instantiating connections.
 * One recommended use is at static initialization time.
 */
class LIME_API DeviceRegistryEntry
{
  public:
    /*!
     * Instantiating the DeviceRegistryEntry
     * registers it into the connection registry.
     * The name describes the device board type,
     * that should be unique to the entry instance.
     * 
     * \param name The name of the device entry.
     */
    DeviceRegistryEntry(const std::string& name);

    //! Unregister a connection type
    virtual ~DeviceRegistryEntry(void);

    /*!
     * A discovery function takes a connection handle hint
     * and returns a list of identifiers that can be used
     * to create connection with makeConnection().
     * \param hint An optional connection handle with some fields filled-in.
     * \return A list of handles which can be used to make a connection.
     */
    virtual std::vector<DeviceHandle> enumerate(const DeviceHandle& hint) = 0;

    /*!
     * Identify the device at hint.addr without communicating with it.
     * Entries for boards that the operating system can tell apart (by their own vendor and
     * product IDs) return the board's handle, so it can be made without an enumeration.
     * Entries that have to probe a device return a handle for it as well, with the fields that
     * need probing left empty, so that the registry asks only this entry to enumerate it.
     * Only hint.addr is matched, the registry compares the rest of the hint.
     * The default implementation identifies nothing.
     * \param hint A connection handle with the addr field filled-in.
     * \return The handles of the device at hint.addr if this entry serves it, empty otherwise.
     */
    virtual std::vector<DeviceHandle> identify(const DeviceHandle& hint);

    /*!
     * \return The name this entry was registered with.
     */
    const std::string& name() const { return _name; }

    /*!
     * A factory function creates a SDRDevice from a device handle.
     * \param handle A device handle with fields filled-in.
     * \return A pointer to a SDRDevice instance.
     */
    virtual SDRDevice* make(const DeviceHandle& handle) = 0;

  private:
    std::string _name;
};

} // namespace lime
#endif
