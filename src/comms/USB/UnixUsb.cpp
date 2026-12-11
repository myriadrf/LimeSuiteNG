#include "UnixUsb.h"

#include <atomic>
#include <thread>
#include <cassert>
#include <cinttypes>
#include <mutex>

#ifdef __GNUC__
    #ifdef __GNUC__
        #pragma GCC diagnostic push
        #pragma GCC diagnostic ignored "-Wpedantic"
    #endif
    #include <libusb.h>
    #ifdef __GNUC__
        #pragma GCC diagnostic pop
    #endif
#endif

#include "limesuiteng/Logger.h"
#include "threadHelper.h"

using namespace std::literals::string_literals;

namespace lime {

static libusb_context* gContextLibUsb{ nullptr };
static std::atomic<int> activeUSBconnections{ 0 };

// The libusb event thread is needed only to complete asynchronous transfers (data streaming).
// Synchronous transfers handle libusb events themselves, so the thread runs only while
// asynchronous transfer contexts exist.
static std::mutex gEventThreadMutex;
static int gAsyncContextCount{ 0 };
static std::atomic<bool> gEventThreadRun{ false };
static std::thread gUSBProcessingThread; // single thread for processing USB callbacks

static void HandleLibusbEvents(libusb_context* context)
{
    timeval tv{};
    tv.tv_sec = 0;
    tv.tv_usec = 100000;

    while (gEventThreadRun)
    {
        int returnCode = libusb_handle_events_timeout_completed(context, &tv, nullptr);
        if (returnCode != 0)
            lime::error("libusb_handle_events: %s", libusb_strerror(static_cast<libusb_error>(returnCode)));
    }
}

static void AsyncContextRefCountIncrement()
{
    std::lock_guard<std::mutex> lock(gEventThreadMutex);
    if (++gAsyncContextCount != 1 || !gContextLibUsb)
        return;

    gEventThreadRun = true;
    gUSBProcessingThread = std::thread(HandleLibusbEvents, gContextLibUsb);
    SetOSThreadPriority(ThreadPriority::HIGHEST, ThreadPolicy::REALTIME, &gUSBProcessingThread);
#ifdef __linux__
    char threadName[16] = "limeUSB"; // limited to 16 chars, including null byte.
    pthread_setname_np(gUSBProcessingThread.native_handle(), threadName);
#endif
}

static void AsyncContextRefCountDecrement()
{
    std::lock_guard<std::mutex> lock(gEventThreadMutex);
    if (--gAsyncContextCount != 0 || !gUSBProcessingThread.joinable())
        return;

    gEventThreadRun = false;
#if defined(LIBUSB_API_VERSION) && (LIBUSB_API_VERSION >= 0x01000105)
    libusb_interrupt_event_handler(gContextLibUsb); // wake the thread instead of waiting out its poll timeout
#endif
    gUSBProcessingThread.join();
}

static int SessionRefCountIncrement()
{
    if (++activeUSBconnections == 1)
    {
        int returnCode = libusb_init(&gContextLibUsb); // Initialize the library for the session we just declared
        if (returnCode < 0)
            lime::error("UnixUsb::libusb_init Error %i", returnCode); // There was an error
#if LIBUSBX_API_VERSION < 0x01000106
        libusb_set_debug(gContextLibUsb, 3); // Set verbosity level to 3, as suggested in the documentation
#else
        libusb_set_option(gContextLibUsb,
            LIBUSB_OPTION_LOG_LEVEL,
            LIBUSB_LOG_LEVEL_INFO); // Set verbosity level to info, as suggested in the documentation
#endif
    }
    return activeUSBconnections;
}

static int SessionRefCountDecrement()
{
    if (--activeUSBconnections == 0 && gContextLibUsb)
    {
        libusb_exit(gContextLibUsb);
        gContextLibUsb = nullptr;
    }
    return activeUSBconnections;
}

void UnixUsb::process_libusbtransfer(libusb_transfer* trans)
{
    UnixUsb::AsyncContext* context = static_cast<UnixUsb::AsyncContext*>(trans->user_data);
    std::unique_lock<std::mutex> lck(context->transferLock);
    switch (trans->status)
    {
    case LIBUSB_TRANSFER_CANCELLED:
        context->bytesXfered = trans->actual_length;
        context->done.store(true);
        break;
    case LIBUSB_TRANSFER_COMPLETED:
        context->bytesXfered = trans->actual_length;
        context->done.store(true);
        break;
    case LIBUSB_TRANSFER_ERROR:
        lime::error("USB TRANSFER ERROR ep:%02X", int(trans->endpoint));
        context->bytesXfered = trans->actual_length;
        context->done.store(true);
        break;
    case LIBUSB_TRANSFER_TIMED_OUT:
        lime::warning("USB TRANSFER TIMEOUT ep:%02X", int(trans->endpoint));
        context->bytesXfered = trans->actual_length;
        context->done.store(true);
        break;
    case LIBUSB_TRANSFER_OVERFLOW:
        lime::error("USB transfer overflow ep:%02X, actual %i", int(trans->endpoint), trans->actual_length);
        context->bytesXfered = trans->actual_length;
        context->done.store(true);
        break;
    case LIBUSB_TRANSFER_STALL:
        lime::error("USB transfer stalled ep:%02X", int(trans->endpoint));
        context->done.store(true);
        break;
    case LIBUSB_TRANSFER_NO_DEVICE:
        lime::error("USB transfer no device"s);
        context->done.store(true);
        break;
    }
    lck.unlock();
    context->cv.notify_one();
}

UnixUsb::AsyncContext::AsyncContext()
    : transfer(libusb_alloc_transfer(0))
    , bytesXfered(0)
    , done{ false }
{
}

UnixUsb::AsyncContext::~AsyncContext()
{
    libusb_free_transfer(transfer);
}

void UnixUsb::AsyncContext::Reset()
{
    done.store(false);
    bytesXfered = 0;
}

static std::string GetStringDescriptor(libusb_device_handle* handle, const libusb_device_descriptor& src, uint8_t index)
{
    char ctemp[512];
    int strLen = libusb_get_string_descriptor_ascii(handle, index, reinterpret_cast<unsigned char*>(ctemp), sizeof(ctemp));

    if (strLen < 0)
    {
        lime::warning("Failed to get descriptor string"s);
        return std::string();
    }
    return std::string(ctemp);
}

static void TransferUSBDescriptor(libusb_device* device, USBDescriptor& dest, const libusb_device_descriptor& src)
{
    dest.vid = src.idVendor;
    dest.pid = src.idProduct;

    libusb_device_handle* handle;
    int openStatus = libusb_open(device, &handle);
    if (openStatus != LIBUSB_SUCCESS)
        return;

    if (src.iSerialNumber > 0)
        dest.serial = GetStringDescriptor(handle, src, src.iSerialNumber);

    if (src.iProduct > 0)
        dest.product = GetStringDescriptor(handle, src, src.iProduct);

    libusb_close(handle);
}

std::vector<USBDescriptor> UnixUsb::enumerateDevices(const std::set<IUSB::VendorProductId>& ids)
{
    std::vector<USBDescriptor> devDescriptors;

    libusb_device** devs; // used to retrieve a list of devices
    int usbDeviceCount = libusb_get_device_list(gContextLibUsb, &devs);
    if (usbDeviceCount < 0)
    {
        lime::error("UnixUsb: Failed to get libusb device list: %s", libusb_strerror(libusb_error(usbDeviceCount)));
        return devDescriptors;
    }

    for (int i = 0; i < usbDeviceCount; ++i)
    {
        libusb_device_descriptor desc{};
        int returnCode = libusb_get_device_descriptor(devs[i], &desc);
        if (returnCode < 0)
        {
            lime::error("Failed to get device description"s);
            continue;
        }

        if (ids.find({ desc.idVendor, desc.idProduct }) == ids.end())
            continue;

        USBDescriptor dest;
        TransferUSBDescriptor(devs[i], dest, desc);

        const int speed = libusb_get_device_speed(devs[i]);
        switch (speed)
        {
        case LIBUSB_SPEED_LOW:
            dest.speed = USBSpeed::USB1_0;
            break;
        case LIBUSB_SPEED_FULL:
            dest.speed = USBSpeed::USB1_1;
            break;
        case LIBUSB_SPEED_HIGH:
            dest.speed = USBSpeed::USB2_0;
            break;
        case LIBUSB_SPEED_SUPER:
            dest.speed = USBSpeed::USB3_0;
            break;
        case LIBUSB_SPEED_SUPER_PLUS:
            dest.speed = USBSpeed::USB3_1;
            break;
        default:
            dest.speed = USBSpeed::Unknown;
        }
        devDescriptors.push_back(dest);
    }
    libusb_free_device_list(devs, 1);
    return devDescriptors;
}

UnixUsb::UnixUsb()
    : dev_handle(nullptr)
{
    SessionRefCountIncrement();
}

UnixUsb::~UnixUsb()
{
    Disconnect();
    SessionRefCountDecrement();
}

bool UnixUsb::Connect(uint16_t vid, uint16_t pid, const char* serial)
{
    libusb_device** devs; // Pointer to pointer of device, used to retrieve a list of devices
    int usbDeviceCount = libusb_get_device_list(gContextLibUsb, &devs);

    if (usbDeviceCount < 0)
    {
        lime::error("libusb_get_device_list failed: %s", libusb_strerror(static_cast<libusb_error>(usbDeviceCount)));
        return false;
    }

    for (int i = 0; i < usbDeviceCount; ++i)
    {
        libusb_device_descriptor desc{};
        int returnCode = libusb_get_device_descriptor(devs[i], &desc);

        if (returnCode < 0)
        {
            lime::error("failed to get device description"s);
            continue;
        }

        if (desc.idProduct != pid || desc.idVendor != vid)
            continue;

        int openStatus = libusb_open(devs[i], &dev_handle);
        switch (openStatus)
        {
        case LIBUSB_ERROR_ACCESS:
            lime::error("Insufficient permissions to open USB device");
            break;
        case LIBUSB_ERROR_NO_MEM:
            lime::error("USB device memory allocation failed");
            break;
        case LIBUSB_ERROR_NO_DEVICE:
            lime::error("Expected device has been disconnected");
            continue;
        }

        // on any open failure dev_handle is left null, skip this device instead
        // of dereferencing it below
        if (openStatus != LIBUSB_SUCCESS)
        {
            dev_handle = nullptr;
            continue;
        }

        std::string foundSerial;
        if (desc.iSerialNumber > 0)
        {
            char data[255];
            int stringLength = libusb_get_string_descriptor_ascii(
                dev_handle, desc.iSerialNumber, reinterpret_cast<unsigned char*>(data), sizeof(data));

            if (stringLength < 0)
                lime::error("Failed to get serial number"s);
            else
                foundSerial = std::string(data, static_cast<size_t>(stringLength));
        }

        if (std::string{ serial }.empty() || std::string{ serial } == foundSerial)
            break; //found it

        libusb_close(dev_handle);
        dev_handle = nullptr;
    }

    libusb_free_device_list(devs, 1);

    if (!dev_handle)
    {
        lime::error("libusb_open failed"s);
        return false;
    }

    OpStatus status = ClaimInterface(0);
    if (status != OpStatus::Success)
    {
        Disconnect();
        return false;
    }
    return true;
}

bool UnixUsb::IsConnected()
{
    return dev_handle != nullptr;
}

void UnixUsb::Disconnect()
{
    if (dev_handle)
    {
        libusb_release_interface(dev_handle, 0);
        libusb_release_interface(dev_handle, 1);
        libusb_close(dev_handle);
    }
    dev_handle = nullptr;
}

int32_t UnixUsb::BulkTransfer(uint8_t endPointAddr, uint8_t* data, size_t length, int32_t timeout_ms)
{
    assert(data);
    if (!IsConnected())
        return static_cast<int32_t>(OpStatus::NotConnected);

    int actualTransferred = 0;
    int status = libusb_bulk_transfer(dev_handle, endPointAddr, data, length, &actualTransferred, timeout_ms);
    if (status != 0)
    {
        lime::error("UnixUsb::BulkTransfer(0x%02X) : %s, transferred: %i, expected: %" PRIuPTR,
            endPointAddr,
            libusb_error_name(status),
            actualTransferred,
            length);
    }
    return actualTransferred;
}

int32_t UnixUsb::ControlTransfer(
    int requestType, int request, int value, int index, uint8_t* data, size_t length, int32_t timeout_ms)
{
    assert(data);
    if (!IsConnected())
        return -1;
    return libusb_control_transfer(dev_handle, requestType, request, value, index, data, length, timeout_ms);
}

void* UnixUsb::AllocateAsyncContext()
{
    AsyncContextRefCountIncrement();
    return new AsyncContext();
}

OpStatus UnixUsb::BeginDataXfer(void* context, uint8_t* buffer, size_t length, uint8_t endPointAddr)
{
    assert(context);
    assert(length > 0);
    assert(buffer);
    AsyncContext* xfer = reinterpret_cast<AsyncContext*>(context);
    assert(xfer->done.load() == false);

    libusb_transfer* tr = xfer->transfer;
    libusb_fill_bulk_transfer(tr, dev_handle, endPointAddr, buffer, length, process_libusbtransfer, xfer, 0);
    xfer->done.store(false);
    xfer->bytesXfered = 0;
    int status = libusb_submit_transfer(tr);
    if (status != LIBUSB_SUCCESS)
    {
        lime::error("UnixUsb::BeginDataXfer error: %s", libusb_error_name(status));
        return OpStatus::Error;
    }
    return OpStatus::Success;
}

OpStatus UnixUsb::WaitForXfer(void* context, int32_t timeout_ms)
{
    assert(context);

    AsyncContext* xfer = reinterpret_cast<AsyncContext*>(context);
    // Blocking not to waste CPU
    std::unique_lock<std::mutex> lck(xfer->transferLock);
    bool value = xfer->cv.wait_for(lck, std::chrono::milliseconds(timeout_ms), [&]() { return xfer->done.load(); });
    return value ? OpStatus::Success : OpStatus::Timeout;
}

size_t UnixUsb::FinishDataXfer(void* context)
{
    assert(context);
    AsyncContext* xfer = reinterpret_cast<AsyncContext*>(context);
    size_t length = xfer->bytesXfered;
    xfer->Reset();
    return length;
}

OpStatus UnixUsb::AbortXfer(void* context)
{
    assert(context);
    AsyncContext* xfer = reinterpret_cast<AsyncContext*>(context);
    libusb_cancel_transfer(xfer->transfer);
    return OpStatus::Success;
}

void UnixUsb::FreeAsyncContext(void* context)
{
    assert(context);
    AsyncContext* xfer = reinterpret_cast<AsyncContext*>(context);
    delete xfer;
    AsyncContextRefCountDecrement();
}

OpStatus UnixUsb::ClaimInterface(int32_t interface_number)
{
    assert(dev_handle);
    if (libusb_kernel_driver_active(dev_handle, interface_number) == 1) // Find out if kernel driver is attached
    {
        lime::debug("libusb: kernel driver is active."s);
        int returnCode = libusb_detach_kernel_driver(dev_handle, interface_number);
        if (returnCode == LIBUSB_SUCCESS)
            lime::debug("libusb: kernel driver detached!"s);
        else
        {
            lime::error("libusb: failed to detach kernel driver, %s.", libusb_strerror(libusb_error(returnCode)));
            return OpStatus::Error;
        }
    }

    int returnCode = libusb_claim_interface(dev_handle, interface_number); // Claim interface of device
    if (returnCode != LIBUSB_SUCCESS)
    {
        lime::error("libusb: cannot claim USB interface: %s", libusb_strerror(libusb_error(returnCode)));
        return OpStatus::Error;
    }
    return OpStatus::Success;
}

void UnixUsb::FlushEndpoint()
{
    // do nothing, libusb does not have such functionality
}

} // namespace lime
