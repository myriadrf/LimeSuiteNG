#include <gtest/gtest.h>

#include "limesuiteng/DeviceHandle.h"

using namespace lime;

TEST(DeviceHandle, ParsesSerializedHandle)
{
    const DeviceHandle handle("LimeSDR XTRX, media=PCIe2x2, addr=/dev/limepcie1, serial=0123");
    EXPECT_EQ(handle.name, "LimeSDR XTRX");
    EXPECT_EQ(handle.media, "PCIe2x2");
    EXPECT_EQ(handle.addr, "/dev/limepcie1");
    EXPECT_EQ(handle.serial, "0123");
}

TEST(DeviceHandle, SerializeRoundTrips)
{
    DeviceHandle handle;
    handle.name = "LimeSDR-Micro";
    handle.media = "PCIe3x1";
    handle.addr = "/dev/limepcie0";
    handle.serial = "1D90";
    const DeviceHandle parsed(handle.Serialize());
    EXPECT_EQ(parsed.name, handle.name);
    EXPECT_EQ(parsed.media, handle.media);
    EXPECT_EQ(parsed.addr, handle.addr);
    EXPECT_EQ(parsed.serial, handle.serial);
}

TEST(DeviceHandle, KeyValueWithoutName)
{
    const DeviceHandle handle("media=USB3.0");
    EXPECT_TRUE(handle.name.empty());
    EXPECT_EQ(handle.media, "USB3.0");
}

TEST(DeviceHandle, LeadingCommaAndSpaces)
{
    const DeviceHandle handle(" , media = PCIe , serial=12 ");
    EXPECT_TRUE(handle.name.empty());
    EXPECT_EQ(handle.media, "PCIe");
    EXPECT_EQ(handle.serial, "12");
}

TEST(DeviceHandle, ExplicitNameKey)
{
    const DeviceHandle handle("name=LimeSDR Mini, addr=/dev/bus/usb/006/002");
    EXPECT_EQ(handle.name, "LimeSDR Mini");
    EXPECT_EQ(handle.addr, "/dev/bus/usb/006/002");
}

TEST(DeviceHandle, ValueKeepsEqualsSign)
{
    const DeviceHandle handle("addr=a=b");
    EXPECT_EQ(handle.addr, "a=b");
}

TEST(DeviceHandle, BareNameOnly)
{
    const DeviceHandle handle("/dev/limepcie0");
    EXPECT_EQ(handle.name, "/dev/limepcie0");
    EXPECT_TRUE(handle.media.empty());
    EXPECT_TRUE(handle.addr.empty());
}

TEST(DeviceHandle, Empty)
{
    const DeviceHandle handle("");
    EXPECT_TRUE(handle.name.empty());
    EXPECT_TRUE(handle.media.empty());
    EXPECT_TRUE(handle.addr.empty());
    EXPECT_TRUE(handle.serial.empty());
}
