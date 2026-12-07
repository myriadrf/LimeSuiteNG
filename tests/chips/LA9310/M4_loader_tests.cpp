#include <gtest/gtest.h>

#include <array>
#include <cstdint>
#include <cstring>
#include <optional>
#include <string>
#include <vector>

#include "chips/LA9310/M4_loader.h"

using namespace lime;

namespace {

constexpr uint32_t PREAMBLE = 0xAA55AA55;
constexpr uint32_t TCML = 0x1F800000;
constexpr uint32_t BYPASS_PLUGIN = 1u << 16;
constexpr uint32_t BYPASS_EDMA = 1u << 0;

// Same as the images produced by the firmware build
M4_BootHeader ValidHeader(uint32_t imageSize)
{
    return M4_BootHeader{ PREAMBLE, 0, 0, imageSize, 0, TCML, TCML + 0x201, BYPASS_PLUGIN };
}

std::vector<char> ImageWithHeader(const M4_BootHeader& header, size_t size)
{
    std::vector<char> image(size);
    std::memcpy(image.data(), &header, sizeof(header));
    return image;
}

} // namespace

TEST(M4_loader, RawImageRunsFromTCML)
{
    const std::vector<char> image(1024, 0x11);

    M4_BootHeader header;
    ASSERT_EQ(ParseM4Firmware(image, header), OpStatus::Success);

    EXPECT_EQ(header.preamble, PREAMBLE);
    EXPECT_EQ(header.plugin_size, 0u);
    EXPECT_EQ(header.plugin_offset, 0u);
    EXPECT_EQ(header.bl_size, 1024u);
    EXPECT_EQ(header.bl_src_offset, 0u);
    EXPECT_EQ(header.bl_dest, TCML);
    EXPECT_EQ(header.bl_entry, TCML);
    EXPECT_EQ(header.reserved, BYPASS_PLUGIN | BYPASS_EDMA);
}

TEST(M4_loader, RawImageShorterThanPreamble)
{
    const std::vector<char> image(2, 0x11);

    M4_BootHeader header;
    ASSERT_EQ(ParseM4Firmware(image, header), OpStatus::Success);
    EXPECT_EQ(header.bl_size, 2u);
}

TEST(M4_loader, ImageProvidesItsOwnHeader)
{
    const std::vector<char> image = ImageWithHeader(ValidHeader(1024), 1024);

    M4_BootHeader header;
    ASSERT_EQ(ParseM4Firmware(image, header), OpStatus::Success);

    EXPECT_EQ(header.bl_size, 1024u);
    EXPECT_EQ(header.bl_src_offset, 0u);
    EXPECT_EQ(header.bl_dest, TCML);
    EXPECT_EQ(header.bl_entry, TCML + 0x201);
}

TEST(M4_loader, BootCodeIsAlwaysToldToBypassEDMA)
{
    M4_BootHeader source = ValidHeader(1024);
    source.reserved = 0;
    const std::vector<char> image = ImageWithHeader(source, 1024);

    M4_BootHeader header;
    ASSERT_EQ(ParseM4Firmware(image, header), OpStatus::Success);
    EXPECT_EQ(header.reserved, BYPASS_EDMA);
}

TEST(M4_loader, RejectsEmptyImage)
{
    M4_BootHeader header;
    EXPECT_EQ(ParseM4Firmware({}, header), OpStatus::InvalidValue);
}

TEST(M4_loader, AcceptsImageThatFillsTCML)
{
    const std::vector<char> image(0x20000, 0x11);

    M4_BootHeader header;
    EXPECT_EQ(ParseM4Firmware(image, header), OpStatus::Success);
}

TEST(M4_loader, RejectsImageLargerThanTCML)
{
    const std::vector<char> image(0x20001, 0x11);

    M4_BootHeader header;
    EXPECT_EQ(ParseM4Firmware(image, header), OpStatus::InvalidValue);
}

TEST(M4_loader, RejectsTruncatedHeader)
{
    std::vector<char> image(sizeof(M4_BootHeader) - 1);
    std::memcpy(image.data(), &PREAMBLE, sizeof(PREAMBLE));

    M4_BootHeader header;
    EXPECT_EQ(ParseM4Firmware(image, header), OpStatus::InvalidValue);
}

TEST(M4_loader, RejectsFirmwareLargerThanImage)
{
    const std::vector<char> image = ImageWithHeader(ValidHeader(1025), 1024);

    M4_BootHeader header;
    EXPECT_EQ(ParseM4Firmware(image, header), OpStatus::InvalidValue);
}

TEST(M4_loader, RejectsFirmwareOffsetThatOverflows)
{
    M4_BootHeader source = ValidHeader(1024);
    source.bl_src_offset = 0xFFFFFFFF;
    const std::vector<char> image = ImageWithHeader(source, 1024);

    M4_BootHeader header;
    EXPECT_EQ(ParseM4Firmware(image, header), OpStatus::InvalidValue);
}

TEST(M4_loader, RejectsPluginOutOfBounds)
{
    M4_BootHeader source = ValidHeader(1024);
    source.plugin_size = 16;
    source.plugin_offset = 1020;
    const std::vector<char> image = ImageWithHeader(source, 1024);

    M4_BootHeader header;
    EXPECT_EQ(ParseM4Firmware(image, header), OpStatus::InvalidValue);
}

TEST(M4_loader, BootImageWithHeaderIsAccepted)
{
    const std::vector<char> image = ImageWithHeader(ValidHeader(1024), 1024);

    M4_BootHeader header;
    ASSERT_EQ(ParseM4BootImage(image, 1024, header), OpStatus::Success);
    EXPECT_EQ(header.bl_size, 1024u);
    EXPECT_EQ(header.bl_entry, TCML + 0x201);
}

TEST(M4_loader, BootImageRejectsRawBinary)
{
    const std::vector<char> image(1024, 0x11);

    M4_BootHeader header;
    EXPECT_EQ(ParseM4BootImage(image, 65532, header), OpStatus::InvalidValue);
}

TEST(M4_loader, BootImageRejectsImageShorterThanPreamble)
{
    const std::vector<char> image(2, 0x55);

    M4_BootHeader header;
    EXPECT_EQ(ParseM4BootImage(image, 65532, header), OpStatus::InvalidValue);
}

TEST(M4_loader, BootImageRejectsEmptyImage)
{
    M4_BootHeader header;
    EXPECT_EQ(ParseM4BootImage({}, 65532, header), OpStatus::InvalidValue);
}

TEST(M4_loader, BootImageRejectsImageLargerThanMemory)
{
    const std::vector<char> image = ImageWithHeader(ValidHeader(1024), 1025);

    M4_BootHeader header;
    EXPECT_EQ(ParseM4BootImage(image, 1024, header), OpStatus::OutOfRange);
}

TEST(M4_loader, BootImageRejectsFirmwareOutOfBounds)
{
    const std::vector<char> image = ImageWithHeader(ValidHeader(1025), 1024);

    M4_BootHeader header;
    EXPECT_EQ(ParseM4BootImage(image, 65532, header), OpStatus::InvalidValue);
}

TEST(M4_loader, BootImageRejectsEmptyFirmware)
{
    const std::vector<char> image = ImageWithHeader(ValidHeader(0), 1024);

    M4_BootHeader header;
    EXPECT_EQ(ParseM4BootImage(image, 65532, header), OpStatus::InvalidValue);
}

namespace {

constexpr uint32_t META_MAGIC = 0x4154454D;

// Builds the metadata block the same way the firmware build does: magic, fields padded to 4 bytes, END field
class MetadataBuilder
{
  public:
    MetadataBuilder() { Append(&META_MAGIC, sizeof(META_MAGIC)); }

    MetadataBuilder& Field(uint16_t type, const void* data, size_t size)
    {
        const size_t padded = (size + 3) & ~size_t{ 3 };
        const uint16_t next = static_cast<uint16_t>(4 + padded);
        Append(&type, sizeof(type));
        Append(&next, sizeof(next));
        Append(data, size);
        bytes.resize(bytes.size() + padded - size, 0);
        return *this;
    }

    MetadataBuilder& Raw(uint16_t type, uint16_t next)
    {
        Append(&type, sizeof(type));
        Append(&next, sizeof(next));
        return *this;
    }

    MetadataBuilder& End() { return Raw(0, 0); }

    std::vector<char> Image(size_t size = 1024) const
    {
        std::vector<char> image = ImageWithHeader(ValidHeader(static_cast<uint32_t>(size)), size);
        std::memcpy(image.data() + sizeof(M4_BootHeader), bytes.data(), bytes.size());
        return image;
    }

  private:
    void Append(const void* data, size_t size)
    {
        const char* p = static_cast<const char*>(data);
        bytes.insert(bytes.end(), p, p + size);
    }

    std::vector<char> bytes;
};

MetadataBuilder FullMetadata(uint16_t productId)
{
    const uint32_t git = 0xd02b34b2;
    const uint8_t version[4] = { 1, 2, 3, 4 };
    const char description[] = "M4 default firmware";
    MetadataBuilder builder;
    builder.Field(2, &productId, sizeof(productId))
        .Field(3, version, sizeof(version))
        .Field(1, &git, sizeof(git))
        .Field(4, description, sizeof(description))
        .End();
    return builder;
}

} // namespace

TEST(M4_loader, MetadataAllFields)
{
    const std::vector<char> image = FullMetadata(29).Image();

    std::optional<M4_FirmwareMetadata> metadata;
    ASSERT_EQ(ParseM4FirmwareMetadata(image, metadata), OpStatus::Success);
    ASSERT_TRUE(metadata.has_value());
    EXPECT_EQ(metadata->productId, 29);
    EXPECT_EQ(metadata->version, (std::array<uint8_t, 4>{ 1, 2, 3, 4 }));
    EXPECT_EQ(metadata->gitRevision, 0xd02b34b2u);
    EXPECT_EQ(metadata->description, "M4 default firmware");
}

TEST(M4_loader, MetadataNoFields)
{
    const std::vector<char> image = MetadataBuilder().End().Image();

    std::optional<M4_FirmwareMetadata> metadata;
    ASSERT_EQ(ParseM4FirmwareMetadata(image, metadata), OpStatus::Success);
    ASSERT_TRUE(metadata.has_value());
    EXPECT_FALSE(metadata->productId.has_value());
    EXPECT_FALSE(metadata->version.has_value());
    EXPECT_FALSE(metadata->gitRevision.has_value());
    EXPECT_FALSE(metadata->description.has_value());
}

TEST(M4_loader, MetadataAbsent)
{
    const std::vector<char> image = ImageWithHeader(ValidHeader(1024), 1024);

    std::optional<M4_FirmwareMetadata> metadata = M4_FirmwareMetadata{};
    ASSERT_EQ(ParseM4FirmwareMetadata(image, metadata), OpStatus::Success);
    EXPECT_FALSE(metadata.has_value());
}

TEST(M4_loader, MetadataNotReadFromRawImage)
{
    std::vector<char> image(1024, 0x11);
    std::memcpy(image.data() + sizeof(M4_BootHeader), &META_MAGIC, sizeof(META_MAGIC));

    std::optional<M4_FirmwareMetadata> metadata;
    ASSERT_EQ(ParseM4FirmwareMetadata(image, metadata), OpStatus::Success);
    EXPECT_FALSE(metadata.has_value());
}

TEST(M4_loader, MetadataSkipsUnknownFields)
{
    const uint8_t unknown[8] = {};
    const uint16_t productId = 29;
    MetadataBuilder builder;
    builder.Field(0x7FFF, unknown, sizeof(unknown)).Field(2, &productId, sizeof(productId)).End();

    std::optional<M4_FirmwareMetadata> metadata;
    ASSERT_EQ(ParseM4FirmwareMetadata(builder.Image(), metadata), OpStatus::Success);
    ASSERT_TRUE(metadata.has_value());
    EXPECT_EQ(metadata->productId, 29);
}

TEST(M4_loader, MetadataRejectsMissingEnd)
{
    const uint16_t productId = 29;
    MetadataBuilder builder;
    builder.Field(2, &productId, sizeof(productId));
    // the field list runs to the end of the image
    const std::vector<char> image = builder.Image(sizeof(M4_BootHeader) + 12);

    std::optional<M4_FirmwareMetadata> metadata;
    EXPECT_EQ(ParseM4FirmwareMetadata(image, metadata), OpStatus::InvalidValue);
    EXPECT_FALSE(metadata.has_value());
}

TEST(M4_loader, MetadataRejectsFieldThatDoesNotAdvance)
{
    const std::vector<char> image = MetadataBuilder().Raw(2, 0).End().Image();

    std::optional<M4_FirmwareMetadata> metadata;
    EXPECT_EQ(ParseM4FirmwareMetadata(image, metadata), OpStatus::InvalidValue);
}

TEST(M4_loader, MetadataRejectsUnalignedField)
{
    const std::vector<char> image = MetadataBuilder().Raw(2, 6).End().Image();

    std::optional<M4_FirmwareMetadata> metadata;
    EXPECT_EQ(ParseM4FirmwareMetadata(image, metadata), OpStatus::InvalidValue);
}

TEST(M4_loader, MetadataRejectsFieldOutOfBounds)
{
    const std::vector<char> image = MetadataBuilder().Raw(2, 0xFFFC).Image();

    std::optional<M4_FirmwareMetadata> metadata;
    EXPECT_EQ(ParseM4FirmwareMetadata(image, metadata), OpStatus::InvalidValue);
}

TEST(M4_loader, MetadataRejectsUnterminatedDescription)
{
    const char description[4] = { 'a', 'b', 'c', 'd' };
    const std::vector<char> image = MetadataBuilder().Field(4, description, sizeof(description)).End().Image();

    std::optional<M4_FirmwareMetadata> metadata;
    EXPECT_EQ(ParseM4FirmwareMetadata(image, metadata), OpStatus::InvalidValue);
}

TEST(M4_loader, MetadataRejectsShortProductId)
{
    const std::vector<char> image = MetadataBuilder().Raw(2, 4).End().Image();

    std::optional<M4_FirmwareMetadata> metadata;
    EXPECT_EQ(ParseM4FirmwareMetadata(image, metadata), OpStatus::InvalidValue);
}

TEST(M4_loader, MetadataToString)
{
    std::optional<M4_FirmwareMetadata> metadata;
    ASSERT_EQ(ParseM4FirmwareMetadata(FullMetadata(29).Image(), metadata), OpStatus::Success);
    ASSERT_TRUE(metadata.has_value());
    EXPECT_EQ(
        metadata->ToString(), "\"M4 default firmware\", version 1.2.3.4, git revision d02b34b2, product ID 29 (LimeSDR Micro)");

    metadata->gitRevision = 0;
    EXPECT_NE(metadata->ToString().find("git revision unknown"), std::string::npos);
    EXPECT_EQ(M4_FirmwareMetadata{}.ToString(), "no fields");
}

TEST(M4_loader, VerifyMetadataAcceptsMatchingProduct)
{
    EXPECT_EQ(VerifyM4FirmwareMetadata(FullMetadata(29).Image(), 29), OpStatus::Success);
}

TEST(M4_loader, VerifyMetadataRejectsOtherProduct)
{
    EXPECT_EQ(VerifyM4FirmwareMetadata(FullMetadata(27).Image(), 29), OpStatus::InvalidValue);
}

TEST(M4_loader, VerifyMetadataForcedAcceptsOtherProduct)
{
    EXPECT_EQ(VerifyM4FirmwareMetadata(FullMetadata(27).Image(), 29, true), OpStatus::Success);
}

TEST(M4_loader, VerifyMetadataAcceptsImageWithoutProduct)
{
    EXPECT_EQ(VerifyM4FirmwareMetadata(MetadataBuilder().End().Image(), 29), OpStatus::Success);
}

TEST(M4_loader, VerifyMetadataAcceptsImageWithoutMetadata)
{
    EXPECT_EQ(VerifyM4FirmwareMetadata(ImageWithHeader(ValidHeader(1024), 1024), 29), OpStatus::Success);
    EXPECT_EQ(VerifyM4FirmwareMetadata(std::vector<char>(1024, 0x11), 29), OpStatus::Success);
}

TEST(M4_loader, VerifyMetadataIgnoresMalformedBlock)
{
    EXPECT_EQ(VerifyM4FirmwareMetadata(MetadataBuilder().Raw(2, 0).Image(), 29), OpStatus::Success);
}
