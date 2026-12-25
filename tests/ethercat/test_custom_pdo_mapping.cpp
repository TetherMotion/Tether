#include <gtest/gtest.h>

#include <vector>

#include "tether/ethercat/CustomPDOMapping.hpp"

using namespace EtherCAT;
using OD = ObjectDictionary::ObjectDictionaryDataType;

namespace {

ObjectDictionary::ObjectDictionaryEntry makeEntry(
    uint16_t index, uint8_t subindex, const char* name,
    ObjectDictionary::ObjectDictionaryDataType type) {
    return {
        .index = index,
        .subindex = subindex,
        .name = name,
        .data_type = type,
        .default_value = 0,
        .min_value = 0,
        .max_value = 0,
        .modification_mode = ObjectDictionary::ModificationMode::ReadOnly,
        .effective_time = ObjectDictionary::EffectiveTime::Immediately,
    };
}

} // namespace

TEST(CustomPDOMapping, InfersExactBitAndByteWidths) {
    EXPECT_EQ(PDO::inferBitLength(OD::Boolean), 1);
    EXPECT_EQ(PDO::inferBitLength(OD::Unsigned8), 8);
    EXPECT_EQ(PDO::inferBitLength(OD::Unsigned16), 16);
    EXPECT_EQ(PDO::inferBitLength(OD::Unsigned24), 24);
    EXPECT_EQ(PDO::inferBitLength(OD::Unsigned32), 32);
    EXPECT_EQ(PDO::inferBitLength(OD::Real64), 64);
    EXPECT_EQ(PDO::inferBitLength(OD::OctetString), 0);

    EXPECT_EQ(inferByteSize(OD::Boolean), 1);
    EXPECT_EQ(inferByteSize(OD::Integer8), 1);
    EXPECT_EQ(inferByteSize(OD::Integer16), 2);
    EXPECT_EQ(inferByteSize(OD::Integer24), 3);
    EXPECT_EQ(inferByteSize(OD::Integer32), 4);
    EXPECT_EQ(inferByteSize(OD::Integer64), 8);
    EXPECT_EQ(inferByteSize(OD::Domain), 0);
}

TEST(CustomPDOMapping, WireCodecIsCanonical) {
    constexpr uint32_t encoded =
        PDO::encodeMappingEntryValue(0x7010, 0x02, 16);
    static_assert(encoded == 0x70100210U);

    uint16_t index = 0;
    uint8_t subindex = 0;
    uint8_t bits = 0;
    PDO::decodeMappingEntryValue(encoded, index, subindex, bits);
    EXPECT_EQ(index, 0x7010);
    EXPECT_EQ(subindex, 0x02);
    EXPECT_EQ(bits, 16);

    const auto decoded = PDO::MappingEntry::fromWireValue(encoded);
    EXPECT_EQ(decoded.index, 0x7010);
    EXPECT_EQ(decoded.subindex, 0x02);
    EXPECT_EQ(decoded.bit_length, 16);
}

TEST(CustomPDOMapping, EntryCopiesDescriptorFacts) {
    const auto object = makeEntry(0x2000, 3, "actual position", OD::Integer32);
    PDO::MappingEntry entry(object);

    EXPECT_EQ(entry.descriptor, &object);
    EXPECT_EQ(entry.index, 0x2000);
    EXPECT_EQ(entry.subindex, 3);
    EXPECT_EQ(entry.bit_length, 32);
    EXPECT_EQ(entry.byteLength(), 4);
    EXPECT_EQ(entry.wireValue(), 0x20000320U);
    EXPECT_STREQ(entry.name(), "actual position");
    EXPECT_TRUE(entry.sameObject(object));
}

TEST(CustomPDOMapping, ExplicitWidthsAreNamedByUnit) {
    const auto octet = makeEntry(0x6000, 1, "octet data", OD::OctetString);

    const PDO::MappingEntry inferred(octet);
    EXPECT_EQ(inferred.bit_length, 0);

    const auto bytes = PDO::MappingEntry::withByteLength(octet, 31);
    EXPECT_EQ(bytes.bit_length, 248);
    EXPECT_EQ(bytes.byteLength(), 31);
    EXPECT_EQ(bytes.wireValue(), 0x600001F8U);

    const auto bits = PDO::MappingEntry::withBitLength(octet, 12);
    EXPECT_EQ(bits.bit_length, 12);
    EXPECT_EQ(bits.wireValue(), 0x6000010CU);
}

TEST(CustomPDOMapping, BuilderAcceptsDescriptorsDirectly) {
    const auto control = makeEntry(0x6040, 0, "controlword", OD::Unsigned16);
    const auto target = makeEntry(0x607A, 0, "target position", OD::Integer32);

    const auto mapping = PDO::CustomMapping::rx(0x1601, {
        control,
        target,
    });

    ASSERT_TRUE(mapping.validateForWrite());
    EXPECT_EQ(mapping.pdoIndex(), 0x1601);
    EXPECT_EQ(mapping.direction(), PDO::PDODirection::RxPDO);
    EXPECT_EQ(mapping.entryCount(), 2u);
    EXPECT_EQ(mapping.totalBits(), 48u);
    EXPECT_EQ(mapping.byteLength(), 6u);
    EXPECT_TRUE(mapping.byteAddressable());

    const auto wire = mapping.wireValues();
    ASSERT_EQ(wire.size(), 2u);
    EXPECT_EQ(wire[0], 0x60400010U);
    EXPECT_EQ(wire[1], 0x607A0020U);

    const auto layout = mapping.layout();
    ASSERT_EQ(layout.size(), 2u);
    EXPECT_EQ(layout[0].bit_offset, 0u);
    EXPECT_EQ(layout[1].bit_offset, 16u);
    EXPECT_EQ(layout[1].byteOffset(), 2u);
}

TEST(CustomPDOMapping, BuilderSupportsLocalModification) {
    const auto first = makeEntry(0x6000, 0, "first", OD::Unsigned8);
    const auto middle = makeEntry(0x6001, 0, "middle", OD::Unsigned16);
    const auto replacement = makeEntry(0x6002, 0, "replacement", OD::Unsigned32);

    auto mapping = PDO::CustomMapping::tx(0x1A01);
    mapping.add(first);
    ASSERT_TRUE(mapping.insert(1, middle));
    ASSERT_EQ(mapping.find(middle), 1u);
    ASSERT_TRUE(mapping.replaceObject(middle.index, middle.subindex, replacement));
    EXPECT_EQ(mapping.find(middle), PDO::CustomMapping::npos);
    EXPECT_EQ(mapping.find(replacement), 1u);
    ASSERT_TRUE(mapping.removeObject(replacement.index, replacement.subindex));
    ASSERT_EQ(mapping.entryCount(), 1u);
    EXPECT_EQ(mapping.entries()[0].index, first.index);
}

TEST(CustomPDOMapping, ValidationFindsEmptyAndUnsizedMappings) {
    const auto unsized_object = makeEntry(0x6000, 1, "blob", OD::OctetString);

    const auto empty = PDO::CustomMapping::tx(0x1A00);
    const auto empty_validation = empty.validateForWrite();
    ASSERT_FALSE(empty_validation);
    EXPECT_EQ(empty_validation.error.code, PDO::MappingErrorCode::Empty);

    auto unsized = PDO::CustomMapping::tx(0x1A00, {unsized_object});
    const auto unsized_validation = unsized.validateForWrite();
    ASSERT_FALSE(unsized_validation);
    EXPECT_EQ(unsized_validation.error.code, PDO::MappingErrorCode::UnsizedEntry);
    EXPECT_EQ(unsized_validation.error.entry_position, 0u);

    ASSERT_TRUE(unsized.replace(0, PDO::MappingEntry::withByteLength(unsized_object, 4)));
    EXPECT_TRUE(unsized.validateForWrite());
}

TEST(CustomPDOMapping, BitPackedLayoutIsRepresentedExactly) {
    const auto flag = makeEntry(0x6000, 0, "flag", OD::Boolean);
    const auto byte = makeEntry(0x6001, 0, "byte", OD::Unsigned8);

    const auto mapping = PDO::CustomMapping::tx(0x1A00, {flag, byte});
    ASSERT_TRUE(mapping.validateForWrite());
    EXPECT_EQ(mapping.totalBits(), 9u);
    EXPECT_EQ(mapping.byteLength(), 2u);
    EXPECT_FALSE(mapping.byteAddressable());

    const auto layout = mapping.layout();
    ASSERT_EQ(layout.size(), 2u);
    EXPECT_EQ(layout[0].bit_offset, 0u);
    EXPECT_EQ(layout[1].bit_offset, 1u);
    EXPECT_FALSE(layout[1].byteAligned());
}

TEST(CustomPDOMapping, LegacyAliasAndEncoderRemainCompatible) {
    const auto object = makeEntry(0x7010, 0, "OutputCounter", OD::Unsigned32);
    CustomPDOMappingEntry entry(&object);

    EXPECT_EQ(entry.resolvedSize(), 4);
    EXPECT_EQ(entry.wireValue(), 0x70100020U);
    EXPECT_EQ(encodePDOMappingValue(&object, 4), 0x70100020U);
}
