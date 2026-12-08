/* IO-Link data-link codec tests: A.1.6 checksum vectors, frame
 * construction, CKS verification, DPP1 lengths, ISDU stream codec. */
#include <gtest/gtest.h>
#include "tether/automation/iolink/DataLink.hpp"

using namespace tether::automation::iolink;

TEST(IoLinkDataLink, Checksum6FoldingIsSelfChecking) {
    /* build a frame, then confirm the checksum validates when the
       CKT checksum bits are zeroed — the round-trip property the
       device side relies on */
    uint8_t frame[8];
    const uint8_t ckt = buildCkt(uint8_t(MC_READ | CH_PAGE | 0x05), 0,
                                 nullptr, 0, frame);
    EXPECT_EQ(frame[1], ckt);
    EXPECT_EQ(ckt & 0xC0, 0);           /* type 0 */
    /* validation zeroes the checksum bits before recomputing — the
       checksum octet enters the fold with bits 0-5 clear */
    const uint8_t masked[2] = {frame[0], uint8_t(frame[1] & 0xC0)};
    EXPECT_EQ(checksum6(masked, 2), ckt & 0x3F);
}

TEST(IoLinkDataLink, BuildCktCarriesMseqTypeBits) {
    uint8_t frame[8];
    const uint8_t rest[2] = {0xAA, 0xBB};
    buildCkt(CH_PROCESS, MSEQ_T2V, rest, 2, frame);
    /* MSEQ_T2V (=6) carries the variant encoding; on the wire the
       two type bits are 10b — 6<<6 truncates to exactly that */
    EXPECT_EQ(frame[1] >> 6, 2);
    EXPECT_EQ(frame[2], 0xAA);
    EXPECT_EQ(frame[3], 0xBB);
    /* type bits must not participate in the checksum comparison */
    const uint8_t ck = checksum6(frame, 4);
    EXPECT_EQ(frame[1] & 0x3F, ck);
}

TEST(IoLinkDataLink, VerifyCksAcceptsFlagsAndRejectsCorruption) {
    uint8_t reply[4] = {0x11, 0x22, 0x33, 0};
    /* compute a valid CKS with flags 0x80 (event pending) */
    uint8_t chk[4];
    memcpy(chk, reply, 3);
    chk[3] = 0x80;
    const uint8_t cks = uint8_t(0x80 | checksum6(chk, 4));
    EXPECT_TRUE(verifyCks(reply, 3, cks));
    EXPECT_FALSE(verifyCks(reply, 3, uint8_t(cks ^ 1)));
    /* single-bit corruption is detected (note: an all-ones inversion
       of a whole octet is NOT — the XOR fold is linear and every
       parity combination has an even number of bits) */
    reply[0] ^= 0x01;
    EXPECT_FALSE(verifyCks(reply, 3, cks));
}

TEST(IoLinkDataLink, PdOctetsDecodesBitAndByteCounts) {
    EXPECT_EQ(pdOctets(0x84), 4u);   /* byte-count flag: 4 octets  */
    EXPECT_EQ(pdOctets(0x04), 1u);   /* 4 bits -> 1 octet          */
    EXPECT_EQ(pdOctets(0x0C), 2u);   /* 12 bits -> 2 octets (ceil) */
    EXPECT_EQ(pdOctets(0x00), 0u);
}

TEST(IoLinkDataLink, IsduIndexLenTableA15) {
    EXPECT_EQ(isduIndexLen(0x12, 0), 1);
    EXPECT_EQ(isduIndexLen(0x12, 3), 2);
    EXPECT_EQ(isduIndexLen(0x1234, 1), 3);
}

TEST(IoLinkDataLink, IsduEncodeRequestShortRead) {
    /* read 8-bit index 0x10, no subindex: ilen 1, total 1+1+0+1=3 */
    uint8_t out[ISDU_STREAM_MAX];
    const uint32_t n = isduEncodeRequest(false, 0x10, 0, nullptr, 0,
                                         out, sizeof out);
    ASSERT_EQ(n, 3u);
    EXPECT_EQ(out[0] >> 4, 0x8 + 1);   /* read svc, ilen 1 */
    EXPECT_EQ(out[0] & 0x0F, 3);       /* direct length 3  */
    EXPECT_EQ(out[1], 0x10);
    EXPECT_EQ(out[2], uint8_t(out[0] ^ out[1]));  /* CHKPDU */
}

TEST(IoLinkDataLink, IsduEncodeRequestWrite16BitIndex) {
    const uint8_t data[2] = {0xDE, 0xAD};
    uint8_t out[ISDU_STREAM_MAX];
    const uint32_t n = isduEncodeRequest(true, 0x1234, 5, data, 2,
                                         out, sizeof out);
    /* total = 1 + 3 + 2 + 1 = 7 */
    ASSERT_EQ(n, 7u);
    EXPECT_EQ(out[0] >> 4, 3);         /* write svc, ilen 3 */
    EXPECT_EQ(out[1], 0x12);
    EXPECT_EQ(out[2], 0x34);
    EXPECT_EQ(out[3], 5);
    EXPECT_EQ(out[4], 0xDE);
    EXPECT_EQ(out[5], 0xAD);
}

TEST(IoLinkDataLink, IsduEncodeRequestRejectsReservedLength16) {
    /* write with total exactly 16 hits the reserved direct length */
    uint8_t out[ISDU_STREAM_MAX];
    const uint8_t data[12] = {};
    /* ilen 1, total = 1+1+12+1+? — construct to land on 16:
       ilen 2 -> 1+2+dlen+1 = 16 -> dlen 12 */
    EXPECT_EQ(isduEncodeRequest(true, 0x10, 1, data, 12, out, sizeof out), 0u);
}

TEST(IoLinkDataLink, IsduEncodeRequestExtendedLength) {
    uint8_t out[ISDU_STREAM_MAX];
    const uint8_t data[20] = {};
    /* ilen 1, total = 1+1+20+1 = 23 -> extended form */
    const uint32_t n = isduEncodeRequest(true, 0x10, 0, data, 20,
                                         out, sizeof out);
    ASSERT_EQ(n, 24u);  /* +1 for the ExtLen octet itself */
    EXPECT_EQ(out[0] & 0x0F, 1);
    EXPECT_EQ(out[1], 24);
}

TEST(IoLinkDataLink, IsduDecodePositiveResponse) {
    /* stream: {svc|len, data, chk} folding to zero */
    uint8_t st[5] = {0x95, 0x42, 0xFF, 0, 0};
    st[4] = uint8_t(st[0] ^ st[1] ^ st[2] ^ st[3]);
    IsduResponse r;
    ASSERT_TRUE(isduDecodeResponse(st, 5, r));
    EXPECT_FALSE(r.negative);
    /* len nibble 5 -> payload starts at 1, len = 5-1-1 = 3 */
    ASSERT_EQ(r.len, 3u);
    EXPECT_EQ(r.data[0], 0x42);
}

TEST(IoLinkDataLink, IsduDecodeNegativeResponse) {
    uint8_t st[4] = {0x43, 0x80, 0x11, 0};
    st[3] = uint8_t(st[0] ^ st[1] ^ st[2]);
    IsduResponse r;
    ASSERT_TRUE(isduDecodeResponse(st, 4, r));
    EXPECT_TRUE(r.negative);
    EXPECT_EQ(r.error, 0x8011u);
}

TEST(IoLinkDataLink, IsduDecodeDetectsChkpduCorruption) {
    uint8_t st[4] = {0x92, 0x42, 0x00, 0xFF};  /* xor != 0 */
    IsduResponse r;
    ASSERT_TRUE(isduDecodeResponse(st, 4, r));
    EXPECT_TRUE(r.negative);
    EXPECT_EQ(r.error, 0x81u);
}

TEST(IoLinkDataLink, IsduExpectedLengthForms) {
    const uint8_t direct[2] = {0x95, 0};
    EXPECT_EQ(isduExpectedLength(direct, 1).value_or(0), 5u);
    const uint8_t ext[2] = {0x91, 40};
    EXPECT_EQ(isduExpectedLength(ext, 1), std::nullopt);
    EXPECT_EQ(isduExpectedLength(ext, 2).value_or(0), 40u);
    const uint8_t bad[1] = {0x90};
    EXPECT_EQ(isduExpectedLength(bad, 1).value_or(1), 0u);
}
