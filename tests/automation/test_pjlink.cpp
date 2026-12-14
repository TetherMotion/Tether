/* PJLink codec golden tests, including RFC 1321 MD5 vectors. */
#include <gtest/gtest.h>
#include "tether/automation/pjlink/Pjlink.hpp"

using namespace tether::automation::pjlink;

TEST(PjlinkCodec, Md5Rfc1321Vectors) {
    char out[33];
    md5hex("", out);
    EXPECT_STREQ(out, "d41d8cd98f00b204e9800998ecf8427e");
    md5hex("abc", out);
    EXPECT_STREQ(out, "900150983cd24fb0d6963f7d28e17f72");
    md5hex("The quick brown fox jumps over the lazy dog", out);
    EXPECT_STREQ(out, "9e107d9d372bb6826bd81d3542a419d6");
}

TEST(PjlinkCodec, Md5StreamingBoundary) {
    /* multi-block input crossing the 64-byte block boundary */
    Md5 m;
    const char* chunk = "0123456789012345678901234567890123456789"
                        "0123456789012345678901234";  /* 64 bytes */
    m.update(chunk, 30);
    m.update(chunk + 30, 34);   /* complete one block in pieces */
    uint8_t d[16];
    m.final(d);
    Md5 one;
    one.update(chunk, 64);
    uint8_t d2[16];
    one.final(d2);
    EXPECT_EQ(memcmp(d, d2, 16), 0);
}

TEST(PjlinkCodec, CmdLineGolden) {
    char line[64];
    ASSERT_TRUE(cmdLine(line, sizeof line, 1, "POWR", "1"));
    EXPECT_STREQ(line, "%1POWR 1\r");
    ASSERT_TRUE(cmdLine(line, sizeof line, 2, "INPT", "?"));
    EXPECT_STREQ(line, "%2INPT ?\r");
}

TEST(PjlinkCodec, GreetingParse) {
    char nonce[9];
    EXPECT_EQ(parseGreeting("PJLINK 1 a1b2c3d4", nonce), Greeting::Auth);
    EXPECT_STREQ(nonce, "a1b2c3d4");
    EXPECT_EQ(parseGreeting("PJLINK 0", nonce), Greeting::NoAuth);
    EXPECT_EQ(parseGreeting("PJLINK", nonce), Greeting::NoAuth);
    EXPECT_EQ(parseGreeting("HELLO 1 xxxxxxxx", nonce), Greeting::Invalid);
}

TEST(PjlinkCodec, AuthDigestDeterministic) {
    char dig[33], dig2[33];
    authDigest("a1b2c3d4", "secret", dig);
    authDigest("a1b2c3d4", "secret", dig2);
    EXPECT_STREQ(dig, dig2);
    EXPECT_EQ(strlen(dig), 32u);
    /* digest of a different password differs */
    authDigest("a1b2c3d4", "other", dig2);
    EXPECT_STRNE(dig, dig2);
}
