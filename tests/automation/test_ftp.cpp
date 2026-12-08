/* FTP control-channel wire codec golden tests. */
#include <gtest/gtest.h>
#include "tether/automation/ftp/Ftp.hpp"

using namespace tether::automation::ftp;

TEST(FtpCodec, ReplyCodeParse) {
    EXPECT_EQ(replyCode("227 Entering Passive Mode"), 227u);
    EXPECT_EQ(replyCode("150- opening data"), 150u);
    EXPECT_EQ(replyCode("550 nope"), 550u);
    EXPECT_EQ(replyCode("x50 bad"), 0u);
    EXPECT_EQ(replyCode("22 bad"), 0u);
    EXPECT_EQ(replyCode(nullptr), 0u);
}

TEST(FtpCodec, ReplyFinalVsContinuation) {
    EXPECT_TRUE(replyFinal("227 Entering"));
    EXPECT_FALSE(replyFinal("227-continuation"));
    EXPECT_TRUE(replyFinal("227"));
}

TEST(FtpCodec, ReplyTextExtract) {
    char out[64];
    replyText("227 Entering Passive Mode (1,2,3,4,5,6)\r\n", out, sizeof out);
    EXPECT_STREQ(out, "Entering Passive Mode (1,2,3,4,5,6)");
    replyText("227-cont", out, sizeof out);
    EXPECT_STREQ(out, "");   /* continuation lines have no text here */
}

TEST(FtpCodec, PasvTupleParse) {
    uint8_t host[4]; uint16_t port;
    ASSERT_TRUE(parsePasvTuple(
        "Entering Passive Mode (192,168,1,10,19,136).", host, &port));
    EXPECT_EQ(host[0], 192);
    EXPECT_EQ(host[3], 10);
    EXPECT_EQ(port, 19 * 256 + 136);
}

TEST(FtpCodec, PasvTupleRejectsMalformed) {
    uint8_t host[4]; uint16_t port;
    EXPECT_FALSE(parsePasvTuple("no parens here", host, &port));
    EXPECT_FALSE(parsePasvTuple("(1,2,3,4,5)", host, &port));     /* too few */
    EXPECT_FALSE(parsePasvTuple("(1,2,3,4,300,6)", host, &port)); /* port octet > 255 */
    EXPECT_FALSE(parsePasvTuple("(1,2,3,4,5,999)", host, &port)); /* p2 > 255 */
    EXPECT_FALSE(parsePasvTuple("(a,2,3,4,5,6)", host, &port));
}
