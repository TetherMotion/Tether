/* Golden-capture codec tests for the PNIO-CM / DCE-RPC layer: decodes
 * the real p-net IODRead frames captured from a S7-1500 CPU <-> p-net
 * device exchange and checks recovered fields against the capture's
 * documented identity.  Pure codec — no network. */
#include <gtest/gtest.h>
#include "tether/automation/profinet/PnioCm.hpp"

#include <cctype>
#include <fstream>
#include <string>
#include <vector>

using namespace tether::automation::profinet;

#ifndef PNIO_GOLDEN_DIR
#define PNIO_GOLDEN_DIR "tests/data-pnio-cm-golden"
#endif

namespace {

std::vector<uint8_t> loadHex(const std::string& path) {
    std::ifstream f(path);
    std::string line, all;
    while (std::getline(f, line)) {
        if (line.empty() || line[0] == '#') continue;
        all += line;
    }
    std::string h;
    for (char c : all)
        if (std::isxdigit((unsigned char)c)) h += c;
    std::vector<uint8_t> out;
    out.reserve(h.size() / 2);
    for (size_t i = 0; i + 1 < h.size(); i += 2)
        out.push_back(uint8_t(std::stoul(h.substr(i, 2), 0, 16)));
    return out;
}

std::string goldPath(const char* name) {
    return std::string(PNIO_GOLDEN_DIR) + "/" + name;
}

} // namespace

TEST(ProfinetCodecGolden, IodReadRequestHeaderFields) {
    auto req = loadHex(goldPath("im0_read_req.hex"));
    ASSERT_EQ(req.size(), 206u);
    PnioRpcHeader rh;
    ASSERT_TRUE(pnioDecRpcHeader(req.data() + 42, req.size() - 42, rh));
    EXPECT_TRUE(rh.ptype == PnioPtype::Request && rh.opnum == 2);
    const uint8_t* rb = req.data() + 142; /* 42 eth/ip/udp + 80 rpc + 20 ndr */
    EXPECT_EQ(uint16_t(rb[0] << 8 | rb[1]), kBlkIodReadReqHeader);
    const uint8_t* b = rb + 6;
    const size_t bl = (uint16_t(rb[2] << 8 | rb[3])) - 2;
    EXPECT_EQ(bl, 58u);
    EXPECT_EQ(uint16_t(b[0] << 8 | b[1]), 6u);
    EXPECT_EQ(uint16_t(b[28] << 8 | b[29]), kPnioIndexIm0);
    EXPECT_EQ(uint16_t(b[22] << 8 | b[23]), 0u);
    EXPECT_EQ(uint16_t(b[24] << 8 | b[25]), 1u);
}

TEST(ProfinetCodecGolden, IodReadResponseIm0Identity) {
    auto res = loadHex(goldPath("im0_read_res.hex"));
    ASSERT_EQ(res.size(), 266u);
    PnioRpcHeader rh;
    ASSERT_TRUE(pnioDecRpcHeader(res.data() + 42, res.size() - 42, rh));
    EXPECT_TRUE(rh.ptype == PnioPtype::Response && rh.opnum == 2);
    std::vector<PnioReadResRecord> rr;
    ASSERT_TRUE(pnioDecReadRes(res.data() + 142, res.size() - 142, rr));
    ASSERT_EQ(rr.size(), 1u);
    const auto& r = rr[0];
    EXPECT_TRUE(r.req.seq == 6 && r.req.index == kPnioIndexIm0 &&
                r.req.slot == 0 && r.req.subslot == 1);
    ASSERT_EQ(r.data.size(), 60u);
    PnioIm0View v;
    ASSERT_TRUE(pnioDecIm0(r.data.data(), r.data.size(), v));
    EXPECT_EQ(v.vendorId, 0x0493);
    EXPECT_EQ(v.orderId, "12345 Abcdefghijk");
    EXPECT_EQ(v.serialNumber, "007");
    EXPECT_EQ(v.hardwareRevision, 0x0003);
    EXPECT_TRUE(v.swPrefix == 'V' && v.swFunctional == 0 &&
                v.swBugFix == 2 && v.swInternal == 0);
    EXPECT_EQ(v.supported, kPnioImSupportedDap);
}

TEST(ProfinetCodecGolden, ImplicitReadVariantResponse) {
    auto resif = loadHex(goldPath("im0_read_res_if.hex"));
    std::vector<PnioReadResRecord> rr;
    ASSERT_TRUE(pnioDecReadRes(resif.data() + 142, resif.size() - 142, rr));
    ASSERT_EQ(rr.size(), 1u);
    PnioIm0View v;
    ASSERT_TRUE(pnioDecIm0(rr[0].data.data(), rr[0].data.size(), v));
    EXPECT_EQ(v.vendorId, 0x0493);
    EXPECT_EQ(v.orderId, "12345 Abcdefghijk");
}

TEST(ProfinetCodecGolden, RejectsTruncatedAndWrongType) {
    auto res = loadHex(goldPath("im0_read_res.hex"));
    std::vector<PnioReadResRecord> bad;
    EXPECT_FALSE(pnioDecReadRes(res.data() + 142, 10, bad));
    uint8_t wrong[8] = {0x00, 0x10, 0x00, 0x08, 1, 0, 0, 0};
    EXPECT_FALSE(pnioDecReadRes(wrong, sizeof wrong, bad));
}
