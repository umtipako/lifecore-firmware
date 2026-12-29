#include <gtest/gtest.h>

#include <cstring>
#include <fstream>
#include <string>
#include <vector>

#include "LifeLineProtocol.h"

namespace {

using Bytes = std::vector<uint8_t>;

// Same fixture values as FakeWristbandConfig in
// examples/lifeline_wristband/tools/lifeline_sim.py.
class FakeHost : public LifeLineHost {
public:
  std::string name = "LifeLine-TEST";
  uint16_t batt_mv = 3950;
  uint32_t used_kb = 12, total_kb = 256;
  uint8_t sos_error = 0;   // returned by all SOS handlers

  int app_starts = 0;
  Bytes last_app_payload;
  int locations = 0;
  int32_t last_lat = 0, last_lon = 0;
  std::vector<std::pair<uint8_t, Bytes>> sos_log;

  void getSelfInfo(LifeLineSelfInfo& info) override {
    info.adv_type = 1;
    info.tx_power_dbm = 22;
    info.max_tx_power_dbm = 22;
    for (int i = 0; i < LL_PUB_KEY_SIZE; i++) info.pub_key[i] = (uint8_t)i;
    info.freq_khz = 869618;
    info.bw_hz = 62500;
    info.sf = 8;
    info.cr = 5;
    info.name = name.c_str();
  }
  uint16_t getBattMilliVolts() override { return batt_mv; }
  void getStorageKb(uint32_t& used, uint32_t& total) override { used = used_kb; total = total_kb; }
  void onAppStart(const uint8_t* payload, size_t len) override {
    app_starts++;
    last_app_payload.assign(payload, payload + len);
  }
  void onPhoneLocation(int32_t lat, int32_t lon) override {
    locations++;
    last_lat = lat;
    last_lon = lon;
  }
  uint8_t onSosAck(const uint8_t* p, size_t len) override { return logSos(LL_CMD_SOS_ACK, p, len); }
  uint8_t onSosResult(const uint8_t* p, size_t len) override { return logSos(LL_CMD_SOS_RESULT, p, len); }
  uint8_t onSosCancel(const uint8_t* p, size_t len) override { return logSos(LL_CMD_SOS_CANCEL, p, len); }

private:
  uint8_t logSos(uint8_t cmd, const uint8_t* p, size_t len) {
    sos_log.emplace_back(cmd, Bytes(p, p + len));
    return sos_error;
  }
};

// Host that keeps every LifeLineHost default.
class MinimalHost : public LifeLineHost {
public:
  void getSelfInfo(LifeLineSelfInfo& info) override { info.name = "x"; }
  uint16_t getBattMilliVolts() override { return 4100; }
};

Bytes le32(int32_t v) {
  uint32_t u = (uint32_t)v;
  return {(uint8_t)u, (uint8_t)(u >> 8), (uint8_t)(u >> 16), (uint8_t)(u >> 24)};
}

Bytes setLocation(int32_t lat, int32_t lon) {
  Bytes f = {LL_CMD_SET_LOCATION};
  Bytes a = le32(lat), b = le32(lon);
  f.insert(f.end(), a.begin(), a.end());
  f.insert(f.end(), b.begin(), b.end());
  return f;
}

int32_t readI32(const Bytes& b, size_t at) {
  return (int32_t)((uint32_t)b[at] | ((uint32_t)b[at + 1] << 8) | ((uint32_t)b[at + 2] << 16) | ((uint32_t)b[at + 3] << 24));
}

class LifeLineProtocolTest : public ::testing::Test {
protected:
  FakeHost host;
  LifeLineProtocol proto{host};

  Bytes send(const Bytes& req, size_t out_max = LL_MAX_FRAME_SIZE) {
    uint8_t out[LL_MAX_FRAME_SIZE + 16];
    memset(out, 0xAA, sizeof(out));
    size_t n = proto.handleFrame(req.data(), req.size(), out, out_max);
    for (size_t i = n; i < sizeof(out); i++) {
      EXPECT_EQ(out[i], 0xAA) << "reply wrote past its length at " << i;
    }
    return Bytes(out, out + n);
  }
};

const Bytes OK = {LL_RESP_OK};
const Bytes ERR_ILLEGAL = {LL_RESP_ERR, LL_ERR_ILLEGAL_ARG};
const Bytes ERR_UNSUPPORTED = {LL_RESP_ERR, LL_ERR_UNSUPPORTED_CMD};

}  // namespace

// ---- APP_START / SELF_INFO -------------------------------------------------

TEST_F(LifeLineProtocolTest, AppStartRepliesWithSelfInfoLayout) {
  Bytes r = send({LL_CMD_APP_START});
  ASSERT_EQ(r.size(), (size_t)LL_SELF_INFO_FIXED_LEN + host.name.size());
  EXPECT_EQ(r[0], LL_RESP_SELF_INFO);
  EXPECT_EQ(r[1], 1);    // adv_type
  EXPECT_EQ(r[2], 22);   // tx power
  EXPECT_EQ(r[3], 22);   // max tx power
  for (int i = 0; i < LL_PUB_KEY_SIZE; i++) EXPECT_EQ(r[4 + i], i);
  EXPECT_EQ(readI32(r, 36), 0);   // no location yet
  EXPECT_EQ(readI32(r, 40), 0);
  EXPECT_EQ(readI32(r, 48), 869618);
  EXPECT_EQ(readI32(r, 52), 62500);
  EXPECT_EQ(r[56], 8);
  EXPECT_EQ(r[57], 5);
  EXPECT_EQ(std::string(r.begin() + 58, r.end()), "LifeLine-TEST");
  EXPECT_EQ(host.app_starts, 1);
}

TEST_F(LifeLineProtocolTest, AppStartPassesCompanionPayloadToHost) {
  Bytes req = {LL_CMD_APP_START, 3, 0, 0, 0, 0, 0, 0, 'a', 'p', 'p'};
  Bytes r = send(req);
  EXPECT_EQ(r[0], LL_RESP_SELF_INFO);
  EXPECT_EQ(host.last_app_payload, Bytes(req.begin() + 1, req.end()));
}

TEST_F(LifeLineProtocolTest, SelfInfoNameIsTruncatedTo32Bytes) {
  host.name = std::string(40, 'N');
  Bytes r = send({LL_CMD_APP_START});
  EXPECT_EQ(r.size(), (size_t)LL_SELF_INFO_FIXED_LEN + LL_MAX_NAME_LEN);
}

TEST_F(LifeLineProtocolTest, SelfInfoNameIsTruncatedToOutputBuffer) {
  Bytes r = send({LL_CMD_APP_START}, LL_SELF_INFO_FIXED_LEN + 4);
  ASSERT_EQ(r.size(), (size_t)LL_SELF_INFO_FIXED_LEN + 4);
  EXPECT_EQ(std::string(r.begin() + 58, r.end()), "Life");
}

TEST_F(LifeLineProtocolTest, SelfInfoNeverOverflowsTinyBuffer) {
  EXPECT_EQ(send({LL_CMD_APP_START}, 10), ERR_ILLEGAL);
  EXPECT_TRUE(send({LL_CMD_APP_START}, 1).empty());
}

// ---- GET_BATT ----------------------------------------------------------------

TEST_F(LifeLineProtocolTest, GetBattReportsMillivoltsAndStorage) {
  Bytes r = send({LL_CMD_GET_BATT});
  Bytes expected = {LL_RESP_BATT, 0x6E, 0x0F, 12, 0, 0, 0, 0x00, 0x01, 0, 0};
  EXPECT_EQ(r, expected);
}

TEST_F(LifeLineProtocolTest, GetBattDefaultsStorageToZero) {
  MinimalHost minimal;
  LifeLineProtocol p(minimal);
  uint8_t req = LL_CMD_GET_BATT, out[LL_MAX_FRAME_SIZE];
  ASSERT_EQ(p.handleFrame(&req, 1, out, sizeof(out)), (size_t)LL_BATT_FRAME_LEN);
  EXPECT_EQ(out[1] | (out[2] << 8), 4100);
  for (int i = 3; i < LL_BATT_FRAME_LEN; i++) EXPECT_EQ(out[i], 0);
}

// ---- SET_LOCATION ---------------------------------------------------------------

TEST_F(LifeLineProtocolTest, SetLocationStoresAndReportsInSelfInfo) {
  EXPECT_EQ(send(setLocation(39925533, 32866287)), OK);
  EXPECT_TRUE(proto.hasPhoneLocation());
  EXPECT_EQ(proto.getPhoneLat(), 39925533);
  EXPECT_EQ(proto.getPhoneLon(), 32866287);
  EXPECT_EQ(host.locations, 1);
  EXPECT_EQ(host.last_lat, 39925533);

  Bytes r = send({LL_CMD_APP_START});
  EXPECT_EQ(readI32(r, 36), 39925533);
  EXPECT_EQ(readI32(r, 40), 32866287);
}

TEST_F(LifeLineProtocolTest, SetLocationAcceptsNegativeAndEdgeValues) {
  EXPECT_EQ(send(setLocation(-33868820, 151209296)), OK);
  EXPECT_EQ(proto.getPhoneLat(), -33868820);
  EXPECT_EQ(send(setLocation(90000000, -180000000)), OK);
  EXPECT_EQ(send(setLocation(-90000000, 180000000)), OK);
  EXPECT_EQ(proto.getPhoneLon(), 180000000);
}

TEST_F(LifeLineProtocolTest, SetLocationIgnoresTrailingAltitude) {
  Bytes f = setLocation(1, 2);
  Bytes alt = le32(1234);
  f.insert(f.end(), alt.begin(), alt.end());
  EXPECT_EQ(send(f), OK);
  EXPECT_EQ(proto.getPhoneLat(), 1);
  EXPECT_EQ(proto.getPhoneLon(), 2);
}

TEST_F(LifeLineProtocolTest, SetLocationRejectsShortFrames) {
  Bytes full = setLocation(1, 2);
  for (size_t len = 1; len < LL_SET_LOCATION_MIN_LEN; len++) {
    EXPECT_EQ(send(Bytes(full.begin(), full.begin() + len)), ERR_ILLEGAL) << "len " << len;
  }
  EXPECT_FALSE(proto.hasPhoneLocation());
  EXPECT_EQ(host.locations, 0);
}

TEST_F(LifeLineProtocolTest, SetLocationRejectsOutOfRange) {
  EXPECT_EQ(send(setLocation(90000001, 0)), ERR_ILLEGAL);
  EXPECT_EQ(send(setLocation(-90000001, 0)), ERR_ILLEGAL);
  EXPECT_EQ(send(setLocation(0, 180000001)), ERR_ILLEGAL);
  EXPECT_EQ(send(setLocation(0, -180000001)), ERR_ILLEGAL);
  EXPECT_EQ(send(setLocation(INT32_MIN, INT32_MAX)), ERR_ILLEGAL);
  EXPECT_FALSE(proto.hasPhoneLocation());
}

TEST_F(LifeLineProtocolTest, RejectedLocationKeepsPreviousOne) {
  ASSERT_EQ(send(setLocation(10, 20)), OK);
  EXPECT_EQ(send(setLocation(100000000, 20)), ERR_ILLEGAL);
  EXPECT_EQ(proto.getPhoneLat(), 10);
  EXPECT_EQ(proto.getPhoneLon(), 20);
}

TEST_F(LifeLineProtocolTest, ClearPhoneLocation) {
  ASSERT_EQ(send(setLocation(10, 20)), OK);
  proto.clearPhoneLocation();
  EXPECT_FALSE(proto.hasPhoneLocation());
  EXPECT_EQ(readI32(send({LL_CMD_APP_START}), 36), 0);
}

// ---- SOS ---------------------------------------------------------------------------

TEST_F(LifeLineProtocolTest, SosCommandsReachHostWithPayload) {
  EXPECT_EQ(send({LL_CMD_SOS_ACK}), OK);
  EXPECT_EQ(send({LL_CMD_SOS_RESULT, 1, 2}), OK);
  EXPECT_EQ(send({LL_CMD_SOS_CANCEL, 9}), OK);
  ASSERT_EQ(host.sos_log.size(), 3u);
  EXPECT_EQ(host.sos_log[0].first, LL_CMD_SOS_ACK);
  EXPECT_TRUE(host.sos_log[0].second.empty());
  EXPECT_EQ(host.sos_log[1].first, LL_CMD_SOS_RESULT);
  EXPECT_EQ(host.sos_log[1].second, Bytes({1, 2}));
  EXPECT_EQ(host.sos_log[2].first, LL_CMD_SOS_CANCEL);
  EXPECT_EQ(host.sos_log[2].second, Bytes({9}));
}

TEST_F(LifeLineProtocolTest, SosHostErrorIsReturnedAsErrFrame) {
  host.sos_error = LL_ERR_ILLEGAL_ARG;
  EXPECT_EQ(send({LL_CMD_SOS_RESULT}), ERR_ILLEGAL);
}

TEST(LifeLineProtocolDefaults, SosIsUnsupportedUnlessHostOptsIn) {
  MinimalHost minimal;
  LifeLineProtocol p(minimal);
  uint8_t out[4];
  for (uint8_t cmd : {LL_CMD_SOS_ACK, LL_CMD_SOS_RESULT, LL_CMD_SOS_CANCEL}) {
    ASSERT_EQ(p.handleFrame(&cmd, 1, out, sizeof(out)), 2u);
    EXPECT_EQ(out[0], LL_RESP_ERR);
    EXPECT_EQ(out[1], LL_ERR_UNSUPPORTED_CMD);
  }
}

// ---- malformed / unknown -------------------------------------------------------------

TEST_F(LifeLineProtocolTest, UnknownCommandsAreUnsupported) {
  for (int cmd : {0x00, 0x02, 0x03, 0x13, 0x15, 0xEF, 0xF4, 0xFF}) {
    EXPECT_EQ(send({(uint8_t)cmd, 1, 2, 3}), ERR_UNSUPPORTED) << "cmd " << cmd;
  }
}

TEST_F(LifeLineProtocolTest, EmptyOrNullFramesGetNoReply) {
  uint8_t out[8];
  EXPECT_EQ(proto.handleFrame(nullptr, 5, out, sizeof(out)), 0u);
  uint8_t req = LL_CMD_GET_BATT;
  EXPECT_EQ(proto.handleFrame(&req, 0, out, sizeof(out)), 0u);
  EXPECT_EQ(proto.handleFrame(&req, 1, nullptr, 8), 0u);
  EXPECT_EQ(host.app_starts, 0);
}

TEST_F(LifeLineProtocolTest, ErrorRepliesRespectTinyOutputBuffer) {
  EXPECT_TRUE(send({0x02}, 1).empty());
  EXPECT_EQ(send({LL_CMD_SOS_ACK}, 1), OK);
  EXPECT_TRUE(send({LL_CMD_SOS_ACK}, 0).empty());
}

// ---- golden vectors shared with tools/lifeline_sim.py ------------------------------------

namespace {

bool parseHex(const std::string& s, Bytes& out) {
  out.clear();
  int hi = -1;
  for (char c : s) {
    int v;
    if (c >= '0' && c <= '9') v = c - '0';
    else if (c >= 'a' && c <= 'f') v = c - 'a' + 10;
    else if (c >= 'A' && c <= 'F') v = c - 'A' + 10;
    else if (c == ' ' || c == '\t' || c == '\r') continue;
    else return false;
    if (hi < 0) { hi = v; } else { out.push_back((uint8_t)((hi << 4) | v)); hi = -1; }
  }
  return hi < 0;
}

std::string hex(const Bytes& b) {
  static const char* digits = "0123456789abcdef";
  std::string s;
  for (uint8_t x : b) { s += digits[x >> 4]; s += digits[x & 15]; s += ' '; }
  return s;
}

}  // namespace

TEST_F(LifeLineProtocolTest, GoldenVectorsMatchPythonReferenceModel) {
  // pio test runs from the project root
  std::ifstream in("examples/lifeline_wristband/tools/lifeline_vectors.txt");
  ASSERT_TRUE(in.is_open()) << "vectors file not found (run from the project root)";

  std::string line;
  Bytes req, expected;
  bool have_req = false;
  int count = 0, lineno = 0;
  while (std::getline(in, line)) {
    lineno++;
    if (line.empty() || line[0] == '#' || line == "\r") continue;
    ASSERT_TRUE(line[0] == '>' || line[0] == '<') << "line " << lineno;
    if (line[0] == '>') {
      ASSERT_FALSE(have_req) << "line " << lineno;
      ASSERT_TRUE(parseHex(line.substr(1), req)) << "line " << lineno;
      have_req = true;
    } else {
      ASSERT_TRUE(have_req) << "line " << lineno;
      ASSERT_TRUE(parseHex(line.substr(1), expected)) << "line " << lineno;
      EXPECT_EQ(hex(send(req)), hex(expected)) << "request " << hex(req) << "(line " << lineno << ")";
      have_req = false;
      count++;
    }
  }
  EXPECT_FALSE(have_req);
  EXPECT_GE(count, 20);
  EXPECT_EQ(host.sos_log.size(), 4u);
}

int main(int argc, char** argv) {
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
