// Tests for src/bridge.h (rosbridge 1.py binary packets).
//   g++ -std=c++17 -Wall -Isrc tests/test_bridge.cpp -o /tmp/test_bridge && /tmp/test_bridge
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>
#include "bridge.h"

static int fails = 0;
#define CHECK(c) do { if (!(c)) { printf("FAIL line %d: %s\n", __LINE__, #c); ++fails; } } while (0)

// Same bytes as rosbridge 1.py: struct.pack("<Bfffff", ...) + xor checksum
static std::vector<uint8_t> pkt(uint8_t id, float pos, float vel, float tq, float kp, float kd) {
  std::vector<uint8_t> b(BRIDGE_PKT_LEN);
  b[0] = id;
  float v[5] = { pos, vel, tq, kp, kd };
  memcpy(&b[1], v, 20);
  uint8_t x = 0;
  for (int i = 0; i < 21; ++i) x ^= b[i];
  b[21] = x;
  return b;
}

static int count_packets(BridgeParser& p, const std::vector<uint8_t>& s, std::vector<BridgePkt>* got = nullptr) {
  int n = 0;
  BridgePkt k;
  for (uint8_t c : s)
    if (p.feed(c, k)) { ++n; if (got) got->push_back(k); }
  return n;
}

int main() {
  {   // one packet
    BridgeParser p;
    std::vector<BridgePkt> got;
    CHECK(count_packets(p, pkt(2, 0.5f, -1.25f, 0.0f, 83.0f, 4.5f), &got) == 1);
    CHECK(got.size() == 1 && got[0].id == 2 && got[0].pos == 0.5f && got[0].vel == -1.25f &&
          got[0].kp == 83.0f && got[0].kd == 4.5f);
  }
  {   // stream that starts in the middle of a packet + lost byte later: re-syncs
    BridgeParser p;
    std::vector<uint8_t> s;
    auto a = pkt(1, 0.1f, 0.2f, 3.05f, 65.0f, 3.6f);
    s.insert(s.end(), a.begin() + 7, a.end());          // tail of a packet
    for (int k = 0; k < 20; ++k) {
      auto b = pkt(1 + k % 5, 0.01f * k, 0.1f, 0.0f, 23.0f, 1.3f);
      if (k == 10) b.erase(b.begin() + 5);              // one byte lost on the wire
      s.insert(s.end(), b.begin(), b.end());
    }
    std::vector<BridgePkt> got;
    int n = count_packets(p, s, &got);
    CHECK(n >= 18 && n <= 19);                           // lost one, maybe the one after it
    bool ids_ok = true;
    for (auto& k : got) ids_ok &= (k.id >= 1 && k.id <= 5 && k.kp == 23.0f);
    CHECK(ids_ok);
  }
  {   // wrong checksum / silly values are rejected
    BridgeParser p;
    auto a = pkt(3, 0.1f, 0.0f, 0.0f, 23.5f, 1.3f);
    a[21] ^= 0x01;
    CHECK(count_packets(p, a) == 0);
    CHECK(count_packets(p, pkt(3, 1e9f, 0, 0, 23.5f, 1.3f)) == 0);      // position nonsense
    CHECK(count_packets(p, pkt(3, 0.1f, 0, 0, -5.0f, 1.3f)) == 0);      // negative kp
    CHECK(count_packets(p, pkt(0, 0.1f, 0, 0, 5.0f, 1.3f)) == 0);       // id 0
  }
  {   // typed text and tuner commands never produce a packet for motor ids 1..5
    BridgeParser p;
    const char* txt =
        "e\r a2 25.00 12.3\r a4 -10.50 0.0\r i1 kp 65\r i3 kd 1.6\r x z k 0 g p h ?\r\n"
        "\x1b[<0;40;5M\x1b[<32;41;5M\x1b[<0;42;5m a1 30\r a5 -15\r";
    std::vector<uint8_t> s;
    for (int rep = 0; rep < 200; ++rep) s.insert(s.end(), txt, txt + strlen(txt));
    std::vector<BridgePkt> got;
    count_packets(p, s, &got);
    bool ours = false;
    for (auto& k : got) ours |= (k.id >= 1 && k.id <= 5);
    CHECK(!ours);
  }
  {   // every rosbridge packet has a "binary" byte within its first 2 bytes (the id) -> keys are dropped
    CHECK(bridge_binary_byte(1) && bridge_binary_byte(5) && bridge_binary_byte(17) && bridge_binary_byte(0x00));
    CHECK(bridge_binary_byte(0x80) && bridge_binary_byte(0xBF) && bridge_binary_byte(0x7F));
    CHECK(!bridge_binary_byte('x') && !bridge_binary_byte('z') && !bridge_binary_byte('\r') &&
          !bridge_binary_byte('\n') && !bridge_binary_byte(0x1B) && !bridge_binary_byte(' '));
  }
  {   // random mid-stream starts: the longest run of printable bytes before a binary byte is short
    int worst = 0;
    srand(7);
    for (int trial = 0; trial < 2000; ++trial) {
      std::vector<uint8_t> s;
      for (int k = 0; k < 4; ++k) {
        auto b = pkt(1 + rand() % 5, (rand() % 3000 - 1500) / 1000.0f, (rand() % 2000 - 1000) / 100.0f,
                     0.0f, 23.0f, 1.3f);
        s.insert(s.end(), b.begin(), b.end());
      }
      int start = rand() % BRIDGE_PKT_LEN, run = 0;
      for (size_t i = start; i < s.size() && !bridge_binary_byte(s[i]); ++i) ++run;
      if (run > worst) worst = run;
    }
    printf("longest printable run at a random start: %d bytes\n", worst);
    CHECK(worst < 22);
  }
  if (fails) { printf("test_bridge: %d FAILED\n", fails); return 1; }
  printf("test_bridge: ALL OK\n");
  return 0;
}
