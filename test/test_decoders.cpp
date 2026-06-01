// Copyright 2026 KAIA.AI, MAKERSPET.COM
//
// Licensed under the Apache License, Version 2.0 (the "License").
//
// Hardware-free sanity test for the vendored LDS decoders, the read-byte /
// scan-point callback wiring used by lds_node, and the LD14P motor frames.
// Builds with plain g++ (no ROS):
//
//   g++ -std=c++17 -Isrc test/test_decoders.cpp -o /tmp/test_decoders && /tmp/test_decoders

#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <vector>

#include "lds.h"
#include "lds_ldrobot_ld14p.h"
#include "ld14p_motor.hpp"

using lds_ros2::ld14p::crc8;

// --- a tiny harness that mimics lds_node's byte/point plumbing ---
struct Harness
{
  std::vector<uint8_t> bytes;
  size_t idx = 0;
  std::vector<std::array<float, 3>> points;   // angle, dist, quality

  static int read_byte(const void * ctx)
  {
    auto * h = const_cast<Harness *>(reinterpret_cast<const Harness *>(ctx));
    return h->idx < h->bytes.size() ? h->bytes[h->idx++] : -1;
  }
  static void scan_point(const void * ctx, float a, float d, float q, float, bool)
  {
    const_cast<Harness *>(reinterpret_cast<const Harness *>(ctx))
      ->points.push_back({a, d, q});
  }
};

static void put_u16le(std::vector<uint8_t> & v, uint16_t x)
{
  v.push_back(x & 0xFF);
  v.push_back(x >> 8);
}

// Build one valid 47-byte LD14P packet: start 0deg, end 11deg, 12 samples of
// 1000 mm / intensity 200, with a correct poly-0x4D CRC over the first 46 bytes.
static std::vector<uint8_t> make_ld14p_packet()
{
  std::vector<uint8_t> p;
  p.push_back(0x54);                 // header
  p.push_back(0x2C);                 // ver/len
  put_u16le(p, 2160);                // speed deg/s (6 Hz)
  put_u16le(p, 0);                   // start angle x100 = 0.00 deg
  for (int i = 0; i < 12; ++i) {
    put_u16le(p, 1000);              // distance mm
    p.push_back(200);                // intensity
  }
  put_u16le(p, 1100);                // end angle x100 = 11.00 deg
  put_u16le(p, 12345);               // timestamp
  p.push_back(crc8(p.data(), 46));   // CRC over the 46 preceding bytes
  return p;
}

static int failures = 0;
#define CHECK(cond, msg) do { \
    if (!(cond)) { std::printf("FAIL: %s\n", msg); ++failures; } \
    else { std::printf("ok:   %s\n", msg); } \
  } while (0)

int main()
{
  // 1) LD14P packet decode through the real vendored decoder.
  Harness h;
  h.bytes = make_ld14p_packet();
  LDS_LDRobotLD14P lidar;
  lidar.setReadByteCallback(&Harness::read_byte);
  lidar.setScanPointCallback(&Harness::scan_point);
  while (h.idx < h.bytes.size()) {
    lidar.decode_data(&h);
  }
  CHECK(h.points.size() == 12, "LD14P packet yields 12 scan points");
  bool dist_ok = true;
  for (auto & pt : h.points) {
    if (std::lround(pt[1]) != 1000) dist_ok = false;
  }
  CHECK(dist_ok, "all 12 points report 1000 mm");
  CHECK(h.points.empty() || std::lround(h.points[0][2]) == 200,
        "intensity/quality preserved (200)");

  // A single bit flip must be caught by the CRC (no points emitted).
  Harness bad;
  bad.bytes = make_ld14p_packet();
  bad.bytes[10] ^= 0xFF;             // corrupt a distance byte
  LDS_LDRobotLD14P lidar2;
  lidar2.setReadByteCallback(&Harness::read_byte);
  lidar2.setScanPointCallback(&Harness::scan_point);
  while (bad.idx < bad.bytes.size()) {
    lidar2.decode_data(&bad);
  }
  CHECK(bad.points.empty(), "corrupted packet rejected by CRC");

  // 2) LD14P motor frames must match the documented device bytes.
  auto start = lds_ros2::ld14p::start_frame();
  const uint8_t want_start[8] = {0x54, 0xA0, 0x04, 0x00, 0x00, 0x00, 0x00, 0x5E};
  CHECK(std::equal(start.begin(), start.end(), want_start),
        "start frame == 54 A0 04 00 00 00 00 5E");

  auto stop = lds_ros2::ld14p::stop_frame();
  const uint8_t want_stop[8] = {0x54, 0xA1, 0x04, 0x00, 0x00, 0x00, 0x00, 0x4A};
  CHECK(std::equal(stop.begin(), stop.end(), want_stop),
        "stop frame == 54 A1 04 00 00 00 00 4A");

  auto speed6 = lds_ros2::ld14p::set_speed_frame(6.0);
  const uint8_t want_speed6[8] = {0x54, 0xA2, 0x04, 0x70, 0x08, 0x00, 0x00, 0xA1};
  CHECK(std::equal(speed6.begin(), speed6.end(), want_speed6),
        "set 6 Hz frame == 54 A2 04 70 08 00 00 A1");

  std::printf("\n%s\n", failures == 0 ? "ALL TESTS PASSED" : "SOME TESTS FAILED");
  return failures == 0 ? 0 : 1;
}
