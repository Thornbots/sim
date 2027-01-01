// Copyright 2026 Thornbots
//
// This program is free software: you can redistribute it and/or modify
// it under the terms of the GNU General Public License as published by
// the Free Software Foundation, either version 3 of the License, or
// (at your option) any later version.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
// GNU General Public License for more details.
//
// You should have received a copy of the GNU General Public License
// along with this program.  If not, see <https://www.gnu.org/licenses/>.

#include <gtest/gtest.h>

#include <cstring>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "sim/mcb_protocol.hpp"

namespace
{

namespace wire = sim::mcb_protocol;

uint32_t crc32(const std::vector<uint8_t> & bytes)
{
  uint32_t crc = 0xFFFFFFFFU;
  for (const uint8_t byte : bytes) {
    crc ^= byte;
    for (int bit = 0; bit < 8; ++bit) {
      crc = (crc >> 1) ^ ((crc & 1U) ? 0xEDB88320U : 0U);
    }
  }
  return ~crc;
}

uint16_t read_u16(const std::vector<uint8_t> & bytes, size_t offset)
{
  return static_cast<uint16_t>(bytes.at(offset) |
         (static_cast<uint16_t>(bytes.at(offset + 1)) << 8));
}

}  // namespace

TEST(McbProtocol, StructSizesAreTheFirmwares)
{
  EXPECT_EQ(wire::CvTarget::kSize, 13U);
  EXPECT_EQ(wire::TargetState::kSize, 80U);
  EXPECT_EQ(wire::pack(wire::TargetState{}).size(), wire::TargetState::kSize);
  EXPECT_EQ(wire::Relocalize::kSize, 8U);
  EXPECT_EQ(wire::NavGoal::kSize, 8U);
  EXPECT_EQ(wire::Pose::kSize, 25U);
  EXPECT_EQ(wire::RefSys::kSize, 11U);
  EXPECT_EQ(wire::pack(wire::CvTarget{}).size(), wire::CvTarget::kSize);
  EXPECT_EQ(wire::pack(wire::Relocalize{}).size(), wire::Relocalize::kSize);
  EXPECT_EQ(wire::pack(wire::NavGoal{}).size(), wire::NavGoal::kSize);
  EXPECT_EQ(wire::pack(wire::Pose{}).size(), wire::Pose::kSize);
  EXPECT_EQ(wire::pack(wire::RefSys{}).size(), wire::RefSys::kSize);
}

TEST(McbProtocol, CrcTablesMatchTaproot)
{
  const auto & table8 = wire::crc8_table();
  EXPECT_EQ(crc32(std::vector<uint8_t>(table8.begin(), table8.end())), 0x0D53EB11U);
  std::vector<uint8_t> bytes16;
  bytes16.reserve(512);
  for (uint16_t entry : wire::crc16_table()) {
    bytes16.push_back(static_cast<uint8_t>(entry));
    bytes16.push_back(static_cast<uint8_t>(entry >> 8));
  }
  EXPECT_EQ(crc32(bytes16), 0x0917CC20U);
}

TEST(McbProtocol, FrameLayout)
{
  const wire::Pose pose{1.0F, 2.0F, 0.5F, -0.5F, 0.05F, 3.0F, wire::kOdomPods};
  const auto bytes = wire::frame(pose);
  ASSERT_EQ(bytes.size(), wire::Pose::kSize + 9);
  EXPECT_EQ(bytes[0], 0xA5);
  EXPECT_EQ(read_u16(bytes, 1), 25);
  EXPECT_EQ(bytes[3], 0);
  EXPECT_EQ(read_u16(bytes, 5), wire::kPose);
  EXPECT_EQ(bytes[4], wire::crc8(bytes.data(), 4));
  EXPECT_EQ(read_u16(bytes, 32), wire::crc16(bytes.data(), 32));
  const auto decoded = wire::unpack<wire::Pose>(
    {bytes.begin() + 7, bytes.begin() + 32});
  EXPECT_EQ(decoded.x, pose.x);
  EXPECT_EQ(decoded.y, pose.y);
  EXPECT_EQ(decoded.vel_x, pose.vel_x);
  EXPECT_EQ(decoded.vel_y, pose.vel_y);
  EXPECT_EQ(decoded.head_pitch, pose.head_pitch);
  EXPECT_EQ(decoded.head_yaw, pose.head_yaw);
  EXPECT_EQ(decoded.odom_status, pose.odom_status);
}

TEST(McbProtocol, ParserFindsFramesInNoiseAndSplitReads)
{
  const auto a = wire::encode_frame(
    wire::kCvTarget, wire::pack(wire::CvTarget{0, 0, 2.0F, wire::kCvTargetFlagTurnToHit}));
  const auto b = wire::encode_frame(wire::kRelocalize, wire::pack(wire::Relocalize{1, 2}));
  std::vector<uint8_t> stream{0x00, 0x13};
  stream.insert(stream.end(), a.begin(), a.end());
  stream.push_back(0xFF);
  stream.insert(stream.end(), b.begin(), b.end());
  wire::DJISerial parser;
  std::vector<wire::Frame> frames;
  for (size_t i = 0; i < stream.size(); i += 5) {
    auto chunk = parser.feed(stream.data() + i, std::min<size_t>(5, stream.size() - i));
    frames.insert(frames.end(), chunk.begin(), chunk.end());
  }
  ASSERT_EQ(frames.size(), 2U);
  EXPECT_EQ(frames[0].msg_type, wire::kCvTarget);
  EXPECT_EQ(frames[1].msg_type, wire::kRelocalize);
  EXPECT_EQ(wire::unpack<wire::CvTarget>(frames[0].payload).z, 2.0F);
}

TEST(McbProtocol, ParserDropsBadCrcAndResyncs)
{
  const auto good = wire::encode_frame(wire::kNavGoal, wire::pack(wire::NavGoal{1, 2}));
  auto bad16 = good;
  bad16.back() ^= 0xFF;
  auto bad8 = good;
  bad8[4] ^= 0xFF;
  std::vector<uint8_t> stream = bad16;
  stream.insert(stream.end(), bad8.begin(), bad8.end());
  stream.insert(stream.end(), good.begin(), good.end());
  wire::DJISerial parser;
  const auto frames = parser.feed(stream);
  ASSERT_EQ(frames.size(), 1U);
  EXPECT_EQ(frames[0].msg_type, wire::kNavGoal);
  EXPECT_EQ(parser.errors().crc16, 1U);
  EXPECT_EQ(parser.errors().crc8, 1U);
}

TEST(McbProtocol, CvTargetIsThirteenBytesWithOnlyTheTwoPermissionBits)
{
  for (uint8_t flags = 0; flags < 16; ++flags) {
    const auto payload = wire::pack(wire::CvTarget{3, 1, 0.2F, flags});
    ASSERT_EQ(payload.size(), 13U);
    EXPECT_EQ(payload.back(), flags);
    EXPECT_EQ(wire::unpack<wire::CvTarget>(payload).flags, flags);
  }
  EXPECT_EQ(wire::kCvTargetFlagTypeCBasedPatrol, 0x02);
  EXPECT_EQ(wire::kCvTargetFlagTurnToHit, 0x04);
  EXPECT_EQ(wire::kCvTargetFlagsDefault, 0x06);
  EXPECT_THROW(wire::unpack<wire::CvTarget>(std::vector<uint8_t>(15)), std::invalid_argument);
}

TEST(McbProtocol, TargetStateLayoutMatchesTheContract)
{
  wire::TargetState state;
  state.center[0] = 1.0F;
  state.center[2] = 3.0F;
  state.velocity[1] = -2.0F;
  state.acceleration[2] = 0.5F;
  state.yaw = 0.25F;
  state.yaw_rate = -4.0F;
  state.radius[1] = 0.26F;
  state.z_offset[0] = 0.03F;
  state.panel[0] = 9.0F;
  state.state_age_ms = 0x1234;
  state.detection_age_ms = 0x0102;
  state.track_id = 0xBEEF;
  state.confidence = 128;
  state.flags = wire::kTargetStateFlagValid | wire::kTargetStateFlagTypeCBasedPatrol;
  const auto payload = wire::pack(state);
  ASSERT_EQ(payload.size(), 80U);
  float yaw = 0.0F, yaw_rate = 0.0F, panel_x = 0.0F;
  std::memcpy(&yaw, payload.data() + 36, 4);
  std::memcpy(&yaw_rate, payload.data() + 40, 4);
  std::memcpy(&panel_x, payload.data() + 60, 4);
  EXPECT_EQ(yaw, 0.25F);
  EXPECT_EQ(yaw_rate, -4.0F);
  EXPECT_EQ(panel_x, 9.0F);
  EXPECT_EQ(read_u16(payload, 72), 0x1234);
  EXPECT_EQ(read_u16(payload, 74), 0x0102);
  EXPECT_EQ(read_u16(payload, 76), 0xBEEF);
  EXPECT_EQ(payload[78], 128);
  EXPECT_EQ(payload[79], 0x03);
  const auto back = wire::unpack<wire::TargetState>(payload);
  EXPECT_EQ(back.center[2], 3.0F);
  EXPECT_EQ(back.velocity[1], -2.0F);
  EXPECT_EQ(back.radius[1], 0.26F);
  EXPECT_EQ(back.z_offset[0], 0.03F);
  EXPECT_EQ(back.track_id, 0xBEEF);
  EXPECT_THROW(wire::unpack<wire::TargetState>(std::vector<uint8_t>(79)), std::invalid_argument);
  EXPECT_EQ(wire::frame(state).size(), 89U);
}

TEST(McbProtocol, OpaqueDebugBlob) {
  EXPECT_EQ(sim::mcb_protocol::kDebugMaxPayload, 128u);
  using namespace sim::mcb_protocol;
  for (const auto &data : {std::vector<uint8_t>{}, std::vector<uint8_t>{0, 0xa5, 0xff},
                          std::vector<uint8_t>(kDebugMaxPayload, 0xff)}) {
    DJISerial parser;
    const auto frames = parser.feed(frame(DebugBlob{data}));
    ASSERT_EQ(frames.size(), 1u);
    EXPECT_EQ(frames[0].msg_type, kDebug);
    EXPECT_EQ(unpack<DebugBlob>(frames[0].payload).data, data);
  }
  EXPECT_THROW(pack(DebugBlob{std::vector<uint8_t>(kDebugMaxPayload + 1)}), std::length_error);
}

TEST(McbProtocol, ClearFlagStaysIndependentOfValidAndGeometry) {
  wire::TargetState state;
  state.flags = wire::kTargetStateFlagClear | wire::kTargetStateFlagValid;
  state.track_id = 789;
  const auto decoded = wire::unpack<wire::TargetState>(wire::pack(state));
  EXPECT_EQ(decoded.flags & wire::kTargetStateFlagClear, 4);
  EXPECT_EQ(decoded.flags & wire::kTargetStateFlagValid, 1);
  EXPECT_EQ(decoded.track_id, 789);
}
