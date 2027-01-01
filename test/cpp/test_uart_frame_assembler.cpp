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
#include "sim/uart_frame_assembler.hpp"

TEST(UartFrameAssembler, CapturesFirstByteAcrossSplitAndCoalescedFrames) {
  const auto a = sim::mcb_protocol::encode_frame(sim::mcb_protocol::kPing, {42}, 255);
  const auto b = sim::mcb_protocol::encode_frame(sim::mcb_protocol::kPing, {43}, 0);
  sim::UartFrameAssembler assembler;
  EXPECT_TRUE(assembler.feed(a.data(), 3, 100).empty());
  std::vector<uint8_t> rest(a.begin() + 3, a.end());
  rest.insert(rest.end(), b.begin(), b.end());
  const auto frames = assembler.feed(rest.data(), rest.size(), 200);
  ASSERT_EQ(frames.size(), 2u);
  EXPECT_EQ(frames[0].id, 1u);
  EXPECT_EQ(frames[0].capture_ns, 100);
  EXPECT_EQ(frames[0].bytes, a);
  EXPECT_EQ(frames[1].id, 2u);
  EXPECT_EQ(frames[1].capture_ns, 200);
  EXPECT_EQ(frames[1].bytes, b);
}

TEST(UartFrameAssembler, RejectsMalformedAndUnsupportedFrames) {
  auto frame = sim::mcb_protocol::encode_frame(sim::mcb_protocol::kPing, {42});
  frame.back() ^= 1;
  sim::UartFrameAssembler corrupt;
  EXPECT_THROW(corrupt.feed(frame.data(), frame.size(), 1), std::runtime_error);
  const auto valid = sim::mcb_protocol::encode_frame(sim::mcb_protocol::kPing, {42});
  EXPECT_THROW(corrupt.feed(valid.data(), valid.size(), 2), std::runtime_error);
  frame = sim::mcb_protocol::encode_frame(sim::mcb_protocol::kNavGoal, std::vector<uint8_t>(8));
  sim::UartFrameAssembler unsupported;
  EXPECT_THROW(unsupported.feed(frame.data(), frame.size(), 1), std::runtime_error);
  frame[0] = 0;
  sim::UartFrameAssembler bad_start;
  EXPECT_THROW(bad_start.feed(frame.data(), frame.size(), 1), std::runtime_error);
}
