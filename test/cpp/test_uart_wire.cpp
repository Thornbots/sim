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
#include "sim/uart_wire.hpp"

TEST(UartWire, SerializesBytesWithoutRoundingDrift) {
  sim::UartWire wire(115200);
  wire.enqueue(0, std::vector<uint8_t>(1152, 42));
  EXPECT_TRUE(wire.ready(86805).empty());
  EXPECT_EQ(wire.next_deadline_ns(), 86806);
  EXPECT_EQ(wire.ready(99'999'999).size(), 1151u);
  EXPECT_EQ(wire.ready(100'000'000).size(), 1152u);
}

TEST(UartWire, PreservesOrderAcrossBatchesAndIdleAndPartialWrites) {
  sim::UartWire wire(10000);
  wire.enqueue(10, {1, 2});
  wire.enqueue(500'010, {3});
  EXPECT_EQ(wire.ready(2'000'010), (std::vector<uint8_t>{1, 2}));
  wire.consume(1);
  EXPECT_EQ(wire.ready(3'000'010), (std::vector<uint8_t>{2, 3}));
  wire.consume(2);
  EXPECT_TRUE(wire.empty());
  wire.enqueue(10'000'000, {4});
  EXPECT_TRUE(wire.ready(10'999'999).empty());
  EXPECT_EQ(wire.ready(11'000'000), (std::vector<uint8_t>{4}));
}

TEST(UartWire, RejectsInvalidInput) {
  EXPECT_THROW(sim::UartWire(0), std::invalid_argument);
  sim::UartWire wire(115200);
  EXPECT_THROW(wire.enqueue(-1, {1}), std::invalid_argument);
  wire.enqueue(10, {1});
  EXPECT_THROW(wire.enqueue(9, {2}), std::invalid_argument);
  EXPECT_THROW(wire.consume(2), std::out_of_range);
  EXPECT_THROW(wire.enqueue(INT64_MAX, {1}), std::overflow_error);
}
