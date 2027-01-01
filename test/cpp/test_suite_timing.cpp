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

#include "sim/suite_timing.hpp"
#include <gtest/gtest.h>
#include <sstream>
#include <string>
#include <vector>
namespace {
namespace timing = sim::suite_timing;
class SuiteTiming : public testing::Test {
protected:
  double wall = 0.0, sim = 0.0;
  void SetUp() override {
    timing::reset();
    timing::set_wall_clock_for_testing([this] { return wall; });
  }
  void TearDown() override { timing::reset(); }
};
TEST_F(SuiteTiming, GapsCountAsScored) {
  {
    timing::Suite suite("s");
    {
      timing::Phase phase("bringup");
      wall += 10.0;
    }
    timing::Case test("c");
    {
      timing::Phase phase("reset");
      wall += 2.0;
    }
    timing::set_sim_clock([this] { return sim; });
    wall += 1;
    sim += 1;
    wall += 4;
    sim += 8;
    {
      timing::Phase phase("teardown");
      timing::set_sim_clock({});
      wall += 3;
    }
  }
  const auto lines = timing::report();
  ASSERT_EQ(lines.size(), 5U);
  EXPECT_NE(lines[2].find("10.0"), std::string::npos);
  EXPECT_NE(lines[3].find("2.0"), std::string::npos);
  EXPECT_NE(lines[3].find("5.0"), std::string::npos);
  EXPECT_NE(lines[3].find("3.0"), std::string::npos);
  EXPECT_EQ(lines[3].substr(lines[3].size() - 6), "     -");
}
TEST_F(SuiteTiming, RtfUsesOnlySimTimedSpans) {
  timing::set_sim_clock([this] { return sim; });
  sim = 1;
  {
    timing::Suite suite("s");
    timing::Case test("c");
    wall += 4;
    sim += 8;
  }
  const auto lines = timing::report();
  ASSERT_EQ(lines.size(), 4U);
  EXPECT_EQ(lines[0].rfind("s:", 0), 0U);
  EXPECT_EQ(lines[2].substr(lines[2].size() - 4), "2.00");
  EXPECT_NE(lines.back().find("total"), std::string::npos);
}
TEST_F(SuiteTiming, NestedPhaseHasItsColumnAndCountsOnce) {
  {
    timing::Suite suite("s");
    {
      timing::Phase bringup("bringup");
      wall += 10;
      timing::set_sim_clock([this] { return sim; });
      sim = 1;
      {
        timing::Phase ingress("ingress");
        wall += 4;
        sim += 8;
      }
      wall += 2;
      sim += 4;
    }
    timing::Case test("c");
    wall += 6;
    sim += 12;
  }
  const auto lines = timing::report();
  ASSERT_EQ(lines.size(), 5U);
  EXPECT_NE(lines[1].find("scored   ingress  teardown"), std::string::npos) << lines[1];
  const auto fields = [](const std::string &text) {
    std::istringstream in(text);
    std::vector<std::string> out;
    for (std::string field; in >> field;) out.push_back(field);
    return out;
  };
  EXPECT_EQ(fields(lines[2]),
            (std::vector<std::string>{"(setup)", "12.0", "4.0", "16.0", "2.00"}));
  EXPECT_EQ(fields(lines.back()),
            (std::vector<std::string>{"total", "12.0", "6.0", "4.0", "22.0", "2.00"}));
}
TEST_F(SuiteTiming, ReportEmptyBeforeAnyCase) {
  EXPECT_TRUE(timing::report().empty());
}
} // namespace
