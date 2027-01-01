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

#include "sim/mcb_firmware.hpp"
#include <gtest/gtest.h>
#include <unistd.h>
namespace {
namespace fs = std::filesystem;
using sim::mcb_firmware::PtyLink;

class McbPtyLink : public testing::Test {
protected:
  fs::path dir;
  void SetUp() override {
    dir = fs::temp_directory_path() / ("mcb-pty-link-" + std::to_string(getpid()));
    fs::create_directory(dir);
  }
  void TearDown() override { fs::remove_all(dir); }
  std::string path(const char *name) const { return (dir / name).string(); }
};

TEST_F(McbPtyLink, DistinctLinksAreIndependent) {
  auto first = std::make_unique<PtyLink>(path("a"));
  auto second = std::make_unique<PtyLink>(path("b"));
  EXPECT_EQ(fs::read_symlink(path("a")), first->slave_name());
  EXPECT_EQ(fs::read_symlink(path("b")), second->slave_name());
  first.reset();
  EXPECT_FALSE(fs::is_symlink(path("a")));
  EXPECT_EQ(fs::read_symlink(path("b")), second->slave_name());
}

TEST_F(McbPtyLink, LiveOwnerIsNotReplaced) {
  PtyLink first(path("uart"));
  EXPECT_THROW(PtyLink second(path("uart")), std::runtime_error);
  EXPECT_EQ(fs::read_symlink(path("uart")), first.slave_name());
}

TEST_F(McbPtyLink, StaleLinkIsReplaced) {
  fs::create_symlink("/dev/pts/does-not-exist", path("uart"));
  PtyLink link(path("uart"));
  EXPECT_EQ(fs::read_symlink(path("uart")), link.slave_name());
}

// Retry until the kernel reuses the pts number; another process may grab it in between.
TEST_F(McbPtyLink, LinkToAReusedPtsIsReplaced) {
  bool reused = false;
  for (int attempt = 0; attempt < 20 && !reused; ++attempt) {
    std::string dead;
    {
      PtyLink killed(path("probe"));
      dead = killed.slave_name();
    }
    fs::create_symlink(dead, path("uart"));
    PtyLink link(path("uart"));
    EXPECT_EQ(fs::read_symlink(path("uart")), link.slave_name());
    reused = link.slave_name() == dead;
    if (!reused) {
      fs::remove(path("uart"));
    }
  }
  EXPECT_TRUE(reused) << "openpty never reused the dead pts number";
}

TEST_F(McbPtyLink, TeardownKeepsALinkItNoLongerOwns) {
  auto first = std::make_unique<PtyLink>(path("uart"));
  fs::remove(path("uart"));
  fs::create_symlink("/dev/pts/other", path("uart"));
  first.reset();
  EXPECT_EQ(fs::read_symlink(path("uart")), "/dev/pts/other");
}
}  // namespace
