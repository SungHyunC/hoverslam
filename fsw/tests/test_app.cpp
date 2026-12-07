#include <array>
#include <sstream>
#include <string>
#include <string_view>

#include <gtest/gtest.h>

#include "hoverslam/app.hpp"

namespace {

using hoverslam::ExitCode;

TEST(App, HelpExitsCleanly) {
  std::ostringstream out;
  std::ostringstream err;
  constexpr std::array<std::string_view, 1> kArgs{"--help"};
  EXPECT_EQ(hoverslam::run(kArgs, out, err), ExitCode::kOk);
  EXPECT_NE(out.str().find("usage: hs-fsw"), std::string::npos);
  EXPECT_TRUE(err.str().empty());
}

TEST(App, UnknownOptionIsUsageError) {
  std::ostringstream out;
  std::ostringstream err;
  constexpr std::array<std::string_view, 1> kArgs{"--bogus"};
  EXPECT_EQ(hoverslam::run(kArgs, out, err), ExitCode::kUsage);
}

TEST(App, LoadsSharedVehicleConfig) {
  std::ostringstream out;
  std::ostringstream err;
  const std::string path = std::string(HS_REPO_ROOT) + "/config/vehicle.toml";
  const std::array<std::string_view, 3> args{"--vehicle", path, "--dry-run"};
  EXPECT_EQ(hoverslam::run(args, out, err), ExitCode::kOk) << err.str();
  EXPECT_NE(out.str().find("dry 800 kg"), std::string::npos) << out.str();
}

}  // namespace
