#include <array>
#include <sstream>
#include <string>
#include <string_view>

#include <gtest/gtest.h>

#include "hoverslam/app.hpp"
#include <unistd.h>

namespace {

using hoverslam::ExitCode;

std::string repo(const char* relative) {
  return std::string(HS_REPO_ROOT) + "/" + relative;
}

TEST(App, HelpExitsCleanly) {
  std::ostringstream out;
  std::ostringstream err;
  constexpr std::array<std::string_view, 1> kArgs{"--help"};
  EXPECT_EQ(hoverslam::run(kArgs, out, err), ExitCode::kOk);
  EXPECT_NE(out.str().find("usage: hs-fsw"), std::string::npos);
  EXPECT_TRUE(err.str().empty());
}

TEST(App, VersionPrintsSchemaHash) {
  std::ostringstream out;
  std::ostringstream err;
  constexpr std::array<std::string_view, 1> kArgs{"--version"};
  EXPECT_EQ(hoverslam::run(kArgs, out, err), ExitCode::kOk);
  EXPECT_NE(out.str().find("schema 0x"), std::string::npos);
}

TEST(App, UnknownOptionIsUsageError) {
  std::ostringstream out;
  std::ostringstream err;
  constexpr std::array<std::string_view, 1> kArgs{"--bogus"};
  EXPECT_EQ(hoverslam::run(kArgs, out, err), ExitCode::kUsage);
  constexpr std::array<std::string_view, 2> kArgs2{"--bogus", "value"};
  EXPECT_EQ(hoverslam::run(kArgs2, out, err), ExitCode::kUsage);
  constexpr std::array<std::string_view, 2> kPort{"--port-base", "70000"};
  EXPECT_EQ(hoverslam::run(kPort, out, err), ExitCode::kUsage);
  constexpr std::array<std::string_view, 2> kTimeout{"--handshake-timeout", "-1"};
  EXPECT_EQ(hoverslam::run(kTimeout, out, err), ExitCode::kUsage);
}

TEST(App, DryRunLoadsAllConfiguration) {
  std::ostringstream out;
  std::ostringstream err;
  const std::string vehicle = repo("config/vehicle.toml");
  const std::string config = repo("fsw/config/fsw.toml");
  const std::string sequence = repo("config/sequences/hover_demo.toml");
  const std::array<std::string_view, 7> args{"--vehicle",  vehicle,  "--config", config,
                                             "--sequence", sequence, "--dry-run"};
  EXPECT_EQ(hoverslam::run(args, out, err), ExitCode::kOk) << err.str();
  EXPECT_NE(out.str().find("dry 800 kg"), std::string::npos) << out.str();
  EXPECT_NE(out.str().find("sequence: 2 commands"), std::string::npos) << out.str();
  // The site defaults to site.toml next to the vehicle file.
  EXPECT_NE(out.str().find("site range-a: 2 pads, launch pad 1"), std::string::npos) << out.str();
  // So does the nav tuning.
  EXPECT_NE(out.str().find("nav: lag 7 frames"), std::string::npos) << out.str();
}

TEST(App, BadSiteIsExitTwo) {
  std::ostringstream out;
  std::ostringstream err;
  const std::string vehicle = repo("config/vehicle.toml");
  const std::string config = repo("fsw/config/fsw.toml");
  const std::array<std::string_view, 7> args{"--vehicle", vehicle,  "--config", config,
                                             "--site",    vehicle,  "--dry-run"};
  EXPECT_EQ(hoverslam::run(args, out, err), ExitCode::kUsage);
  EXPECT_NE(err.str().find("'site' is missing"), std::string::npos) << err.str();
}

TEST(App, BadNavIsExitTwo) {
  std::ostringstream out;
  std::ostringstream err;
  const std::string vehicle = repo("config/vehicle.toml");
  const std::string config = repo("fsw/config/fsw.toml");
  const std::array<std::string_view, 7> args{"--vehicle", vehicle,  "--config", config,
                                             "--nav",     vehicle,  "--dry-run"};
  EXPECT_EQ(hoverslam::run(args, out, err), ExitCode::kUsage);
  EXPECT_NE(err.str().find("'nav' is missing"), std::string::npos) << err.str();
}

TEST(App, BadConfigurationIsExitTwo) {
  std::ostringstream out;
  std::ostringstream err;
  const std::string config = repo("fsw/config/fsw.toml");
  const std::array<std::string_view, 5> bad_vehicle{"--vehicle", "/nonexistent.toml", "--config",
                                                    config, "--dry-run"};
  EXPECT_EQ(hoverslam::run(bad_vehicle, out, err), ExitCode::kUsage);
  const std::string vehicle = repo("config/vehicle.toml");
  const std::array<std::string_view, 5> bad_config{"--vehicle", vehicle, "--config", vehicle,
                                                   "--dry-run"};
  EXPECT_EQ(hoverslam::run(bad_config, out, err), ExitCode::kUsage);
  const std::array<std::string_view, 7> bad_sequence{"--vehicle",  vehicle, "--config", config,
                                                     "--sequence", vehicle, "--dry-run"};
  EXPECT_EQ(hoverslam::run(bad_sequence, out, err), ExitCode::kUsage);
}

TEST(App, HandshakeTimeoutExitsThree) {
  std::ostringstream out;
  std::ostringstream err;
  const std::string vehicle = repo("config/vehicle.toml");
  const std::string config = repo("fsw/config/fsw.toml");
  const std::string port = std::to_string(60000 + ((::getpid() % 25) * 200));
  const std::array<std::string_view, 8> args{
      "--vehicle", vehicle, "--config", config, "--port-base", port, "--handshake-timeout", "0.2"};
  EXPECT_EQ(hoverslam::run(args, out, err), ExitCode::kHandshakeTimeout) << err.str();
  EXPECT_NE(out.str().find("exit 3"), std::string::npos) << out.str();
}

}  // namespace
