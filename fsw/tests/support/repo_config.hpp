#pragma once

// Loads the repository's shared configuration for tests (HS_REPO_ROOT is set by CMake).

#include <optional>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "hoverslam/command_sequence.hpp"
#include "hoverslam/config.hpp"

namespace hoverslam::testing {

inline std::string repo_path(const std::string& relative) {
  return std::string(HS_REPO_ROOT) + "/" + relative;
}

inline VehicleConfig repo_vehicle() {
  VehicleConfig v;
  const std::optional<std::string> error = load_vehicle_config(repo_path("config/vehicle.toml"), v);
  EXPECT_FALSE(error.has_value()) << *error;
  return v;
}

inline FswConfig repo_fsw_config() {
  FswConfig c;
  const std::optional<std::string> error = load_fsw_config(repo_path("fsw/config/fsw.toml"), c);
  EXPECT_FALSE(error.has_value()) << *error;
  return c;
}

inline SiteConfig repo_site() {
  SiteConfig site;
  const std::optional<std::string> error = load_site_config(repo_path("config/site.toml"), site);
  EXPECT_FALSE(error.has_value()) << *error;
  return site;
}

inline std::vector<SequenceEntry> sequence(const std::string& file) {
  std::vector<SequenceEntry> s;
  const std::optional<std::string> error =
      load_command_sequence(repo_path("config/sequences/" + file), s);
  EXPECT_FALSE(error.has_value()) << *error;
  return s;
}

inline std::vector<SequenceEntry> hover_demo_sequence() {
  return sequence("hover_demo.toml");
}

}  // namespace hoverslam::testing
