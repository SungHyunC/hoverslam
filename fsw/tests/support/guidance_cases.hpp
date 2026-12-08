#pragma once

// Loads the shared guidance test cases (fsw/tests/data/guidance_cases.toml) and the offline
// Clarabel reference (fsw/tests/data/guidance_reference.toml, written by tools/guidance-ref).

#include <array>
#include <cstddef>
#include <optional>
#include <string>
#include <vector>

#include <gtest/gtest.h>
#include <toml++/toml.hpp>

#include "hoverslam/config.hpp"
#include "hoverslam/guidance/pdg.hpp"
#include "hoverslam/linalg.hpp"
#include "support/repo_config.hpp"

namespace hoverslam::testing {

struct GuidanceCase {
  std::string name;
  std::string description;
  guidance::PdgInput input;
  bool expect_feasible = true;
  // Reference (Clarabel) results.
  bool ref_feasible = false;
  double ref_tf_s = 0.0;
  double ref_propellant_kg = 0.0;
  double ref_cost_mps = 0.0;
  double fine_tf_s = 0.0;
  double fine_propellant_kg = 0.0;
  std::vector<Vec3> ref_position_m;
};

struct GuidanceSuite {
  guidance::PdgLimits limits;
  std::size_t intervals = 0;
  std::vector<GuidanceCase> cases;
};

inline Vec3 vec3_of(const toml::node_view<const toml::node>& n) {
  const toml::array* a = n.as_array();
  if (a == nullptr || a->size() != 3) {
    ADD_FAILURE() << "expected a 3-vector";
    return {};
  }
  const auto at = [&](std::size_t i) { return (*a)[i].value<double>().value_or(0.0); };
  return {at(0), at(1), at(2)};
}

/// Reads both files; the limits come from the reference file, which echoes the vehicle.toml
/// values the tool used. The test checks them against vehicle.toml.
inline GuidanceSuite load_guidance_suite() {
  GuidanceSuite suite;
  const toml::table cases = toml::parse_file(repo_path("fsw/tests/data/guidance_cases.toml"));
  const toml::table ref = toml::parse_file(repo_path("fsw/tests/data/guidance_reference.toml"));
  suite.intervals = static_cast<std::size_t>(ref["intervals"].value<std::int64_t>().value_or(0));
  const auto lim = ref["limits"];
  suite.limits.g0_mps2 = lim["g0_mps2"].value<double>().value_or(0.0);
  suite.limits.isp_s = lim["isp_s"].value<double>().value_or(0.0);
  suite.limits.thrust_min_n = lim["thrust_min_n"].value<double>().value_or(0.0);
  suite.limits.thrust_max_n = lim["thrust_max_n"].value<double>().value_or(0.0);
  suite.limits.min_final_mass_kg = lim["min_final_mass_kg"].value<double>().value_or(0.0);
  suite.limits.max_tilt_rad = lim["max_tilt_rad"].value<double>().value_or(0.0);
  suite.limits.glide_slope_rad = lim["glide_slope_rad"].value<double>().value_or(0.0);
  suite.limits.max_lateral_jerk_mps3 = lim["max_lateral_jerk_mps3"].value<double>().value_or(0.0);

  const toml::array* in_cases = cases["case"].as_array();
  const toml::array* ref_cases = ref["case"].as_array();
  if (in_cases == nullptr || ref_cases == nullptr || in_cases->size() != ref_cases->size()) {
    ADD_FAILURE() << "cases and reference do not match; rerun tools/guidance-ref";
    return suite;
  }
  for (std::size_t i = 0; i < in_cases->size(); ++i) {
    const toml::table* cp = in_cases->get_as<toml::table>(i);
    const toml::table* rp = ref_cases->get_as<toml::table>(i);
    if (cp == nullptr || rp == nullptr) {
      ADD_FAILURE() << "case " << i << " is not a table";
      return suite;
    }
    const toml::table& c = *cp;
    const toml::table& r = *rp;
    GuidanceCase gc;
    gc.name = c["name"].value<std::string>().value_or("");
    gc.description = c["description"].value<std::string>().value_or("");
    gc.input.position_m = vec3_of(c["position_m"]);
    gc.input.velocity_mps = vec3_of(c["velocity_mps"]);
    gc.input.mass_kg = c["mass_kg"].value<double>().value_or(0.0);
    gc.input.target_position_m = vec3_of(c["target_position_m"]);
    gc.input.target_velocity_mps = vec3_of(c["target_velocity_mps"]);
    gc.expect_feasible = c["expect"].value<std::string>().value_or("") == "feasible";
    EXPECT_EQ(r["name"].value<std::string>().value_or(""), gc.name)
        << "reference out of date; rerun tools/guidance-ref";
    gc.ref_feasible = r["feasible"].value<bool>().value_or(false);
    if (gc.ref_feasible) {
      gc.ref_tf_s = r["optimum"]["tf_s"].value<double>().value_or(0.0);
      gc.ref_propellant_kg = r["optimum"]["propellant_kg"].value<double>().value_or(0.0);
      gc.ref_cost_mps = r["optimum"]["cost_mps"].value<double>().value_or(0.0);
      gc.fine_tf_s = r["fine_tf_s"].value<double>().value_or(0.0);
      gc.fine_propellant_kg = r["fine_propellant_kg"].value<double>().value_or(0.0);
      if (const toml::array* pos = r["optimum"]["position_m"].as_array()) {
        for (const toml::node& p : *pos) {
          gc.ref_position_m.push_back(vec3_of(toml::node_view<const toml::node>(&p)));
        }
      }
    }
    suite.cases.push_back(gc);
  }
  return suite;
}

}  // namespace hoverslam::testing
