//! `config/site.toml`: the landing pads of the test site, shared by hs-sim,
//! hs-fsw and hs-ground (docs/icd.md section 11).
//!
//! Unknown and missing keys are errors (`deny_unknown_fields`, no defaults),
//! and [`SiteConfig::validate`] applies exactly the checks of ICD section
//! 11.2, which fsw's C++ loader applies too, so the three processes can never
//! silently disagree about where a pad is.
//!
//! ```
//! let site = hs_site::SiteConfig::baseline();
//! assert_eq!(site.launch_pad().position_m, [0.0, 0.0, 0.0]);
//! assert!(site.pad(2).is_some());
//! ```

use std::path::Path;

use anyhow::{bail, ensure, Context, Result};
use serde::Deserialize;

/// Site file schema version this reader understands.
pub const SCHEMA_VERSION: u32 = 1;
/// Most pads a site may list (fsw keeps them in a fixed-size table).
pub const MAX_PADS: usize = 16;
/// Largest |east| or |north| coordinate of a pad center [m].
pub const MAX_PAD_DISTANCE_M: f64 = 1000.0;
/// Largest landing-zone radius [m].
pub const MAX_ZONE_RADIUS_M: f64 = 50.0;
/// Longest site or pad name [characters].
pub const MAX_NAME_LEN: usize = 32;

/// The name rule of ICD section 11.2, shared with fsw's loader: 1 to
/// [`MAX_NAME_LEN`] printable ASCII characters (0x20-0x7E), not all spaces.
pub fn valid_name(name: &str) -> bool {
    !name.is_empty()
        && name.len() <= MAX_NAME_LEN
        && name.bytes().all(|b| (0x20..=0x7e).contains(&b))
        && name.bytes().any(|b| b != b' ')
}

/// The whole site file.
#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SiteConfig {
    /// `[site]`
    pub site: SiteSection,
    /// `[[pad]]`, in file order.
    #[serde(rename = "pad")]
    pub pads: Vec<Pad>,
}

/// `[site]`
#[derive(Debug, Clone, PartialEq, Eq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SiteSection {
    /// Site name (informational).
    pub name: String,
    /// File schema version; this reader understands [`SCHEMA_VERSION`].
    pub schema_version: u32,
    /// Id of the pad the vehicle starts on. It must be at the origin.
    pub launch_pad_id: u8,
}

/// One `[[pad]]`.
#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Pad {
    /// Pad id, 1..=255 (`Command.pad_id`, `TelemetryState.target_pad_id`).
    pub id: u8,
    /// Pad name (unique, informational).
    pub name: String,
    /// Pad center, world ENU [m]. `z` is 0 (flat ground plane).
    pub position_m: [f64; 3],
    /// Touchdown within this horizontal distance of the center lands on the pad [m].
    pub landing_zone_radius_m: f64,
}

impl Pad {
    /// Horizontal distance from the pad center to the world point `p` [m].
    pub fn horizontal_distance_m(&self, p: [f64; 3]) -> f64 {
        // sqrt(dx² + dy²), not f64::hypot, whose last bit depends on the libm version: the
        // same as the simulator's math::hypot2 and fsw's hypot2 (linalg.hpp), which check the
        // same pad spacing (docs/sil.md, Determinism).
        let dx = p[0] - self.position_m[0];
        let dy = p[1] - self.position_m[1];
        (dx * dx + dy * dy).sqrt()
    }
}

impl SiteConfig {
    /// Reads and validates a site file.
    pub fn load(path: &Path) -> Result<Self> {
        let text = std::fs::read_to_string(path)
            .with_context(|| format!("reading site file {}", path.display()))?;
        Self::parse(&text).with_context(|| format!("in site file {}", path.display()))
    }

    /// Parses and validates site TOML text.
    pub fn parse(text: &str) -> Result<Self> {
        let cfg: Self = toml::from_str(text)?;
        cfg.validate()?;
        Ok(cfg)
    }

    /// The repository's `config/site.toml`, embedded at compile time (tests, defaults).
    pub fn baseline() -> Self {
        Self::parse(include_str!("../../../config/site.toml"))
            .expect("config/site.toml in the repository is valid")
    }

    /// The checks of docs/icd.md section 11.2.
    pub fn validate(&self) -> Result<()> {
        ensure!(
            self.site.schema_version == SCHEMA_VERSION,
            "unsupported site schema_version {} (this build reads {SCHEMA_VERSION})",
            self.site.schema_version
        );
        ensure!(
            valid_name(&self.site.name),
            "site.name must be 1 to {MAX_NAME_LEN} printable ASCII characters, not all spaces"
        );
        ensure!(!self.pads.is_empty(), "no [[pad]]");
        ensure!(
            self.pads.len() <= MAX_PADS,
            "{} pads, at most {MAX_PADS} allowed",
            self.pads.len()
        );
        for (i, pad) in self.pads.iter().enumerate() {
            ensure!(
                pad.id != 0,
                "pad {}: id 0 is reserved for \"no pad\"",
                i + 1
            );
            ensure!(
                valid_name(&pad.name),
                "pad {}: name must be 1 to {MAX_NAME_LEN} printable ASCII characters, not all spaces",
                pad.id
            );
            let [x, y, z] = pad.position_m;
            ensure!(
                x.is_finite() && y.is_finite() && z.is_finite(),
                "pad {}: position_m is not finite",
                pad.id
            );
            ensure!(
                x.abs() <= MAX_PAD_DISTANCE_M && y.abs() <= MAX_PAD_DISTANCE_M,
                "pad {}: position_m east and north must be within +/-{MAX_PAD_DISTANCE_M} m",
                pad.id
            );
            ensure!(
                z == 0.0,
                "pad {}: position_m[2] must be 0 (flat ground plane z = 0)",
                pad.id
            );
            let r = pad.landing_zone_radius_m;
            ensure!(
                r.is_finite() && r > 0.0 && r <= MAX_ZONE_RADIUS_M,
                "pad {}: landing_zone_radius_m must be in (0, {MAX_ZONE_RADIUS_M}]",
                pad.id
            );
            for other in &self.pads[..i] {
                ensure!(other.id != pad.id, "duplicate pad id {}", pad.id);
                ensure!(other.name != pad.name, "duplicate pad name `{}`", pad.name);
                let d = other.horizontal_distance_m(pad.position_m);
                ensure!(
                    d > other.landing_zone_radius_m + r,
                    "landing zones of pads {} and {} overlap",
                    other.id,
                    pad.id
                );
            }
        }
        let Some(launch) = self.pad(self.site.launch_pad_id) else {
            bail!(
                "site.launch_pad_id {} names no [[pad]]",
                self.site.launch_pad_id
            );
        };
        ensure!(
            launch.position_m == [0.0, 0.0, 0.0],
            "launch pad {} must be at the origin [0, 0, 0] (the world frame is centred on it)",
            launch.id
        );
        Ok(())
    }

    /// The pad with this id.
    pub fn pad(&self, id: u8) -> Option<&Pad> {
        self.pads.iter().find(|p| p.id == id)
    }

    /// The launch pad (exists after validation).
    pub fn launch_pad(&self) -> &Pad {
        self.pad(self.site.launch_pad_id)
            .expect("validated: launch_pad_id names a pad")
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const BASE: &str = include_str!("../../../config/site.toml");

    fn err(text: &str) -> String {
        format!("{:#}", SiteConfig::parse(text).unwrap_err())
    }

    #[test]
    fn baseline_has_launch_and_target_pads() {
        let s = SiteConfig::baseline();
        assert_eq!(s.pads.len(), 2);
        assert_eq!(s.launch_pad().id, 1);
        let target = s.pad(2).unwrap();
        assert_eq!(target.position_m, [40.0, 30.0, 0.0]);
        assert!((target.horizontal_distance_m([0.0, 0.0, 0.0]) - 50.0).abs() < 1e-12);
        assert!(s.pad(3).is_none());
    }

    #[test]
    fn names_follow_the_shared_rule() {
        assert!(valid_name("TP-1"));
        assert!(valid_name(" a "));
        assert!(valid_name(&"x".repeat(MAX_NAME_LEN)));
        for bad in ["", "   ", "\t", "pad\u{a0}", "caf\u{e9}", "a\nb"] {
            assert!(!valid_name(bad), "{bad:?}");
        }
        assert!(!valid_name(&"x".repeat(MAX_NAME_LEN + 1)));
        assert!(err(&BASE.replace("\"TP-1\"", "\"  \"")).contains("printable ASCII"));
    }

    #[test]
    fn unknown_and_missing_keys_are_rejected() {
        assert!(err(&BASE.replace("[site]", "[site]\naltitude_m = 3.0")).contains("altitude_m"));
        assert!(SiteConfig::parse(&BASE.replace("landing_zone_radius_m = 3.0 ", "")).is_err());
        assert!(err(&BASE.replace("schema_version = 1", "schema_version = 2")).contains("schema"));
    }

    #[test]
    fn bad_pads_are_rejected() {
        assert!(err(&BASE.replace("id = 2", "id = 1")).contains("duplicate pad id"));
        assert!(err(&BASE.replace("id = 2", "id = 0")).contains("reserved"));
        assert!(SiteConfig::parse(&BASE.replace("id = 2", "id = 256")).is_err());
        assert!(err(&BASE.replace("\"TP-1\"", "\"LP-1\"")).contains("duplicate pad name"));
        assert!(err(&BASE.replace("[40.0, 30.0, 0.0]", "[40.0, 30.0, 1.0]")).contains("z = 0"));
        assert!(err(&BASE.replace("[40.0, 30.0, 0.0]", "[4.0, 3.0, 0.0]")).contains("overlap"));
        assert!(err(&BASE.replace("[40.0, 30.0, 0.0]", "[4000.0, 0.0, 0.0]")).contains("within"));
        assert!(err(&BASE.replace("launch_pad_id = 1", "launch_pad_id = 2")).contains("origin"));
        assert!(err(&BASE.replace("launch_pad_id = 1", "launch_pad_id = 9")).contains("names no"));
        assert!(err(&BASE.replace(
            "landing_zone_radius_m = 3.0         # [m] touchdown",
            "landing_zone_radius_m = 0.0         # [m] touchdown"
        ))
        .contains("landing_zone_radius_m"));
    }
}
