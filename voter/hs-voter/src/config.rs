//! voter/config/voter.toml (docs/fdir.md section 10): strict, every key required.

use std::path::Path;

use anyhow::{bail, Context, Result};
use serde::Deserialize;

/// The `[voter]` table.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Timing {
    /// As fast as possible: a silent replica after this long is an omission
    /// (injected hang) or a host stall.
    pub omission_timeout_s: f64,
    /// Real time: frames a replica may trail the first answer by.
    pub lag_limit_frames: u32,
    /// Real time: the bound for a replica waiting on a PLAN_TAKE.
    pub plan_wait_limit_s: f64,
    /// Resend interval for frames, stamps and controls.
    pub link_retransmit_s: f64,
    /// fsw cycle budget (the real-time deadline, the LOOP_OVERRUN threshold).
    pub cycle_budget_s: f64,
    /// The voter's share of the cycle budget.
    pub voter_share_s: f64,
    /// Wait for every replica's FswShutdownAck.
    pub shutdown_wait_s: f64,
}

/// The `[rejoin]` table (re-integration by replay, docs/fdir.md 5.8).
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Rejoin {
    /// Frames between the replay and the live tick before `live_from_tick` is set.
    pub margin_frames: u32,
    /// `live_from_tick` moves at most this often, then REJOIN_FAILED.
    pub max_moves: u32,
    /// Preallocated recording [MB].
    pub recording_mb: u32,
}

/// voter.toml.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct VoterConfig {
    /// Timing.
    pub voter: Timing,
    /// Re-integration.
    pub rejoin: Rejoin,
}

fn us(s: f64, name: &str) -> Result<u64> {
    if !(s.is_finite() && s > 0.0 && s < 3600.0) {
        bail!("{name} = {s} must be in (0, 3600) s");
    }
    Ok((s * 1e6).round() as u64)
}

impl VoterConfig {
    /// Loads and checks the file.
    pub fn load(path: &Path) -> Result<Self> {
        let text =
            std::fs::read_to_string(path).with_context(|| format!("reading {}", path.display()))?;
        let cfg: Self =
            toml::from_str(&text).with_context(|| format!("parsing {}", path.display()))?;
        cfg.check()
            .with_context(|| format!("in {}", path.display()))?;
        Ok(cfg)
    }

    fn check(&self) -> Result<()> {
        let v = &self.voter;
        us(v.omission_timeout_s, "omission_timeout_s")?;
        us(v.plan_wait_limit_s, "plan_wait_limit_s")?;
        us(v.link_retransmit_s, "link_retransmit_s")?;
        us(v.cycle_budget_s, "cycle_budget_s")?;
        us(v.voter_share_s, "voter_share_s")?;
        us(v.shutdown_wait_s, "shutdown_wait_s")?;
        if v.voter_share_s >= v.cycle_budget_s {
            bail!("voter_share_s must be below cycle_budget_s");
        }
        if v.lag_limit_frames == 0 || v.lag_limit_frames > 50 {
            bail!(
                "lag_limit_frames = {} must be in 1..=50",
                v.lag_limit_frames
            );
        }
        // The core keeps 128 frames: a PLAN_TAKE waiter may trail by the whole wait.
        if v.plan_wait_limit_s > 1.2 {
            bail!(
                "plan_wait_limit_s = {} exceeds the 1.2 s the voter's frame ring holds",
                v.plan_wait_limit_s
            );
        }
        if v.link_retransmit_s * 2.0 > v.omission_timeout_s {
            bail!("link_retransmit_s must be well below omission_timeout_s");
        }
        let r = &self.rejoin;
        if r.recording_mb == 0 || r.recording_mb > 1024 {
            bail!("recording_mb = {} must be in 1..=1024", r.recording_mb);
        }
        if r.margin_frames == 0 || r.max_moves == 0 {
            bail!("margin_frames and max_moves must be positive");
        }
        Ok(())
    }

    /// The core's configuration (no injected hang: set from the command line).
    pub fn core(&self) -> hs_voter_core::Config {
        let v = &self.voter;
        let t = |s: f64| (s * 1e6).round() as u64;
        hs_voter_core::Config {
            omission_timeout_us: t(v.omission_timeout_s),
            lag_limit_frames: v.lag_limit_frames,
            plan_wait_limit_us: t(v.plan_wait_limit_s),
            link_retransmit_us: t(v.link_retransmit_s),
            cycle_budget_us: t(v.cycle_budget_s),
            voter_share_us: t(v.voter_share_s),
            shutdown_wait_us: t(v.shutdown_wait_s),
            injected_hang_mask: 0,
        }
    }

    /// Recording size in bytes.
    pub fn recording_bytes(&self) -> usize {
        self.rejoin.recording_mb as usize * 1_000_000
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_shipped_file_loads_with_the_documented_values() {
        let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("../config/voter.toml");
        let cfg = VoterConfig::load(&path).unwrap();
        let c = cfg.core();
        assert_eq!(c.omission_timeout_us, 5_000_000);
        assert_eq!(c.lag_limit_frames, 5);
        assert_eq!(c.plan_wait_limit_us, 1_000_000);
        assert_eq!(c.link_retransmit_us, 20_000);
        assert_eq!(cfg.rejoin.margin_frames, 10);
        assert_eq!(cfg.rejoin.max_moves, 10);
        assert_eq!(cfg.recording_bytes(), 12_000_000);
    }

    #[test]
    fn unknown_and_missing_keys_are_errors() {
        let good = std::fs::read_to_string(
            Path::new(env!("CARGO_MANIFEST_DIR")).join("../config/voter.toml"),
        )
        .unwrap();
        let extra = good.replace("[rejoin]", "[rejoin]\nbogus = 1");
        assert!(toml::from_str::<VoterConfig>(&extra).is_err());
        let missing = good.replace("lag_limit_frames = 5", "");
        assert!(toml::from_str::<VoterConfig>(&missing).is_err());
    }
}
