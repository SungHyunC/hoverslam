//! Replay of a recording: deterministic processing and wall-clock scheduling.
//!
//! Replay feeds recorded datagrams through the same [`Processor`] as live
//! telemetry, using the recorded receive times as the clock. The updates are
//! therefore a pure function of the recording; speed only changes when they
//! are delivered.

use std::time::Duration;

use crate::recording::Record;
use crate::telemetry::{Processor, Update};

/// Replay speed: a multiple of real time, or as fast as possible.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Speed {
    /// `factor` times real time (1.0 = recorded pace). Must be > 0.
    Factor(f64),
    /// No waiting.
    Unpaced,
}

impl Speed {
    /// Parses `"1"`, `"4x"`, `"0.5"` or `"max"`.
    pub fn parse(s: &str) -> Result<Self, String> {
        let s = s.trim();
        if s.eq_ignore_ascii_case("max") {
            return Ok(Self::Unpaced);
        }
        let t = s.strip_suffix(['x', 'X']).unwrap_or(s);
        match t.parse::<f64>() {
            Ok(f) if f.is_finite() && f > 0.0 => Ok(Self::Factor(f)),
            _ => Err(format!(
                "invalid speed {s:?}; use a positive factor or \"max\""
            )),
        }
    }

    /// Wall-clock offset at which a record received at `rx` (relative to the
    /// first record at `first`) is delivered.
    pub fn wall_offset(self, first: Duration, rx: Duration) -> Duration {
        match self {
            Self::Unpaced => Duration::ZERO,
            Self::Factor(f) => rx.saturating_sub(first).div_f64(f),
        }
    }
}

/// Processes a whole recording, returning every update in order, plus a
/// final statistics snapshot at the last record's time.
pub fn process_all(records: &[Record], processor: &mut Processor) -> Vec<Update> {
    let mut out = Vec::new();
    for r in records {
        processor.poll(r.rx, &mut out);
        processor.ingest(r.source, r.rx, &r.bytes, &mut out);
    }
    if let Some(last) = records.last() {
        out.push(Update::Stats(processor.stats(last.rx)));
    }
    out
}

/// Feeds `records` into a station core at `speed`, stamping each with its
/// recorded receive time. Timers (LOS, statistics) are driven by recorded
/// time too, with a tick at least every [`crate::station::STATS_PERIOD`] of
/// recorded time, so a replay reproduces the live session's link view.
pub async fn run(
    records: Vec<Record>,
    speed: Speed,
    handle: crate::station::StationHandle,
) -> Result<(), tokio::sync::mpsc::error::SendError<crate::station::Input>> {
    use crate::station::{Input, STATS_PERIOD};
    let Some(first) = records.first().map(|r| r.rx) else {
        return Ok(());
    };
    let wall_start = tokio::time::Instant::now();
    let mut last_tick = first;
    for r in records {
        // Ticks through gaps in the recording, so LOS appears when it happened.
        while r.rx.saturating_sub(last_tick) > STATS_PERIOD {
            last_tick += STATS_PERIOD;
            tokio::time::sleep_until(wall_start + speed.wall_offset(first, last_tick)).await;
            handle.input.send(Input::Tick(last_tick)).await?;
        }
        tokio::time::sleep_until(wall_start + speed.wall_offset(first, r.rx)).await;
        let rx = r.rx;
        handle
            .input
            .send(Input::Datagram {
                source: r.source,
                rx,
                bytes: r.bytes,
            })
            .await?;
        if rx.saturating_sub(last_tick) >= STATS_PERIOD {
            last_tick = rx;
            handle.input.send(Input::Tick(rx)).await?;
        }
    }
    handle
        .input
        .send(Input::Tick(last_tick + STATS_PERIOD))
        .await?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parse_speeds() {
        assert_eq!(Speed::parse("1").unwrap(), Speed::Factor(1.0));
        assert_eq!(Speed::parse("4x").unwrap(), Speed::Factor(4.0));
        assert_eq!(Speed::parse("max").unwrap(), Speed::Unpaced);
        assert!(Speed::parse("0").is_err());
        assert!(Speed::parse("-2").is_err());
        assert!(Speed::parse("fast").is_err());
    }

    #[test]
    fn schedule_scales_with_speed() {
        let first = Duration::from_secs(10);
        let rx = Duration::from_secs(14);
        assert_eq!(
            Speed::Factor(1.0).wall_offset(first, rx),
            Duration::from_secs(4)
        );
        assert_eq!(
            Speed::Factor(4.0).wall_offset(first, rx),
            Duration::from_secs(1)
        );
        assert_eq!(Speed::Unpaced.wall_offset(first, rx), Duration::ZERO);
    }
}
