//! Link status: acquisition (AOS) and loss of signal (LOS) with a timeout.
//!
//! Time is passed in explicitly as the offset since the station (or the
//! recording) started, so the same logic runs live and in replay.

use std::time::Duration;

use serde::Serialize;

/// Default time without a valid packet before declaring loss of signal.
/// fsw telemetry arrives at 50 Hz, so this is 25 missed frames.
pub const DEFAULT_LOS_TIMEOUT: Duration = Duration::from_millis(500);

/// State of one link.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "SCREAMING_SNAKE_CASE")]
pub enum LinkState {
    /// Nothing received yet.
    NoSignal,
    /// Valid packets arriving.
    Acquired,
    /// Was acquired, then nothing valid for longer than the timeout.
    Lost,
}

/// A change of link state.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LinkTransition {
    /// Acquisition of signal at this time.
    Aos(Duration),
    /// Loss of signal declared at this time (last packet + timeout).
    Los(Duration),
}

/// Summary of one link for the dashboard.
#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
pub struct LinkStatus {
    /// Current state.
    pub state: LinkState,
    /// Number of acquisitions.
    pub aos_count: u32,
    /// Number of losses.
    pub los_count: u32,
    /// Seconds since the last valid packet, if any.
    pub since_last_s: Option<f64>,
    /// Seconds the link has been in its current state, if it was ever acquired.
    pub in_state_s: Option<f64>,
}

/// Tracks one link.
#[derive(Debug, Clone)]
pub struct LinkMonitor {
    timeout: Duration,
    state: LinkState,
    last_valid: Option<Duration>,
    state_since: Option<Duration>,
    aos_count: u32,
    los_count: u32,
}

impl LinkMonitor {
    /// Monitor with the given loss-of-signal timeout.
    pub fn new(timeout: Duration) -> Self {
        Self {
            timeout,
            state: LinkState::NoSignal,
            last_valid: None,
            state_since: None,
            aos_count: 0,
            los_count: 0,
        }
    }

    /// Current state.
    pub fn state(&self) -> LinkState {
        self.state
    }

    /// A valid packet arrived at `now`. First checks for a timeout since the
    /// previous packet, so a gap in a replayed log is reported as LOS then AOS.
    pub fn on_valid(&mut self, now: Duration) -> Vec<LinkTransition> {
        let mut out = Vec::new();
        out.extend(self.poll(now));
        self.last_valid = Some(now);
        if self.state != LinkState::Acquired {
            self.state = LinkState::Acquired;
            self.state_since = Some(now);
            self.aos_count += 1;
            out.push(LinkTransition::Aos(now));
        }
        out
    }

    /// Checks the timeout at `now`.
    pub fn poll(&mut self, now: Duration) -> Option<LinkTransition> {
        let last = self.last_valid?;
        if self.state == LinkState::Acquired && now.saturating_sub(last) > self.timeout {
            let at = last + self.timeout;
            self.state = LinkState::Lost;
            self.state_since = Some(at);
            self.los_count += 1;
            return Some(LinkTransition::Los(at));
        }
        None
    }

    /// Snapshot at `now`.
    pub fn status(&self, now: Duration) -> LinkStatus {
        LinkStatus {
            state: self.state,
            aos_count: self.aos_count,
            los_count: self.los_count,
            since_last_s: self.last_valid.map(|t| now.saturating_sub(t).as_secs_f64()),
            in_state_s: self
                .state_since
                .map(|t| now.saturating_sub(t).as_secs_f64()),
        }
    }
}

impl Default for LinkMonitor {
    fn default() -> Self {
        Self::new(DEFAULT_LOS_TIMEOUT)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn ms(v: u64) -> Duration {
        Duration::from_millis(v)
    }

    #[test]
    fn acquire_then_lose_then_reacquire() {
        let mut m = LinkMonitor::new(ms(500));
        assert_eq!(m.state(), LinkState::NoSignal);
        assert_eq!(m.poll(ms(10_000)), None, "no LOS before first AOS");
        assert_eq!(m.on_valid(ms(100)), vec![LinkTransition::Aos(ms(100))]);
        assert!(m.on_valid(ms(120)).is_empty());
        assert_eq!(
            m.poll(ms(620)),
            None,
            "exactly at the timeout is not yet lost"
        );
        assert_eq!(m.poll(ms(621)), Some(LinkTransition::Los(ms(620))));
        assert_eq!(m.state(), LinkState::Lost);
        assert_eq!(m.poll(ms(2000)), None, "LOS reported once");
        assert_eq!(m.on_valid(ms(3000)), vec![LinkTransition::Aos(ms(3000))]);
        let s = m.status(ms(3100));
        assert_eq!((s.aos_count, s.los_count), (2, 1));
        assert_eq!(s.state, LinkState::Acquired);
    }

    #[test]
    fn gap_seen_only_at_next_packet_reports_los_then_aos() {
        let mut m = LinkMonitor::new(ms(500));
        m.on_valid(ms(0));
        assert_eq!(
            m.on_valid(ms(2000)),
            vec![LinkTransition::Los(ms(500)), LinkTransition::Aos(ms(2000))]
        );
    }
}
