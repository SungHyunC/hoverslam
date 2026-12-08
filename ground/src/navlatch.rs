//! NAV_INVALID episodes, latched in the station until an operator
//! acknowledges them.
//!
//! An episode can last a single GNSS reset (a few seconds), less than a
//! glance away from the screen. The station sees every `TelemetryState`, so
//! it keeps the episodes rather than the page: a reload, a second operator,
//! a reconnect long after the telemetry backlog has moved on, or an fsw
//! restart (MET reset) must all still show an episode nobody acknowledged.
//! Only `POST /api/nav-ack` clears it. A restart of the station itself
//! forgets them; the recording and its events still hold every episode.

use serde::Serialize;

/// One INVALID episode.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct Episode {
    /// Station-assigned id, increasing.
    pub id: u32,
    /// MET of the first INVALID state, s.
    pub start_met_s: f64,
    /// MET of the first state after it that was not INVALID; `None` while it
    /// lasts. After an fsw restart this is the last MET seen before it.
    pub end_met_s: Option<f64>,
    /// Station time of the first INVALID state, s (unambiguous across fsw
    /// restarts, where MET starts over).
    pub start_rx_s: f64,
    /// The episode ended because fsw restarted (MET went back), not because
    /// the filter recovered.
    pub ended_by_restart: bool,
}

/// MET step back that counts as an fsw restart, s.
const RESTART_S: f64 = 1.0;

/// The latch: the ongoing episode, if any, and every ended episode not yet
/// acknowledged, oldest first.
#[derive(Debug, Default)]
pub struct InvalidLatch {
    episodes: Vec<Episode>,
    next_id: u32,
    last_met_s: Option<f64>,
}

impl InvalidLatch {
    /// Feeds one state; returns true if the episode list changed.
    pub fn on_state(&mut self, met_s: f64, rx_s: f64, invalid: bool) -> bool {
        let mut changed = false;
        if let Some(last) = self.last_met_s {
            if met_s < last - RESTART_S {
                if let Some(e) = self.open_mut() {
                    e.end_met_s = Some(last);
                    e.ended_by_restart = true;
                    changed = true;
                }
            }
        }
        self.last_met_s = Some(met_s);
        match (invalid, self.open_mut()) {
            (true, None) => {
                self.next_id += 1;
                self.episodes.push(Episode {
                    id: self.next_id,
                    start_met_s: met_s,
                    end_met_s: None,
                    start_rx_s: rx_s,
                    ended_by_restart: false,
                });
                true
            }
            (false, Some(e)) => {
                e.end_met_s = Some(met_s);
                true
            }
            _ => changed,
        }
    }

    fn open_mut(&mut self) -> Option<&mut Episode> {
        self.episodes.last_mut().filter(|e| e.end_met_s.is_none())
    }

    /// The ongoing episode (if any) and every unacknowledged ended one.
    pub fn episodes(&self) -> &[Episode] {
        &self.episodes
    }

    /// Acknowledges every ended episode and returns them; an ongoing one
    /// stays (it cannot be acknowledged before it is over).
    pub fn acknowledge(&mut self) -> Vec<Episode> {
        let (open, ended): (Vec<_>, Vec<_>) =
            self.episodes.drain(..).partition(|e| e.end_met_s.is_none());
        self.episodes = open;
        ended
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn feed(l: &mut InvalidLatch, steps: &[(f64, bool)]) -> usize {
        steps
            .iter()
            .filter(|&&(met, inv)| l.on_state(met, met, inv))
            .count()
    }

    #[test]
    fn episodes_latch_until_acknowledged() {
        let mut l = InvalidLatch::default();
        let changes = feed(
            &mut l,
            &[
                (1.0, false),
                (2.0, true),
                (3.0, true),
                (5.0, false),
                (6.0, false),
            ],
        );
        assert_eq!(changes, 2, "start and end only");
        assert_eq!(l.episodes().len(), 1);
        assert_eq!(
            (l.episodes()[0].start_met_s, l.episodes()[0].end_met_s),
            (2.0, Some(5.0))
        );
        feed(&mut l, &[(8.0, true)]);
        let acked = l.acknowledge();
        assert_eq!(acked.len(), 1, "the ended one");
        assert_eq!(l.episodes().len(), 1, "the ongoing one stays");
        assert!(l.episodes()[0].end_met_s.is_none());
        feed(&mut l, &[(9.0, false)]);
        assert_eq!(l.episodes()[0].id, 2);
        l.acknowledge();
        assert!(l.episodes().is_empty());
    }

    #[test]
    fn an_fsw_restart_ends_the_episode_but_keeps_it() {
        let mut l = InvalidLatch::default();
        feed(&mut l, &[(40.0, true), (41.0, true)]);
        // fsw restarts: MET starts over, status UNINITIALIZED.
        assert!(l.on_state(0.02, 100.0, false));
        let e = &l.episodes()[0];
        assert_eq!(e.end_met_s, Some(41.0));
        assert!(e.ended_by_restart);
        // A long healthy run afterwards keeps it.
        for i in 0..10_000 {
            l.on_state(f64::from(i) * 0.02, 100.0, false);
        }
        assert_eq!(l.episodes().len(), 1);
    }
}
