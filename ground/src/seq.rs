//! Per-APID CCSDS sequence-count accounting: loss, reordering, duplicates.
//!
//! The 14-bit sequence count increments by one per new packet and wraps
//! 16383 -> 0 (docs/icd.md, section 3). A forward jump of `n` counts `n`
//! packets as lost and remembers them; if one of them arrives later it is
//! moved from "lost" to "reordered". A count at or behind the newest one that
//! was not missing is a duplicate (for example a retransmission). A count far
//! behind the newest one means the sender restarted, and tracking resyncs.

use std::collections::VecDeque;

use serde::Serialize;

/// Sequence counts are modulo 2^14.
pub const SEQ_MODULUS: u16 = 1 << 14;
const SEQ_MASK: u16 = SEQ_MODULUS - 1;
/// A difference below half the modulus is "ahead", otherwise "behind".
const HALF: u16 = SEQ_MODULUS / 2;
/// How many missing counts are remembered for late (reordered) arrivals, and
/// how far behind the newest count a packet may be before tracking resyncs.
pub const REORDER_WINDOW: u16 = 1024;

/// Counters for one APID.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize)]
pub struct SeqStats {
    /// Valid packets observed.
    pub received: u64,
    /// Packets never seen (gaps minus late arrivals).
    pub lost: u64,
    /// Packets that arrived after a newer one.
    pub reordered: u64,
    /// Packets whose count was already seen.
    pub duplicates: u64,
    /// Resyncs after a large backward jump (sender restart).
    pub resyncs: u64,
}

/// What one observation meant.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SeqOutcome {
    /// First packet of this APID.
    First,
    /// Exactly the expected next count.
    InOrder,
    /// Jumped ahead; this many packets are missing.
    Gap(u16),
    /// A previously missing packet arrived late.
    Late,
    /// Count already seen.
    Duplicate,
    /// Far behind the newest count: the sender restarted.
    Resync,
}

/// Tracks one APID's sequence counts.
#[derive(Debug, Clone, Default)]
pub struct SequenceTracker {
    newest: Option<u16>,
    missing: VecDeque<u16>,
    stats: SeqStats,
}

impl SequenceTracker {
    /// New tracker with no history.
    pub fn new() -> Self {
        Self::default()
    }

    /// Counters so far.
    pub fn stats(&self) -> SeqStats {
        self.stats
    }

    /// Records one packet's sequence count.
    pub fn observe(&mut self, count: u16) -> SeqOutcome {
        let count = count & SEQ_MASK;
        self.stats.received += 1;
        let Some(newest) = self.newest else {
            self.newest = Some(count);
            return SeqOutcome::First;
        };
        let expected = (newest + 1) & SEQ_MASK;
        let ahead = count.wrapping_sub(expected) & SEQ_MASK;
        if ahead == 0 {
            self.newest = Some(count);
            return SeqOutcome::InOrder;
        }
        if ahead < HALF {
            // Remember at most REORDER_WINDOW of the skipped counts.
            let skip = ahead.saturating_sub(REORDER_WINDOW);
            for i in skip..ahead {
                if self.missing.len() == usize::from(REORDER_WINDOW) {
                    self.missing.pop_front();
                }
                self.missing.push_back((expected + i) & SEQ_MASK);
            }
            self.stats.lost += u64::from(ahead);
            self.newest = Some(count);
            return SeqOutcome::Gap(ahead);
        }
        // At or behind the newest count.
        if let Some(pos) = self.missing.iter().position(|&m| m == count) {
            self.missing.remove(pos);
            self.stats.lost -= 1;
            self.stats.reordered += 1;
            return SeqOutcome::Late;
        }
        let behind = newest.wrapping_sub(count) & SEQ_MASK;
        if behind >= REORDER_WINDOW {
            self.newest = Some(count);
            self.missing.clear();
            self.stats.resyncs += 1;
            return SeqOutcome::Resync;
        }
        self.stats.duplicates += 1;
        SeqOutcome::Duplicate
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn feed(counts: &[u16]) -> (SequenceTracker, Vec<SeqOutcome>) {
        let mut t = SequenceTracker::new();
        let out = counts.iter().map(|&c| t.observe(c)).collect();
        (t, out)
    }

    #[test]
    fn in_order_has_no_loss() {
        let (t, out) = feed(&[5, 6, 7, 8]);
        assert_eq!(out[0], SeqOutcome::First);
        assert!(out[1..].iter().all(|o| *o == SeqOutcome::InOrder));
        assert_eq!(
            t.stats(),
            SeqStats {
                received: 4,
                ..SeqStats::default()
            }
        );
    }

    #[test]
    fn gap_counts_lost_packets() {
        let (t, out) = feed(&[0, 1, 4, 5]);
        assert_eq!(out[2], SeqOutcome::Gap(2));
        assert_eq!(t.stats().lost, 2);
        assert_eq!(t.stats().received, 4);
    }

    #[test]
    fn wraparound_is_in_order() {
        let (t, out) = feed(&[16382, 16383, 0, 1]);
        assert_eq!(out[2], SeqOutcome::InOrder);
        assert_eq!(t.stats().lost, 0);
    }

    #[test]
    fn gap_across_wrap() {
        let (t, out) = feed(&[16382, 1]);
        assert_eq!(out[1], SeqOutcome::Gap(2));
        assert_eq!(t.stats().lost, 2);
    }

    #[test]
    fn swapped_pair_is_reorder_not_loss() {
        let (t, out) = feed(&[0, 2, 1, 3]);
        assert_eq!(out[1], SeqOutcome::Gap(1));
        assert_eq!(out[2], SeqOutcome::Late);
        let s = t.stats();
        assert_eq!((s.lost, s.reordered, s.duplicates), (0, 1, 0));
    }

    #[test]
    fn late_across_wrap() {
        let (t, out) = feed(&[16383, 1, 0]);
        assert_eq!(out[2], SeqOutcome::Late);
        assert_eq!((t.stats().lost, t.stats().reordered), (0, 1));
    }

    #[test]
    fn duplicates_are_counted_once_each() {
        let (t, out) = feed(&[0, 1, 1, 2, 0]);
        assert_eq!(out[2], SeqOutcome::Duplicate);
        assert_eq!(out[4], SeqOutcome::Duplicate);
        let s = t.stats();
        assert_eq!((s.lost, s.reordered, s.duplicates), (0, 0, 2));
    }

    #[test]
    fn late_packet_seen_twice_is_then_duplicate() {
        let (t, out) = feed(&[0, 2, 1, 1]);
        assert_eq!(out[2], SeqOutcome::Late);
        assert_eq!(out[3], SeqOutcome::Duplicate);
        assert_eq!(t.stats().lost, 0);
    }

    #[test]
    fn sender_restart_resyncs() {
        let (t, out) = feed(&[5000, 5001, 0, 1, 2]);
        assert_eq!(out[2], SeqOutcome::Resync);
        assert_eq!(out[3], SeqOutcome::InOrder);
        assert_eq!(t.stats().resyncs, 1);
        assert_eq!(t.stats().duplicates, 0);
    }

    #[test]
    fn huge_gap_keeps_window_bounded() {
        let mut t = SequenceTracker::new();
        t.observe(0);
        assert_eq!(t.observe(5000), SeqOutcome::Gap(4999));
        assert_eq!(t.stats().lost, 4999);
        // A recent missing count is still recognized as late.
        assert_eq!(t.observe(4990), SeqOutcome::Late);
        assert!(t.missing.len() <= usize::from(REORDER_WINDOW));
    }

    #[test]
    fn random_permutation_accounting_is_consistent() {
        // Deliver 0..2000 with every 7th packet dropped and adjacent pairs swapped
        // every 11 packets; totals must add up.
        let mut order: Vec<u16> = (0..2000).filter(|i| i % 7 != 3).collect();
        let mut i = 5;
        while i + 1 < order.len() {
            order.swap(i, i + 1);
            i += 11;
        }
        let (t, _) = feed(&order);
        let s = t.stats();
        let dropped = (0..2000u16).filter(|i| i % 7 == 3).count() as u64;
        assert_eq!(s.received, order.len() as u64);
        assert_eq!(s.duplicates, 0);
        assert_eq!(s.lost, dropped);
        assert!(s.reordered > 0);
    }
}
