//! Telemetry relay: the first copy of each (APID, sequence count) goes to the
//! ground, later copies are dropped (docs/fdir.md section 5.7).

/// CCSDS sequence counts are 14 bits.
const SEQ_MODULO: u16 = 1 << 14;
/// Half the sequence space: a count at most this far ahead of the highest is new.
const HALF: u16 = SEQ_MODULO / 2;
/// Window of counts remembered behind the highest forwarded one, per APID.
pub const WINDOW: u16 = 1024;
const WORDS: usize = WINDOW as usize / 64;
/// APIDs tracked at most (the replicas' downlink has four).
pub const MAX_APIDS: usize = 8;

#[derive(Debug, Clone, Copy)]
struct Slot {
    apid: u16,
    /// Highest count forwarded (modulo 2^14).
    high: u16,
    /// Bit `i`: count `high - i` was forwarded.
    seen: [u64; WORDS],
}

/// What [`TelemetryRelay::admit`] decided for one packet.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Admit {
    /// First copy: forward it.
    Forward,
    /// This count was forwarded already.
    Duplicate,
    /// Further behind the highest count than the window remembers: dropped.
    TooOld,
    /// More APIDs than [`MAX_APIDS`]: dropped.
    NoSlot,
}

/// Per-APID window of forwarded sequence counts.
#[derive(Debug, Clone)]
pub struct TelemetryRelay {
    slots: [Option<Slot>; MAX_APIDS],
}

impl Default for TelemetryRelay {
    fn default() -> Self {
        Self::new()
    }
}

impl TelemetryRelay {
    /// Empty relay.
    pub const fn new() -> Self {
        Self {
            slots: [None; MAX_APIDS],
        }
    }

    /// Decides whether the packet `(apid, seq)` is a first copy, and remembers it.
    pub fn admit(&mut self, apid: u16, seq: u16) -> Admit {
        let seq = seq % SEQ_MODULO;
        let idx = match self
            .slots
            .iter()
            .position(|s| s.is_some_and(|s| s.apid == apid))
        {
            Some(i) => i,
            None => {
                let Some(free) = self.slots.iter().position(Option::is_none) else {
                    return Admit::NoSlot;
                };
                let mut seen = [0u64; WORDS];
                seen[0] = 1;
                self.slots[free] = Some(Slot {
                    apid,
                    high: seq,
                    seen,
                });
                return Admit::Forward;
            }
        };
        let Some(slot) = self.slots[idx].as_mut() else {
            return Admit::NoSlot;
        };
        let ahead = seq.wrapping_sub(slot.high) % SEQ_MODULO;
        if ahead == 0 {
            return Admit::Duplicate;
        }
        if ahead < HALF {
            shift(&mut slot.seen, ahead);
            slot.seen[0] |= 1;
            slot.high = seq;
            return Admit::Forward;
        }
        let behind = SEQ_MODULO - ahead;
        if behind >= WINDOW {
            return Admit::TooOld;
        }
        let (w, b) = (usize::from(behind) / 64, behind % 64);
        if slot.seen[w] & (1 << b) != 0 {
            return Admit::Duplicate;
        }
        slot.seen[w] |= 1 << b;
        Admit::Forward
    }
}

/// Moves every bit `n` places towards higher indices (older counts).
fn shift(bits: &mut [u64; WORDS], n: u16) {
    if n >= WINDOW {
        *bits = [0; WORDS];
        return;
    }
    let words = usize::from(n / 64);
    let rest = u32::from(n % 64);
    for i in (0..WORDS).rev() {
        let lo = i.checked_sub(words).map_or(0, |j| bits[j]);
        let below = i.checked_sub(words + 1).map_or(0, |j| bits[j]);
        bits[i] = if rest == 0 {
            lo
        } else {
            (lo << rest) | (below >> (64 - rest))
        };
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn first_copy_forwarded_later_copies_dropped() {
        let mut r = TelemetryRelay::new();
        for seq in 0..3000u16 {
            assert_eq!(r.admit(0x100, seq), Admit::Forward, "{seq}");
            assert_eq!(r.admit(0x100, seq), Admit::Duplicate);
            // A lagging channel's copy of an older count.
            if seq >= 5 {
                assert_eq!(r.admit(0x100, seq - 5), Admit::Duplicate);
            }
        }
        // Another APID has its own counts.
        assert_eq!(r.admit(0x101, 10), Admit::Forward);
        assert_eq!(r.admit(0x100, 2999), Admit::Duplicate);
    }

    #[test]
    fn counts_wrap_and_are_new_again() {
        let mut r = TelemetryRelay::new();
        let mut seq = 0u16;
        for _ in 0..(3 * u32::from(SEQ_MODULO)) {
            assert_eq!(r.admit(0x200, seq), Admit::Forward);
            assert_eq!(r.admit(0x200, seq), Admit::Duplicate);
            seq = (seq + 1) % SEQ_MODULO;
        }
    }

    #[test]
    fn a_gap_filled_later_is_forwarded_once() {
        // The leading channel crashed after part of a tick's telemetry: the
        // other channel's copies of the missing counts arrive after newer ones.
        let mut r = TelemetryRelay::new();
        for seq in [0u16, 1, 2, 5, 6] {
            assert_eq!(r.admit(0x120, seq), Admit::Forward);
        }
        assert_eq!(r.admit(0x120, 3), Admit::Forward);
        assert_eq!(r.admit(0x120, 4), Admit::Forward);
        assert_eq!(r.admit(0x120, 3), Admit::Duplicate);
        // Across a word boundary of the window and across a wrap.
        let mut r = TelemetryRelay::new();
        assert_eq!(r.admit(1, SEQ_MODULO - 70), Admit::Forward);
        assert_eq!(r.admit(1, 60), Admit::Forward);
        assert_eq!(r.admit(1, SEQ_MODULO - 70), Admit::Duplicate);
        assert_eq!(r.admit(1, SEQ_MODULO - 69), Admit::Forward);
        assert_eq!(r.admit(1, SEQ_MODULO - 69), Admit::Duplicate);
        // Older than the window.
        assert_eq!(r.admit(1, 60 + SEQ_MODULO - WINDOW - 5), Admit::TooOld);
    }

    #[test]
    fn shift_moves_bits() {
        for n in [1u16, 63, 64, 65, 127, 128, 500, 1023] {
            let mut b = [0u64; WORDS];
            b[0] = 1;
            b[0] |= 1 << 63;
            shift(&mut b, n);
            for i in 0..WINDOW {
                let set = b[usize::from(i / 64)] & (1 << (i % 64)) != 0;
                assert_eq!(set, i == n || i == 63 + n, "n {n} bit {i}");
            }
        }
        let mut b = [u64::MAX; WORDS];
        shift(&mut b, WINDOW);
        assert_eq!(b, [0; WORDS]);
    }

    #[test]
    fn apid_slots_are_bounded() {
        let mut r = TelemetryRelay::new();
        for apid in 0..MAX_APIDS as u16 {
            assert_eq!(r.admit(apid, 0), Admit::Forward);
        }
        assert_eq!(r.admit(99, 0), Admit::NoSlot);
    }
}
