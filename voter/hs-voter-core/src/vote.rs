//! The vote of one frame (docs/fdir.md section 5.4), as a pure function.

use hs_msgs::{ActuatorCommand, ChannelFault, Message, VoteResult};

use crate::CHANNELS;

/// What is voted of one replica's answer to one frame: the `ActuatorCommand`
/// payload bytes (the header tick is the frame's, checked on receipt), the
/// `state_digest` and the `plan_due_tick`. Sequence counts, `met_us` and the
/// host fields of `ReplicaStatus` are not part of it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Key {
    /// `ActuatorCommand` payload, compared bitwise.
    pub command: [u8; ActuatorCommand::PAYLOAD_SIZE],
    /// `ReplicaStatus.state_digest`.
    pub digest: u64,
    /// `ReplicaStatus.plan_due_tick`.
    pub plan_due_tick: u64,
}

impl Key {
    /// The fault a replica answering `self` commits against the majority's `majority`.
    pub fn fault_against(&self, majority: &Key) -> ChannelFault {
        if self.command == majority.command {
            ChannelFault::DigestMiscompare
        } else {
            ChannelFault::Miscompare
        }
    }
}

/// The outcome of [`decide`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Decision {
    /// Not yet: wait for more answers.
    Wait,
    /// No live channel: nothing to forward.
    Nothing,
    /// Forward channel `from`'s command with `result`. `odd` is a live channel
    /// whose answer differs from the majority's, to isolate with its fault.
    /// `provisional` marks a real-time majority of two of three live channels
    /// taken before the third answered; it becomes UNANIMOUS if the third agrees.
    Forward {
        /// Channel whose `ActuatorCommand` is forwarded (the lowest of the winning group).
        from: usize,
        /// Vote result.
        result: VoteResult,
        /// The channel outvoted by the majority, and why.
        odd: Option<(usize, ChannelFault)>,
        /// Taken before every live channel answered.
        provisional: bool,
    },
}

/// Votes one frame.
///
/// `live[k]`: channel `k` takes part in the vote. `answers[k]`: its complete
/// answer, if any (ignored for a channel that is not live). `wait_for_all`:
/// as fast as possible the vote waits for every live channel; in real time it
/// forwards as soon as two of three agree.
pub fn decide(
    live: [bool; CHANNELS],
    answers: [Option<Key>; CHANNELS],
    wait_for_all: bool,
) -> Decision {
    let mut keys: [Option<Key>; CHANNELS] = [None; CHANNELS];
    let mut live_n = 0;
    let mut answered_n = 0;
    for k in 0..CHANNELS {
        if live[k] {
            live_n += 1;
            keys[k] = answers[k];
            if answers[k].is_some() {
                answered_n += 1;
            }
        }
    }
    if live_n == 0 {
        return Decision::Nothing;
    }
    // Largest group of equal answers; ties go to the group with the lowest channel.
    let mut best: Option<(usize, usize)> = None; // (lowest channel, size)
    for i in 0..CHANNELS {
        let Some(ki) = keys[i] else { continue };
        if (0..i).any(|j| keys[j] == Some(ki)) {
            continue; // counted with a lower channel
        }
        let size = keys.iter().filter(|k| **k == Some(ki)).count();
        if best.is_none_or(|(_, s)| size > s) {
            best = Some((i, size));
        }
    }
    let lowest_live = (0..CHANNELS).find(|&k| live[k]).unwrap_or(0);
    if answered_n < live_n {
        if !wait_for_all && live_n == 3 {
            if let Some((from, size)) = best {
                if size >= 2 {
                    return Decision::Forward {
                        from,
                        result: VoteResult::Majority,
                        odd: None,
                        provisional: true,
                    };
                }
            }
        }
        return Decision::Wait;
    }
    let (from, size) = best.unwrap_or((lowest_live, 0));
    match (live_n, size) {
        (1, _) => Decision::Forward {
            from,
            result: VoteResult::Single,
            odd: None,
            provisional: false,
        },
        (2, 2) => Decision::Forward {
            from,
            result: VoteResult::DuplexAgree,
            odd: None,
            provisional: false,
        },
        (3, 3) => Decision::Forward {
            from,
            result: VoteResult::Unanimous,
            odd: None,
            provisional: false,
        },
        (3, 2) => {
            let majority = keys[from].unwrap_or(Key {
                command: [0; ActuatorCommand::PAYLOAD_SIZE],
                digest: 0,
                plan_due_tick: 0,
            });
            let odd = (0..CHANNELS)
                .find(|&k| keys[k].is_some_and(|key| key != majority))
                .map(|k| {
                    (
                        k,
                        keys[k]
                            .map_or(ChannelFault::Miscompare, |key| key.fault_against(&majority)),
                    )
                });
            Decision::Forward {
                from,
                result: VoteResult::Majority,
                odd,
                provisional: false,
            }
        }
        // Two live that differ, or three that all differ: detected, counted,
        // not resolved. The lowest live channel's command goes out.
        _ => Decision::Forward {
            from: lowest_live,
            result: VoteResult::NoMajority,
            odd: None,
            provisional: false,
        },
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn key(c: u8, digest: u64) -> Key {
        let mut command = [0u8; ActuatorCommand::PAYLOAD_SIZE];
        command[3] = c;
        Key {
            command,
            digest,
            plan_due_tick: 0,
        }
    }

    const ALL: [bool; 3] = [true; 3];

    #[test]
    fn unanimous_majority_and_no_majority_with_three() {
        let a = key(1, 7);
        assert_eq!(
            decide(ALL, [Some(a); 3], true),
            Decision::Forward {
                from: 0,
                result: VoteResult::Unanimous,
                odd: None,
                provisional: false
            }
        );
        // A different command on B: MISCOMPARE, A's command forwarded.
        assert_eq!(
            decide(ALL, [Some(a), Some(key(2, 7)), Some(a)], true),
            Decision::Forward {
                from: 0,
                result: VoteResult::Majority,
                odd: Some((1, ChannelFault::Miscompare)),
                provisional: false
            }
        );
        // Same command, different digest on A: DIGEST_MISCOMPARE, B forwarded.
        assert_eq!(
            decide(ALL, [Some(key(1, 8)), Some(a), Some(a)], true),
            Decision::Forward {
                from: 1,
                result: VoteResult::Majority,
                odd: Some((0, ChannelFault::DigestMiscompare)),
                provisional: false
            }
        );
        // plan_due_tick is voted too.
        let mut p = a;
        p.plan_due_tick = 250;
        assert_eq!(
            decide(ALL, [Some(a), Some(a), Some(p)], true),
            Decision::Forward {
                from: 0,
                result: VoteResult::Majority,
                odd: Some((2, ChannelFault::DigestMiscompare)),
                provisional: false
            }
        );
        // Three different answers: NO_MAJORITY, lowest live channel forwarded.
        assert_eq!(
            decide(
                ALL,
                [Some(key(1, 1)), Some(key(2, 1)), Some(key(3, 1))],
                true
            ),
            Decision::Forward {
                from: 0,
                result: VoteResult::NoMajority,
                odd: None,
                provisional: false
            }
        );
    }

    #[test]
    fn every_single_byte_difference_is_caught() {
        let a = key(0, 0);
        for byte in 0..ActuatorCommand::PAYLOAD_SIZE {
            for bit in 0..8 {
                let mut b = a;
                b.command[byte] ^= 1 << bit;
                let d = decide(ALL, [Some(a), Some(a), Some(b)], true);
                assert_eq!(
                    d,
                    Decision::Forward {
                        from: 0,
                        result: VoteResult::Majority,
                        odd: Some((2, ChannelFault::Miscompare)),
                        provisional: false
                    }
                );
            }
        }
        for bit in 0..64 {
            let mut b = a;
            b.digest ^= 1 << bit;
            assert!(matches!(
                decide(ALL, [Some(b), Some(a), Some(a)], true),
                Decision::Forward {
                    odd: Some((0, ChannelFault::DigestMiscompare)),
                    ..
                }
            ));
        }
    }

    #[test]
    fn two_live_and_one_live() {
        let a = key(1, 1);
        let b = key(2, 1);
        let live = [true, false, true];
        // The isolated channel's answer is ignored.
        assert_eq!(
            decide(live, [Some(a), Some(b), Some(a)], true),
            Decision::Forward {
                from: 0,
                result: VoteResult::DuplexAgree,
                odd: None,
                provisional: false
            }
        );
        assert_eq!(
            decide(live, [Some(b), None, Some(a)], false),
            Decision::Forward {
                from: 0,
                result: VoteResult::NoMajority,
                odd: None,
                provisional: false
            }
        );
        assert_eq!(
            decide([false, true, true], [None, Some(b), Some(a)], true),
            Decision::Forward {
                from: 1,
                result: VoteResult::NoMajority,
                odd: None,
                provisional: false
            }
        );
        // Two live: both must answer, in either pacing.
        assert_eq!(decide(live, [Some(a), None, None], false), Decision::Wait);
        assert_eq!(
            decide([false, false, true], [None, None, Some(b)], true),
            Decision::Forward {
                from: 2,
                result: VoteResult::Single,
                odd: None,
                provisional: false
            }
        );
        assert_eq!(decide([false; 3], [Some(a); 3], true), Decision::Nothing);
    }

    #[test]
    fn real_time_forwards_two_agreeing_of_three() {
        let a = key(1, 1);
        assert_eq!(decide(ALL, [Some(a), None, None], false), Decision::Wait);
        assert_eq!(
            decide(ALL, [None, Some(a), Some(a)], false),
            Decision::Forward {
                from: 1,
                result: VoteResult::Majority,
                odd: None,
                provisional: true
            }
        );
        // Two that differ: wait for the third.
        assert_eq!(
            decide(ALL, [Some(a), Some(key(2, 1)), None], false),
            Decision::Wait
        );
        // As fast as possible: always every live channel.
        assert_eq!(decide(ALL, [Some(a), Some(a), None], true), Decision::Wait);
    }
}
