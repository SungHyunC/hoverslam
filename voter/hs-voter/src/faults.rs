//! Test-only link faults (docs/fdir.md section 6.3, X4): one datagram
//! between the voter and a replica corrupted or dropped, once.

use anyhow::{bail, Context, Result};
use hs_msgs::{
    peek_apid, ActuatorCommand, CommandStamp, Message, ReplicaControl, SensorFrame, StampKind,
    HEADER_SIZE,
};

use crate::parse_channel;

/// What to do with one datagram.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Verdict {
    /// Send it as it is.
    Pass,
    /// Lose it.
    Drop,
    /// Flip a bit of this byte (the CRC then fails).
    Corrupt(usize),
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Rule {
    /// The `SensorFrame` of this tick to the replica, corrupted.
    CorruptFrame,
    /// The replica's `ActuatorCommand` of this tick, corrupted.
    CorruptCommand,
    /// The `SensorFrame` of this tick to the replica, dropped.
    DropFrame,
    /// The first ground-command `CommandStamp` applying at or after the tick, dropped.
    DropStamp,
    /// The first `ReplicaControl` applying at or after the tick, dropped.
    DropControl,
}

#[derive(Debug, Clone, Copy)]
struct Fault {
    channel: usize,
    tick: u64,
    rule: Rule,
    used: bool,
}

/// The link faults of one run; each applies to one datagram.
#[derive(Debug, Default)]
pub struct LinkFaults {
    faults: Vec<Fault>,
}

fn tick(bytes: &[u8]) -> u64 {
    bytes
        .get(6..14)
        .and_then(|b| b.try_into().ok())
        .map_or(0, u64::from_be_bytes)
}

fn split(s: &str, what: &str) -> Result<(usize, u64, String)> {
    let p: Vec<&str> = s.split(':').collect();
    if p.len() != 3 {
        bail!("{what} '{s}': expected channel:tick:kind");
    }
    let tick = p[1]
        .parse()
        .with_context(|| format!("{what} '{s}': tick"))?;
    Ok((parse_channel(p[0])?, tick, p[2].to_ascii_lowercase()))
}

impl LinkFaults {
    /// From `--corrupt-link channel:tick:down|up` and `--drop-link channel:tick:frame|stamp|control`.
    pub fn parse(corrupt: &[String], drop: &[String]) -> Result<Self> {
        let mut faults = Vec::new();
        for s in corrupt {
            let (channel, tick, kind) = split(s, "--corrupt-link")?;
            let rule = match kind.as_str() {
                "down" => Rule::CorruptFrame,
                "up" => Rule::CorruptCommand,
                _ => bail!("--corrupt-link '{s}': direction down or up"),
            };
            faults.push(Fault {
                channel,
                tick,
                rule,
                used: false,
            });
        }
        for s in drop {
            let (channel, tick, kind) = split(s, "--drop-link")?;
            let rule = match kind.as_str() {
                "frame" => Rule::DropFrame,
                "stamp" => Rule::DropStamp,
                "control" => Rule::DropControl,
                _ => bail!("--drop-link '{s}': message frame, stamp or control"),
            };
            faults.push(Fault {
                channel,
                tick,
                rule,
                used: false,
            });
        }
        Ok(Self { faults })
    }

    /// A datagram from the voter to replica `channel`.
    pub fn down(&mut self, channel: usize, bytes: &[u8]) -> Verdict {
        let apid = peek_apid(bytes);
        for f in self
            .faults
            .iter_mut()
            .filter(|f| !f.used && f.channel == channel)
        {
            let hit = match f.rule {
                Rule::CorruptFrame | Rule::DropFrame => {
                    apid == Some(SensorFrame::APID) && tick(bytes) == f.tick
                }
                Rule::DropStamp => {
                    apid == Some(CommandStamp::APID)
                        && CommandStamp::decode(bytes).is_ok_and(|(s, _)| {
                            s.kind == StampKind::Command && s.apply_tick >= f.tick
                        })
                }
                Rule::DropControl => {
                    apid == Some(ReplicaControl::APID)
                        && ReplicaControl::decode(bytes)
                            .is_ok_and(|(c, _)| c.isolated_apply_tick >= f.tick)
                }
                Rule::CorruptCommand => false,
            };
            if hit {
                f.used = true;
                return if f.rule == Rule::CorruptFrame {
                    Verdict::Corrupt(HEADER_SIZE + 8)
                } else {
                    Verdict::Drop
                };
            }
        }
        Verdict::Pass
    }

    /// A datagram from replica `channel` to the voter.
    pub fn up(&mut self, channel: usize, bytes: &[u8]) -> Verdict {
        let apid = peek_apid(bytes);
        for f in self
            .faults
            .iter_mut()
            .filter(|f| !f.used && f.channel == channel)
        {
            if f.rule == Rule::CorruptCommand
                && apid == Some(ActuatorCommand::APID)
                && tick(bytes) == f.tick
            {
                f.used = true;
                return Verdict::Corrupt(HEADER_SIZE + 2);
            }
        }
        Verdict::Pass
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hs_msgs::PacketMeta;

    fn meta(tick: u64) -> PacketMeta {
        PacketMeta {
            seq_count: 0,
            tick,
            met_us: 0,
        }
    }

    #[test]
    fn each_fault_hits_one_datagram() {
        let mut f = LinkFaults::parse(
            &["b:20:down".into(), "c:30:up".into()],
            &["a:100:stamp".into(), "c:0:control".into()],
        )
        .unwrap();
        let frame = |t| SensorFrame::default().encode(&meta(t));
        assert_eq!(f.down(1, &frame(10)), Verdict::Pass);
        assert_eq!(f.down(0, &frame(20)), Verdict::Pass);
        assert_eq!(f.down(1, &frame(20)), Verdict::Corrupt(HEADER_SIZE + 8));
        assert_eq!(f.down(1, &frame(20)), Verdict::Pass, "once");
        let cmd = ActuatorCommand::default().encode(&meta(30));
        assert_eq!(f.up(2, &cmd), Verdict::Corrupt(HEADER_SIZE + 2));
        assert_eq!(f.up(2, &cmd), Verdict::Pass);
        let stamp = |kind, apply_tick| {
            CommandStamp {
                kind,
                apply_tick,
                ..Default::default()
            }
            .encode(&meta(0))
        };
        assert_eq!(
            f.down(0, &stamp(StampKind::PlanTake, 200)),
            Verdict::Pass,
            "only ground commands"
        );
        assert_eq!(
            f.down(0, &stamp(StampKind::Command, 50)),
            Verdict::Pass,
            "before the tick"
        );
        assert_eq!(f.down(0, &stamp(StampKind::Command, 120)), Verdict::Drop);
        assert_eq!(f.down(0, &stamp(StampKind::Command, 120)), Verdict::Pass);
        let control = ReplicaControl::default().encode(&meta(0));
        assert_eq!(f.down(2, &control), Verdict::Drop);
        assert_eq!(f.down(2, &control), Verdict::Pass);
    }

    #[test]
    fn bad_specs_are_rejected() {
        assert!(LinkFaults::parse(&["b:20".into()], &[]).is_err());
        assert!(LinkFaults::parse(&["b:x:down".into()], &[]).is_err());
        assert!(LinkFaults::parse(&[], &["b:2:bogus".into()]).is_err());
    }
}
