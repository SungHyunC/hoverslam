//! The ground station accepts the cross-language golden packets from
//! `interface/golden/vectors.toml` and rejects every corrupted variant.

use std::time::Duration;

use hs_ground::telemetry::{Processor, Source, Update};
use hs_msgs::{decode_any, AnyPacket};

fn golden() -> Vec<(String, Vec<u8>)> {
    let path = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../interface/golden/vectors.toml"
    );
    let text = std::fs::read_to_string(path).expect("golden vectors");
    let doc: toml::Table = text.parse().expect("valid toml");
    assert_eq!(
        doc["schema_hash"].as_str().unwrap(),
        format!("0x{:016X}", hs_msgs::SCHEMA_HASH),
        "golden vectors and hs-msgs out of sync"
    );
    doc.iter()
        .filter_map(|(name, v)| {
            let hex = v.as_table()?.get("bytes")?.as_str()?;
            let bytes = (0..hex.len())
                .step_by(2)
                .map(|i| u8::from_str_radix(&hex[i..i + 2], 16).unwrap())
                .collect();
            Some((name.clone(), bytes))
        })
        .collect()
}

fn source_for(name: &str) -> Option<Source> {
    match name {
        "TelemetryState" | "TelemetryEvent" => Some(Source::Telemetry),
        "TruthState" => Some(Source::Truth),
        "Command" => Some(Source::Uplink),
        _ => None,
    }
}

#[test]
fn golden_packets_decode() {
    let vectors = golden();
    let names: Vec<_> = vectors.iter().map(|(n, _)| n.as_str()).collect();
    for want in ["TelemetryState", "TelemetryEvent", "TruthState", "Command"] {
        assert!(names.contains(&want), "missing golden {want}");
    }
    for (name, bytes) in &vectors {
        let Some(source) = source_for(name) else {
            continue;
        };
        let mut p = Processor::default();
        let mut out = Vec::new();
        assert!(
            p.ingest(source, Duration::ZERO, bytes, &mut out).is_some(),
            "{name} rejected"
        );
        let (packet, meta) = decode_any(bytes).unwrap();
        let view = out
            .iter()
            .find(|u| !matches!(u, Update::Link { .. }))
            .unwrap_or_else(|| panic!("{name}: no update"));
        let json = serde_json::to_value(view).unwrap();
        assert_eq!(json["seq"], meta.seq_count, "{name}");
        assert_eq!(json["tick"], meta.tick, "{name}");
        match packet {
            AnyPacket::TelemetryState(s) => {
                assert_eq!(json["type"], "state");
                assert_eq!(json["mode"], s.mode.to_string());
                assert_eq!(json["last_cmd_seq"], s.last_cmd_seq);
                assert_eq!(json["cycle_count"], s.cycle_count);
            }
            AnyPacket::TelemetryEvent(e) => {
                assert_eq!(json["type"], "event");
                assert_eq!(json["event_id"], e.event_id);
                assert_eq!(json["kind"], e.kind.to_string());
                if e.kind == hs_msgs::EventKind::CmdNack {
                    assert_eq!(json["nack_reason"], e.nack_reason.to_string());
                } else {
                    assert!(json.get("nack_reason").is_none(), "{json}");
                }
            }
            AnyPacket::TruthState(_) => assert_eq!(json["type"], "truth"),
            AnyPacket::Command(c) => {
                assert_eq!(json["type"], "uplink");
                assert_eq!(json["cmd_seq"], c.cmd_seq);
            }
            _ => unreachable!(),
        }
    }
}

#[test]
fn every_corruption_is_rejected() {
    for (name, bytes) in golden() {
        let Some(source) = source_for(&name) else {
            continue;
        };
        let mut p = Processor::default();
        let mut out = Vec::new();
        let mut n = 0;
        for i in 0..bytes.len() {
            for bit in 0..8 {
                let mut b = bytes.clone();
                b[i] ^= 1 << bit;
                n += 1;
                assert!(
                    p.ingest(source, Duration::ZERO, &b, &mut out).is_none(),
                    "{name}: flip of byte {i} bit {bit} accepted"
                );
            }
        }
        let r = p.rejected();
        assert_eq!(r.total(), n, "{name}");
        // Flips in the payload and CRC are CRC failures.
        assert!(
            r.bad_crc >= ((bytes.len() - hs_msgs::HEADER_SIZE) * 8) as u64,
            "{name}"
        );
        assert!(
            out.is_empty(),
            "{name}: a rejected packet produced an update"
        );
        // Truncated and padded datagrams too.
        assert!(p
            .ingest(source, Duration::ZERO, &bytes[..bytes.len() - 1], &mut out)
            .is_none());
        let mut long = bytes.clone();
        long.push(0);
        assert!(p.ingest(source, Duration::ZERO, &long, &mut out).is_none());
    }
}
