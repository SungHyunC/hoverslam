//! Cross-language golden tests: the bytes in `golden_vectors/mod.rs` come from
//! msggen's reference encoder, and fsw/tests/test_msgs_golden.cpp checks the
//! very same bytes against the generated C++ codec.

use hs_msgs::{decode_any, DecodeError, Message, PacketMeta};

#[rustfmt::skip]
mod golden_vectors;

/// One golden vector: sample message, header metadata and expected packet.
#[derive(Debug)]
pub struct Golden<M> {
    pub sample: M,
    pub meta: PacketMeta,
    pub bytes: &'static [u8],
}

/// Encode must reproduce the golden bytes; decode must reproduce the sample;
/// corruption must be detected.
pub fn check<M: Message>(g: Golden<M>) {
    assert_eq!(g.bytes.len(), M::PACKET_SIZE, "{}: size", M::NAME);

    let mut buf = [0u8; hs_msgs::MAX_DATAGRAM_SIZE];
    let n = g.sample.encode_into(&g.meta, &mut buf).unwrap();
    assert_eq!(&buf[..n], g.bytes, "{}: encoded bytes differ", M::NAME);

    let (msg, meta) = M::decode(g.bytes).unwrap();
    assert_eq!(msg, g.sample, "{}: decoded message differs", M::NAME);
    assert_eq!(meta, g.meta, "{}: decoded meta differs", M::NAME);

    let (any, _) = decode_any(g.bytes).unwrap();
    assert_eq!(any.name(), M::NAME);

    // Every single-bit flip in the payload or CRC is caught.
    let mut corrupt = g.bytes.to_vec();
    for i in hs_msgs::HEADER_SIZE..corrupt.len() {
        corrupt[i] ^= 0x01;
        assert_eq!(
            M::decode(&corrupt).unwrap_err(),
            DecodeError::BadCrc,
            "{} byte {i}",
            M::NAME
        );
        corrupt[i] ^= 0x01;
    }
    assert_eq!(
        M::decode(&g.bytes[..g.bytes.len() - 1]).unwrap_err(),
        DecodeError::WrongSize
    );
    assert!(g
        .sample
        .encode_into(&g.meta, &mut buf[..M::PACKET_SIZE - 1])
        .is_err());
}

#[test]
fn crc_catalogue_check_value() {
    assert_eq!(hs_msgs::crc16_ccitt_false(b"123456789"), 0x29B1);
}

#[test]
fn wrong_apid_is_rejected() {
    let g = golden_vectors::sensor_frame();
    assert_eq!(
        hs_msgs::ActuatorCommand::decode(g.bytes).unwrap_err(),
        DecodeError::WrongSize,
        "size check comes first"
    );
    let cmd = hs_msgs::Command::default().encode(&PacketMeta::default());
    let mut patched = cmd;
    patched[1] ^= 0x01; // APID 0x180 -> 0x181
    assert_eq!(
        hs_msgs::Command::decode(&patched).unwrap_err(),
        DecodeError::WrongApid
    );
}

#[test]
fn bad_enum_and_bool_are_rejected() {
    use hs_msgs::{Command, TruthState};
    let mut cmd = Command::default().encode(&PacketMeta::default());
    cmd[hs_msgs::HEADER_SIZE + 4] = 0xEE; // opcode
    hs_msgs::wire::write_crc(&mut cmd);
    assert_eq!(Command::decode(&cmd).unwrap_err(), DecodeError::BadEnum);

    let mut truth = TruthState::default().encode(&PacketMeta::default());
    let contact = truth.len() - hs_msgs::wire::CRC_SIZE - 1;
    truth[contact] = 2;
    hs_msgs::wire::write_crc(&mut truth);
    assert_eq!(
        TruthState::decode(&truth).unwrap_err(),
        DecodeError::BadBool
    );
}

/// Strict messages (telecommand and lockstep) reject every undefined enum
/// value; docs/icd.md section 7.
#[test]
fn strict_messages_reject_undefined_enums() {
    use hs_msgs::{ActuatorCommand, Command, SimShutdown};
    for raw in [6u8, 0x7F, 0xFF] {
        let mut cmd = Command::default().encode(&PacketMeta::default());
        cmd[hs_msgs::HEADER_SIZE + 4] = raw; // opcode
        hs_msgs::wire::write_crc(&mut cmd);
        assert_eq!(Command::decode(&cmd).unwrap_err(), DecodeError::BadEnum);
        assert_eq!(decode_any(&cmd).unwrap_err(), DecodeError::BadEnum);
    }
    let mut stop = SimShutdown::default().encode(&PacketMeta::default());
    stop[hs_msgs::HEADER_SIZE] = 0xEE; // reason
    hs_msgs::wire::write_crc(&mut stop);
    assert_eq!(
        SimShutdown::decode(&stop).unwrap_err(),
        DecodeError::BadEnum
    );
    let mut act = ActuatorCommand::default().encode(&PacketMeta::default());
    let mode = act.len() - hs_msgs::wire::CRC_SIZE - 1; // FlightMode, last field
    act[mode] = 0xEE;
    hs_msgs::wire::write_crc(&mut act);
    assert_eq!(
        ActuatorCommand::decode(&act).unwrap_err(),
        DecodeError::BadEnum
    );
}

/// Open messages (downlink telemetry) keep an undefined value, decode the
/// rest, re-encode byte for byte, and report it.
#[test]
fn open_messages_keep_undefined_enums() {
    use hs_msgs::{EventKind, InfoCode, Open, TelemetryEvent, TelemetryState};
    let meta = PacketMeta {
        seq_count: 7,
        tick: 1,
        met_us: 1000,
    };
    for raw in [16u32, 255, u32::MAX] {
        let e = TelemetryEvent {
            event_id: 3,
            kind: EventKind::Info.into(),
            code: InfoCode::ImuDegraded.into(),
            value: 1.5,
            ..Default::default()
        };
        let mut bytes = e.encode(&meta);
        let at = bytes.len() - hs_msgs::wire::CRC_SIZE - 4 - 4; // code (u32) before value (f32)
        bytes[at..at + 4].copy_from_slice(&raw.to_be_bytes());
        hs_msgs::wire::write_crc(&mut bytes);

        let (d, m) = TelemetryEvent::decode(&bytes).unwrap();
        assert_eq!(m, meta);
        assert_eq!(d.code, Open::<InfoCode>::Unknown(raw));
        assert!(!d.code.is_known());
        assert_eq!(d.code.known(), None);
        assert_eq!(d.code.to_repr(), raw);
        assert_eq!(d.code.to_string(), format!("UNKNOWN({raw})"));
        assert_eq!(
            (d.event_id, d.kind, d.value),
            (3, EventKind::Info.into(), 1.5)
        );
        assert_eq!(d.unknown_enum_values(), 1);
        assert_eq!(d.encode(&meta), bytes, "round trip keeps the raw value");
        let (any, _) = decode_any(&bytes).unwrap();
        assert_eq!(any.unknown_enum_values(), 1);
    }

    // A defined value is Known and compares equal to the plain enum.
    let s = TelemetryState {
        mode: hs_msgs::FlightMode::Hover.into(),
        ..Default::default()
    };
    let (d, _) = TelemetryState::decode(&s.encode(&meta)).unwrap();
    assert_eq!(d.mode, hs_msgs::FlightMode::Hover);
    assert_eq!(d.mode.to_string(), "HOVER");
    assert_eq!(d.unknown_enum_values(), 0);
    assert_eq!(
        Open::<hs_msgs::FlightMode>::from_repr(4),
        hs_msgs::FlightMode::Hover
    );
    assert_ne!(
        Open::<hs_msgs::FlightMode>::Unknown(200),
        Open::from_repr(4)
    );

    // A CRC error still rejects an open message.
    let mut bad = s.encode(&meta);
    bad[hs_msgs::HEADER_SIZE] ^= 0x01;
    assert_eq!(
        TelemetryState::decode(&bad).unwrap_err(),
        DecodeError::BadCrc
    );
}
