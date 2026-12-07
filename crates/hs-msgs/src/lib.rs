//! hoverslam packet definitions.
//!
//! Every type in [`generated`] comes from `interface/messages.toml` via
//! `tools/msggen`; do not edit it by hand. [`wire`] holds the shared framing:
//! CCSDS primary header, time secondary header, big-endian payload and a
//! CRC-16/CCITT-FALSE trailer (see `docs/icd.md`).
//!
//! The crate is `no_std` so the same definitions can run on a microcontroller.
//!
//! ```
//! use hs_msgs::{Command, CommandOpcode, Message, PacketMeta};
//!
//! let cmd = Command { cmd_seq: 1, opcode: CommandOpcode::Arm, ..Default::default() };
//! let meta = PacketMeta { seq_count: 0, tick: 0, met_us: 0 };
//! let bytes = cmd.encode(&meta);
//! assert_eq!(bytes.len(), Command::PACKET_SIZE);
//! let (decoded, _) = Command::decode(&bytes).unwrap();
//! assert_eq!(decoded, cmd);
//! ```
#![no_std]

#[rustfmt::skip]
pub mod generated;
pub mod wire;

pub use generated::*;
pub use wire::{
    crc16_ccitt_false, peek_apid, BufferTooSmall, DecodeError, Message, Open, PacketMeta,
    PacketType, WireEnum, HEADER_SIZE, MAX_DATAGRAM_SIZE, PACKET_OVERHEAD,
};
