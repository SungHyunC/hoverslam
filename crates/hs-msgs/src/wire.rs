//! Packet framing shared by every message: CCSDS primary header, 16-byte time
//! secondary header, big-endian payload, CRC-16/CCITT-FALSE trailer.
//!
//! See `docs/icd.md` for the normative description.

use core::fmt;

/// Size of the CCSDS primary header in bytes.
pub const PRIMARY_HEADER_SIZE: usize = 6;
/// Size of the time secondary header (tick u64 + met_us u64) in bytes.
pub const SECONDARY_HEADER_SIZE: usize = 16;
/// Primary plus secondary header.
pub const HEADER_SIZE: usize = PRIMARY_HEADER_SIZE + SECONDARY_HEADER_SIZE;
/// Size of the CRC trailer in bytes.
pub const CRC_SIZE: usize = 2;
/// Fixed per-packet overhead (headers plus CRC).
pub const PACKET_OVERHEAD: usize = HEADER_SIZE + CRC_SIZE;
/// Mask of the 11-bit APID.
pub const APID_MASK: u16 = 0x07FF;
/// Mask of the 14-bit sequence count.
pub const SEQ_COUNT_MASK: u16 = 0x3FFF;
/// Largest packet any hoverslam link carries; receive buffers use this size.
pub const MAX_DATAGRAM_SIZE: usize = 1024;

/// CCSDS packet type bit.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum PacketType {
    /// Telemetry (type bit 0).
    Telemetry = 0,
    /// Telecommand (type bit 1).
    Telecommand = 1,
}

/// Header values that vary per packet.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct PacketMeta {
    /// 14-bit CCSDS sequence count (masked on encode).
    pub seq_count: u16,
    /// Simulation tick (1 kHz physics steps since start).
    pub tick: u64,
    /// Mission elapsed time in microseconds.
    pub met_us: u64,
}

/// Why a packet failed to decode.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum DecodeError {
    /// Buffer length differs from the message's fixed packet size.
    WrongSize,
    /// CCSDS version number is not 0.
    BadVersion,
    /// TM/TC bit does not match the message.
    WrongPacketType,
    /// Secondary header flag is 0.
    NoSecondaryHeader,
    /// APID does not match the message (or is unknown, for `decode_any`).
    WrongApid,
    /// Sequence flags are not 0b11 (unsegmented).
    BadSequenceFlags,
    /// Packet data length field inconsistent with the size.
    BadDataLength,
    /// CRC trailer mismatch.
    BadCrc,
    /// An enum field of a strict message (`enum_decode = "strict"`, the
    /// default) holds an undefined value. Open messages keep the value instead
    /// (see [`Open`]).
    BadEnum,
    /// A bool field holds a value other than 0 or 1.
    BadBool,
}

impl fmt::Display for DecodeError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let s = match self {
            Self::WrongSize => "wrong size",
            Self::BadVersion => "bad CCSDS version",
            Self::WrongPacketType => "wrong packet type",
            Self::NoSecondaryHeader => "no secondary header",
            Self::WrongApid => "wrong APID",
            Self::BadSequenceFlags => "bad sequence flags",
            Self::BadDataLength => "bad data length",
            Self::BadCrc => "bad CRC",
            Self::BadEnum => "bad enum value",
            Self::BadBool => "bad bool value",
        };
        f.write_str(s)
    }
}

impl core::error::Error for DecodeError {}

/// The output buffer is shorter than the packet.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct BufferTooSmall {
    /// Bytes needed.
    pub needed: usize,
}

impl fmt::Display for BufferTooSmall {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "output buffer too small, need {} bytes", self.needed)
    }
}

impl core::error::Error for BufferTooSmall {}

/// CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF, no reflection, xorout 0.
pub const fn crc16_ccitt_false(data: &[u8]) -> u16 {
    let mut crc: u16 = 0xFFFF;
    let mut i = 0;
    while i < data.len() {
        crc ^= (data[i] as u16) << 8;
        let mut bit = 0;
        while bit < 8 {
            crc = if crc & 0x8000 != 0 {
                (crc << 1) ^ 0x1021
            } else {
                crc << 1
            };
            bit += 1;
        }
        i += 1;
    }
    crc
}

/// A fixed-size packet type generated from `interface/messages.toml`.
pub trait Message: Sized + Copy + PartialEq + fmt::Debug {
    /// Message name as written in messages.toml.
    const NAME: &'static str;
    /// 11-bit APID.
    const APID: u16;
    /// TM or TC.
    const PACKET_TYPE: PacketType;
    /// Payload size in bytes.
    const PAYLOAD_SIZE: usize;
    /// Full packet size in bytes (headers + payload + CRC).
    const PACKET_SIZE: usize = PACKET_OVERHEAD + Self::PAYLOAD_SIZE;

    /// Writes the payload. `payload.len()` must equal `PAYLOAD_SIZE`.
    fn encode_payload(&self, payload: &mut [u8]);

    /// Reads the payload. `payload.len()` must equal `PAYLOAD_SIZE`.
    fn decode_payload(payload: &[u8]) -> Result<Self, DecodeError>;

    /// Encodes the full packet into the front of `out`; returns its length.
    fn encode_into(&self, meta: &PacketMeta, out: &mut [u8]) -> Result<usize, BufferTooSmall> {
        let n = Self::PACKET_SIZE;
        let out = out.get_mut(..n).ok_or(BufferTooSmall { needed: n })?;
        write_header(out, Self::PACKET_TYPE, Self::APID, meta);
        self.encode_payload(&mut out[HEADER_SIZE..n - CRC_SIZE]);
        write_crc(out);
        Ok(n)
    }

    /// Decodes and validates a complete packet (one datagram).
    fn decode(bytes: &[u8]) -> Result<(Self, PacketMeta), DecodeError> {
        let meta = check_packet(bytes, Self::PACKET_TYPE, Self::APID, Self::PACKET_SIZE)?;
        let msg = Self::decode_payload(&bytes[HEADER_SIZE..Self::PACKET_SIZE - CRC_SIZE])?;
        Ok((msg, meta))
    }

    /// Number of enum fields holding a value the schema does not define.
    /// Always 0 for strict messages, which reject such packets.
    fn unknown_enum_values(&self) -> usize {
        0
    }
}

/// A generated enum: wire representation and names.
pub trait WireEnum: Sized + Copy + Eq + Default + fmt::Debug + 'static {
    /// Unsigned wire type (`repr` in messages.toml).
    type Repr: Copy + Eq + core::hash::Hash + Default + fmt::Debug + fmt::Display;
    /// Wire value.
    fn to_repr(self) -> Self::Repr;
    /// Variant for a wire value, or `None` if undefined.
    fn from_repr(value: Self::Repr) -> Option<Self>;
    /// Name as written in messages.toml.
    fn name(self) -> &'static str;
}

/// Enum field of an open message (`enum_decode = "open"` in messages.toml):
/// a value this build does not define is kept rather than failing the packet,
/// so a newer sender's code still reaches the operator as `UNKNOWN(n)`.
#[derive(Clone, Copy)]
pub enum Open<E: WireEnum> {
    /// A variant defined in the schema.
    Known(E),
    /// Raw wire value that names no variant.
    Unknown(E::Repr),
}

impl<E: WireEnum> Open<E> {
    /// Wraps a wire value; never fails.
    pub fn from_repr(value: E::Repr) -> Self {
        E::from_repr(value).map_or(Self::Unknown(value), Self::Known)
    }

    /// Wire value (raw for `Unknown`), so a packet re-encodes byte for byte.
    pub fn to_repr(self) -> E::Repr {
        match self {
            Self::Known(e) => e.to_repr(),
            Self::Unknown(r) => r,
        }
    }

    /// The variant, or `None` for an undefined value.
    pub fn known(self) -> Option<E> {
        match self {
            Self::Known(e) => Some(e),
            Self::Unknown(_) => None,
        }
    }

    /// True for a defined value.
    pub fn is_known(self) -> bool {
        matches!(self, Self::Known(_))
    }

    /// Variant name, or `None` for an undefined value; `Display` gives `UNKNOWN(n)`.
    pub fn name(self) -> Option<&'static str> {
        self.known().map(E::name)
    }
}

impl<E: WireEnum> Default for Open<E> {
    fn default() -> Self {
        Self::Known(E::default())
    }
}

impl<E: WireEnum> From<E> for Open<E> {
    fn from(e: E) -> Self {
        Self::Known(e)
    }
}

/// Compares wire values, so `Known(e) == Unknown(r)` never holds for a defined `r`.
impl<E: WireEnum> PartialEq for Open<E> {
    fn eq(&self, other: &Self) -> bool {
        self.to_repr() == other.to_repr()
    }
}

impl<E: WireEnum> Eq for Open<E> {}

impl<E: WireEnum> core::hash::Hash for Open<E> {
    fn hash<H: core::hash::Hasher>(&self, state: &mut H) {
        self.to_repr().hash(state);
    }
}

impl<E: WireEnum> PartialEq<E> for Open<E> {
    fn eq(&self, other: &E) -> bool {
        self.known() == Some(*other)
    }
}

impl<E: WireEnum> fmt::Debug for Open<E> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Known(e) => fmt::Debug::fmt(e, f),
            Self::Unknown(r) => write!(f, "Unknown({r})"),
        }
    }
}

/// Variant name, or `UNKNOWN(n)` with the decimal wire value.
impl<E: WireEnum> fmt::Display for Open<E> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Known(e) => f.write_str(e.name()),
            Self::Unknown(r) => write!(f, "UNKNOWN({r})"),
        }
    }
}

/// Writes primary and secondary header into `packet` (whose length is the packet size).
pub fn write_header(packet: &mut [u8], packet_type: PacketType, apid: u16, meta: &PacketMeta) {
    let word0 = ((packet_type as u16) << 12) | 0x0800 | (apid & APID_MASK);
    let word1 = 0xC000 | (meta.seq_count & SEQ_COUNT_MASK);
    // Packet sizes are bounded by MAX_DATAGRAM_SIZE, so this never truncates.
    let data_len = (packet.len() - PRIMARY_HEADER_SIZE - 1) as u16;
    packet[0..2].copy_from_slice(&word0.to_be_bytes());
    packet[2..4].copy_from_slice(&word1.to_be_bytes());
    packet[4..6].copy_from_slice(&data_len.to_be_bytes());
    packet[6..14].copy_from_slice(&meta.tick.to_be_bytes());
    packet[14..22].copy_from_slice(&meta.met_us.to_be_bytes());
}

/// Computes the CRC over all but the last two bytes and stores it there.
pub fn write_crc(packet: &mut [u8]) {
    let body = packet.len() - CRC_SIZE;
    let crc = crc16_ccitt_false(&packet[..body]);
    packet[body..].copy_from_slice(&crc.to_be_bytes());
}

/// Validates framing (size, header fields, CRC) and returns the metadata.
pub fn check_packet(
    bytes: &[u8],
    packet_type: PacketType,
    apid: u16,
    packet_size: usize,
) -> Result<PacketMeta, DecodeError> {
    if bytes.len() != packet_size {
        return Err(DecodeError::WrongSize);
    }
    let word0 = u16::from_be_bytes([bytes[0], bytes[1]]);
    let word1 = u16::from_be_bytes([bytes[2], bytes[3]]);
    let data_len = usize::from(u16::from_be_bytes([bytes[4], bytes[5]]));
    if word0 >> 13 != 0 {
        return Err(DecodeError::BadVersion);
    }
    if (word0 >> 12) & 1 != packet_type as u16 {
        return Err(DecodeError::WrongPacketType);
    }
    if word0 & 0x0800 == 0 {
        return Err(DecodeError::NoSecondaryHeader);
    }
    if word0 & APID_MASK != apid {
        return Err(DecodeError::WrongApid);
    }
    if word1 >> 14 != 0b11 {
        return Err(DecodeError::BadSequenceFlags);
    }
    if data_len != packet_size - PRIMARY_HEADER_SIZE - 1 {
        return Err(DecodeError::BadDataLength);
    }
    let body = packet_size - CRC_SIZE;
    let crc = u16::from_be_bytes([bytes[body], bytes[body + 1]]);
    if crc16_ccitt_false(&bytes[..body]) != crc {
        return Err(DecodeError::BadCrc);
    }
    Ok(PacketMeta {
        seq_count: word1 & SEQ_COUNT_MASK,
        tick: u64::from_be_bytes(take(bytes, 6)),
        met_us: u64::from_be_bytes(take(bytes, 14)),
    })
}

/// APID of a datagram for dispatch, or `None` if shorter than a primary header.
pub fn peek_apid(bytes: &[u8]) -> Option<u16> {
    (bytes.len() >= PRIMARY_HEADER_SIZE)
        .then(|| u16::from_be_bytes([bytes[0], bytes[1]]) & APID_MASK)
}

/// Copies `N` bytes starting at `offset`. Used by generated code.
#[inline]
pub fn take<const N: usize>(bytes: &[u8], offset: usize) -> [u8; N] {
    let mut out = [0u8; N];
    out.copy_from_slice(&bytes[offset..offset + N]);
    out
}

/// Stores `N` bytes at `offset`. Used by generated code.
#[inline]
pub fn put<const N: usize>(out: &mut [u8], offset: usize, bytes: [u8; N]) {
    out[offset..offset + N].copy_from_slice(&bytes);
}

/// Reads a bool byte (0 or 1). Used by generated code.
#[inline]
pub fn get_bool(bytes: &[u8], offset: usize) -> Result<bool, DecodeError> {
    match bytes[offset] {
        0 => Ok(false),
        1 => Ok(true),
        _ => Err(DecodeError::BadBool),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn crc_check_value() {
        assert_eq!(crc16_ccitt_false(b"123456789"), 0x29B1);
        assert_eq!(crc16_ccitt_false(b""), 0xFFFF);
    }

    #[test]
    fn peek_apid_short() {
        assert_eq!(peek_apid(&[0x08, 0x20, 0, 0, 0]), None);
        assert_eq!(peek_apid(&[0x08, 0x20, 0, 0, 0, 0]), Some(0x020));
    }
}
