//! File formats of the navigation cross-check (docs/nav.md section 10):
//!
//! * the **sensor replay log** (`.hssens`): the `SensorFrame` stream exactly
//!   as fsw received it, written by `hs-sim --record-sensors`;
//! * the **nav output** file (`.hsnav`): one filter state and covariance per
//!   `SensorFrame`, written by both navigation replay tools (C++ and Rust)
//!   so CI can compare them;
//! * the **config hash** that ties both files to the `vehicle.toml`,
//!   `site.toml` and `nav.toml` they were made with.
//!
//! Everything is big-endian, like the wire format.

use std::io::{self, Read, Write};

/// Sensor log magic.
pub const SENSOR_LOG_MAGIC: [u8; 8] = *b"HSSNS\0\r\n";
/// Sensor log format version: 2 since the SensorFrame carries three units of
/// each sensor kind (protocol 4, docs/nav.md section 11.1).
pub const SENSOR_LOG_VERSION: u16 = 2;
/// Nav output magic.
pub const NAV_OUTPUT_MAGIC: [u8; 8] = *b"HSNAV\0\r\n";
/// Nav output format version: 2 since the filter estimates the GNSS and
/// altimeter biases (19 error states, docs/nav.md section 10.2).
pub const NAV_OUTPUT_VERSION: u16 = 2;
/// Size of either file header.
pub const FILE_HEADER_SIZE: usize = 64;

/// FNV-1a 64 over `bytes`.
pub fn fnv1a64(bytes: &[u8]) -> u64 {
    let mut h: u64 = 0xcbf2_9ce4_8422_2325;
    for &b in bytes {
        h ^= u64::from(b);
        h = h.wrapping_mul(0x0000_0100_0000_01b3);
    }
    h
}

/// Hash of a configuration file (docs/icd.md section 11.3): FNV-1a 64 over
/// its bytes with every CR LF pair replaced by LF, so a Windows checkout
/// hashes like a Linux one.
pub fn config_hash(bytes: &[u8]) -> u64 {
    let mut h: u64 = 0xcbf2_9ce4_8422_2325;
    for (i, &b) in bytes.iter().enumerate() {
        if b == b'\r' && bytes.get(i + 1) == Some(&b'\n') {
            continue;
        }
        h ^= u64::from(b);
        h = h.wrapping_mul(0x0000_0100_0000_01b3);
    }
    h
}

/// Errors reading either file.
#[derive(Debug)]
pub enum FormatError {
    /// I/O error.
    Io(io::Error),
    /// Wrong magic, unsupported version or non-zero reserved bytes.
    BadHeader(String),
    /// A record is malformed.
    BadRecord {
        /// Byte offset of the record.
        offset: u64,
        /// What is wrong.
        reason: String,
    },
}

impl std::fmt::Display for FormatError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Io(e) => write!(f, "I/O: {e}"),
            Self::BadHeader(s) => write!(f, "bad file header: {s}"),
            Self::BadRecord { offset, reason } => {
                write!(f, "bad record at byte {offset}: {reason}")
            }
        }
    }
}

impl std::error::Error for FormatError {}

impl From<io::Error> for FormatError {
    fn from(e: io::Error) -> Self {
        Self::Io(e)
    }
}

fn be_u16(b: &[u8], at: usize) -> u16 {
    u16::from_be_bytes([b[at], b[at + 1]])
}

fn be_u32(b: &[u8], at: usize) -> u32 {
    u32::from_be_bytes(b[at..at + 4].try_into().expect("4 bytes"))
}

fn be_u64(b: &[u8], at: usize) -> u64 {
    u64::from_be_bytes(b[at..at + 8].try_into().expect("8 bytes"))
}

/// Reads until `buf` is full or the input ends; returns the bytes read.
fn read_full<R: Read>(r: &mut R, buf: &mut [u8]) -> io::Result<usize> {
    let mut n = 0;
    while n < buf.len() {
        match r.read(&mut buf[n..]) {
            Ok(0) => break,
            Ok(k) => n += k,
            Err(e) if e.kind() == io::ErrorKind::Interrupted => {}
            Err(e) => return Err(e),
        }
    }
    Ok(n)
}

fn check_reserved(h: &[u8], ranges: &[(usize, usize)]) -> Result<(), FormatError> {
    for &(a, b) in ranges {
        if h[a..b].iter().any(|&x| x != 0) {
            return Err(FormatError::BadHeader(format!(
                "reserved bytes {a}..{b} are not zero"
            )));
        }
    }
    Ok(())
}

// ---------------------------------------------------------------------------
// Sensor replay log
// ---------------------------------------------------------------------------

/// Sensor log file header (docs/nav.md section 10.1).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SensorLogHeader {
    /// `meta.protocol_version` of the recorder.
    pub protocol_version: u16,
    /// `SCHEMA_HASH` of the recorder.
    pub schema_hash: u64,
    /// [`config_hash`] of the `vehicle.toml` the run used.
    pub vehicle_hash: u64,
    /// [`config_hash`] of the `site.toml` the run used.
    pub site_hash: u64,
    /// Scenario seed (informational).
    pub seed: u64,
    /// Physics rate (informational).
    pub physics_rate_hz: u32,
    /// Ticks per SensorFrame (informational).
    pub fsw_rate_divider: u32,
    /// [`config_hash`] of the scenario file the run used (informational).
    pub scenario_hash: u64,
}

impl SensorLogHeader {
    /// The 64 header bytes.
    pub fn encode(&self) -> [u8; FILE_HEADER_SIZE] {
        let mut h = [0u8; FILE_HEADER_SIZE];
        h[0..8].copy_from_slice(&SENSOR_LOG_MAGIC);
        h[8..10].copy_from_slice(&SENSOR_LOG_VERSION.to_be_bytes());
        h[10..12].copy_from_slice(&self.protocol_version.to_be_bytes());
        h[16..24].copy_from_slice(&self.schema_hash.to_be_bytes());
        h[24..32].copy_from_slice(&self.vehicle_hash.to_be_bytes());
        h[32..40].copy_from_slice(&self.site_hash.to_be_bytes());
        h[40..48].copy_from_slice(&self.seed.to_be_bytes());
        h[48..52].copy_from_slice(&self.physics_rate_hz.to_be_bytes());
        h[52..56].copy_from_slice(&self.fsw_rate_divider.to_be_bytes());
        h[56..64].copy_from_slice(&self.scenario_hash.to_be_bytes());
        h
    }

    /// Parses and checks the 64 header bytes.
    pub fn decode(h: &[u8; FILE_HEADER_SIZE]) -> Result<Self, FormatError> {
        if h[0..8] != SENSOR_LOG_MAGIC {
            return Err(FormatError::BadHeader("not a sensor log (magic)".into()));
        }
        let version = be_u16(h, 8);
        if version != SENSOR_LOG_VERSION {
            return Err(FormatError::BadHeader(format!(
                "sensor log version {version}, this build reads {SENSOR_LOG_VERSION}"
            )));
        }
        check_reserved(h, &[(12, 16)])?;
        Ok(Self {
            protocol_version: be_u16(h, 10),
            schema_hash: be_u64(h, 16),
            vehicle_hash: be_u64(h, 24),
            site_hash: be_u64(h, 32),
            seed: be_u64(h, 40),
            physics_rate_hz: be_u32(h, 48),
            fsw_rate_divider: be_u32(h, 52),
            scenario_hash: be_u64(h, 56),
        })
    }
}

/// Writes a sensor log: the header, then one record per `SensorFrame`.
#[derive(Debug)]
pub struct SensorLogWriter<W: Write> {
    out: W,
    records: u64,
}

impl<W: Write> SensorLogWriter<W> {
    /// Writes the header.
    pub fn new(mut out: W, header: &SensorLogHeader) -> io::Result<Self> {
        out.write_all(&header.encode())?;
        Ok(Self { out, records: 0 })
    }

    /// Appends one encoded `SensorFrame` packet (header, payload and CRC),
    /// exactly the bytes of its first transmission to fsw.
    pub fn write_packet(&mut self, packet: &[u8]) -> io::Result<()> {
        let len = u16::try_from(packet.len())
            .ok()
            .filter(|&n| n > 0 && usize::from(n) <= hs_msgs::MAX_DATAGRAM_SIZE)
            .ok_or_else(|| io::Error::new(io::ErrorKind::InvalidInput, "bad packet length"))?;
        self.out.write_all(&len.to_be_bytes())?;
        self.out.write_all(packet)?;
        self.records += 1;
        Ok(())
    }

    /// Records written.
    pub fn records(&self) -> u64 {
        self.records
    }

    /// Flushes and returns the writer.
    pub fn finish(mut self) -> io::Result<W> {
        self.out.flush()?;
        Ok(self.out)
    }
}

/// Reads a sensor log.
#[derive(Debug)]
pub struct SensorLogReader<R: Read> {
    input: R,
    header: SensorLogHeader,
    offset: u64,
}

impl<R: Read> SensorLogReader<R> {
    /// Reads and checks the header.
    pub fn new(mut input: R) -> Result<Self, FormatError> {
        let mut h = [0u8; FILE_HEADER_SIZE];
        if read_full(&mut input, &mut h)? != FILE_HEADER_SIZE {
            return Err(FormatError::BadHeader(
                "file shorter than its header".into(),
            ));
        }
        Ok(Self {
            header: SensorLogHeader::decode(&h)?,
            input,
            offset: FILE_HEADER_SIZE as u64,
        })
    }

    /// The file header.
    pub fn header(&self) -> SensorLogHeader {
        self.header
    }

    /// The next packet, or `None` at the end. A truncated last record (the
    /// recorder was killed mid-write) also ends the file.
    pub fn next_packet(&mut self) -> Result<Option<Vec<u8>>, FormatError> {
        let at = self.offset;
        let mut len = [0u8; 2];
        let n = read_full(&mut self.input, &mut len)?;
        if n < 2 {
            return Ok(None);
        }
        let len = usize::from(u16::from_be_bytes(len));
        if len == 0 || len > hs_msgs::MAX_DATAGRAM_SIZE {
            return Err(FormatError::BadRecord {
                offset: at,
                reason: format!("length {len}"),
            });
        }
        let mut bytes = vec![0u8; len];
        if read_full(&mut self.input, &mut bytes)? != len {
            return Ok(None);
        }
        self.offset += 2 + len as u64;
        Ok(Some(bytes))
    }
}

// ---------------------------------------------------------------------------
// Nav output
// ---------------------------------------------------------------------------

/// Which navigation implementation wrote a nav output file.
pub mod implementation {
    /// Not stated.
    pub const UNSPECIFIED: u16 = 0;
    /// The C++ filter of hs-fsw.
    pub const FSW_CPP: u16 = 1;
    /// The Rust filter.
    pub const RUST: u16 = 2;
    /// The Python reference (tools/nav).
    pub const PYTHON_REFERENCE: u16 = 3;
}

/// Nav output file header (docs/nav.md section 10.2).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct NavOutputHeader {
    /// [`implementation`] code of the writer.
    pub implementation: u16,
    /// [`fnv1a64`] of the whole input sensor log file.
    pub sensor_log_hash: u64,
    /// [`config_hash`] of the `vehicle.toml` the filter read.
    pub vehicle_hash: u64,
    /// [`config_hash`] of the `site.toml` the filter read.
    pub site_hash: u64,
    /// [`config_hash`] of the `nav.toml` the filter read.
    pub nav_hash: u64,
    /// `SCHEMA_HASH` of the writer's packet codecs.
    pub schema_hash: u64,
}

impl NavOutputHeader {
    /// The 64 header bytes.
    pub fn encode(&self) -> [u8; FILE_HEADER_SIZE] {
        let mut h = [0u8; FILE_HEADER_SIZE];
        h[0..8].copy_from_slice(&NAV_OUTPUT_MAGIC);
        h[8..10].copy_from_slice(&NAV_OUTPUT_VERSION.to_be_bytes());
        h[10..12].copy_from_slice(&self.implementation.to_be_bytes());
        h[16..24].copy_from_slice(&self.sensor_log_hash.to_be_bytes());
        h[24..32].copy_from_slice(&self.vehicle_hash.to_be_bytes());
        h[32..40].copy_from_slice(&self.site_hash.to_be_bytes());
        h[40..48].copy_from_slice(&self.nav_hash.to_be_bytes());
        h[48..56].copy_from_slice(&self.schema_hash.to_be_bytes());
        h
    }

    /// Parses and checks the 64 header bytes.
    pub fn decode(h: &[u8; FILE_HEADER_SIZE]) -> Result<Self, FormatError> {
        if h[0..8] != NAV_OUTPUT_MAGIC {
            return Err(FormatError::BadHeader(
                "not a nav output file (magic)".into(),
            ));
        }
        let version = be_u16(h, 8);
        if version != NAV_OUTPUT_VERSION {
            return Err(FormatError::BadHeader(format!(
                "nav output version {version}, this build reads {NAV_OUTPUT_VERSION}"
            )));
        }
        check_reserved(h, &[(12, 16), (56, 64)])?;
        Ok(Self {
            implementation: be_u16(h, 10),
            sensor_log_hash: be_u64(h, 16),
            vehicle_hash: be_u64(h, 24),
            site_hash: be_u64(h, 32),
            nav_hash: be_u64(h, 40),
            schema_hash: be_u64(h, 48),
        })
    }
}

/// Number of error states.
pub const ERROR_STATES: usize = 19;
/// Numbers of the nominal state: the attitude quaternion has 4, its error 3.
pub const STATE_NUMBERS: usize = ERROR_STATES + 1;
/// Unique covariance entries (upper triangle with the diagonal).
pub const COVARIANCE_ENTRIES: usize = ERROR_STATES * (ERROR_STATES + 1) / 2;
/// Number of counters in a nav output record (docs/nav.md section 10.2).
pub const NAV_COUNTS: usize = 11;
/// Size of one nav output record.
pub const NAV_RECORD_SIZE: usize =
    8 + 8 + 1 + 8 + STATE_NUMBERS * 8 + COVARIANCE_ENTRIES * 8 + NAV_COUNTS * 4;

/// One nav output record: the filter output after one `SensorFrame`
/// (docs/nav.md section 10.2).
#[derive(Debug, Clone, PartialEq)]
pub struct NavRecord {
    /// Header tick of the SensorFrame.
    pub tick: u64,
    /// Header MET of the SensorFrame [us].
    pub met_us: u64,
    /// `NavStatus` wire value.
    pub nav_status: u8,
    /// MET of the newest fused epoch [us]; 0 before alignment completes.
    pub fused_met_us: u64,
    /// Output state at `met_us`: position (3), velocity (3), attitude
    /// quaternion w x y z (4), accelerometer bias (3), gyro bias (3), GNSS
    /// position bias (3), altimeter range bias (1).
    pub state: [f64; STATE_NUMBERS],
    /// Output error-state covariance, upper triangle row by row
    /// (P00, P01, .., P0,18, P11, ..).
    pub covariance: [f64; COVARIANCE_ENTRIES],
    /// Counters, in this order: GNSS position accepted, rejected; GNSS
    /// velocity accepted, rejected; altimeter accepted, rejected; GNSS late;
    /// altimeter late; ZUPT accepted, rejected; GNSS resets.
    pub counts: [u32; NAV_COUNTS],
}

impl Default for NavRecord {
    fn default() -> Self {
        Self {
            tick: 0,
            met_us: 0,
            nav_status: 0,
            fused_met_us: 0,
            state: [0.0; STATE_NUMBERS],
            covariance: [0.0; COVARIANCE_ENTRIES],
            counts: [0; NAV_COUNTS],
        }
    }
}

impl NavRecord {
    /// Index of `P[i][j]` (either order) in [`NavRecord::covariance`].
    pub fn cov_index(i: usize, j: usize) -> usize {
        let (r, c) = if i <= j { (i, j) } else { (j, i) };
        r * ERROR_STATES - r * (r + 1) / 2 + c
    }

    /// `P[i][j]`.
    pub fn cov(&self, i: usize, j: usize) -> f64 {
        self.covariance[Self::cov_index(i, j)]
    }

    /// The record bytes.
    pub fn encode(&self) -> [u8; NAV_RECORD_SIZE] {
        let mut b = [0u8; NAV_RECORD_SIZE];
        let mut at = 0;
        let mut put = |bytes: &[u8]| {
            b[at..at + bytes.len()].copy_from_slice(bytes);
            at += bytes.len();
        };
        put(&self.tick.to_be_bytes());
        put(&self.met_us.to_be_bytes());
        put(&[self.nav_status]);
        put(&self.fused_met_us.to_be_bytes());
        for v in self.state {
            put(&v.to_be_bytes());
        }
        for v in self.covariance {
            put(&v.to_be_bytes());
        }
        for v in self.counts {
            put(&v.to_be_bytes());
        }
        b
    }

    /// Parses record bytes.
    pub fn decode(b: &[u8; NAV_RECORD_SIZE]) -> Self {
        let mut r = Self {
            tick: be_u64(b, 0),
            met_us: be_u64(b, 8),
            nav_status: b[16],
            fused_met_us: be_u64(b, 17),
            ..Self::default()
        };
        let mut at = 25;
        for v in &mut r.state {
            *v = f64::from_bits(be_u64(b, at));
            at += 8;
        }
        for v in &mut r.covariance {
            *v = f64::from_bits(be_u64(b, at));
            at += 8;
        }
        for v in &mut r.counts {
            *v = be_u32(b, at);
            at += 4;
        }
        debug_assert_eq!(at, NAV_RECORD_SIZE);
        r
    }
}

/// Reads a nav output file.
#[derive(Debug)]
pub struct NavOutputReader<R: Read> {
    input: R,
    header: NavOutputHeader,
    offset: u64,
}

impl<R: Read> NavOutputReader<R> {
    /// Reads and checks the header.
    pub fn new(mut input: R) -> Result<Self, FormatError> {
        let mut h = [0u8; FILE_HEADER_SIZE];
        if read_full(&mut input, &mut h)? != FILE_HEADER_SIZE {
            return Err(FormatError::BadHeader(
                "file shorter than its header".into(),
            ));
        }
        Ok(Self {
            header: NavOutputHeader::decode(&h)?,
            input,
            offset: FILE_HEADER_SIZE as u64,
        })
    }

    /// The file header.
    pub fn header(&self) -> NavOutputHeader {
        self.header
    }

    /// The next record, or `None` at the end. Unlike the sensor log, a
    /// partial record is an error: a replay tool that stops mid-file failed.
    pub fn next_record(&mut self) -> Result<Option<NavRecord>, FormatError> {
        let mut b = [0u8; NAV_RECORD_SIZE];
        match read_full(&mut self.input, &mut b)? {
            0 => Ok(None),
            NAV_RECORD_SIZE => {
                self.offset += NAV_RECORD_SIZE as u64;
                Ok(Some(NavRecord::decode(&b)))
            }
            n => Err(FormatError::BadRecord {
                offset: self.offset,
                reason: format!("truncated record ({n} of {NAV_RECORD_SIZE} bytes)"),
            }),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hs_msgs::{Message, PacketMeta, SensorFrame};

    #[test]
    fn hashes() {
        assert_eq!(fnv1a64(b""), 0xcbf2_9ce4_8422_2325);
        assert_eq!(fnv1a64(b"a"), 0xaf63_dc4c_8601_ec8c);
        assert_eq!(
            config_hash(b"x = 1\r\ny = 2\r\n"),
            fnv1a64(b"x = 1\ny = 2\n")
        );
        assert_eq!(config_hash(b"a\rb"), fnv1a64(b"a\rb"));
    }

    fn header() -> SensorLogHeader {
        SensorLogHeader {
            protocol_version: hs_msgs::PROTOCOL_VERSION,
            schema_hash: hs_msgs::SCHEMA_HASH,
            vehicle_hash: 1,
            site_hash: 2,
            seed: 7,
            physics_rate_hz: 1000,
            fsw_rate_divider: 10,
            scenario_hash: 0x1122_3344_5566_7788,
        }
    }

    #[test]
    fn sensor_log_roundtrip_and_truncated_tail() {
        let mut w = SensorLogWriter::new(Vec::new(), &header()).unwrap();
        let mut packets = Vec::new();
        for i in 0..3u64 {
            let f = SensorFrame {
                gnss_fix_count: [i as u32; 3],
                ..Default::default()
            };
            let p = f.encode(&PacketMeta {
                seq_count: i as u16,
                tick: 10 * i,
                met_us: 10_000 * i,
            });
            w.write_packet(&p).unwrap();
            packets.push(p.to_vec());
        }
        assert_eq!(w.records(), 3);
        let mut bytes = w.finish().unwrap();
        assert_eq!(bytes.len(), 64 + 3 * (2 + SensorFrame::PACKET_SIZE));
        let mut r = SensorLogReader::new(&bytes[..]).unwrap();
        assert_eq!(r.header(), header());
        for p in &packets {
            assert_eq!(r.next_packet().unwrap().as_ref(), Some(p));
        }
        assert!(r.next_packet().unwrap().is_none());
        bytes.truncate(bytes.len() - 5);
        let mut r = SensorLogReader::new(&bytes[..]).unwrap();
        assert_eq!(r.next_packet().unwrap().as_ref(), Some(&packets[0]));
        assert_eq!(r.next_packet().unwrap().as_ref(), Some(&packets[1]));
        assert!(r.next_packet().unwrap().is_none());
    }

    #[test]
    fn sensor_log_rejects_bad_headers() {
        let good = header().encode();
        let mut bad = good;
        bad[0] = b'X';
        assert!(SensorLogReader::new(&bad[..]).is_err());
        let mut bad = good;
        bad[9] = 1; // version 1: the single-unit SensorFrame of protocol 3
        assert!(SensorLogReader::new(&bad[..]).is_err());
        let mut bad = good;
        bad[13] = 1;
        assert!(SensorLogReader::new(&bad[..]).is_err());
        assert!(SensorLogReader::new(&good[..10]).is_err());
    }

    #[test]
    fn nav_output_roundtrip() {
        assert_eq!(NAV_RECORD_SIZE, 1749);
        assert_eq!(NavRecord::cov_index(0, 0), 0);
        assert_eq!(NavRecord::cov_index(0, 18), 18);
        assert_eq!(NavRecord::cov_index(1, 1), 19);
        assert_eq!(NavRecord::cov_index(18, 18), COVARIANCE_ENTRIES - 1);
        assert_eq!(NavRecord::cov_index(3, 2), NavRecord::cov_index(2, 3));
        let h = NavOutputHeader {
            implementation: implementation::RUST,
            sensor_log_hash: 1,
            vehicle_hash: 2,
            site_hash: 3,
            nav_hash: 4,
            schema_hash: 5,
        };
        let mut rec = NavRecord {
            tick: 10,
            met_us: 10_000,
            nav_status: 2,
            fused_met_us: 5_000,
            counts: [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11],
            ..NavRecord::default()
        };
        for (i, v) in rec.state.iter_mut().enumerate() {
            *v = i as f64 * 0.5 - 1.0;
        }
        for (i, v) in rec.covariance.iter_mut().enumerate() {
            *v = 1e-9 * i as f64;
        }
        let mut bytes = h.encode().to_vec();
        bytes.extend_from_slice(&rec.encode());
        let mut r = NavOutputReader::new(&bytes[..]).unwrap();
        assert_eq!(r.header(), h);
        assert_eq!(r.next_record().unwrap(), Some(rec));
        assert_eq!(r.next_record().unwrap(), None);
        bytes.pop();
        let mut r = NavOutputReader::new(&bytes[..]).unwrap();
        assert!(r.next_record().is_err());
    }

    #[test]
    fn nav_output_of_another_version_is_refused() {
        let good = NavOutputHeader {
            implementation: implementation::RUST,
            sensor_log_hash: 1,
            vehicle_hash: 2,
            site_hash: 3,
            nav_hash: 4,
            schema_hash: 5,
        }
        .encode();
        assert_eq!(NAV_OUTPUT_VERSION, 2);
        // Version 1: 15 error states and 1157-byte records.
        for version in [1u16, 3] {
            let mut h = good;
            h[8..10].copy_from_slice(&version.to_be_bytes());
            let mut bytes = h.to_vec();
            bytes.extend_from_slice(&NavRecord::default().encode());
            let e = NavOutputReader::new(&bytes[..]).unwrap_err().to_string();
            assert!(
                e.contains(&format!("nav output version {version}, this build reads 2")),
                "{e}"
            );
        }
    }
}
