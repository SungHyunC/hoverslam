//! Binary recording of raw packets with receive timestamps (`.hsrec`).
//!
//! Everything is big-endian, matching the wire format.
//!
//! ```text
//! file header (32 B)
//!   magic        8 B   "HSREC\0\r\n"
//!   version      u16   2 (1 is still read)
//!   reserved     u16   0
//!   reserved     u32   0
//!   schema_hash  u64   hs_msgs::SCHEMA_HASH of the recorder
//!   start_unix_us u64  wall-clock time of rx offset 0 (informational)
//! record, version 2 (17 B + len), repeated
//!   sync         u32   0x1ACFFC1D
//!   rx_offset_ns u64   receive time since recording start
//!   source       u8    0 = telemetry port, 1 = truth port, 2 = uplinked command
//!   len          u16   datagram length (<= MAX_DATAGRAM_SIZE)
//!   bytes        len   the datagram exactly as received or sent, valid or not
//!   crc          u16   CRC-16/CCITT-FALSE over rx_offset_ns..bytes
//! record, version 1 (11 B + len): the same without sync and crc
//! ```
//!
//! Raw bytes are stored before decoding, so a recording also preserves the
//! corrupt datagrams a run received; replay counts them again.
//!
//! A damaged version-2 record (bad sync, source, length or CRC) does not end
//! the file: the reader skips forward to the next sync marker that starts a
//! record with a valid CRC and counts what it skipped ([`Damage`]). A record
//! cut short at the end (a crash while recording) ends the file cleanly. A
//! version-1 file has no sync or CRC, so damage there ends the readable part,
//! also reported in [`Damage`] instead of as an error.

use std::fs::File;
use std::io::{self, BufReader, BufWriter, Read, Write};
use std::path::Path;
use std::time::{Duration, SystemTime, UNIX_EPOCH};

use crate::telemetry::Source;

/// File magic.
pub const MAGIC: [u8; 8] = *b"HSREC\0\r\n";
/// Format version written.
pub const FORMAT_VERSION: u16 = 2;
/// File header size.
pub const FILE_HEADER_SIZE: usize = 32;
/// Record sync marker (version 2).
pub const SYNC: [u8; 4] = [0x1A, 0xCF, 0xFC, 0x1D];
/// Record header size (version 2): sync, rx offset, source, length.
pub const RECORD_HEADER_SIZE: usize = 15;
/// Record trailer size (version 2): CRC.
pub const RECORD_TRAILER_SIZE: usize = 2;
/// Record header size of version 1.
pub const RECORD_HEADER_SIZE_V1: usize = 11;

/// Recording file header.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FileHeader {
    /// Schema hash of the recorder's packet definitions.
    pub schema_hash: u64,
    /// Wall-clock time of offset 0, microseconds since the Unix epoch.
    pub start_unix_us: u64,
}

/// One recorded datagram.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Record {
    /// Receive (or send) time since the recording started.
    pub rx: Duration,
    /// Which link.
    pub source: Source,
    /// Raw datagram.
    pub bytes: Vec<u8>,
}

/// Damage found while reading a recording.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Damage {
    /// Damaged stretches skipped between good records.
    pub skipped_regions: u64,
    /// Bytes in those stretches.
    pub skipped_bytes: u64,
    /// Bytes at the end that are the start of a record cut short (a crash
    /// while recording): they begin with the sync marker and the record
    /// they start runs past the end of the file. Anything else after the
    /// last good record (a complete record with a bad CRC, several records
    /// worth of damage) counts as a skipped region instead.
    pub tail_bytes: u64,
    /// Version 1 only: byte offset of a damaged record where reading stopped.
    pub v1_stopped_at: Option<u64>,
}

impl Damage {
    /// Whether anything was skipped or lost (an incomplete tail alone is the
    /// normal result of a crash and does not count).
    pub fn is_damaged(&self) -> bool {
        self.skipped_regions > 0 || self.v1_stopped_at.is_some()
    }
}

impl std::fmt::Display for Damage {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        if let Some(at) = self.v1_stopped_at {
            return write!(
                f,
                "damaged record at byte {at} in a version-1 recording (no sync markers): \
                 the rest of the file was not read"
            );
        }
        write!(
            f,
            "skipped {} damaged stretch(es), {} bytes; incomplete tail {} bytes",
            self.skipped_regions, self.skipped_bytes, self.tail_bytes
        )
    }
}

/// Errors reading a recording.
#[derive(Debug)]
pub enum RecordingError {
    /// I/O error.
    Io(io::Error),
    /// Not a recording, or an unsupported version.
    BadHeader(String),
}

impl std::fmt::Display for RecordingError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Io(e) => write!(f, "recording I/O: {e}"),
            Self::BadHeader(s) => write!(f, "not a valid recording: {s}"),
        }
    }
}

impl std::error::Error for RecordingError {}

impl From<io::Error> for RecordingError {
    fn from(e: io::Error) -> Self {
        Self::Io(e)
    }
}

/// Appends records to a writer.
#[derive(Debug)]
pub struct RecordWriter<W: Write> {
    out: W,
    records: u64,
}

impl RecordWriter<BufWriter<File>> {
    /// Creates (truncates) a recording file, with offset 0 = now.
    pub fn create(path: &Path) -> io::Result<Self> {
        let start_unix_us = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map_or(0, |d| d.as_micros() as u64);
        Self::new(
            BufWriter::new(File::create(path)?),
            FileHeader {
                schema_hash: hs_msgs::SCHEMA_HASH,
                start_unix_us,
            },
        )
    }
}

impl<W: Write> RecordWriter<W> {
    /// Writes the file header.
    pub fn new(mut out: W, header: FileHeader) -> io::Result<Self> {
        let mut h = [0u8; FILE_HEADER_SIZE];
        h[0..8].copy_from_slice(&MAGIC);
        h[8..10].copy_from_slice(&FORMAT_VERSION.to_be_bytes());
        h[16..24].copy_from_slice(&header.schema_hash.to_be_bytes());
        h[24..32].copy_from_slice(&header.start_unix_us.to_be_bytes());
        out.write_all(&h)?;
        Ok(Self { out, records: 0 })
    }

    /// Appends one datagram. Datagrams longer than `MAX_DATAGRAM_SIZE` are
    /// truncated to it (no valid packet is that long).
    pub fn write(&mut self, rx: Duration, source: Source, bytes: &[u8]) -> io::Result<()> {
        let bytes = &bytes[..bytes.len().min(hs_msgs::MAX_DATAGRAM_SIZE)];
        let mut rec = Vec::with_capacity(RECORD_HEADER_SIZE + bytes.len() + RECORD_TRAILER_SIZE);
        let ns = u64::try_from(rx.as_nanos()).unwrap_or(u64::MAX);
        rec.extend_from_slice(&SYNC);
        rec.extend_from_slice(&ns.to_be_bytes());
        rec.push(source.tag());
        rec.extend_from_slice(&(bytes.len() as u16).to_be_bytes());
        rec.extend_from_slice(bytes);
        let crc = hs_msgs::wire::crc16_ccitt_false(&rec[SYNC.len()..]);
        rec.extend_from_slice(&crc.to_be_bytes());
        self.out.write_all(&rec)?;
        self.records += 1;
        Ok(())
    }

    /// Records written.
    pub fn records(&self) -> u64 {
        self.records
    }

    /// Flushes buffered records.
    pub fn flush(&mut self) -> io::Result<()> {
        self.out.flush()
    }

    /// The inner writer.
    pub fn get_mut(&mut self) -> &mut W {
        &mut self.out
    }

    /// Flushes and returns the inner writer.
    pub fn into_inner(mut self) -> io::Result<W> {
        self.out.flush()?;
        Ok(self.out)
    }
}

/// Reads records from a recording.
#[derive(Debug)]
pub struct RecordReader<R: Read> {
    input: R,
    header: FileHeader,
    version: u16,
    /// Bytes read but not consumed, from file offset `buf_offset`.
    buf: Vec<u8>,
    pos: usize,
    buf_offset: u64,
    eof: bool,
    /// Start of the damaged stretch being skipped, if any.
    skipping_from: Option<u64>,
    /// Offset of a record that starts cleanly but runs past the end of the
    /// file, found while not skipping: the candidate crash tail.
    truncated_at: Option<u64>,
    damage: Damage,
}

impl RecordReader<BufReader<File>> {
    /// Opens a recording file.
    pub fn open(path: &Path) -> Result<Self, RecordingError> {
        Self::new(BufReader::new(File::open(path)?))
    }
}

impl<R: Read> RecordReader<R> {
    /// Reads and checks the file header.
    pub fn new(mut input: R) -> Result<Self, RecordingError> {
        let mut h = [0u8; FILE_HEADER_SIZE];
        input
            .read_exact(&mut h)
            .map_err(|_| RecordingError::BadHeader("file shorter than its header".into()))?;
        if h[0..8] != MAGIC {
            return Err(RecordingError::BadHeader("bad magic".into()));
        }
        let version = u16::from_be_bytes([h[8], h[9]]);
        if !(1..=FORMAT_VERSION).contains(&version) {
            return Err(RecordingError::BadHeader(format!(
                "format version {version}, this build reads 1 to {FORMAT_VERSION}"
            )));
        }
        let header = FileHeader {
            schema_hash: u64::from_be_bytes(h[16..24].try_into().unwrap_or_default()),
            start_unix_us: u64::from_be_bytes(h[24..32].try_into().unwrap_or_default()),
        };
        Ok(Self {
            input,
            header,
            version,
            buf: Vec::new(),
            pos: 0,
            buf_offset: FILE_HEADER_SIZE as u64,
            eof: false,
            skipping_from: None,
            truncated_at: None,
            damage: Damage::default(),
        })
    }

    /// File header.
    pub fn header(&self) -> FileHeader {
        self.header
    }

    /// Format version of the file.
    pub fn version(&self) -> u16 {
        self.version
    }

    /// Damage found so far (complete once [`Self::next_record`] returned
    /// `None`).
    pub fn damage(&self) -> Damage {
        self.damage
    }

    /// Operator notice if the file was recorded with another packet schema
    /// than this build's, `None` if they match. See [`schema_notice`].
    pub fn schema_notice(&self, file: &Path) -> Option<String> {
        schema_notice(file, self.header.schema_hash)
    }

    /// File offset of the next unread byte.
    fn offset(&self) -> u64 {
        self.buf_offset + self.pos as u64
    }

    /// Makes at least `n` unconsumed bytes available; false at end of file.
    fn fill(&mut self, n: usize) -> io::Result<bool> {
        while self.buf.len() - self.pos < n {
            if self.eof {
                return Ok(false);
            }
            if self.pos > 0 {
                self.buf.drain(..self.pos);
                self.buf_offset += self.pos as u64;
                self.pos = 0;
            }
            let old = self.buf.len();
            self.buf.resize(old + 64 * 1024, 0);
            let k = loop {
                match self.input.read(&mut self.buf[old..]) {
                    Ok(k) => break k,
                    Err(e) if e.kind() == io::ErrorKind::Interrupted => {}
                    Err(e) => {
                        self.buf.truncate(old);
                        return Err(e);
                    }
                }
            };
            self.buf.truncate(old + k);
            if k == 0 {
                self.eof = true;
            }
        }
        Ok(true)
    }

    /// Next record, `Ok(None)` at the end of the file. Damage is skipped and
    /// counted in [`Self::damage`]; only I/O errors are errors.
    pub fn next_record(&mut self) -> Result<Option<Record>, RecordingError> {
        if self.version == 1 {
            return self.next_record_v1();
        }
        loop {
            if !self.fill(RECORD_HEADER_SIZE)? {
                return Ok(self.end());
            }
            let at = self.offset();
            let b = &self.buf[self.pos..];
            if b[..4] != SYNC {
                self.skip_byte(at);
                continue;
            }
            let source = Source::from_tag(b[12]);
            let len = usize::from(u16::from_be_bytes([b[13], b[14]]));
            let (Some(source), true) = (source, len <= hs_msgs::MAX_DATAGRAM_SIZE) else {
                self.skip_byte(at);
                continue;
            };
            let total = RECORD_HEADER_SIZE + len + RECORD_TRAILER_SIZE;
            if !self.fill(total)? {
                // Not enough bytes left: a cut-short last record, or a damaged
                // length. Keep looking for a later complete record.
                if self.skipping_from.is_none() {
                    self.truncated_at = Some(at);
                }
                self.skip_byte(at);
                continue;
            }
            let b = &self.buf[self.pos..self.pos + total];
            let crc = u16::from_be_bytes([b[total - 2], b[total - 1]]);
            if hs_msgs::wire::crc16_ccitt_false(&b[SYNC.len()..total - 2]) != crc {
                self.skip_byte(at);
                continue;
            }
            let ns = u64::from_be_bytes(b[4..12].try_into().unwrap_or_default());
            let bytes = b[RECORD_HEADER_SIZE..RECORD_HEADER_SIZE + len].to_vec();
            if let Some(from) = self.skipping_from.take() {
                self.damage.skipped_regions += 1;
                self.damage.skipped_bytes += at - from;
            }
            self.pos += total;
            return Ok(Some(Record {
                rx: Duration::from_nanos(ns),
                source,
                bytes,
            }));
        }
    }

    fn skip_byte(&mut self, at: u64) {
        self.skipping_from.get_or_insert(at);
        self.pos += 1;
    }

    /// End of file: whatever was being skipped, plus what is left, is the
    /// tail. It is a crash tail only if it is the start of a record cut short:
    /// it begins with the sync marker (or a prefix of it, if shorter) and,
    /// for version 2, the record it starts runs past the end of the file.
    /// Anything else is damage at the end and is reported as such.
    fn end(&mut self) -> Option<Record> {
        let left = (self.buf.len() - self.pos) as u64;
        let start = self.skipping_from.take().unwrap_or_else(|| self.offset());
        let tail = self.offset() + left - start;
        let crash = tail == 0
            || self.version == 1
            || self.truncated_at == Some(start)
            || (start == self.offset() && {
                // Shorter than a record header: only a cut-short sync marker
                // and header qualify.
                let b = &self.buf[self.pos..];
                let n = b.len().min(SYNC.len());
                b[..n] == SYNC[..n]
            });
        if crash {
            self.damage.tail_bytes = tail;
        } else {
            self.damage.skipped_regions += 1;
            self.damage.skipped_bytes += tail;
        }
        self.pos = self.buf.len();
        None
    }

    fn next_record_v1(&mut self) -> Result<Option<Record>, RecordingError> {
        if self.damage.v1_stopped_at.is_some() {
            return Ok(None);
        }
        if !self.fill(RECORD_HEADER_SIZE_V1)? {
            return Ok(self.end());
        }
        let at = self.offset();
        let b = &self.buf[self.pos..];
        let ns = u64::from_be_bytes(b[0..8].try_into().unwrap_or_default());
        let len = usize::from(u16::from_be_bytes([b[9], b[10]]));
        let Some(source) = Source::from_tag(b[8]).filter(|_| len <= hs_msgs::MAX_DATAGRAM_SIZE)
        else {
            self.damage.v1_stopped_at = Some(at);
            return Ok(None);
        };
        if !self.fill(RECORD_HEADER_SIZE_V1 + len)? {
            return Ok(self.end());
        }
        let start = self.pos + RECORD_HEADER_SIZE_V1;
        let bytes = self.buf[start..start + len].to_vec();
        self.pos = start + len;
        Ok(Some(Record {
            rx: Duration::from_nanos(ns),
            source,
            bytes,
        }))
    }

    /// Reads all remaining records; see [`Self::damage`] afterwards.
    pub fn read_to_end(&mut self) -> Result<Vec<Record>, RecordingError> {
        let mut v = Vec::new();
        while let Some(r) = self.next_record()? {
            v.push(r);
        }
        Ok(v)
    }

    /// Reads all remaining records, ignoring the damage report.
    pub fn read_all(mut self) -> Result<Vec<Record>, RecordingError> {
        self.read_to_end()
    }
}

/// What a schema mismatch means and what to do about it, or `None` if
/// `recorded` is this build's `hs_msgs::SCHEMA_HASH`.
pub fn schema_notice(file: &Path, recorded: u64) -> Option<String> {
    let ours = hs_msgs::SCHEMA_HASH;
    (recorded != ours).then(|| {
        format!(
            "{} was recorded with packet schema 0x{recorded:016X}, but this hs-ground decodes \
             schema 0x{ours:016X} (protocol {}). Packets whose layout differs are counted as \
             rejected and left out; enum values this build does not define are shown as \
             UNKNOWN(n). To read the file exactly, use the hs-ground built from the commit \
             that recorded it: `git log -S 0x{recorded:016X} --oneline -- docs/messages.md` \
             names it.",
            file.display(),
            hs_msgs::PROTOCOL_VERSION,
        )
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample() -> Vec<Record> {
        vec![
            Record {
                rx: Duration::from_nanos(1),
                source: Source::Telemetry,
                bytes: vec![1, 2, 3],
            },
            Record {
                rx: Duration::from_millis(20),
                source: Source::Truth,
                bytes: vec![],
            },
            Record {
                rx: Duration::from_secs(3600),
                source: Source::Uplink,
                bytes: vec![0xAB; 37],
            },
        ]
    }

    fn write(records: &[Record]) -> Vec<u8> {
        let mut w = RecordWriter::new(
            Vec::new(),
            FileHeader {
                schema_hash: 0x1234,
                start_unix_us: 99,
            },
        )
        .unwrap();
        for r in records {
            w.write(r.rx, r.source, &r.bytes).unwrap();
        }
        assert_eq!(w.records(), records.len() as u64);
        w.into_inner().unwrap()
    }

    /// Writes `records` in the version-1 layout.
    fn write_v1(records: &[Record]) -> Vec<u8> {
        let mut buf = write(&[]);
        buf[8..10].copy_from_slice(&1u16.to_be_bytes());
        for r in records {
            buf.extend_from_slice(&(r.rx.as_nanos() as u64).to_be_bytes());
            buf.push(r.source.tag());
            buf.extend_from_slice(&(r.bytes.len() as u16).to_be_bytes());
            buf.extend_from_slice(&r.bytes);
        }
        buf
    }

    fn read(buf: &[u8]) -> (Vec<Record>, Damage) {
        let mut r = RecordReader::new(buf).unwrap();
        let v = r.read_to_end().unwrap();
        (v, r.damage())
    }

    /// Byte offset of record `i` of [`sample`] in a version-2 file.
    fn offset_of(i: usize) -> usize {
        FILE_HEADER_SIZE
            + sample()[..i]
                .iter()
                .map(|r| RECORD_HEADER_SIZE + r.bytes.len() + RECORD_TRAILER_SIZE)
                .sum::<usize>()
    }

    #[test]
    fn roundtrip() {
        let buf = write(&sample());
        let r = RecordReader::new(&buf[..]).unwrap();
        assert_eq!(
            r.header(),
            FileHeader {
                schema_hash: 0x1234,
                start_unix_us: 99
            }
        );
        assert_eq!(r.version(), 2);
        let (got, damage) = read(&buf);
        assert_eq!(got, sample());
        assert_eq!(damage, Damage::default());
    }

    #[test]
    fn truncated_tail_ends_cleanly() {
        let buf = write(&sample());
        for cut in [
            buf.len() - 1,
            buf.len() - 37,
            buf.len() - 40,
            offset_of(2) + 3,
        ] {
            let (got, damage) = read(&buf[..cut]);
            assert_eq!(got, sample()[..2]);
            assert!(!damage.is_damaged());
            assert_eq!(damage.tail_bytes, (cut - offset_of(2)) as u64);
        }
    }

    #[test]
    fn corrupt_record_is_skipped_and_reading_resumes() {
        // Review of PR #2: one bad source tag or length used to end the file.
        let good = write(&sample());
        let at = offset_of(1);
        for (what, idx, value) in [
            ("source tag", at + 12, 9u8),
            ("length", at + 13, 0x7F),
            ("payload byte", offset_of(0) + RECORD_HEADER_SIZE + 1, 0xEE),
            ("sync", at, 0xFF),
        ] {
            let mut buf = good.clone();
            buf[idx] ^= value;
            let (got, damage) = read(&buf);
            let expect: Vec<Record> = if what == "payload byte" {
                vec![sample()[1].clone(), sample()[2].clone()]
            } else {
                vec![sample()[0].clone(), sample()[2].clone()]
            };
            assert_eq!(got, expect, "{what}");
            assert_eq!(damage.skipped_regions, 1, "{what}");
            let lost = if what == "payload byte" { 0 } else { 1 };
            assert_eq!(
                damage.skipped_bytes,
                (offset_of(lost + 1) - offset_of(lost)) as u64
            );
            assert_eq!(damage.tail_bytes, 0, "{what}");
        }
    }

    #[test]
    fn garbage_between_records_and_damaged_last_record() {
        let good = write(&sample());
        // 50 bytes of garbage (including a false sync marker) inserted
        // between records 0 and 1.
        let mut buf = good[..offset_of(1)].to_vec();
        let mut junk = vec![0x55u8; 50];
        junk[10..14].copy_from_slice(&SYNC);
        buf.extend_from_slice(&junk);
        buf.extend_from_slice(&good[offset_of(1)..]);
        let (got, damage) = read(&buf);
        assert_eq!(got, sample());
        assert_eq!((damage.skipped_regions, damage.skipped_bytes), (1, 50));
    }

    /// Review of PR #10: damage at the very end used to pass as a crash tail,
    /// losing records without a warning.
    #[test]
    fn damage_at_the_end_is_reported_not_taken_for_a_crash() {
        let good = write(&sample());
        // A complete last record with a bad CRC.
        let mut buf = good.clone();
        let last = buf.len() - 1;
        buf[last] ^= 1;
        let (got, damage) = read(&buf);
        assert_eq!(got, sample()[..2]);
        assert!(damage.is_damaged());
        assert_eq!(damage.tail_bytes, 0);
        assert_eq!(
            (damage.skipped_regions, damage.skipped_bytes),
            (1, (good.len() - offset_of(2)) as u64)
        );

        // The sync markers of the last 200 records zeroed.
        let many: Vec<Record> = (0..300u64)
            .map(|i| Record {
                rx: Duration::from_millis(i * 20),
                source: Source::Telemetry,
                bytes: vec![i as u8; 40],
            })
            .collect();
        let mut buf = write(&many);
        let size = RECORD_HEADER_SIZE + 40 + RECORD_TRAILER_SIZE;
        let first_bad = FILE_HEADER_SIZE + 100 * size;
        for k in 0..200 {
            buf[first_bad + k * size..][..SYNC.len()].fill(0);
        }
        let (got, damage) = read(&buf);
        assert_eq!(got, many[..100]);
        assert!(damage.is_damaged());
        assert_eq!((damage.skipped_regions, damage.tail_bytes), (1, 0));
        assert_eq!(damage.skipped_bytes, (200 * size) as u64);

        // Garbage after a complete file is damage too, but a cut-short record
        // after it is still a crash tail.
        let mut buf = good.clone();
        buf.extend_from_slice(&[0x42; 30]);
        let (_, damage) = read(&buf);
        assert_eq!((damage.skipped_regions, damage.skipped_bytes), (1, 30));
        let mut buf = good.clone();
        buf.extend_from_slice(&good[offset_of(0)..offset_of(0) + 10]);
        let (got, damage) = read(&buf);
        assert_eq!(got, sample());
        assert!(!damage.is_damaged());
        assert_eq!(damage.tail_bytes, 10);
    }

    #[test]
    fn version_1_files_still_read() {
        let buf = write_v1(&sample());
        let (got, damage) = read(&buf);
        assert_eq!(got, sample());
        assert_eq!(damage, Damage::default());
        // Damage ends a version-1 file, reported rather than an error, and the
        // records before it are kept.
        let mut buf = write_v1(&sample());
        let second = FILE_HEADER_SIZE + RECORD_HEADER_SIZE_V1 + 3;
        buf[second + 8] = 9;
        let (got, damage) = read(&buf);
        assert_eq!(got, sample()[..1]);
        assert_eq!(damage.v1_stopped_at, Some(second as u64));
        assert!(damage.is_damaged());
    }

    #[test]
    fn rejects_bad_files() {
        assert!(RecordReader::new(&b"short"[..]).is_err());
        let mut buf = write(&sample());
        buf[0] = b'X';
        assert!(matches!(
            RecordReader::new(&buf[..]),
            Err(RecordingError::BadHeader(_))
        ));
        let mut buf = write(&sample());
        buf[8..10].copy_from_slice(&3u16.to_be_bytes());
        assert!(matches!(
            RecordReader::new(&buf[..]),
            Err(RecordingError::BadHeader(_))
        ));
    }

    #[test]
    fn large_file_streams_through_the_buffer() {
        // More than one 64 KiB refill, with a damaged record in the middle.
        let recs: Vec<Record> = (0..5000u64)
            .map(|i| Record {
                rx: Duration::from_millis(i),
                source: Source::Telemetry,
                bytes: vec![(i % 251) as u8; 40],
            })
            .collect();
        let mut buf = write(&recs);
        let size = RECORD_HEADER_SIZE + 40 + RECORD_TRAILER_SIZE;
        buf[FILE_HEADER_SIZE + 2500 * size + 20] ^= 0xFF;
        let (got, damage) = read(&buf);
        assert_eq!(got.len(), 4999);
        assert_eq!(damage.skipped_regions, 1);
        assert!(got.iter().all(|r| r.rx != Duration::from_millis(2500)));
    }
}
