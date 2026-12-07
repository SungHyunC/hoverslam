//! Binary recording of raw packets with receive timestamps (`.hsrec`).
//!
//! Everything is big-endian, matching the wire format.
//!
//! ```text
//! file header (32 B)
//!   magic        8 B   "HSREC\0\r\n"
//!   version      u16   1
//!   reserved     u16   0
//!   reserved     u32   0
//!   schema_hash  u64   hs_msgs::SCHEMA_HASH of the recorder
//!   start_unix_us u64  wall-clock time of rx offset 0 (informational)
//! record (11 B + len), repeated
//!   rx_offset_ns u64   receive time since recording start
//!   source       u8    0 = telemetry port, 1 = truth port, 2 = uplinked command
//!   len          u16   datagram length (<= MAX_DATAGRAM_SIZE)
//!   bytes        len   the datagram exactly as received or sent, valid or not
//! ```
//!
//! Raw bytes are stored before decoding, so a recording also preserves the
//! corrupt datagrams a run received; replay counts them again.

use std::fs::File;
use std::io::{self, BufReader, BufWriter, Read, Write};
use std::path::Path;
use std::time::{Duration, SystemTime, UNIX_EPOCH};

use crate::telemetry::Source;

/// File magic.
pub const MAGIC: [u8; 8] = *b"HSREC\0\r\n";
/// Format version.
pub const FORMAT_VERSION: u16 = 1;
/// File header size.
pub const FILE_HEADER_SIZE: usize = 32;
/// Record header size.
pub const RECORD_HEADER_SIZE: usize = 11;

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

/// Errors reading a recording.
#[derive(Debug)]
pub enum RecordingError {
    /// I/O error.
    Io(io::Error),
    /// Not a recording, or an unsupported version.
    BadHeader(String),
    /// A record is malformed (unknown source, oversize length).
    BadRecord {
        /// Byte offset of the record.
        offset: u64,
        /// What is wrong.
        reason: String,
    },
}

impl std::fmt::Display for RecordingError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Io(e) => write!(f, "recording I/O: {e}"),
            Self::BadHeader(s) => write!(f, "not a valid recording: {s}"),
            Self::BadRecord { offset, reason } => {
                write!(f, "bad record at byte {offset}: {reason}")
            }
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
        let mut h = [0u8; RECORD_HEADER_SIZE];
        let ns = u64::try_from(rx.as_nanos()).unwrap_or(u64::MAX);
        h[0..8].copy_from_slice(&ns.to_be_bytes());
        h[8] = source.tag();
        h[9..11].copy_from_slice(&(bytes.len() as u16).to_be_bytes());
        self.out.write_all(&h)?;
        self.out.write_all(bytes)?;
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
    offset: u64,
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
        if version != FORMAT_VERSION {
            return Err(RecordingError::BadHeader(format!(
                "format version {version}, expected {FORMAT_VERSION}"
            )));
        }
        let header = FileHeader {
            schema_hash: u64::from_be_bytes(h[16..24].try_into().unwrap_or_default()),
            start_unix_us: u64::from_be_bytes(h[24..32].try_into().unwrap_or_default()),
        };
        Ok(Self {
            input,
            header,
            offset: FILE_HEADER_SIZE as u64,
        })
    }

    /// File header.
    pub fn header(&self) -> FileHeader {
        self.header
    }

    /// Operator notice if the file was recorded with another packet schema
    /// than this build's, `None` if they match. See [`schema_notice`].
    pub fn schema_notice(&self, file: &Path) -> Option<String> {
        schema_notice(file, self.header.schema_hash)
    }

    /// Next record, `Ok(None)` at a clean end of file. A record cut short by
    /// a crash during recording also ends the file cleanly.
    pub fn next_record(&mut self) -> Result<Option<Record>, RecordingError> {
        let mut h = [0u8; RECORD_HEADER_SIZE];
        match read_full(&mut self.input, &mut h)? {
            0 => return Ok(None),
            n if n < RECORD_HEADER_SIZE => return Ok(None),
            _ => {}
        }
        let at = self.offset;
        let ns = u64::from_be_bytes(h[0..8].try_into().unwrap_or_default());
        let source = Source::from_tag(h[8]).ok_or_else(|| RecordingError::BadRecord {
            offset: at,
            reason: format!("unknown source tag {}", h[8]),
        })?;
        let len = usize::from(u16::from_be_bytes([h[9], h[10]]));
        if len > hs_msgs::MAX_DATAGRAM_SIZE {
            return Err(RecordingError::BadRecord {
                offset: at,
                reason: format!("length {len} exceeds {}", hs_msgs::MAX_DATAGRAM_SIZE),
            });
        }
        let mut bytes = vec![0u8; len];
        if read_full(&mut self.input, &mut bytes)? < len {
            return Ok(None);
        }
        self.offset += (RECORD_HEADER_SIZE + len) as u64;
        Ok(Some(Record {
            rx: Duration::from_nanos(ns),
            source,
            bytes,
        }))
    }

    /// Reads all remaining records.
    pub fn read_all(mut self) -> Result<Vec<Record>, RecordingError> {
        let mut v = Vec::new();
        while let Some(r) = self.next_record()? {
            v.push(r);
        }
        Ok(v)
    }
}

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
        assert_eq!(r.read_all().unwrap(), sample());
    }

    #[test]
    fn truncated_tail_ends_cleanly() {
        let buf = write(&sample());
        for cut in [buf.len() - 1, buf.len() - 37, buf.len() - 40] {
            let got = RecordReader::new(&buf[..cut]).unwrap().read_all().unwrap();
            assert_eq!(got, sample()[..2]);
        }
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
        buf[FILE_HEADER_SIZE + 8] = 9;
        let mut r = RecordReader::new(&buf[..]).unwrap();
        assert!(matches!(
            r.next_record(),
            Err(RecordingError::BadRecord { offset: 32, .. })
        ));
    }
}
