//! The replay recording (docs/fdir.md section 5.8): every input the voter
//! sends, preallocated at start and never grown.

use hs_voter_core::Record;

/// Inputs recorded for re-integration by replay: `SimHello`, every
/// `SensorFrame`, every `CommandStamp` and every `ReplicaControl`. Each entry
/// is a kind byte, a big-endian `u16` length and the datagram.
#[derive(Debug)]
pub struct Recording {
    buf: Vec<u8>,
    overflow: bool,
}

impl Recording {
    /// A recording of at most `bytes`, allocated now.
    pub fn with_capacity(bytes: usize) -> Self {
        Self {
            buf: Vec::with_capacity(bytes),
            overflow: false,
        }
    }

    /// Appends one input. A flight that would overflow the buffer stops
    /// recording (re-integration is then disabled) rather than allocate.
    pub fn append(&mut self, what: Record, bytes: &[u8]) {
        let Ok(len) = u16::try_from(bytes.len()) else {
            self.overflow = true;
            return;
        };
        if self.overflow || self.buf.len() + 3 + bytes.len() > self.buf.capacity() {
            self.overflow = true;
            return;
        }
        let kind = match what {
            Record::Hello => 0u8,
            Record::Frame => 1,
            Record::Stamp => 2,
            Record::Control => 3,
        };
        self.buf.push(kind);
        self.buf.extend_from_slice(&len.to_be_bytes());
        self.buf.extend_from_slice(bytes);
    }

    /// Bytes recorded.
    pub fn len(&self) -> usize {
        self.buf.len()
    }

    /// The flight outgrew the buffer.
    pub fn overflowed(&self) -> bool {
        self.overflow
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn never_grows() {
        let mut r = Recording::with_capacity(100);
        let cap = r.buf.capacity();
        r.append(Record::Frame, &[1; 60]);
        assert_eq!(r.len(), 63);
        r.append(Record::Frame, &[1; 60]);
        assert!(r.overflowed());
        assert_eq!(r.len(), 63);
        r.append(Record::Stamp, &[1; 2]);
        assert_eq!(r.len(), 63, "nothing after an overflow");
        assert_eq!(r.buf.capacity(), cap);
    }
}
