//! Golden vectors: deterministic sample values per message, encoded by a
//! reference encoder that is independent of the generated C++ and Rust code.
//! Both generated test suites must reproduce these bytes exactly.

use crate::schema::{
    Message, PacketType, Prim, Scalar, Schema, PRIMARY_HEADER_SIZE, SECONDARY_HEADER_SIZE,
};

/// One scalar sample value.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Value {
    Unsigned(u64),
    Signed(i64),
    F32(f32),
    F64(f64),
    Bool(bool),
    /// Index into the enum's variant list.
    Variant(usize),
}

/// Header metadata of a golden packet.
#[derive(Debug, Clone, Copy)]
pub struct Meta {
    pub seq_count: u16,
    pub tick: u64,
    pub met_us: u64,
}

/// A golden vector: sample values for each field element plus the bytes.
#[derive(Debug)]
pub struct Golden {
    pub meta: Meta,
    /// Per field, one value per element (one for scalars).
    pub values: Vec<Vec<Value>>,
    pub bytes: Vec<u8>,
}

/// CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF, no reflection, xorout 0).
pub fn crc16_ccitt_false(data: &[u8]) -> u16 {
    let mut crc: u16 = 0xFFFF;
    for &b in data {
        crc ^= u16::from(b) << 8;
        for _ in 0..8 {
            crc = if crc & 0x8000 != 0 {
                (crc << 1) ^ 0x1021
            } else {
                crc << 1
            };
        }
    }
    crc
}

fn sample(schema: &Schema, scalar: &Scalar, k: u64) -> Value {
    match scalar {
        Scalar::Enum(i) => Value::Variant((k as usize) % schema.enums[*i].variants.len()),
        Scalar::Prim(p) => {
            // Byte patterns differ in every byte so byte-order bugs show up.
            let pattern =
                0x0102_0304_0506_0708u64.wrapping_add(k.wrapping_mul(0x1111_1111_1111_1111));
            let sign = if k % 2 == 0 { 1.0 } else { -1.0 };
            let real = sign * (k as f64 * 3.75 + 0.1);
            match p {
                Prim::U8 => Value::Unsigned(pattern & 0xFF),
                Prim::U16 => Value::Unsigned(pattern & 0xFFFF),
                Prim::U32 => Value::Unsigned(pattern & 0xFFFF_FFFF),
                Prim::U64 => Value::Unsigned(pattern | 0x8000_0000_0000_0000),
                Prim::I8 => Value::Signed(-((pattern & 0x7F) as i64)),
                Prim::I16 => Value::Signed(-((pattern & 0x7FFF) as i64)),
                Prim::I32 => Value::Signed(-((pattern & 0x7FFF_FFFF) as i64)),
                Prim::I64 => Value::Signed(-((pattern & 0x7FFF_FFFF_FFFF_FFFF) as i64)),
                Prim::F32 => Value::F32(real as f32),
                Prim::F64 => Value::F64(real),
                Prim::Bool => Value::Bool(k % 2 == 1),
            }
        }
    }
}

fn put(out: &mut Vec<u8>, schema: &Schema, scalar: &Scalar, v: Value) {
    match (scalar, v) {
        (Scalar::Enum(i), Value::Variant(idx)) => {
            let value = schema.enums[*i].variants[idx].value;
            let size = schema.enum_reprs[*i].size();
            out.extend_from_slice(&value.to_be_bytes()[8 - size..]);
        }
        (Scalar::Prim(p), Value::Unsigned(u)) => {
            out.extend_from_slice(&u.to_be_bytes()[8 - p.size()..]);
        }
        (Scalar::Prim(p), Value::Signed(i)) => {
            out.extend_from_slice(&i.to_be_bytes()[8 - p.size()..]);
        }
        (Scalar::Prim(Prim::F32), Value::F32(f)) => out.extend_from_slice(&f.to_be_bytes()),
        (Scalar::Prim(Prim::F64), Value::F64(f)) => out.extend_from_slice(&f.to_be_bytes()),
        (Scalar::Prim(Prim::Bool), Value::Bool(b)) => out.push(u8::from(b)),
        (s, v) => unreachable!("type/value mismatch: {s:?} {v:?}"),
    }
}

/// Builds the golden vector for message number `index`.
pub fn build(schema: &Schema, index: usize, msg: &Message) -> Golden {
    let i = index as u64;
    let meta = Meta {
        seq_count: (0x1A5 + 0x101 * i as u16) & 0x3FFF,
        tick: 0x0001_0203_0405_0607 + i,
        met_us: 0x0A0B_0C0D_0E0F_1011 + i,
    };
    let mut k = 1 + 16 * i;
    let mut values = Vec::new();
    for f in &msg.fields {
        let mut elems = Vec::new();
        for _ in 0..f.count() {
            elems.push(sample(schema, &f.scalar, k));
            k += 1;
        }
        values.push(elems);
    }

    let mut out = Vec::with_capacity(msg.packet_size());
    let type_bit: u16 = match msg.packet_type {
        PacketType::Tm => 0,
        PacketType::Tc => 1,
    };
    // version 000 | type | sec hdr flag 1 | APID (11 bits)
    let word0 = (type_bit << 12) | (1 << 11) | msg.apid;
    // sequence flags 11 (unsegmented) | sequence count (14 bits)
    let word1 = (0b11 << 14) | meta.seq_count;
    let data_len = (msg.packet_size() - PRIMARY_HEADER_SIZE - 1) as u16;
    out.extend_from_slice(&word0.to_be_bytes());
    out.extend_from_slice(&word1.to_be_bytes());
    out.extend_from_slice(&data_len.to_be_bytes());
    out.extend_from_slice(&meta.tick.to_be_bytes());
    out.extend_from_slice(&meta.met_us.to_be_bytes());
    debug_assert_eq!(out.len(), PRIMARY_HEADER_SIZE + SECONDARY_HEADER_SIZE);
    for (f, elems) in msg.fields.iter().zip(&values) {
        for &v in elems {
            put(&mut out, schema, &f.scalar, v);
        }
    }
    let crc = crc16_ccitt_false(&out);
    out.extend_from_slice(&crc.to_be_bytes());
    assert_eq!(out.len(), msg.packet_size(), "{}: size mismatch", msg.name);
    Golden {
        meta,
        values,
        bytes: out,
    }
}

pub fn hex(bytes: &[u8]) -> String {
    bytes.iter().map(|b| format!("{b:02x}")).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn crc_check_value() {
        // Catalogue check value for CRC-16/CCITT-FALSE.
        assert_eq!(crc16_ccitt_false(b"123456789"), 0x29B1);
    }
}
