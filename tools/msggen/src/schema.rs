//! Schema model for `interface/messages.toml`, plus validation and layout.

use std::collections::{BTreeMap, BTreeSet};

use anyhow::{bail, ensure, Context, Result};
use serde::Deserialize;

/// Size in bytes of the CCSDS primary header.
pub const PRIMARY_HEADER_SIZE: usize = 6;
/// Size in bytes of the time secondary header (tick u64 + met_us u64).
pub const SECONDARY_HEADER_SIZE: usize = 16;
/// Size in bytes of the CRC trailer.
pub const CRC_SIZE: usize = 2;
/// Human-readable header size for docs.
pub const HEADER_SIZE_DOC: &str = "22 (6 B primary + 16 B secondary header)";
/// Total fixed overhead of every packet.
pub const OVERHEAD: usize = PRIMARY_HEADER_SIZE + SECONDARY_HEADER_SIZE + CRC_SIZE;

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RawSchema {
    pub meta: Meta,
    #[serde(rename = "enum", default)]
    pub enums: Vec<EnumDef>,
    #[serde(rename = "message", default)]
    pub messages: Vec<RawMessage>,
}

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Meta {
    pub protocol_version: u16,
}

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct EnumDef {
    pub name: String,
    pub repr: String,
    pub doc: String,
    pub variants: Vec<Variant>,
}

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Variant {
    pub name: String,
    pub value: u64,
    pub doc: String,
}

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RawMessage {
    pub name: String,
    pub apid: u16,
    pub packet_type: String,
    pub link: String,
    pub doc: String,
    /// `"strict"` (default) or `"open"`; see [`EnumDecode`].
    pub enum_decode: Option<String>,
    pub fields: Vec<RawField>,
}

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RawField {
    pub name: String,
    #[serde(rename = "type")]
    pub ty: String,
    pub doc: String,
    pub unit: Option<String>,
    pub frame: Option<String>,
}

/// Primitive wire scalar.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Prim {
    U8,
    U16,
    U32,
    U64,
    I8,
    I16,
    I32,
    I64,
    F32,
    F64,
    Bool,
}

impl Prim {
    pub fn parse(s: &str) -> Option<Self> {
        Some(match s {
            "u8" => Self::U8,
            "u16" => Self::U16,
            "u32" => Self::U32,
            "u64" => Self::U64,
            "i8" => Self::I8,
            "i16" => Self::I16,
            "i32" => Self::I32,
            "i64" => Self::I64,
            "f32" => Self::F32,
            "f64" => Self::F64,
            "bool" => Self::Bool,
            _ => return None,
        })
    }

    pub fn size(self) -> usize {
        match self {
            Self::U8 | Self::I8 | Self::Bool => 1,
            Self::U16 | Self::I16 => 2,
            Self::U32 | Self::I32 | Self::F32 => 4,
            Self::U64 | Self::I64 | Self::F64 => 8,
        }
    }

    pub fn name(self) -> &'static str {
        match self {
            Self::U8 => "u8",
            Self::U16 => "u16",
            Self::U32 => "u32",
            Self::U64 => "u64",
            Self::I8 => "i8",
            Self::I16 => "i16",
            Self::I32 => "i32",
            Self::I64 => "i64",
            Self::F32 => "f32",
            Self::F64 => "f64",
            Self::Bool => "bool",
        }
    }

    pub fn is_unsigned_int(self) -> bool {
        matches!(self, Self::U8 | Self::U16 | Self::U32 | Self::U64)
    }
}

/// Scalar element type of a field.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Scalar {
    Prim(Prim),
    /// Index into `Schema::enums`.
    Enum(usize),
}

#[derive(Debug, Clone)]
pub struct Field {
    pub name: String,
    pub scalar: Scalar,
    /// `None` for a scalar, `Some(n)` for a fixed array of n elements.
    pub array: Option<usize>,
    pub doc: String,
    pub unit: Option<String>,
    pub frame: Option<String>,
    /// Byte offset of the field within the payload.
    pub offset: usize,
    /// Encoded size of one element.
    pub elem_size: usize,
}

impl Field {
    pub fn count(&self) -> usize {
        self.array.unwrap_or(1)
    }

    pub fn size(&self) -> usize {
        self.elem_size * self.count()
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PacketType {
    Tm,
    Tc,
}

/// How a decoder treats an enum field whose wire value names no variant.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EnumDecode {
    /// Reject the whole packet (`BadEnum`). Required for every message that
    /// drives behaviour: telecommands and the sim <-> fsw lockstep.
    Strict,
    /// Keep the raw value and decode the rest of the packet. Only for
    /// telemetry whose consumer displays it (ground station).
    Open,
}

impl EnumDecode {
    pub fn name(self) -> &'static str {
        match self {
            Self::Strict => "strict",
            Self::Open => "open",
        }
    }
}

#[derive(Debug)]
pub struct Message {
    pub name: String,
    pub apid: u16,
    pub packet_type: PacketType,
    pub link: String,
    pub doc: String,
    pub enum_decode: EnumDecode,
    pub fields: Vec<Field>,
    pub payload_size: usize,
}

impl Message {
    pub fn packet_size(&self) -> usize {
        OVERHEAD + self.payload_size
    }

    pub fn is_open(&self) -> bool {
        self.enum_decode == EnumDecode::Open
    }

    pub fn has_enum(&self) -> bool {
        self.fields
            .iter()
            .any(|f| matches!(f.scalar, Scalar::Enum(_)))
    }
}

#[derive(Debug)]
pub struct Schema {
    pub protocol_version: u16,
    pub enums: Vec<EnumDef>,
    pub enum_reprs: Vec<Prim>,
    pub messages: Vec<Message>,
    pub hash: u64,
}

fn is_snake(s: &str) -> bool {
    !s.is_empty()
        && s.starts_with(|c: char| c.is_ascii_lowercase())
        && s.chars()
            .all(|c| c.is_ascii_lowercase() || c.is_ascii_digit() || c == '_')
}

fn is_upper_snake(s: &str) -> bool {
    !s.is_empty()
        && s.starts_with(|c: char| c.is_ascii_uppercase())
        && s.chars()
            .all(|c| c.is_ascii_uppercase() || c.is_ascii_digit() || c == '_')
}

fn is_camel(s: &str) -> bool {
    !s.is_empty()
        && s.starts_with(|c: char| c.is_ascii_uppercase())
        && s.chars().all(|c| c.is_ascii_alphanumeric())
}

/// FNV-1a 64-bit hash.
pub fn fnv1a64(bytes: &[u8]) -> u64 {
    let mut h: u64 = 0xcbf2_9ce4_8422_2325;
    for &b in bytes {
        h ^= u64::from(b);
        h = h.wrapping_mul(0x0000_0100_0000_01b3);
    }
    h
}

impl Schema {
    pub fn parse(text: &str) -> Result<Self> {
        let raw: RawSchema = toml::from_str(text).context("parsing messages.toml")?;
        Self::from_raw(raw)
    }

    fn from_raw(raw: RawSchema) -> Result<Self> {
        let mut enum_index = BTreeMap::new();
        let mut enum_reprs = Vec::new();
        for (i, e) in raw.enums.iter().enumerate() {
            ensure!(
                is_camel(&e.name),
                "enum name `{}` must be CamelCase",
                e.name
            );
            ensure!(
                enum_index.insert(e.name.clone(), i).is_none(),
                "duplicate enum `{}`",
                e.name
            );
            let repr = Prim::parse(&e.repr)
                .filter(|p| p.is_unsigned_int())
                .with_context(|| format!("enum `{}`: repr must be u8/u16/u32/u64", e.name))?;
            let max = if repr.size() == 8 {
                u64::MAX
            } else {
                (1u64 << (8 * repr.size())) - 1
            };
            ensure!(!e.variants.is_empty(), "enum `{}` has no variants", e.name);
            let mut names = BTreeSet::new();
            let mut values = BTreeSet::new();
            for v in &e.variants {
                ensure!(
                    is_upper_snake(&v.name),
                    "{}::{} must be UPPER_SNAKE",
                    e.name,
                    v.name
                );
                ensure!(
                    names.insert(&v.name),
                    "duplicate variant {}::{}",
                    e.name,
                    v.name
                );
                ensure!(
                    values.insert(v.value),
                    "duplicate value in {}::{}",
                    e.name,
                    v.name
                );
                ensure!(
                    v.value <= max,
                    "{}::{} does not fit {}",
                    e.name,
                    v.name,
                    e.repr
                );
            }
            enum_reprs.push(repr);
        }

        let mut messages = Vec::new();
        let mut apids = BTreeSet::new();
        let mut msg_names = BTreeSet::new();
        for m in raw.messages {
            ensure!(
                is_camel(&m.name),
                "message name `{}` must be CamelCase",
                m.name
            );
            ensure!(
                !enum_index.contains_key(&m.name),
                "`{}` is both enum and message",
                m.name
            );
            ensure!(
                msg_names.insert(m.name.clone()),
                "duplicate message `{}`",
                m.name
            );
            ensure!(
                m.apid <= 0x7FE,
                "{}: APID must be <= 0x7FE (0x7FF is idle)",
                m.name
            );
            ensure!(
                apids.insert(m.apid),
                "{}: duplicate APID {:#05x}",
                m.name,
                m.apid
            );
            let packet_type = match m.packet_type.as_str() {
                "tm" => PacketType::Tm,
                "tc" => PacketType::Tc,
                other => bail!("{}: packet_type must be tm or tc, got `{other}`", m.name),
            };
            let enum_decode = match m.enum_decode.as_deref() {
                None | Some("strict") => EnumDecode::Strict,
                Some("open") => EnumDecode::Open,
                Some(other) => bail!(
                    "{}: enum_decode must be strict or open, got `{other}`",
                    m.name
                ),
            };
            ensure!(
                !(enum_decode == EnumDecode::Open && packet_type == PacketType::Tc),
                "{}: a telecommand drives behaviour, its enums must decode strict",
                m.name
            );
            let mut fields = Vec::new();
            let mut offset = 0;
            let mut field_names = BTreeSet::new();
            for f in m.fields {
                ensure!(
                    is_snake(&f.name),
                    "{}.{} must be snake_case",
                    m.name,
                    f.name
                );
                ensure!(
                    field_names.insert(f.name.clone()),
                    "duplicate field {}.{}",
                    m.name,
                    f.name
                );
                let (base, array) = match f.ty.split_once('[') {
                    Some((base, rest)) => {
                        let n: usize = rest
                            .strip_suffix(']')
                            .and_then(|n| n.parse().ok())
                            .with_context(|| format!("{}.{}: bad array type", m.name, f.name))?;
                        ensure!(
                            (1..=64).contains(&n),
                            "{}.{}: array len 1..=64",
                            m.name,
                            f.name
                        );
                        (base, Some(n))
                    }
                    None => (f.ty.as_str(), None),
                };
                let (scalar, elem_size) = if let Some(p) = Prim::parse(base) {
                    (Scalar::Prim(p), p.size())
                } else if let Some(&i) = enum_index.get(base) {
                    (Scalar::Enum(i), enum_reprs[i].size())
                } else {
                    bail!("{}.{}: unknown type `{}`", m.name, f.name, f.ty);
                };
                let field = Field {
                    name: f.name,
                    scalar,
                    array,
                    doc: f.doc,
                    unit: f.unit,
                    frame: f.frame,
                    offset,
                    elem_size,
                };
                offset += field.size();
                fields.push(field);
            }
            ensure!(
                offset + OVERHEAD <= 1024,
                "{}: packet larger than 1024 bytes",
                m.name
            );
            ensure!(
                enum_decode == EnumDecode::Strict
                    || fields.iter().any(|f| matches!(f.scalar, Scalar::Enum(_))),
                "{}: enum_decode = \"open\" on a message without enum fields",
                m.name
            );
            messages.push(Message {
                name: m.name,
                apid: m.apid,
                packet_type,
                link: m.link,
                doc: m.doc,
                enum_decode,
                fields,
                payload_size: offset,
            });
        }

        let mut schema = Self {
            protocol_version: raw.meta.protocol_version,
            enums: raw.enums,
            enum_reprs,
            messages,
            hash: 0,
        };
        schema.hash = fnv1a64(schema.canonical().as_bytes());
        Ok(schema)
    }

    /// Canonical layout description. Its hash changes whenever anything that
    /// affects the bytes on the wire changes, and never for comment/doc edits.
    pub fn canonical(&self) -> String {
        let mut s = format!("protocol_version={}\n", self.protocol_version);
        for (e, repr) in self.enums.iter().zip(&self.enum_reprs) {
            s.push_str(&format!("enum {}:{}", e.name, repr.name()));
            for v in &e.variants {
                s.push_str(&format!(" {}={}", v.name, v.value));
            }
            s.push('\n');
        }
        for m in &self.messages {
            let pt = match m.packet_type {
                PacketType::Tm => "tm",
                PacketType::Tc => "tc",
            };
            s.push_str(&format!("message {}:{:#05x}:{}", m.name, m.apid, pt));
            // Strict is the original behaviour and adds nothing, so schemas
            // without open messages keep their hash.
            if m.is_open() {
                s.push_str(":enum_decode=open");
            }
            for f in &m.fields {
                s.push_str(&format!(" {}:{}", f.name, self.type_name(f)));
            }
            s.push('\n');
        }
        s
    }

    /// Type as written in the schema, e.g. `f64[3]` or `FlightMode`.
    pub fn type_name(&self, f: &Field) -> String {
        let base = match &f.scalar {
            Scalar::Prim(p) => p.name().to_string(),
            Scalar::Enum(i) => self.enums[*i].name.clone(),
        };
        match f.array {
            Some(n) => format!("{base}[{n}]"),
            None => base,
        }
    }
}

/// `SNAKE_CASE` or `snake_case` to `CamelCase`.
pub fn camel(s: &str) -> String {
    s.split('_')
        .filter(|p| !p.is_empty())
        .map(|p| {
            let lower = p.to_ascii_lowercase();
            let mut c = lower.chars();
            match c.next() {
                Some(f) => f.to_ascii_uppercase().to_string() + c.as_str(),
                None => String::new(),
            }
        })
        .collect()
}

/// `CamelCase` to `snake_case`.
pub fn snake(s: &str) -> String {
    let mut out = String::new();
    for (i, c) in s.chars().enumerate() {
        if c.is_ascii_uppercase() {
            if i > 0 {
                out.push('_');
            }
            out.push(c.to_ascii_lowercase());
        } else {
            out.push(c);
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    const MINI: &str = r#"
[meta]
protocol_version = 3
[[enum]]
name = "Mode"
repr = "u8"
doc = "m"
variants = [{ name = "A_B", value = 0, doc = "" }, { name = "C", value = 7, doc = "" }]
[[message]]
name = "Ping"
apid = 0x42
packet_type = "tc"
link = "x"
doc = "d"
fields = [
  { name = "a", type = "u32", doc = "" },
  { name = "v", type = "f64[3]", doc = "", unit = "m" },
  { name = "m", type = "Mode", doc = "" },
]
"#;

    #[test]
    fn parses_and_lays_out() {
        let s = Schema::parse(MINI).unwrap();
        let m = &s.messages[0];
        assert_eq!(m.payload_size, 4 + 24 + 1);
        assert_eq!(m.packet_size(), 29 + OVERHEAD);
        assert_eq!(m.fields[1].offset, 4);
        assert_eq!(m.fields[2].offset, 28);
        assert_eq!(m.packet_type, PacketType::Tc);
    }

    #[test]
    fn hash_ignores_docs() {
        let a = Schema::parse(MINI).unwrap();
        let b = Schema::parse(&MINI.replace("doc = \"d\"", "doc = \"other\"")).unwrap();
        let c = Schema::parse(&MINI.replace("u32", "u16")).unwrap();
        assert_eq!(a.hash, b.hash);
        assert_ne!(a.hash, c.hash);
    }

    #[test]
    fn rejects_duplicate_apid() {
        let block = &MINI[MINI.find("[[message]]").unwrap()..];
        let dup = format!("{MINI}{}", block.replace("Ping", "Pong"));
        let err = Schema::parse(&dup).unwrap_err();
        assert!(format!("{err:#}").contains("duplicate APID"), "{err:#}");
    }

    fn with_policy(text: &str, policy: &str) -> String {
        text.replace(
            "link = \"x\"",
            &format!("link = \"x\"\nenum_decode = \"{policy}\""),
        )
    }

    #[test]
    fn enum_decode_policy() {
        let strict = Schema::parse(MINI).unwrap();
        assert_eq!(strict.messages[0].enum_decode, EnumDecode::Strict);
        let explicit = Schema::parse(&with_policy(MINI, "strict")).unwrap();
        assert_eq!(explicit.hash, strict.hash);

        let tm = MINI.replace("\"tc\"", "\"tm\"");
        let open = Schema::parse(&with_policy(&tm, "open")).unwrap();
        assert_eq!(open.messages[0].enum_decode, EnumDecode::Open);
        assert_ne!(open.hash, Schema::parse(&tm).unwrap().hash);

        let err = Schema::parse(&with_policy(MINI, "open")).unwrap_err();
        assert!(format!("{err:#}").contains("telecommand"), "{err:#}");
        let err = Schema::parse(&with_policy(MINI, "lax")).unwrap_err();
        assert!(format!("{err:#}").contains("strict or open"), "{err:#}");
        let no_enum = tm.replace("  { name = \"m\", type = \"Mode\", doc = \"\" },\n", "");
        let err = Schema::parse(&with_policy(&no_enum, "open")).unwrap_err();
        assert!(
            format!("{err:#}").contains("without enum fields"),
            "{err:#}"
        );
    }

    #[test]
    fn case_helpers() {
        assert_eq!(camel("AS_FAST_AS_POSSIBLE"), "AsFastAsPossible");
        assert_eq!(snake("TelemetryState"), "telemetry_state");
        assert_eq!(fnv1a64(b""), 0xcbf2_9ce4_8422_2325);
        assert_eq!(fnv1a64(b"a"), 0xaf63_dc4c_8601_ec8c);
    }
}
