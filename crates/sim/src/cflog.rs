//! Crazyflie micro SD card deck log reader (session 17, #42; REF-bench in docs/EXPERIMENTS.md). Decodes the binary log the
//! deck writes, so the reference platform's logs (#42) have somewhere to go.
//!
//! The format, as written by crazyflie-firmware's `src/deck/drivers/src/usddeck.c` and read by its
//! `tools/usdlog/cfusdlog.py` at commit 2231bbfe9eef830363c722694538a16a661a276a. Both are GPL-3.0, and nothing is copied
//! from them: this is the format re-implemented from reading them. Little-endian throughout.
//! - Header: magic 0xBC (u8), version (u16: 1 or 2), number of event types (u16). Then per event type: its id (u16), its
//!   name (NUL-terminated), its number of variables (u16), and each variable as a NUL-terminated `name(t)`. `t` is a
//!   Python struct character: B b H h I i f, or e (half float, event payloads only). Fixed-frequency logging is the event
//!   type `fixedFrequency`, id 0xFFFF.
//! - Records to the end of the file, less 4 bytes: event id (u16), timestamp (version 1: u32 ms; version 2: u64 us), then
//!   the values packed in header order, with no padding.
//! - Last 4 bytes: CRC-32 (zlib's) of everything before them.
//!
//! The deck drops a record when its ring buffer is full and marks nothing, so missing samples show only as timestamp
//! gaps (`Log::gaps`). Fail closed: a bad magic, version or CRC, a header that runs off the end, an unknown event id or a
//! partial record is an error under `ReadMode::Strict`. `ReadMode::AllowTruncated` (a log whose power went before its CRC
//! was written) keeps every complete record and marks the log truncated.

/// One variable's type, by its struct character.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum VarType {
    U8,
    I8,
    U16,
    I16,
    U32,
    I32,
    F32,
    /// IEEE half float ('e'), used by event payloads.
    F16,
}

impl VarType {
    pub fn from_char(c: u8) -> Option<VarType> {
        Some(match c {
            b'B' => VarType::U8,
            b'b' => VarType::I8,
            b'H' => VarType::U16,
            b'h' => VarType::I16,
            b'I' => VarType::U32,
            b'i' => VarType::I32,
            b'f' => VarType::F32,
            b'e' => VarType::F16,
            _ => return None,
        })
    }
    pub fn to_char(self) -> u8 {
        match self {
            VarType::U8 => b'B',
            VarType::I8 => b'b',
            VarType::U16 => b'H',
            VarType::I16 => b'h',
            VarType::U32 => b'I',
            VarType::I32 => b'i',
            VarType::F32 => b'f',
            VarType::F16 => b'e',
        }
    }
    pub fn size(self) -> usize {
        match self {
            VarType::U8 | VarType::I8 => 1,
            VarType::U16 | VarType::I16 | VarType::F16 => 2,
            VarType::U32 | VarType::I32 | VarType::F32 => 4,
        }
    }
    /// The value at the start of `b` (at least `size()` bytes).
    fn read(self, b: &[u8]) -> f64 {
        match self {
            VarType::U8 => b[0] as f64,
            VarType::I8 => b[0] as i8 as f64,
            VarType::U16 => u16::from_le_bytes([b[0], b[1]]) as f64,
            VarType::I16 => i16::from_le_bytes([b[0], b[1]]) as f64,
            VarType::U32 => u32::from_le_bytes([b[0], b[1], b[2], b[3]]) as f64,
            VarType::I32 => i32::from_le_bytes([b[0], b[1], b[2], b[3]]) as f64,
            VarType::F32 => f32::from_le_bytes([b[0], b[1], b[2], b[3]]) as f64,
            VarType::F16 => f16_to_f64(u16::from_le_bytes([b[0], b[1]])),
        }
    }
}

/// IEEE 754 binary16 to f64.
pub fn f16_to_f64(h: u16) -> f64 {
    let sign = if h & 0x8000 != 0 { -1.0 } else { 1.0 };
    let exp = ((h >> 10) & 0x1f) as i32;
    let frac = (h & 0x3ff) as f64;
    match exp {
        0 => sign * frac * 2f64.powi(-24),
        31 => {
            if frac == 0.0 {
                sign * f64::INFINITY
            } else {
                f64::NAN
            }
        }
        e => sign * (1.0 + frac / 1024.0) * 2f64.powi(e - 15),
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct Var {
    pub name: String,
    pub ty: VarType,
}

#[derive(Clone, Debug, PartialEq)]
pub struct EventType {
    pub id: u16,
    pub name: String,
    pub vars: Vec<Var>,
}

impl EventType {
    /// Bytes of one record's values.
    pub fn payload_size(&self) -> usize {
        self.vars.iter().map(|v| v.ty.size()).sum()
    }
}

/// One event type's records: timestamps in us, and one column per variable, in header order.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Series {
    pub t_us: Vec<u64>,
    pub cols: Vec<Vec<f64>>,
}

#[derive(Clone, Debug)]
pub struct Log {
    pub version: u16,
    pub events: Vec<EventType>,
    /// Parallel to `events`.
    pub data: Vec<Series>,
    /// The stored CRC, if the file ends with one that checks.
    pub crc: Option<u32>,
    /// Read under `ReadMode::AllowTruncated` and something did not check: no CRC, or records after the last complete one.
    pub truncated: bool,
    /// File size, bytes.
    pub bytes: usize,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ReadMode {
    Strict,
    AllowTruncated,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Error {
    TooShort(usize),
    Magic(u8),
    Version(u16),
    /// The header ran off the end of the file, or a name is not UTF-8 or not `name(t)`.
    Header(String),
    UnknownType { var: String },
    Crc { stored: u32, computed: u32 },
    UnknownEvent { id: u16, at: usize },
    PartialRecord { at: usize },
    DuplicateEvent(u16),
}

impl std::fmt::Display for Error {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "{self:?}")
    }
}

/// CRC-32 as zlib computes it (reflected, polynomial 0xEDB88320, initial and final value 0xFFFFFFFF).
pub fn crc32(bytes: &[u8]) -> u32 {
    let mut c = 0xFFFF_FFFFu32;
    for &b in bytes {
        c ^= b as u32;
        for _ in 0..8 {
            c = if c & 1 != 0 { (c >> 1) ^ 0xEDB8_8320 } else { c >> 1 };
        }
    }
    !c
}

struct Cur<'a> {
    b: &'a [u8],
    i: usize,
}

impl Cur<'_> {
    fn take(&mut self, n: usize, what: &str) -> Result<&[u8], Error> {
        if self.i + n > self.b.len() {
            return Err(Error::Header(format!("{what} at byte {} runs off the end", self.i)));
        }
        let s = &self.b[self.i..self.i + n];
        self.i += n;
        Ok(s)
    }
    fn u16(&mut self, what: &str) -> Result<u16, Error> {
        let s = self.take(2, what)?;
        Ok(u16::from_le_bytes([s[0], s[1]]))
    }
    fn cstr(&mut self, what: &str) -> Result<String, Error> {
        let rest = &self.b[self.i.min(self.b.len())..];
        let n = rest.iter().position(|&c| c == 0).ok_or_else(|| Error::Header(format!("{what} at byte {} has no NUL", self.i)))?;
        let s = std::str::from_utf8(&rest[..n]).map_err(|_| Error::Header(format!("{what} at byte {} is not UTF-8", self.i)))?.to_string();
        self.i += n + 1;
        Ok(s)
    }
}

/// Decode a log. See the module docs for what fails.
pub fn parse(bytes: &[u8], mode: ReadMode) -> Result<Log, Error> {
    if bytes.len() < 5 {
        return Err(Error::TooShort(bytes.len()));
    }
    if bytes[0] != 0xBC {
        return Err(Error::Magic(bytes[0]));
    }
    let mut truncated = false;
    let crc = if bytes.len() >= 9 {
        let n = bytes.len() - 4;
        let stored = u32::from_le_bytes([bytes[n], bytes[n + 1], bytes[n + 2], bytes[n + 3]]);
        let computed = crc32(&bytes[..n]);
        if stored == computed {
            Some(stored)
        } else if mode == ReadMode::Strict {
            return Err(Error::Crc { stored, computed });
        } else {
            truncated = true;
            None
        }
    } else if mode == ReadMode::Strict {
        return Err(Error::TooShort(bytes.len()));
    } else {
        truncated = true;
        None
    };
    let end = if crc.is_some() { bytes.len() - 4 } else { bytes.len() };
    let mut c = Cur { b: &bytes[..end], i: 1 };
    let version = c.u16("version")?;
    if version != 1 && version != 2 {
        return Err(Error::Version(version));
    }
    let n_types = c.u16("number of event types")?;
    let mut events = Vec::new();
    for _ in 0..n_types {
        let id = c.u16("event id")?;
        if events.iter().any(|e: &EventType| e.id == id) {
            return Err(Error::DuplicateEvent(id));
        }
        let name = c.cstr("event name")?;
        let n_vars = c.u16("number of variables")?;
        let mut vars = Vec::new();
        for _ in 0..n_vars {
            let s = c.cstr("variable")?;
            let b = s.as_bytes();
            let ok = b.len() >= 4 && b[b.len() - 3] == b'(' && b[b.len() - 1] == b')';
            if !ok {
                return Err(Error::Header(format!("variable {s:?} is not name(t)")));
            }
            let ty = VarType::from_char(b[b.len() - 2]).ok_or_else(|| Error::UnknownType { var: s.clone() })?;
            vars.push(Var { name: s[..s.len() - 3].to_string(), ty });
        }
        events.push(EventType { id, name, vars });
    }
    let mut data: Vec<Series> = events.iter().map(|e| Series { t_us: Vec::new(), cols: vec![Vec::new(); e.vars.len()] }).collect();
    let ts = if version == 1 { 4 } else { 8 };
    while c.i < end {
        let at = c.i;
        if at + 2 + ts > end {
            if mode == ReadMode::Strict {
                return Err(Error::PartialRecord { at });
            }
            truncated = true;
            break;
        }
        let id = u16::from_le_bytes([bytes[at], bytes[at + 1]]);
        let Some(k) = events.iter().position(|e| e.id == id) else {
            if mode == ReadMode::Strict {
                return Err(Error::UnknownEvent { id, at });
            }
            truncated = true;
            break;
        };
        let size = 2 + ts + events[k].payload_size();
        if at + size > end {
            if mode == ReadMode::Strict {
                return Err(Error::PartialRecord { at });
            }
            truncated = true;
            break;
        }
        let tb = &bytes[at + 2..at + 2 + ts];
        let t_us = if version == 1 {
            u32::from_le_bytes([tb[0], tb[1], tb[2], tb[3]]) as u64 * 1000
        } else {
            u64::from_le_bytes([tb[0], tb[1], tb[2], tb[3], tb[4], tb[5], tb[6], tb[7]])
        };
        data[k].t_us.push(t_us);
        let mut off = at + 2 + ts;
        for (j, v) in events[k].vars.iter().enumerate() {
            data[k].cols[j].push(v.ty.read(&bytes[off..]));
            off += v.ty.size();
        }
        c.i = off;
    }
    Ok(Log { version, events, data, crc, truncated, bytes: bytes.len() })
}

/// Timestamp gaps in one event type's records.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Gaps {
    pub records: usize,
    /// Samples the nominal period says are missing: for each gap longer than `tol` periods, round(gap / period) - 1.
    pub missing: u64,
    /// Largest step between consecutive timestamps, us; and steps that go backwards.
    pub max_step_us: u64,
    pub backwards: usize,
    /// missing / (records + missing).
    pub missing_share: f64,
}

/// The name the in-memory test fixtures give an event type of their own, so a fixture can never pass as a real log.
pub const SYNTHETIC: &str = "synthetic_fixture";

impl Log {
    pub fn event(&self, name: &str) -> Option<(&EventType, &Series)> {
        let k = self.events.iter().position(|e| e.name == name)?;
        Some((&self.events[k], &self.data[k]))
    }
    /// Timestamps (us) and values of `event`'s variable `var` (e.g. "fixedFrequency", "acc.x").
    pub fn column(&self, event: &str, var: &str) -> Option<(&[u64], &[f64])> {
        let (e, s) = self.event(event)?;
        let j = e.vars.iter().position(|v| v.name == var)?;
        Some((&s.t_us, &s.cols[j]))
    }
    /// Whether this is an in-memory test fixture (it has an event type named `SYNTHETIC`).
    pub fn synthetic(&self) -> bool {
        self.events.iter().any(|e| e.name == SYNTHETIC)
    }
    /// Gaps in `event`'s timestamps against a nominal period, a step over `tol` periods counting as a gap.
    pub fn gaps(&self, event: &str, period_us: u64, tol: f64) -> Option<Gaps> {
        let (_, s) = self.event(event)?;
        let (mut missing, mut max_step, mut back) = (0u64, 0u64, 0usize);
        for w in s.t_us.windows(2) {
            if w[1] < w[0] {
                back += 1;
                continue;
            }
            let d = w[1] - w[0];
            max_step = max_step.max(d);
            if d as f64 > tol * period_us as f64 {
                missing += ((d as f64 / period_us as f64).round() as u64).saturating_sub(1);
            }
        }
        let n = s.t_us.len();
        let share = if n == 0 { f64::NAN } else { missing as f64 / (n as u64 + missing) as f64 };
        Some(Gaps { records: n, missing, max_step_us: max_step, backwards: back, missing_share: share })
    }
    /// A plain-text summary: version, CRC, each event type with its variables, record count and time span.
    pub fn summary(&self) -> String {
        let mut s = format!(
            "version {} | {} bytes | CRC {} | truncated {} | synthetic {}\n",
            self.version,
            self.bytes,
            self.crc.map_or("none".to_string(), |c| format!("{c:08x} ok")),
            self.truncated,
            self.synthetic()
        );
        for (e, d) in self.events.iter().zip(&self.data) {
            let span = match (d.t_us.first(), d.t_us.last()) {
                (Some(a), Some(b)) => format!("{:.3} s", (b.saturating_sub(*a)) as f64 * 1e-6),
                _ => "-".into(),
            };
            let vars: Vec<String> = e.vars.iter().map(|v| format!("{}({})", v.name, v.ty.to_char() as char)).collect();
            s += &format!("event 0x{:04x} {} | {} records over {} | {}\n", e.id, e.name, d.t_us.len(), span, vars.join(" "));
        }
        s
    }
}

/// Encode a log, for in-memory test fixtures only. Every log it writes has an extra event type named `SYNTHETIC` (id
/// 0xFFFE, no variables, no records) first in the header, so `Log::synthetic` is true for it: rule 11, a fixture must not
/// pass as a real log. `records`: (event id, timestamp us, values in header order). Version 1 writes timestamps in ms.
pub fn encode_fixture(version: u16, events: &[EventType], records: &[(u16, u64, Vec<f64>)]) -> Vec<u8> {
    let mut b = vec![0xBC];
    b.extend_from_slice(&version.to_le_bytes());
    b.extend_from_slice(&(events.len() as u16 + 1).to_le_bytes());
    b.extend_from_slice(&0xFFFEu16.to_le_bytes());
    b.extend_from_slice(SYNTHETIC.as_bytes());
    b.push(0);
    b.extend_from_slice(&0u16.to_le_bytes());
    for e in events {
        b.extend_from_slice(&e.id.to_le_bytes());
        b.extend_from_slice(e.name.as_bytes());
        b.push(0);
        b.extend_from_slice(&(e.vars.len() as u16).to_le_bytes());
        for v in &e.vars {
            b.extend_from_slice(v.name.as_bytes());
            b.extend_from_slice(&[b'(', v.ty.to_char(), b')', 0]);
        }
    }
    for (id, t, vals) in records {
        let e = events.iter().find(|e| e.id == *id).expect("record of an event type not in the header");
        assert_eq!(vals.len(), e.vars.len(), "record width");
        b.extend_from_slice(&id.to_le_bytes());
        if version == 1 {
            b.extend_from_slice(&((t / 1000) as u32).to_le_bytes());
        } else {
            b.extend_from_slice(&t.to_le_bytes());
        }
        for (v, x) in e.vars.iter().zip(vals) {
            let fits = |y: f64| y == *x; // an integer value the type cannot hold would be stored changed
            match v.ty {
                VarType::U8 => {
                    assert!(fits(*x as u8 as f64), "{} = {x} does not fit u8", v.name);
                    b.push(*x as u8)
                }
                VarType::I8 => {
                    assert!(fits(*x as i8 as f64), "{} = {x} does not fit i8", v.name);
                    b.push(*x as i8 as u8)
                }
                VarType::U16 => {
                    assert!(fits(*x as u16 as f64), "{} = {x} does not fit u16", v.name);
                    b.extend_from_slice(&(*x as u16).to_le_bytes())
                }
                VarType::I16 => {
                    assert!(fits(*x as i16 as f64), "{} = {x} does not fit i16", v.name);
                    b.extend_from_slice(&(*x as i16).to_le_bytes())
                }
                VarType::U32 => {
                    assert!(fits(*x as u32 as f64), "{} = {x} does not fit u32", v.name);
                    b.extend_from_slice(&(*x as u32).to_le_bytes())
                }
                VarType::I32 => {
                    assert!(fits(*x as i32 as f64), "{} = {x} does not fit i32", v.name);
                    b.extend_from_slice(&(*x as i32).to_le_bytes())
                }
                VarType::F32 => b.extend_from_slice(&(*x as f32).to_le_bytes()),
                VarType::F16 => b.extend_from_slice(&f64_to_f16(*x).to_le_bytes()),
            }
        }
    }
    let crc = crc32(&b);
    b.extend_from_slice(&crc.to_le_bytes());
    b
}

/// f64 to IEEE binary16, round to nearest (normal and subnormal range; overflow to infinity). For fixtures.
pub fn f64_to_f16(x: f64) -> u16 {
    let sign = if x.is_sign_negative() { 0x8000u16 } else { 0 };
    let a = x.abs();
    if a.is_nan() {
        return 0x7e00;
    }
    if a >= 65520.0 {
        return sign | 0x7c00;
    }
    if a < 2f64.powi(-14) {
        return sign | (a / 2f64.powi(-24)).round() as u16;
    }
    let e = a.log2().floor() as i32;
    let m = ((a / 2f64.powi(e) - 1.0) * 1024.0).round() as u16;
    if m == 1024 {
        sign | (((e + 16) as u16) << 10)
    } else {
        sign | (((e + 15) as u16) << 10) | m
    }
}
