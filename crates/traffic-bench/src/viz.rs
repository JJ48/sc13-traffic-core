//! V1: the replay run file `TCREP01` (`.tcr`) for the browser viewer, as `docs/viz/FORMAT.md`
//! specifies it: a preamble, a JSON header, chunks of about one
//! simulated hour (each one gzip stream; a keyframe, then delta frames), a chunk index and a
//! trailer. This module knows nothing of the step: a caller fills [`VizFrame`]s (m3_lots's
//! `--viz`), [`VizWriter`] encodes them and [`read`] decodes a file by the document alone.
//! Measures only: nothing here reads or writes a step's state.

use std::collections::BTreeMap;
use std::fs::File;
use std::io::{self, BufWriter, Read, Seek, SeekFrom, Write};
use std::path::Path;

pub const MAGIC: &[u8; 8] = b"TCREP01\0";
pub const END_MAGIC: &[u8; 8] = b"TCREP01E";

/// The quantisation scales of the header's `units` (the document's defaults).
pub const TIME_S: f64 = 0.1;
pub const OFFSET_M: f64 = 0.1;
pub const SPEED_M_S: f64 = 0.05;
pub const LENGTH_M: f64 = 0.1;
pub const STAND_S: f64 = 1.0;

/// The standard state codes (section 6) and whether each counts as standing.
pub const STATES: [(u8, &str, bool, &str); 14] = [
    (
        0,
        "moving",
        false,
        "Moving on road lane or junction movement",
    ),
    (
        1,
        "standing_red",
        true,
        "Standing at stop line: signal group is red, yellow, or all-red",
    ),
    (
        2,
        "standing_no_room",
        true,
        "Standing: no room beyond exit lane or short-lane chain",
    ),
    (
        3,
        "standing_conflict",
        true,
        "Standing: a conflicting movement through the junction is held",
    ),
    (
        4,
        "standing_gap_priority",
        true,
        "Standing: waiting for a gap or priority (yield, stop, merge, left turn)",
    ),
    (
        5,
        "standing_behind_vehicle",
        true,
        "Standing behind another vehicle on the same lane or curve",
    ),
    (
        6,
        "joining",
        true,
        "Waiting to join a road from a lot connector or kerb",
    ),
    (
        7,
        "on_lot_curve",
        false,
        "Driving along a parking-lot entry or exit curve",
    ),
    (
        8,
        "arriving",
        false,
        "Braking for or arriving at destination stop",
    ),
    (
        9,
        "standing_other",
        true,
        "Standing for another reason (replanning, box hold, cannot continue)",
    ),
    (
        10,
        "standing_wrong_lane",
        true,
        "Standing with no request: its lane has no movement to its route's next road, and the lane change it wants is refused",
    ),
    (
        11,
        "standing_no_way_on",
        true,
        "Standing: its exit lane is too short to stand in, and that lane has no movement to its route's road after it",
    ),
    (
        12,
        "asking_lane",
        false,
        "Not standing, asking to be let into the lane beside (CONTRACT 27.10); waits_for: the vehicle bound to answer, else the wanted lane's vehicle nearest behind its rear",
    ),
    (
        13,
        "letting_in",
        false,
        "Holding back, standing or creeping, to let an asker into its lane ahead of it (CONTRACT 27.10); waits_for: the asker",
    ),
];

/// `waits_for` kinds (section 5.2).
pub mod waits {
    pub const NONE: u32 = 0;
    pub const VEHICLE: u32 = 1;
    pub const SIGNAL: u32 = 2;
    pub const JUNCTION: u32 = 3;
    pub const ROAD: u32 = 4;
    pub const BUILDING: u32 = 5;
    /// A lane of the vehicle's own road direction (its number), the one it wants (states 10
    /// and 12) when no vehicle there can be named.
    pub const OWN_LANE: u32 = 6;
    /// The tagged reference: kind in bits 31..28, target in bits 27..0.
    pub fn of(kind: u32, target: u32) -> u32 {
        if kind == NONE {
            0
        } else {
            (kind << 28) | (target & 0x0FFF_FFFF)
        }
    }
}

/// Colour codes of a signal group's nibble (section 4.2, item 5).
pub mod colour {
    pub const RED: u8 = 0;
    pub const YELLOW: u8 = 1;
    pub const GREEN: u8 = 2;
    pub const ALL_RED: u8 = 3;
    pub fn pack(group0: u8, group1: u8) -> u8 {
        (group1 << 4) | (group0 & 0x0F)
    }
}

/// `round(v / scale)` clamped to `0..=max`.
pub fn quant(v: f64, scale: f64, max: u32) -> u32 {
    let q = (v / scale).round();
    if q.is_nan() || q <= 0.0 {
        0
    } else if q >= max as f64 {
        max
    } else {
        q as u32
    }
}

/// `place_id_lo` and `place_tag` of a road lane (section 5.1, kind 0).
pub fn place_road(segment: u32, direction: u8, lane: u8) -> (u16, u8) {
    (segment as u16, ((direction & 1) << 2) | ((lane & 7) << 3))
}

/// ... of a junction movement by its index in `network/turns.json` (kind 1).
pub fn place_movement(index: u32) -> (u16, u8) {
    ((index & 0xFFFF) as u16, 1 | (((index >> 16) as u8) << 2))
}

/// ... of a lot curve by its flat index in `lots/lots.json` (kind 2).
pub fn place_lot(index: u32, leaving: bool) -> (u16, u8) {
    (
        (index & 0xFFFF) as u16,
        2 | ((leaving as u8) << 2) | (((index >> 16) as u8) << 3),
    )
}

/// ... of a crossing lane (CONTRACT 22.14) by its index in the header's `crossings` (kind 3).
pub fn place_crossing(index: u32) -> (u16, u8) {
    ((index & 0xFFFF) as u16, 3 | (((index >> 16) as u8) << 2))
}

/// One vehicle of a frame (section 5) and its standing time (keyframes only).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct VizVehicle {
    pub trip: u32,
    pub waits_for: u32,
    pub place_lo: u16,
    pub offset: u16,
    pub place_tag: u8,
    pub speed: u8,
    pub state: u8,
    pub length: u8,
    pub stand_s: u16,
}

impl VizVehicle {
    pub fn bytes(&self) -> [u8; 16] {
        let mut b = [0u8; 16];
        b[0..4].copy_from_slice(&self.trip.to_le_bytes());
        b[4..8].copy_from_slice(&self.waits_for.to_le_bytes());
        b[8..10].copy_from_slice(&self.place_lo.to_le_bytes());
        b[10..12].copy_from_slice(&self.offset.to_le_bytes());
        b[12] = self.place_tag;
        b[13] = self.speed;
        b[14] = self.state;
        b[15] = self.length;
        b
    }

    pub fn from_bytes(b: &[u8]) -> Self {
        VizVehicle {
            trip: u32::from_le_bytes(b[0..4].try_into().unwrap()),
            waits_for: u32::from_le_bytes(b[4..8].try_into().unwrap()),
            place_lo: u16::from_le_bytes(b[8..10].try_into().unwrap()),
            offset: u16::from_le_bytes(b[10..12].try_into().unwrap()),
            place_tag: b[12],
            speed: b[13],
            state: b[14],
            length: b[15],
            stand_s: 0,
        }
    }
}

/// One recorded frame as the caller sees it. The writer sorts and diffs.
#[derive(Clone, Debug, Default)]
pub struct VizFrame {
    pub time_s: f64,
    pub vehicles: Vec<VizVehicle>,
    /// One colour byte per entry of the header's `signal_junctions`.
    pub signals: Vec<u8>,
    /// (trip, building) since the last recorded frame.
    pub launched: Vec<(u32, u32)>,
    pub delivered: Vec<(u32, u32)>,
    /// (building, trips waiting): every building with a queue now (others are 0).
    pub waiting: Vec<(u16, u16)>,
}

/// The header's fields (section 3); `json` writes them.
#[derive(Clone, Debug)]
pub struct VizHeader {
    pub dataset_version: String,
    pub day: String,
    pub seed: u64,
    pub tick_s: f64,
    pub sim_frame_s: f64,
    pub frame_stride: u32,
    pub start_time_s: f64,
    pub chunk_target_s: f64,
    pub gzip: bool,
    pub signal_junctions: Vec<u32>,
    /// CONTRACT 22.14: per crossing lane its centre line, (x, y) points from its start.
    pub crossings: Vec<Vec<[f32; 2]>>,
    pub notes: String,
}

impl VizHeader {
    pub fn json(&self) -> String {
        let states: Vec<serde_json::Value> = STATES
            .iter()
            .map(|&(code, name, standing, d)| {
                serde_json::json!({"code": code, "name": name, "standing": standing, "description": d})
            })
            .collect();
        serde_json::json!({
            "format_version": 1,
            "dataset_version": self.dataset_version,
            "day": self.day,
            "seed": self.seed,
            "tick_s": self.tick_s,
            "sim_frame_s": self.sim_frame_s,
            "frame_stride": self.frame_stride,
            "frame_s": self.sim_frame_s * self.frame_stride as f64,
            "start_time_s": self.start_time_s,
            "chunk_target_s": self.chunk_target_s,
            "compression": if self.gzip { "gzip" } else { "none" },
            "units": {
                "time_s_per_unit": TIME_S,
                "offset_m_per_unit": OFFSET_M,
                "speed_m_s_per_unit": SPEED_M_S,
                "length_m_per_unit": LENGTH_M,
                "stand_s_per_unit": STAND_S
            },
            "signal_junctions": self.signal_junctions,
            "crossings": self.crossings,
            "states": states,
            "notes": self.notes,
        })
        .to_string()
    }
}

struct IndexEntry {
    file_offset: u64,
    compressed_len: u32,
    raw_len: u32,
    first_frame_idx: u32,
    frame_count: u32,
    start_time_u: u32,
    end_time_u: u32,
}

/// Streams frames into a run file: chunks of `chunk_target_s`, each a keyframe and then
/// deltas, gzip-compressed when the header says so; the index and the trailer at `finish`.
pub struct VizWriter<W: Write> {
    out: W,
    pos: u64,
    gzip: bool,
    chunk_target_s: f64,
    chunk: Vec<u8>,
    chunk_frames: u32,
    chunk_start_u: u32,
    chunk_end_u: u32,
    chunk_start_s: f64,
    frames: u32,
    index: Vec<IndexEntry>,
    launched_total: u32,
    delivered_total: u32,
    prev_veh: BTreeMap<u32, [u8; 16]>,
    prev_sig: Vec<u8>,
    prev_wait: BTreeMap<u16, u16>,
    prev_time_u: u32,
}

impl VizWriter<BufWriter<File>> {
    pub fn create(path: &Path, header: &VizHeader) -> io::Result<Self> {
        VizWriter::new(
            BufWriter::new(File::create(path)?),
            header.json().as_bytes(),
            header.gzip,
            header.chunk_target_s,
        )
    }
}

impl<W: Write> VizWriter<W> {
    /// Writes the preamble and the header (`header_json` verbatim).
    pub fn new(
        mut out: W,
        header_json: &[u8],
        gzip: bool,
        chunk_target_s: f64,
    ) -> io::Result<Self> {
        out.write_all(MAGIC)?;
        out.write_all(&(header_json.len() as u32).to_le_bytes())?;
        out.write_all(&(gzip as u32).to_le_bytes())?;
        out.write_all(header_json)?;
        Ok(VizWriter {
            out,
            pos: 16 + header_json.len() as u64,
            gzip,
            chunk_target_s,
            chunk: Vec::new(),
            chunk_frames: 0,
            chunk_start_u: 0,
            chunk_end_u: 0,
            chunk_start_s: 0.0,
            frames: 0,
            index: Vec::new(),
            launched_total: 0,
            delivered_total: 0,
            prev_veh: BTreeMap::new(),
            prev_sig: Vec::new(),
            prev_wait: BTreeMap::new(),
            prev_time_u: 0,
        })
    }

    pub fn frames(&self) -> u32 {
        self.frames
    }

    fn flush_chunk(&mut self) -> io::Result<()> {
        if self.chunk_frames == 0 {
            return Ok(());
        }
        let raw_len = self.chunk.len() as u32;
        let data = if self.gzip {
            let mut e = flate2::write::GzEncoder::new(Vec::new(), flate2::Compression::default());
            e.write_all(&self.chunk)?;
            e.finish()?
        } else {
            std::mem::take(&mut self.chunk)
        };
        self.out.write_all(&data)?;
        self.index.push(IndexEntry {
            file_offset: self.pos,
            compressed_len: data.len() as u32,
            raw_len,
            first_frame_idx: self.frames - self.chunk_frames,
            frame_count: self.chunk_frames,
            start_time_u: self.chunk_start_u,
            end_time_u: self.chunk_end_u,
        });
        self.pos += data.len() as u64;
        self.chunk.clear();
        self.chunk_frames = 0;
        Ok(())
    }

    /// Appends one frame: a keyframe if it opens a chunk, else a delta frame.
    pub fn frame(&mut self, f: &VizFrame) -> io::Result<()> {
        let time_u = quant(f.time_s, TIME_S, u32::MAX);
        if self.chunk_frames > 0 && f.time_s - self.chunk_start_s >= self.chunk_target_s {
            self.flush_chunk()?;
        }
        let key = self.chunk_frames == 0;
        if key {
            self.chunk_start_s = f.time_s;
            self.chunk_start_u = time_u;
        }
        let mut veh: Vec<&VizVehicle> = f.vehicles.iter().collect();
        veh.sort_by_key(|v| v.trip);
        let cur: BTreeMap<u32, [u8; 16]> = veh.iter().map(|v| (v.trip, v.bytes())).collect();
        let mut wait: BTreeMap<u16, u16> = BTreeMap::new();
        for &(b, n) in &f.waiting {
            if n > 0 {
                wait.insert(b, n);
            }
        }
        self.launched_total += f.launched.len() as u32;
        self.delivered_total += f.delivered.len() as u32;
        let b = &mut self.chunk;
        let put16 = |b: &mut Vec<u8>, x: u16| b.extend_from_slice(&x.to_le_bytes());
        let put32 = |b: &mut Vec<u8>, x: u32| b.extend_from_slice(&x.to_le_bytes());
        if key {
            b.push(0);
            b.push(0);
            put16(b, f.signals.len() as u16);
            put32(b, time_u);
            put32(b, veh.len() as u32);
            put32(b, 0);
            put16(b, f.launched.len() as u16);
            put16(b, f.delivered.len() as u16);
            put16(b, wait.len() as u16);
            put16(b, 0);
            put32(b, self.launched_total);
            put32(b, self.delivered_total);
            for v in &veh {
                b.extend_from_slice(&v.bytes());
            }
            for v in &veh {
                put16(b, v.stand_s);
            }
            b.extend_from_slice(&f.signals);
        } else {
            let changed: Vec<&[u8; 16]> = cur
                .iter()
                .filter(|(t, r)| self.prev_veh.get(t) != Some(r))
                .map(|(_, r)| r)
                .collect();
            let removed: Vec<u32> = self
                .prev_veh
                .keys()
                .filter(|t| !cur.contains_key(t))
                .copied()
                .collect();
            let sig: Vec<(u16, u8)> = f
                .signals
                .iter()
                .enumerate()
                .filter(|&(i, &c)| self.prev_sig.get(i) != Some(&c))
                .map(|(i, &c)| (i as u16, c))
                .collect();
            let mut wch: Vec<(u16, u16)> = wait
                .iter()
                .filter(|(k, v)| self.prev_wait.get(k) != Some(v))
                .map(|(&k, &v)| (k, v))
                .collect();
            for &k in self.prev_wait.keys() {
                if !wait.contains_key(&k) {
                    wch.push((k, 0));
                }
            }
            wch.sort_unstable();
            b.push(1);
            b.push(0);
            put16(b, sig.len() as u16);
            put32(b, time_u);
            put32(b, changed.len() as u32);
            put32(b, removed.len() as u32);
            put16(b, f.launched.len() as u16);
            put16(b, f.delivered.len() as u16);
            put16(b, wch.len() as u16);
            put16(b, 0);
            for r in changed {
                b.extend_from_slice(r);
            }
            for t in removed {
                put32(b, t);
            }
            for (i, c) in sig {
                put16(b, i);
                b.push(c);
            }
            for &(t, bd) in &f.launched {
                put32(b, t);
                put32(b, bd);
            }
            for &(t, bd) in &f.delivered {
                put32(b, t);
                put32(b, bd);
            }
            for (k, v) in wch {
                put16(b, k);
                put16(b, v);
            }
        }
        if key {
            for &(t, bd) in &f.launched {
                put32(b, t);
                put32(b, bd);
            }
            for &(t, bd) in &f.delivered {
                put32(b, t);
                put32(b, bd);
            }
            for (&k, &v) in &wait {
                put16(b, k);
                put16(b, v);
            }
        }
        debug_assert!(time_u >= self.prev_time_u);
        self.prev_time_u = time_u;
        self.prev_veh = cur;
        self.prev_sig = f.signals.clone();
        self.prev_wait = wait;
        self.chunk_end_u = time_u;
        self.chunk_frames += 1;
        self.frames += 1;
        Ok(())
    }

    /// The last chunk, the index and the trailer.
    pub fn finish(mut self) -> io::Result<W> {
        self.flush_chunk()?;
        let index_offset = self.pos;
        for e in &self.index {
            self.out.write_all(&e.file_offset.to_le_bytes())?;
            self.out.write_all(&e.compressed_len.to_le_bytes())?;
            self.out.write_all(&e.raw_len.to_le_bytes())?;
            self.out.write_all(&e.first_frame_idx.to_le_bytes())?;
            self.out.write_all(&e.frame_count.to_le_bytes())?;
            self.out.write_all(&e.start_time_u.to_le_bytes())?;
            self.out.write_all(&e.end_time_u.to_le_bytes())?;
        }
        self.out.write_all(&index_offset.to_le_bytes())?;
        self.out
            .write_all(&(self.index.len() as u32).to_le_bytes())?;
        self.out.write_all(&self.frames.to_le_bytes())?;
        self.out.write_all(END_MAGIC)?;
        self.out.flush()?;
        Ok(self.out)
    }
}

/// A frame as a reader sees it once the deltas are applied: the full state.
#[derive(Clone, Debug, Default)]
pub struct ReadFrame {
    pub keyframe: bool,
    pub time_s: f64,
    pub vehicles: BTreeMap<u32, VizVehicle>,
    pub signals: Vec<u8>,
    pub launched_total: u32,
    pub delivered_total: u32,
    pub waiting: BTreeMap<u16, u16>,
}

/// A run file decoded by the document alone: its header and every frame's full state.
pub struct ReadFile {
    pub header: serde_json::Value,
    pub frames: Vec<ReadFrame>,
}

fn bad(m: &str) -> io::Error {
    io::Error::new(io::ErrorKind::InvalidData, m.to_string())
}

/// Reads a run file whole (tests and checks; the viewer streams chunks).
pub fn read(path: &Path) -> io::Result<ReadFile> {
    let mut f = File::open(path)?;
    let mut all = Vec::new();
    f.read_to_end(&mut all)?;
    let _ = f.seek(SeekFrom::Start(0));
    read_bytes(&all)
}

pub fn read_bytes(all: &[u8]) -> io::Result<ReadFile> {
    let u16_at = |o: usize| u16::from_le_bytes(all[o..o + 2].try_into().unwrap());
    let u32_at = |o: usize| u32::from_le_bytes(all[o..o + 4].try_into().unwrap());
    let u64_at = |o: usize| u64::from_le_bytes(all[o..o + 8].try_into().unwrap());
    let _ = u16_at;
    if all.len() < 40 || &all[0..8] != MAGIC || &all[all.len() - 8..] != END_MAGIC {
        return Err(bad("not a finished TCREP01 file"));
    }
    let header_len = u32_at(8) as usize;
    let gzip = u32_at(12) & 1 == 1;
    let header: serde_json::Value =
        serde_json::from_slice(&all[16..16 + header_len]).map_err(|e| bad(&e.to_string()))?;
    let t = all.len() - 24;
    let index_offset = u64_at(t) as usize;
    let chunk_count = u32_at(t + 8) as usize;
    let mut frames = Vec::new();
    let mut state = ReadFrame::default();
    for c in 0..chunk_count {
        let e = index_offset + 32 * c;
        let off = u64_at(e) as usize;
        let clen = u32_at(e + 8) as usize;
        let raw_len = u32_at(e + 12) as usize;
        let count = u32_at(e + 20) as usize;
        let raw = if gzip {
            let mut d = flate2::read::GzDecoder::new(&all[off..off + clen]);
            let mut v = Vec::with_capacity(raw_len);
            d.read_to_end(&mut v)?;
            v
        } else {
            all[off..off + clen].to_vec()
        };
        if raw.len() != raw_len {
            return Err(bad("raw_len"));
        }
        let r16 = |o: usize| u16::from_le_bytes(raw[o..o + 2].try_into().unwrap());
        let r32 = |o: usize| u32::from_le_bytes(raw[o..o + 4].try_into().unwrap());
        let mut p = 0usize;
        for k in 0..count {
            let kind = raw[p];
            let nsig = r16(p + 2) as usize;
            let time_u = r32(p + 4);
            let nveh = r32(p + 8) as usize;
            let nrem = r32(p + 12) as usize;
            let nl = r16(p + 16) as usize;
            let nd = r16(p + 18) as usize;
            let nw = r16(p + 20) as usize;
            p += 24;
            if k == 0 && kind != 0 {
                return Err(bad("a chunk's first frame is not a keyframe"));
            }
            state.keyframe = kind == 0;
            state.time_s = time_u as f64 * TIME_S;
            if kind == 0 {
                state.launched_total = r32(p);
                state.delivered_total = r32(p + 4);
                p += 8;
                state.vehicles.clear();
                let recs: Vec<VizVehicle> = (0..nveh)
                    .map(|i| VizVehicle::from_bytes(&raw[p + 16 * i..p + 16 * i + 16]))
                    .collect();
                p += 16 * nveh;
                for (i, mut v) in recs.into_iter().enumerate() {
                    v.stand_s = r16(p + 2 * i);
                    state.vehicles.insert(v.trip, v);
                }
                p += 2 * nveh;
                state.signals = raw[p..p + nsig].to_vec();
                p += nsig;
            } else {
                for i in 0..nveh {
                    let v = VizVehicle::from_bytes(&raw[p + 16 * i..p + 16 * i + 16]);
                    state.vehicles.insert(v.trip, v);
                }
                p += 16 * nveh;
                for i in 0..nrem {
                    state.vehicles.remove(&r32(p + 4 * i));
                }
                p += 4 * nrem;
                for i in 0..nsig {
                    let ix = r16(p + 3 * i) as usize;
                    if ix < state.signals.len() {
                        state.signals[ix] = raw[p + 3 * i + 2];
                    }
                }
                p += 3 * nsig;
                state.launched_total += nl as u32;
                state.delivered_total += nd as u32;
            }
            p += 8 * nl + 8 * nd;
            if kind == 0 {
                state.waiting.clear();
            }
            for i in 0..nw {
                let (b, n) = (r16(p + 4 * i), r16(p + 4 * i + 2));
                if n == 0 {
                    state.waiting.remove(&b);
                } else {
                    state.waiting.insert(b, n);
                }
            }
            p += 4 * nw;
            frames.push(state.clone());
        }
        if p != raw.len() {
            return Err(bad("a chunk has bytes after its last frame"));
        }
    }
    Ok(ReadFile { header, frames })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn hex(s: &str) -> Vec<u8> {
        s.split_whitespace()
            .map(|x| u8::from_str_radix(x, 16).unwrap())
            .collect()
    }

    /// FORMAT.md section 10: the worked example, byte for byte (its header verbatim).
    #[test]
    fn the_worked_example() {
        let header = r#"{"format_version":1,"dataset_version":"v0.5","day":"baseline_c","seed":1,"tick_s":1.0,"sim_frame_s":8.0,"frame_stride":1,"frame_s":8.0,"start_time_s":21600.0,"chunk_target_s":3600.0,"compression":"none","units":{"time_s_per_unit":0.1,"offset_m_per_unit":0.1,"speed_m_s_per_unit":0.05,"length_m_per_unit":0.1,"stand_s_per_unit":1.0},"signal_junctions":[67],"states":[{"code":0,"name":"moving","standing":false},{"code":1,"name":"standing_red","standing":true},{"code":5,"name":"standing_behind_vehicle","standing":true}]}"#;
        let mut w = VizWriter::new(Vec::new(), header.as_bytes(), false, 3600.0).unwrap();
        let (lo, tag) = place_road(54, 0, 0);
        let f = VizFrame {
            time_s: 21600.0,
            vehicles: vec![
                VizVehicle {
                    trip: 101,
                    waits_for: waits::of(waits::VEHICLE, 100),
                    place_lo: lo,
                    offset: quant(104.0, OFFSET_M, 65535) as u16,
                    place_tag: tag,
                    speed: 0,
                    state: 5,
                    length: quant(5.8, LENGTH_M, 255) as u8,
                    stand_s: 32,
                },
                VizVehicle {
                    trip: 100,
                    waits_for: waits::of(waits::SIGNAL, 67),
                    place_lo: lo,
                    offset: quant(112.5, OFFSET_M, 65535) as u16,
                    place_tag: tag,
                    speed: 0,
                    state: 1,
                    length: quant(6.3, LENGTH_M, 255) as u8,
                    stand_s: 40,
                },
            ],
            signals: vec![colour::pack(colour::GREEN, colour::RED)],
            launched: vec![(101, 7)],
            delivered: vec![],
            waiting: vec![(7, 4)],
        };
        w.frame(&f).unwrap();
        let got = w.finish().unwrap();
        let hl = header.len() as u32;
        let mut want = Vec::new();
        want.extend_from_slice(b"TCREP01\0");
        want.extend_from_slice(&hl.to_le_bytes());
        want.extend_from_slice(&[0, 0, 0, 0]);
        want.extend_from_slice(header.as_bytes());
        let body = hex(
            "00 00 01 00 c0 4b 03 00 02 00 00 00 00 00 00 00 01 00 00 00 01 00 00 00
             01 00 00 00 00 00 00 00
             64 00 00 00 43 00 00 20 36 00 65 04 00 00 01 3f
             65 00 00 00 64 00 00 10 36 00 10 04 00 00 05 3a
             28 00 20 00
             02
             65 00 00 00 07 00 00 00
             07 00 04 00",
        );
        let start = want.len() as u64;
        want.extend_from_slice(&body);
        let index_offset = want.len() as u64;
        want.extend_from_slice(&start.to_le_bytes());
        want.extend_from_slice(&(body.len() as u32).to_le_bytes());
        want.extend_from_slice(&(body.len() as u32).to_le_bytes());
        want.extend_from_slice(&hex("00 00 00 00 01 00 00 00 c0 4b 03 00 c0 4b 03 00"));
        want.extend_from_slice(&index_offset.to_le_bytes());
        want.extend_from_slice(&hex("01 00 00 00 01 00 00 00"));
        want.extend_from_slice(b"TCREP01E");
        assert_eq!(body.len(), 81, "the frame's 81 bytes");
        assert_eq!(got, want);
        // The document's numbers: its header is 520 bytes and its file 673 (see the report
        // if this header's length differs).
        eprintln!(
            "worked example: header {} bytes, file {} bytes",
            header.len(),
            got.len()
        );
        let r = read_bytes(&got).unwrap();
        assert_eq!(r.frames.len(), 1);
        assert_eq!(r.frames[0].vehicles[&100].stand_s, 40);
        assert_eq!(r.frames[0].waiting[&7], 4);
    }

    /// Keyframes and deltas round-trip through gzip chunks; a chunk opens every hour.
    #[test]
    fn deltas_and_chunks_round_trip() {
        let h = VizHeader {
            dataset_version: "test".into(),
            day: "t".into(),
            seed: 1,
            tick_s: 2.0,
            sim_frame_s: 8.0,
            frame_stride: 1,
            start_time_s: 0.0,
            chunk_target_s: 3600.0,
            gzip: true,
            signal_junctions: vec![3, 9],
            crossings: Vec::new(),
            notes: String::new(),
        };
        let mut w = VizWriter::new(Vec::new(), h.json().as_bytes(), true, 3600.0).unwrap();
        let mut want = Vec::new();
        for k in 0..1000u32 {
            let n = 5 + (k % 7);
            let vehicles: Vec<VizVehicle> = (0..n)
                .map(|i| VizVehicle {
                    trip: 10 + i + k / 50,
                    offset: ((k * 3 + i) % 900) as u16,
                    state: (i % 3) as u8,
                    stand_s: (k % 5) as u16,
                    ..VizVehicle::default()
                })
                .collect();
            let f = VizFrame {
                time_s: 8.0 * k as f64,
                vehicles,
                signals: vec![(k / 10 % 3) as u8, 0x20],
                launched: if k % 4 == 0 { vec![(k, 1)] } else { vec![] },
                delivered: vec![],
                waiting: if k % 9 < 4 {
                    vec![(5, (k % 9) as u16)]
                } else {
                    vec![]
                },
            };
            w.frame(&f).unwrap();
            want.push(f);
        }
        let bytes = w.finish().unwrap();
        let r = read_bytes(&bytes).unwrap();
        assert_eq!(r.frames.len(), 1000);
        let mut launched = 0;
        for (f, g) in want.iter().zip(&r.frames) {
            launched += f.launched.len() as u32;
            assert_eq!(g.time_s, f.time_s);
            assert_eq!(g.vehicles.len(), f.vehicles.len());
            for v in &f.vehicles {
                let mut x = g.vehicles[&v.trip];
                if !g.keyframe {
                    x.stand_s = v.stand_s;
                }
                assert_eq!(&x, v);
            }
            assert_eq!(g.signals, f.signals);
            assert_eq!(g.launched_total, launched);
            let wn: BTreeMap<u16, u16> = f.waiting.iter().copied().filter(|x| x.1 > 0).collect();
            assert_eq!(g.waiting, wn);
        }
        assert_eq!(
            r.frames.iter().filter(|f| f.keyframe).count(),
            3,
            "8000 s in chunks of 3600 s"
        );
    }
}
