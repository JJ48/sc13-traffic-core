//! Recorded cases of the embedded mode (section 12) for the host's adapter: a network import,
//! the vehicles taken over, every frame's inputs and the hand-backs the step gave, in one
//! plain format. The adapter's builder replays a vector on its side and
//! compares; this crate holds the format's only reader and writer.
//!
//! **The format, `TCV1`.** Every number is little-endian; a float is its IEEE-754 bit pattern
//! (`f32` as 4 bytes, `f64` as 8), so a value is reproduced to the last bit; `bool` is one byte
//! (0 or 1); a list is a `u32` count and its items; an `Option` is one byte (0 none, 1 some)
//! and the value; a string is a `u32` byte count and UTF-8; an enum is one byte, its variant's
//! index in the declaration below, and its fields. A struct is its fields in declaration
//! order. The file is `"TCV1"`, the format version (`u32`, 1), then a [`Vector`].
//!
//! **A replay.** Build the step with the vector's settings, give it the network and the lane
//! lengths (`EmbeddedStep::build_embedded`), then for every frame, in order: its take-over if
//! it has one (`take_over`), `begin_frame` with its lights and routes, its puts in order
//! (`put`), its signal calls in order, `advance` by its duration, the hand-back. The
//! hand-back's [`handback_digest`] must equal the frame's, and the digest of the own
//! signals' hand-back ([`signals_digest`]) the frame's; a [`Check`] gives the full records,
//! reports and signals after its frame. Before `build_embedded`, `set_own_signals` with the
//! vector's `own_signals`, `set_own_routes` with its `own_routes` and `set_hold_arrivals`
//! with its `hold_arrivals`; after `begin_frame`, before the puts, `arrival_taken` for each
//! of the frame's `arrivals_taken`.

use crate::embedded::{
    ApproachLight, BoxRef, Clock, Handback, LaneLengths, PlaceError, Report, ReportKind,
    RoadLaneLength, Route, RouteHandback, RouteUpdate, Stop, TurnLength, VehicleImport, VehicleKey,
    MAX_NEXT,
};
use crate::*;

/// The format's version written after the magic bytes.
/// 2: a hand-back record carries its right bit (CONTRACT 23.28).
/// 3 (E18, CONTRACT 23.31): the junctions whose lights are the step's own; per frame the
/// calls on their signals and the digest of their hand-back (`own_signals`); a check carries
/// that hand-back; a report may be `RouteNotFromBoxExit`. With them, reserved for E19
/// (CONTRACT 23.32, lane 1): the vector's `own_routes`, each frame's `routes_digest` and each
/// check's `routes` (one format 3 for both, so the host's reader changes once). E20 (CONTRACT
/// 23.34), still format 3: a stop's `reach_before_m`, the vector's `hold_arrivals` and each
/// frame's `arrivals_taken` (a format 3 file written before E20 is read by
/// [`read_before_arrivals`]: a stop of the step's own reach, the arrivals not held).
/// 4 (CONTRACT 23.38): a stop's `either_direction`; a stop read from format 2 or 3 has it off.
/// 5 (CONTRACT 23.42 (b)): a report's `key`; a report read from format 2 to 4 has `{0, 0}`.
pub const VERSION: u32 = 5;
const MAGIC: &[u8; 4] = b"TCV1";

/// One recorded case.
#[derive(Clone, Debug, PartialEq)]
pub struct Vector {
    pub name: String,
    /// What the case shows and how it was made.
    pub about: String,
    /// The step's settings: its tick, its vehicle capacity, its seed, and its rules by name
    /// (`"lane3-pressure"`: the rules of lane 3 with the pressure signal controller, and the
    /// step's default parameters at `core`).
    pub tick_us: u64,
    pub max_vehicles: u32,
    pub seed: u64,
    pub rules: String,
    /// The commit of the core that recorded it.
    pub core: String,
    pub network: Network,
    pub lengths: LaneLengths,
    /// E18: the junctions whose lights are the step's own (`set_own_signals`, before
    /// `build_embedded`); empty: every junction the host's.
    pub own_signals: Vec<u32>,
    /// E19 (CONTRACT 23.32 (h)): the switch of the step's own routes, the length of the
    /// host's route record (read by the next `build_embedded`); 0: the routes are the host's.
    pub own_routes: u8,
    /// E20 (CONTRACT 23.34): the switch of the arrivals held (`set_hold_arrivals`, before
    /// `build_embedded`): 1 held until taken, 0 not (as before E20).
    pub hold_arrivals: u8,
    pub frames: Vec<Frame>,
    pub checks: Vec<Check>,
}

/// A take-over at a frame boundary (12.2, 18.2).
#[derive(Clone, Debug, PartialEq)]
pub struct TakeOver {
    pub clock: Clock,
    pub vehicles: Vec<VehicleImport>,
}

/// One frame's inputs and the digest of the hand-back after it.
#[derive(Clone, Debug, PartialEq)]
pub struct Frame {
    /// Before `begin_frame`.
    pub take_over: Option<TakeOver>,
    pub lights: Vec<ApproachLight>,
    pub routes: Vec<RouteUpdate>,
    /// E20: after `begin_frame`, before the puts, in order: `arrival_taken` for each.
    pub arrivals_taken: Vec<TripId>,
    /// After `begin_frame`, in order.
    pub puts: Vec<VehicleImport>,
    /// E18: after the puts, in order: the calls on the own signals.
    pub calls: Vec<SignalCall>,
    /// `advance` by this much.
    pub advance_us: u64,
    /// [`handback_digest`] of the hand-back after the frame.
    pub handback_digest: u64,
    /// E18: [`signals_digest`] of the own signals' hand-back after the frame.
    pub signals_digest: u64,
    /// E19: [`routes_digest`] of the frame's route hand-back (`route_changes`).
    pub routes_digest: u64,
}

/// E18: a call on a junction of the step's own (CONTRACT 23.31 (d)), as given to the step.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum SignalCall {
    /// `own_signal_request`.
    Request {
        junction: u32,
        group: u8,
        flags: RequestFlags,
    },
    /// `own_signal_end_now`.
    EndNow { junction: u32, group: u8 },
    /// `own_box_hold`.
    BoxHold { junction: u32, hold: bool },
}

/// The full hand-back and reports after frame `after_frame` (1 = the first).
#[derive(Clone, Debug, PartialEq)]
pub struct Check {
    pub after_frame: u32,
    pub handback: Vec<Handback>,
    pub reports: Vec<Report>,
    /// E18: the own signals' hand-back.
    pub signals: Vec<SignalView>,
    /// E19: the frame's route hand-back.
    pub routes: Vec<RouteHandback>,
}

/// Why a vector could not be read.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum ReadError {
    NotAVector,
    Version(u32),
    /// The bytes ended inside a value.
    Truncated,
    /// An enum tag, a bool or a string that is not valid, at this byte offset.
    Invalid(usize),
    /// Bytes left after the vector.
    Trailing,
}

/// The vector's bytes (always the present format, [`VERSION`]; a vector read from format 2
/// is written with E18's fields empty, one read from format 2 or 3 with every stop's
/// `either_direction` off).
pub fn write(v: &Vector) -> Vec<u8> {
    let mut w = Vec::new();
    w.extend_from_slice(MAGIC);
    VERSION.put(&mut w);
    v.put(&mut w);
    w
}

/// A vector from its bytes.
pub fn read(bytes: &[u8]) -> Result<Vector, ReadError> {
    read_with(bytes, true, true)
}

/// A vector of format 3 written before E20 (CONTRACT 0.89), whose stops carry no reach (read
/// as [`crate::embedded::STOP_REACH_PRESENT`]), with no `hold_arrivals` (0) and no
/// `arrivals_taken`. Only to convert such a file: [`read`] does not take it.
pub fn read_before_arrivals(bytes: &[u8]) -> Result<Vector, ReadError> {
    read_with(bytes, true, false)
}

/// A vector of format 3 written before CONTRACT 0.87, whose stops carry no road types (read as
/// every type), nor what [`read_before_arrivals`] reads as absent. Only to convert such a
/// file: [`read`] does not take it.
pub fn read_before_stop_types(bytes: &[u8]) -> Result<Vector, ReadError> {
    read_with(bytes, false, false)
}

fn read_with(bytes: &[u8], stop_types: bool, arrivals: bool) -> Result<Vector, ReadError> {
    if bytes.len() < 8 || &bytes[..4] != MAGIC {
        return Err(ReadError::NotAVector);
    }
    let mut r = Reader {
        b: bytes,
        at: 4,
        ver: VERSION,
        stop_types: false,
        arrivals: false,
    };
    let ver = u32::get(&mut r)?;
    // Formats 2 to 4 are still read (format 2's vectors have no own signals: E18's fields
    // empty; 2 and 3 have no stop's `either_direction`: off; 2 to 4 no report key: {0, 0}).
    if !(2..=VERSION).contains(&ver) {
        return Err(ReadError::Version(ver));
    }
    r.ver = ver;
    r.stop_types = stop_types && ver >= 3;
    r.arrivals = arrivals && ver >= 3;
    let v = Vector::get(&mut r)?;
    if r.at != bytes.len() {
        return Err(ReadError::Trailing);
    }
    Ok(v)
}

/// FNV-1a (64 bits) over the hand-back records' encoding, in the order handed back.
pub fn handback_digest(hb: &[Handback]) -> u64 {
    let mut w = Vec::with_capacity(32);
    let mut h = 0xcbf2_9ce4_8422_2325u64;
    for x in hb {
        w.clear();
        x.put(&mut w);
        for &b in &w {
            h ^= b as u64;
            h = h.wrapping_mul(0x0100_0000_01b3);
        }
    }
    h
}

/// E19: FNV-1a (64 bits) over the route hand-back records' encoding, in order.
pub fn routes_digest(rs: &[RouteHandback]) -> u64 {
    let mut w = Vec::with_capacity(160);
    let mut h = 0xcbf2_9ce4_8422_2325u64;
    for x in rs {
        w.clear();
        x.put(&mut w);
        for &b in &w {
            h ^= b as u64;
            h = h.wrapping_mul(0x0100_0000_01b3);
        }
    }
    h
}

/// E18: FNV-1a (64 bits) over the own signals' hand-back records' encoding, in order.
pub fn signals_digest(sv: &[SignalView]) -> u64 {
    let mut w = Vec::with_capacity(64);
    let mut h = 0xcbf2_9ce4_8422_2325u64;
    for x in sv {
        w.clear();
        x.put(&mut w);
        for &b in &w {
            h ^= b as u64;
            h = h.wrapping_mul(0x0100_0000_01b3);
        }
    }
    h
}

/// The byte cursor of a read.
pub struct Reader<'a> {
    b: &'a [u8],
    at: usize,
    /// The format's version being read.
    ver: u32,
    /// Whether a stop carries its road types (format 3 since CONTRACT 0.87).
    stop_types: bool,
    /// E20: whether a stop carries its reach, the vector its `hold_arrivals` and a frame its
    /// `arrivals_taken` (format 3 since CONTRACT 0.89).
    arrivals: bool,
}

impl Reader<'_> {
    fn take(&mut self, n: usize) -> Result<&[u8], ReadError> {
        let end = self.at.checked_add(n).ok_or(ReadError::Truncated)?;
        let s = self.b.get(self.at..end).ok_or(ReadError::Truncated)?;
        self.at = end;
        Ok(s)
    }
    fn tag(&mut self, max: u8) -> Result<u8, ReadError> {
        let at = self.at;
        let t = u8::get(self)?;
        if t > max {
            return Err(ReadError::Invalid(at));
        }
        Ok(t)
    }
}

/// A value in the format.
pub trait Wire: Sized {
    fn put(&self, w: &mut Vec<u8>);
    fn get(r: &mut Reader) -> Result<Self, ReadError>;
}

macro_rules! num {
    ($($t:ty),*) => {$(
        impl Wire for $t {
            fn put(&self, w: &mut Vec<u8>) {
                w.extend_from_slice(&self.to_le_bytes());
            }
            fn get(r: &mut Reader) -> Result<Self, ReadError> {
                let s = r.take(std::mem::size_of::<$t>())?;
                Ok(<$t>::from_le_bytes(s.try_into().unwrap()))
            }
        }
    )*};
}
num!(u8, u16, u32, u64);

impl Wire for f32 {
    fn put(&self, w: &mut Vec<u8>) {
        self.to_bits().put(w);
    }
    fn get(r: &mut Reader) -> Result<Self, ReadError> {
        Ok(f32::from_bits(u32::get(r)?))
    }
}

impl Wire for f64 {
    fn put(&self, w: &mut Vec<u8>) {
        self.to_bits().put(w);
    }
    fn get(r: &mut Reader) -> Result<Self, ReadError> {
        Ok(f64::from_bits(u64::get(r)?))
    }
}

impl Wire for bool {
    fn put(&self, w: &mut Vec<u8>) {
        (*self as u8).put(w);
    }
    fn get(r: &mut Reader) -> Result<Self, ReadError> {
        Ok(r.tag(1)? == 1)
    }
}

impl Wire for String {
    fn put(&self, w: &mut Vec<u8>) {
        (self.len() as u32).put(w);
        w.extend_from_slice(self.as_bytes());
    }
    fn get(r: &mut Reader) -> Result<Self, ReadError> {
        let n = u32::get(r)? as usize;
        let at = r.at;
        let s = r.take(n)?;
        String::from_utf8(s.to_vec()).map_err(|_| ReadError::Invalid(at))
    }
}

impl<T: Wire> Wire for Vec<T> {
    fn put(&self, w: &mut Vec<u8>) {
        (self.len() as u32).put(w);
        for x in self {
            x.put(w);
        }
    }
    fn get(r: &mut Reader) -> Result<Self, ReadError> {
        let n = u32::get(r)? as usize;
        // Not more than the bytes left could hold (one byte per item at least).
        let mut v = Vec::with_capacity(n.min(r.b.len() - r.at));
        for _ in 0..n {
            v.push(T::get(r)?);
        }
        Ok(v)
    }
}

impl<T: Wire> Wire for Option<T> {
    fn put(&self, w: &mut Vec<u8>) {
        match self {
            None => 0u8.put(w),
            Some(x) => {
                1u8.put(w);
                x.put(w);
            }
        }
    }
    fn get(r: &mut Reader) -> Result<Self, ReadError> {
        Ok(match r.tag(1)? {
            0 => None,
            _ => Some(T::get(r)?),
        })
    }
}

impl<T: Wire + Copy + Default, const N: usize> Wire for [T; N] {
    fn put(&self, w: &mut Vec<u8>) {
        for x in self {
            x.put(w);
        }
    }
    fn get(r: &mut Reader) -> Result<Self, ReadError> {
        let mut a = [T::default(); N];
        for x in &mut a {
            *x = T::get(r)?;
        }
        Ok(a)
    }
}

/// A struct as its fields in order.
macro_rules! record {
    ($t:ident { $($f:ident),* $(,)? }) => {
        impl Wire for $t {
            fn put(&self, w: &mut Vec<u8>) {
                $(self.$f.put(w);)*
            }
            fn get(r: &mut Reader) -> Result<Self, ReadError> {
                Ok($t { $($f: Wire::get(r)?,)* })
            }
        }
    };
}

/// A one-field tuple struct (the ids, the times).
macro_rules! newtype {
    ($($t:ident),*) => {$(
        impl Wire for $t {
            fn put(&self, w: &mut Vec<u8>) {
                self.0.put(w);
            }
            fn get(r: &mut Reader) -> Result<Self, ReadError> {
                Ok($t(Wire::get(r)?))
            }
        }
    )*};
}

/// A field-less enum as its variant's index.
macro_rules! unit_enum {
    ($t:ident { $($v:ident),* $(,)? }) => {
        impl Wire for $t {
            fn put(&self, w: &mut Vec<u8>) {
                let all = [$($t::$v),*];
                let k = all.iter().position(|x| x == self).unwrap() as u8;
                k.put(w);
            }
            fn get(r: &mut Reader) -> Result<Self, ReadError> {
                let all = [$($t::$v),*];
                let k = r.tag(all.len() as u8 - 1)?;
                Ok(all[k as usize])
            }
        }
    };
}

newtype!(
    SimTime,
    SimDuration,
    SegmentId,
    JunctionId,
    RoadTypeId,
    BuildingId,
    LotShapeId,
    DestinationId,
    SeatGroupId,
    TripId,
    VehicleTypeId,
    RequestFlags
);
unit_enum!(SegmentEnd { A, B });
unit_enum!(Direction { AToB, BToA });
unit_enum!(Control {
    Signal,
    AllWayStop,
    Yield,
    Priority,
    Merge,
    Uncontrolled
});
unit_enum!(Light { Red, Green, Yellow });

record!(Vec3 { x, y, z });
record!(Curve { points });
// Section 26: the vectors' networks admit vehicles on every road type, and `vehicles` is not
// on the wire (the files stay as they were written).
impl Wire for RoadType {
    fn put(&self, w: &mut Vec<u8>) {
        self.id.put(w);
        self.lane_width_m.put(w);
        self.first_lane_offset_m.put(w);
        self.free_speed_m_s.put(w);
    }
    fn get(r: &mut Reader) -> Result<Self, ReadError> {
        Ok(RoadType {
            id: Wire::get(r)?,
            lane_width_m: Wire::get(r)?,
            first_lane_offset_m: Wire::get(r)?,
            free_speed_m_s: Wire::get(r)?,
            vehicles: true,
        })
    }
}
record!(LaneSpec {
    lane,
    start_param,
    stop_param
});
record!(Segment {
    id,
    junction_a,
    junction_b,
    curve,
    length_m,
    arc_length_at_param,
    road_type,
    lanes_a_to_b,
    lanes_b_to_a
});
record!(Leg {
    segment,
    end,
    heading_deg
});
record!(Approach {
    segment,
    end,
    control,
    signal_group
});
record!(SignalTimingHint { green_s, yellow_s });
record!(Turn {
    from_segment,
    from_direction,
    from_lane,
    to_segment,
    to_direction,
    to_lane,
    curve,
    length_m
});
record!(Junction {
    id,
    position,
    legs,
    approaches,
    signal,
    turns
});
record!(RoadPoint { segment, param });
record!(LotCurve {
    nodes,
    connector,
    curve,
    length_m
});
record!(LotConnector {
    entry_curve,
    entry_road,
    exit_curve,
    exit_road,
    serves_cars
});
record!(Lot {
    building,
    shape,
    nodes,
    curves,
    connectors
});
record!(CurbAccess {
    segment,
    direction,
    param
});
record!(Building { id, lot, curb });
record!(SeatGroup {
    id,
    building,
    curb,
    either_direction
});
// Section 26.4: the vectors' destinations admit every road type, and `road_types` is not on
// the wire (the files stay as they were written).
impl Wire for Destination {
    fn put(&self, w: &mut Vec<u8>) {
        self.id.put(w);
        self.seat_groups.put(w);
    }
    fn get(r: &mut Reader) -> Result<Self, ReadError> {
        Ok(Destination {
            id: Wire::get(r)?,
            seat_groups: Wire::get(r)?,
            road_types: Vec::new(),
        })
    }
}
record!(Network {
    road_types,
    segments,
    junctions,
    lots,
    buildings,
    seat_groups,
    destinations
});
record!(VehicleType {
    id,
    length_m,
    front_m,
    acceleration_m_s2,
    braking_m_s2,
    top_speed_m_s
});
record!(RoadLaneLength {
    segment,
    direction,
    lane,
    length_m
});
record!(TurnLength {
    junction,
    turn,
    length_m
});
record!(LaneLengths { roads, turns });
record!(BoxRef { junction, turn });
/// A stop: its segment, direction and offset. Format 2 has no road types: a stop read from it
/// admits every road type (`u64::MAX`, CONTRACT 23.32 (h)).
/// A stop carries its road types (CONTRACT 23.32 (h), (i)) in format 3; in format 2 and in a
/// format 3 file written before 0.87 ([`read_before_stop_types`]) it has none: every type.
/// E20: its reach in format 3 since 0.89; before ([`read_before_arrivals`]) the step's own.
/// CONTRACT 23.38: its `either_direction` since format 4; off before.
impl Wire for Stop {
    fn put(&self, w: &mut Vec<u8>) {
        self.segment.put(w);
        self.direction.put(w);
        self.offset_m.put(w);
        self.road_types.put(w);
        self.reach_before_m.put(w);
        self.either_direction.put(w);
    }
    fn get(r: &mut Reader) -> Result<Self, ReadError> {
        Ok(Stop {
            segment: Wire::get(r)?,
            direction: Wire::get(r)?,
            offset_m: Wire::get(r)?,
            road_types: if r.stop_types {
                Wire::get(r)?
            } else {
                u64::MAX
            },
            reach_before_m: if r.arrivals {
                Wire::get(r)?
            } else {
                crate::embedded::STOP_REACH_PRESENT
            },
            either_direction: if r.ver >= 4 { Wire::get(r)? } else { false },
        })
    }
}
record!(VehicleKey { slot, stamp });
record!(Handback {
    key,
    trip,
    place,
    speed_m_s,
    released
});
/// A report: CONTRACT 23.42 (b), its `key` since format 5; `{0, 0}` before.
impl Wire for Report {
    fn put(&self, w: &mut Vec<u8>) {
        self.key.put(w);
        self.trip.put(w);
        self.kind.put(w);
        self.place.put(w);
        self.speed_m_s.put(w);
        self.at.put(w);
    }
    fn get(r: &mut Reader) -> Result<Self, ReadError> {
        Ok(Report {
            key: if r.ver >= 5 {
                Wire::get(r)?
            } else {
                VehicleKey::default()
            },
            trip: Wire::get(r)?,
            kind: Wire::get(r)?,
            place: Wire::get(r)?,
            speed_m_s: Wire::get(r)?,
            at: Wire::get(r)?,
        })
    }
}
record!(Clock { now, carry });
record!(ApproachLight {
    junction,
    approach,
    light,
    timer_s
});
record!(RouteUpdate { trip, route });
record!(VehicleImport {
    key,
    trip,
    vehicle,
    place,
    speed_m_s,
    route,
    entering
});
record!(TakeOver { clock, vehicles });
/// A frame: format 2 has no `calls`, `signals_digest` or `routes_digest` (read as none, and
/// the digests of empty lists).
impl Wire for Frame {
    fn put(&self, w: &mut Vec<u8>) {
        self.take_over.put(w);
        self.lights.put(w);
        self.routes.put(w);
        self.arrivals_taken.put(w);
        self.puts.put(w);
        self.calls.put(w);
        self.advance_us.put(w);
        self.handback_digest.put(w);
        self.signals_digest.put(w);
        self.routes_digest.put(w);
    }
    fn get(r: &mut Reader) -> Result<Self, ReadError> {
        let take_over = Wire::get(r)?;
        let lights = Wire::get(r)?;
        let routes = Wire::get(r)?;
        let arrivals_taken = if r.arrivals {
            Wire::get(r)?
        } else {
            Vec::new()
        };
        let puts = Wire::get(r)?;
        let calls = if r.ver >= 3 {
            Wire::get(r)?
        } else {
            Vec::new()
        };
        let advance_us = Wire::get(r)?;
        let handback_digest = Wire::get(r)?;
        let (signals_digest, routes_digest) = if r.ver >= 3 {
            (Wire::get(r)?, Wire::get(r)?)
        } else {
            (signals_digest(&[]), routes_digest(&[]))
        };
        Ok(Frame {
            take_over,
            lights,
            routes,
            arrivals_taken,
            puts,
            calls,
            advance_us,
            handback_digest,
            signals_digest,
            routes_digest,
        })
    }
}

/// A check: format 2 has no `signals` and no `routes` (read as none).
impl Wire for Check {
    fn put(&self, w: &mut Vec<u8>) {
        self.after_frame.put(w);
        self.handback.put(w);
        self.reports.put(w);
        self.signals.put(w);
        self.routes.put(w);
    }
    fn get(r: &mut Reader) -> Result<Self, ReadError> {
        Ok(Check {
            after_frame: Wire::get(r)?,
            handback: Wire::get(r)?,
            reports: Wire::get(r)?,
            signals: if r.ver >= 3 {
                Wire::get(r)?
            } else {
                Vec::new()
            },
            routes: if r.ver >= 3 {
                Wire::get(r)?
            } else {
                Vec::new()
            },
        })
    }
}
record!(GroupState { light, timer_s });
record!(RouteHandback {
    key,
    trip,
    len,
    next
});
record!(SignalView {
    junction,
    groups,
    requests,
    box_hold
});

/// SignalCall: 0 `Request` (junction, group, flags), 1 `EndNow` (junction, group),
/// 2 `BoxHold` (junction, hold).
impl Wire for SignalCall {
    fn put(&self, w: &mut Vec<u8>) {
        match *self {
            SignalCall::Request {
                junction,
                group,
                flags,
            } => {
                0u8.put(w);
                junction.put(w);
                group.put(w);
                flags.put(w);
            }
            SignalCall::EndNow { junction, group } => {
                1u8.put(w);
                junction.put(w);
                group.put(w);
            }
            SignalCall::BoxHold { junction, hold } => {
                2u8.put(w);
                junction.put(w);
                hold.put(w);
            }
        }
    }
    fn get(r: &mut Reader) -> Result<Self, ReadError> {
        Ok(match r.tag(2)? {
            0 => SignalCall::Request {
                junction: Wire::get(r)?,
                group: Wire::get(r)?,
                flags: Wire::get(r)?,
            },
            1 => SignalCall::EndNow {
                junction: Wire::get(r)?,
                group: Wire::get(r)?,
            },
            _ => SignalCall::BoxHold {
                junction: Wire::get(r)?,
                hold: Wire::get(r)?,
            },
        })
    }
}
/// A vector: format 2 has no `own_signals` and no `own_routes` (read as none and 0: the
/// host's lights and routes); a format 3 file before E20 no `hold_arrivals` (0).
impl Wire for Vector {
    fn put(&self, w: &mut Vec<u8>) {
        self.name.put(w);
        self.about.put(w);
        self.tick_us.put(w);
        self.max_vehicles.put(w);
        self.seed.put(w);
        self.rules.put(w);
        self.core.put(w);
        self.network.put(w);
        self.lengths.put(w);
        self.own_signals.put(w);
        self.own_routes.put(w);
        self.hold_arrivals.put(w);
        self.frames.put(w);
        self.checks.put(w);
    }
    fn get(r: &mut Reader) -> Result<Self, ReadError> {
        Ok(Vector {
            name: Wire::get(r)?,
            about: Wire::get(r)?,
            tick_us: Wire::get(r)?,
            max_vehicles: Wire::get(r)?,
            seed: Wire::get(r)?,
            rules: Wire::get(r)?,
            core: Wire::get(r)?,
            network: Wire::get(r)?,
            lengths: Wire::get(r)?,
            own_signals: if r.ver >= 3 {
                Wire::get(r)?
            } else {
                Vec::new()
            },
            own_routes: if r.ver >= 3 { Wire::get(r)? } else { 0 },
            hold_arrivals: if r.arrivals { Wire::get(r)? } else { 0 },
            frames: Wire::get(r)?,
            checks: Wire::get(r)?,
        })
    }
}

/// A route: its `MAX_NEXT` next segments (unused ones `u32::MAX`), their count, its stop.
impl Wire for Route {
    fn put(&self, w: &mut Vec<u8>) {
        self.next.put(w);
        self.len.put(w);
        self.stop.put(w);
    }
    fn get(r: &mut Reader) -> Result<Self, ReadError> {
        let next = <[u32; MAX_NEXT]>::get(r)?;
        let at = r.at;
        let len = u8::get(r)?;
        if len as usize > MAX_NEXT {
            return Err(ReadError::Invalid(at));
        }
        Ok(Route {
            next,
            len,
            stop: Wire::get(r)?,
        })
    }
}

/// Place: 0 `Nowhere`; 1 `Road` (segment, direction, lane, offset); 2 `Box` (junction, turn,
/// offset); 3 `Lot` (lot, curve, leaving, offset); 4 `Crossing` (crossing, offset).
impl Wire for Place {
    fn put(&self, w: &mut Vec<u8>) {
        match *self {
            Place::Nowhere => 0u8.put(w),
            Place::Road {
                segment,
                direction,
                lane,
                offset_m,
            } => {
                1u8.put(w);
                segment.put(w);
                direction.put(w);
                lane.put(w);
                offset_m.put(w);
            }
            Place::Box {
                junction,
                turn,
                offset_m,
            } => {
                2u8.put(w);
                junction.put(w);
                turn.put(w);
                offset_m.put(w);
            }
            Place::Lot {
                lot,
                curve,
                leaving,
                offset_m,
            } => {
                3u8.put(w);
                lot.put(w);
                curve.put(w);
                leaving.put(w);
                offset_m.put(w);
            }
            Place::Crossing { crossing, offset_m } => {
                4u8.put(w);
                crossing.put(w);
                offset_m.put(w);
            }
        }
    }
    fn get(r: &mut Reader) -> Result<Self, ReadError> {
        Ok(match r.tag(4)? {
            0 => Place::Nowhere,
            1 => Place::Road {
                segment: Wire::get(r)?,
                direction: Wire::get(r)?,
                lane: Wire::get(r)?,
                offset_m: Wire::get(r)?,
            },
            2 => Place::Box {
                junction: Wire::get(r)?,
                turn: Wire::get(r)?,
                offset_m: Wire::get(r)?,
            },
            3 => Place::Lot {
                lot: Wire::get(r)?,
                curve: Wire::get(r)?,
                leaving: Wire::get(r)?,
                offset_m: Wire::get(r)?,
            },
            _ => Place::Crossing {
                crossing: Wire::get(r)?,
                offset_m: Wire::get(r)?,
            },
        })
    }
}

/// PlaceError: 0 `Unknown`, 1 `Duplicate`, 2 `OutsideFrame`, 3 `Failed` (23.43).
impl Wire for PlaceError {
    fn put(&self, w: &mut Vec<u8>) {
        let k: u8 = match self {
            PlaceError::Unknown => 0,
            PlaceError::Duplicate => 1,
            PlaceError::OutsideFrame => 2,
            PlaceError::Failed => 3,
        };
        k.put(w);
    }
    fn get(r: &mut Reader) -> Result<Self, ReadError> {
        Ok(match r.tag(3)? {
            0 => PlaceError::Unknown,
            1 => PlaceError::Duplicate,
            2 => PlaceError::OutsideFrame,
            _ => PlaceError::Failed,
        })
    }
}

/// ReportKind: 0 `ReachedStop`, 1 `RouteEnded`, 2 `RouteNotFromSegment`, 3 `NotPlaced`
/// (its `PlaceError`), 4 `CannotContinue`, 5 `RouteNotFromBoxExit` (format 3).
impl Wire for ReportKind {
    fn put(&self, w: &mut Vec<u8>) {
        match *self {
            ReportKind::ReachedStop => 0u8.put(w),
            ReportKind::RouteEnded => 1u8.put(w),
            ReportKind::RouteNotFromSegment => 2u8.put(w),
            ReportKind::NotPlaced(e) => {
                3u8.put(w);
                e.put(w);
            }
            ReportKind::CannotContinue => 4u8.put(w),
            ReportKind::RouteNotFromBoxExit => 5u8.put(w),
        }
    }
    fn get(r: &mut Reader) -> Result<Self, ReadError> {
        Ok(match r.tag(5)? {
            0 => ReportKind::ReachedStop,
            1 => ReportKind::RouteEnded,
            2 => ReportKind::RouteNotFromSegment,
            3 => ReportKind::NotPlaced(Wire::get(r)?),
            4 => ReportKind::CannotContinue,
            _ => ReportKind::RouteNotFromBoxExit,
        })
    }
}
