//! The loader of the test city (`data-v0.2/`) into the contract's types: milestone 2's entry.
//!
//! It reproduces the counts of `data-v0.2/README.md` and lists what in the dataset has no
//! place in the contract's types ([`UNMAPPED`]). Assumptions it has to make are marked
//! `ASSUMED` and repeated in [`report`].
//!
//! Per `CONTRACT.md` section 10: trips whose list was derived (inferred, or one id from a
//! first sighting) are loaded and flagged ([`Day::recorded`] is false for them); trips with
//! no list at all (never seen on a road) cannot be expressed and are left out and counted.
//! The vehicle type of a trip without one is drawn by the observed counts with a hashed
//! random number (trip row and day); a recorded type without shape or dynamics keeps its id
//! and takes the shape and dynamics of a type drawn the same way.

use crate::report::{Report, Table};
use crate::trips::{Input, Script};
use serde_json::Value;
use std::collections::{BTreeMap, HashMap, HashSet};
use std::io::Read;
use std::path::Path;
use traffic_contract as tc;

/// What in `data/` has no place in the contract's types (or only by an assumption).
pub const UNMAPPED: [(&str, &str); 22] = [
    ("trips: origin_kind (lot / curb / unknown)", "CONTRACT 22.3: TripSpec.start (curb: Kerb; lot with origin_lot_building: Lot; unknown or a lot without a building: Own, the place not given)"),
    ("trips: origin_lot_building", "CONTRACT 22.3: TripSpec.start = Lot(building), the own building's or another's"),
    ("trips: lists still empty (never on a road: 4.3 % / 3.6 % / 0.7 %)", "TripSpec needs 1 to 6 candidates; these trips are left out and counted"),
    ("trips: vehicle_type (empty on the baseline days; 55 poll-day types without shape)", "baseline days: drawn by the origin building's shares (vehicle_type_shares_by_origin.csv, data-v0.2) with a hashed random number, else by the observed counts (CONTRACT 10.2); a type without shape keeps its id with a drawn type's numbers (ASSUMED)"),
    ("vehicle types: min / mean / max of acceleration, braking, top speed", "VehicleType holds one value per trip; the loader uses the mean"),
    ("vehicle types: rear_m, shape_fixed, observed", "VehicleType holds length and front only"),
    ("road types: lanes_per_direction, segments", "redundant with the segments"),
    ("segments: polyline, lanes_per_direction", "derivable from the curve and the lane lists"),
    ("junctions: has_control_record", "implicit: a junction with approaches has a record"),
    ("signal groups: approach_segments by segment, not by segment end", "Approach.signal_group is per segment end; a segment with both ends at one junction would be ambiguous (none here)"),
    ("turns: polyline", "derivable from the curve"),
    ("lots: snap_radius_m, car_road_type, lot active flag", "no place; car_road_type becomes LotConnector.serves_cars"),
    ("lot curves: length_m_local (before the building's scale)", "LotCurve.length_m is the world length; the loader measures the placed curve"),
    ("lot connectors: meets_road distance_m and curve_end, connector road_type", "RoadPoint has segment and param only; distance (30 ends beyond the 320 m snap radius) is lost"),
    ("lot connectors: the direction of travel at the road point", "RoadPoint has no direction; entry and exit from one side of a two-way road is not said"),
    ("buildings: where a trip starts", "CONTRACT 0.10, 15.6: Building.curb is the road point of its lot's first car connector whose exit lies within the snap radius; else the nearest point of the nearest segment to the lot's nodes; else (no lot) its first row in destinations.csv. The direction is the side of the road the point it comes from lies on (ASSUMED: right of a_to_b is AToB; it agrees with the side of the building's own seat groups on the same segment for 480 of 484 buildings)"),
    ("buildings: trips_from_a / trips_from_b, seat_groups", "statistics"),
    ("destinations.csv: side and end", "CurbAccess has a direction; side 0 maps to AToB and side 1 to BToA (dataset v0.2 settles it so; param from junction a on both sides, which the core reads through each lane's start and stop params); segments.json stop_from_either_direction becomes SeatGroup.either_direction (CONTRACT 15.5)"),
    ("destinations.csv: seat_group number, rows that moved during the day", "SeatGroup ids are the loader's row numbers; one location per row"),
    ("seats: capacity, and its 332 changes on day a", "the contract has free seats only (set_free_seats); capacity has no place"),
    ("seats: free seats at 55 instants", "becomes the script's set_free_seats inputs; there is no initial free-seat count in Network (the host must call set_free_seats for every group before the first step)"),
    ("baseline/*.json", "the numbers to beat: report only"),
];

#[derive(Debug, Default)]
pub struct Counts {
    pub road_types: usize,
    pub segments: usize,
    pub junctions: usize,
    pub controlled: usize,
    pub signalled: usize,
    pub approaches_by_control: BTreeMap<String, usize>,
    pub turns: usize,
    pub buildings: usize,
    pub lot_buildings: usize,
    pub lot_shapes: usize,
    pub lot_curves: usize,
    pub lot_connectors: usize,
    pub connector_ends_far: usize,
    pub buildings_with_lot_no_geometry: usize,
    pub destination_ids: usize,
    pub ids_without_seats: usize,
    pub seat_rows: usize,
    pub vehicle_types: usize,
    pub vehicle_types_observed: usize,
    pub days: Vec<DayCounts>,
}

#[derive(Debug, Default, Clone)]
pub struct DayCounts {
    pub name: String,
    pub rows: usize,
    /// Lists still empty: left out.
    pub empty: usize,
    pub inferred: usize,
    pub single_from_sighting: usize,
    pub from_sighting_list: usize,
    /// With a candidate that has no seats; with no candidate that has seats.
    pub any_seatless: usize,
    pub all_seatless: usize,
    pub too_many: usize,
    /// Vehicle type: recorded with its numbers, recorded without (numbers drawn), drawn.
    pub type_recorded: usize,
    pub type_without_numbers: usize,
    pub type_drawn: usize,
    /// Of the drawn: by the origin building's shares (data-v0.2).
    pub type_by_origin: usize,
    pub no_origin: usize,
    pub loaded: usize,
    pub recorded_lists: usize,
    /// CONTRACT 22.3: start places given by the day (`origin_kind`, `origin_lot_building`):
    /// at the kerb, from the own lot, from another building's lot, not given.
    pub start_kerb: usize,
    pub start_own_lot: usize,
    pub start_other_lot: usize,
    pub start_not_given: usize,
    /// With [`LoadOpts::start_at_sighting`]: trips never seen on a road, left out.
    pub no_sighting: usize,
}

/// One day of trips.
pub struct Day {
    pub name: String,
    pub script: Script,
    /// Per loaded trip (its trip id): its row in the day's file.
    pub row: Vec<u32>,
    /// Per loaded trip: its list is the one recorded at its creation (`CONTRACT.md` 10.1).
    pub recorded: Vec<bool>,
    /// Per loaded trip: the dataset's `origin_kind` was `unknown` (never seen on a road).
    pub never_seen: Vec<bool>,
    /// The day's window, simulated seconds.
    pub window_s: (f64, f64),
    /// The day whose seats it uses (the poll days have none of their own).
    pub seats_from: String,
    /// The numbers to beat (`baseline/<day>.json`), if any.
    pub baseline: Option<Value>,
    /// Per loaded trip: `first_candidate_on_origin_segment` is 1 (data-v0.2): the baseline's
    /// numbers "without first candidate on origin segment" leave these trips out.
    pub same_segment: Vec<bool>,
}

/// Choices for sensitivity runs; the default is the loader's assumptions.
#[derive(Clone, Copy, Debug, Default)]
pub struct LoadOpts {
    /// Read `side` 0 as the kerb of `b_to_a` instead of `a_to_b`.
    pub flip_side: bool,
    /// Drop the 9 seatless ids from candidate lists (a list left empty keeps them).
    pub drop_seatless: bool,
    /// Mixed into the hash that draws vehicle types (0: the default draw).
    pub type_seed: u64,
    /// Draw a baseline day's types by the observed counts of `vehicle_types.csv` (the
    /// milestone 2a way), not by the origin building's shares (data-v0.2, the default).
    pub type_by_counts: bool,
    /// Start a trip at its origin building's first seat group, the stand-in before
    /// CONTRACT 0.10 (15.6); off: at its lot's connector.
    pub start_at_seat_group: bool,
    /// Reach every seat group from its own side only, the stand-in before CONTRACT 0.10
    /// (15.5); off: from either direction where `segments.json` allows.
    pub one_side_only: bool,
    /// Read days c and d of data-v0.5 ([`DAYS_C_D`]) instead of [`DAYS`], with their own
    /// seat-group table, `destinations/destinations_c_d.csv` (the set of seat groups differs
    /// a little from days a and b, data-v0.5/README.md "Days c and d").
    pub days_c_d: bool,
    /// Read day e of data-v0.7 ([`DAY_E`]) with its own seat-group table,
    /// `destinations/destinations_e.csv` (data-v0.7/README.md "Day e").
    pub day_e: bool,
    /// Start each trip at `first_sighting_s` (day e only has it) instead of `created_s`;
    /// a trip without one is left out and counted ([`DayCounts::no_sighting`]).
    pub start_at_sighting: bool,
}

/// The days the loader reads.
pub const DAYS: [&str; 3] = ["baseline_a", "baseline_b", "poll_a"];
/// The days the loader reads with [`LoadOpts::days_c_d`] (data-v0.5).
pub const DAYS_C_D: [&str; 2] = ["baseline_c", "baseline_d"];
/// The day the loader reads with [`LoadOpts::day_e`] (data-v0.7).
pub const DAY_E: [&str; 1] = ["baseline_e"];

pub struct Dataset {
    pub network: tc::Network,
    pub vehicle_types: Vec<(tc::VehicleType, u32)>,
    /// The trips as scripts (created_s as `at`; free seats at their instants).
    pub days: Vec<Day>,
    pub counts: Counts,
    pub notes: Vec<String>,
}

type Res<T> = Result<T, String>;

fn read_text(p: &Path) -> Res<String> {
    let bytes = std::fs::read(p).map_err(|e| format!("{}: {e}", p.display()))?;
    if p.extension().is_some_and(|x| x == "gz") {
        let mut s = String::new();
        flate2::read::GzDecoder::new(&bytes[..])
            .read_to_string(&mut s)
            .map_err(|e| format!("{}: {e}", p.display()))?;
        Ok(s)
    } else {
        String::from_utf8(bytes).map_err(|e| format!("{}: {e}", p.display()))
    }
}

fn json(p: &Path) -> Res<Value> {
    serde_json::from_str(&read_text(p)?).map_err(|e| format!("{}: {e}", p.display()))
}

/// A minimal CSV reader (the dataset's CSVs have no quoted fields).
fn csv(p: &Path) -> Res<Vec<HashMap<String, String>>> {
    let text = read_text(p)?;
    let mut lines = text.lines();
    let header: Vec<String> = lines
        .next()
        .ok_or("empty csv")?
        .split(',')
        .map(|s| s.trim().to_string())
        .collect();
    Ok(lines
        .filter(|l| !l.is_empty())
        .map(|l| {
            header
                .iter()
                .cloned()
                .zip(l.split(',').map(|s| s.trim().to_string()))
                .collect()
        })
        .collect())
}

fn f32v(v: &Value) -> f32 {
    v.as_f64().unwrap_or(f64::NAN) as f32
}
fn u32v(v: &Value) -> u32 {
    v.as_u64().unwrap_or(u64::MAX) as u32
}
fn num(r: &HashMap<String, String>, k: &str) -> f64 {
    r.get(k).and_then(|s| s.parse().ok()).unwrap_or(f64::NAN)
}
fn int(r: &HashMap<String, String>, k: &str) -> u32 {
    r.get(k).and_then(|s| s.parse().ok()).unwrap_or(u32::MAX)
}
fn v3(v: &Value) -> tc::Vec3 {
    tc::Vec3 {
        x: f32v(&v[0]),
        y: f32v(&v[1]),
        z: f32v(&v[2]),
    }
}
/// The direction whose right-hand side holds `p`, seen from the segment's centre line at
/// `param` (right of a_to_b: `AToB`, as side 0 of a seat group; see the note on starts).
fn side_of(c: &tc::Curve, param: f32, p: [f32; 2], flip: bool) -> tc::Direction {
    let q = crate::tcgeom::bez(c, param);
    let t = crate::tcgeom::bez_tangent(c, param);
    let cross = t[0] * (p[1] - q[1]) - t[1] * (p[0] - q[0]);
    if (cross < 0.0) != flip {
        tc::Direction::AToB
    } else {
        tc::Direction::BToA
    }
}

/// The point of the nearest segment to `p` (centre lines sampled at 1/64 of the param).
fn nearest_road_point(segments: &[tc::Segment], p: [f32; 2]) -> Option<tc::RoadPoint> {
    let mut best: Option<(f32, tc::RoadPoint)> = None;
    for s in segments {
        for i in 0..=64 {
            let t = i as f32 / 64.0;
            let q = crate::tcgeom::bez(&s.curve, t);
            let d = (q[0] - p[0]).powi(2) + (q[1] - p[1]).powi(2);
            if best.is_none_or(|b| d < b.0) {
                best = Some((
                    d,
                    tc::RoadPoint {
                        segment: s.id,
                        param: t,
                    },
                ));
            }
        }
    }
    best.map(|b| b.1)
}

fn curve(v: &Value) -> tc::Curve {
    tc::Curve {
        points: [v3(&v[0]), v3(&v[1]), v3(&v[2]), v3(&v[3])],
    }
}
fn direction(s: &str) -> tc::Direction {
    if s == "b_to_a" {
        tc::Direction::BToA
    } else {
        tc::Direction::AToB
    }
}
fn end(s: &str) -> tc::SegmentEnd {
    if s == "b" {
        tc::SegmentEnd::B
    } else {
        tc::SegmentEnd::A
    }
}
fn control(s: &str) -> tc::Control {
    match s {
        "signal" => tc::Control::Signal,
        "yield" => tc::Control::Yield,
        "priority" => tc::Control::Priority,
        "all_way_stop" => tc::Control::AllWayStop,
        "merge" => tc::Control::Merge,
        _ => tc::Control::Uncontrolled,
    }
}

fn curve_length(c: &tc::Curve) -> f32 {
    crate::tcgeom::CurveTable::new(c).length()
}

fn opt(r: &HashMap<String, String>, k: &str) -> Option<f64> {
    r.get(k).and_then(|s| s.parse().ok())
}

pub fn load(dir: &Path) -> Res<Dataset> {
    load_with(dir, &LoadOpts::default())
}

/// A dataset file. data-v0.6 and data-v0.7 hold only the files new or changed since the
/// version before (their READMEs): a folder without `network/turns.json` is such an overlay,
/// and a file it does not hold is read from the sibling `data-v0.6`, else `data-v0.5`.
pub fn file(dir: &Path, rel: impl AsRef<Path>) -> std::path::PathBuf {
    let p = dir.join(&rel);
    if p.exists() || dir.join("network/turns.json").exists() {
        return p;
    }
    for base in ["data-v0.6", "data-v0.5"] {
        if let Some(b) = dir.parent().map(|u| u.join(base)) {
            if b.join(&rel).exists() {
                return b.join(rel);
            }
        }
    }
    p
}

/// CONTRACT 26.2: until the dataset marks the road types vehicles may use, the bench closes
/// every road type none of whose segments was entered by a recorded vehicle on the days with
/// flows (`flows/segment_hour_*.csv`). Returns the road type ids closed (ascending).
pub fn close_unused_road_types(dir: &Path, net: &mut tc::Network) -> Res<Vec<u32>> {
    let mut used: HashMap<u32, u64> = HashMap::new();
    let mut files = 0;
    for day in ["c", "d"] {
        let p = file(dir, format!("flows/segment_hour_{day}.csv"));
        if !p.exists() {
            continue;
        }
        files += 1;
        let text = std::fs::read_to_string(&p).map_err(|e| format!("{}: {e}", p.display()))?;
        let mut lines = text.lines();
        let head: Vec<&str> = lines.next().unwrap_or("").split(',').collect();
        let col = |name: &str| head.iter().position(|&h| h == name);
        let (Some(cs), Some(ce)) = (col("segment"), col("entered")) else {
            return Err(format!("{}: no segment or entered column", p.display()));
        };
        for l in lines {
            let f: Vec<&str> = l.split(',').collect();
            if let (Some(s), Some(e)) = (f.get(cs), f.get(ce)) {
                *used.entry(s.parse().unwrap_or(u32::MAX)).or_default() +=
                    e.parse::<u64>().unwrap_or(0);
            }
        }
    }
    if files == 0 {
        return Err(format!("{}: no flows/segment_hour_*.csv", dir.display()));
    }
    let mut closed = Vec::new();
    for rt in &mut net.road_types {
        let mut segs = net
            .segments
            .iter()
            .filter(|s| s.road_type == rt.id)
            .peekable();
        if segs.peek().is_some() && segs.all(|s| used.get(&s.id.0).copied().unwrap_or(0) == 0) {
            rt.vehicles = false;
            closed.push(rt.id.0);
        }
    }
    closed.sort_unstable();
    Ok(closed)
}

pub fn load_with(dir: &Path, opts: &LoadOpts) -> Res<Dataset> {
    if !dir.is_dir() {
        return Err(format!("{}: no such dataset folder", dir.display()));
    }
    let mut counts = Counts::default();
    let mut notes = Vec::new();

    // Road types.
    let road_types: Vec<tc::RoadType> = csv(&file(dir, "network/road_types.csv"))?
        .iter()
        .map(|r| tc::RoadType {
            id: tc::RoadTypeId(int(r, "road_type")),
            lane_width_m: num(r, "lane_width_m") as f32,
            first_lane_offset_m: num(r, "first_lane_offset_m") as f32,
            free_speed_m_s: r.get("free_speed_m_s").and_then(|s| s.parse().ok()),
            // CONTRACT 26.4: data-v0.6's mark (1 or 0); before it, every type (26.2:
            // `close_unused_road_types` closes the unused ones).
            vehicles: r.get("vehicles").is_none_or(|v| v.trim() != "0"),
        })
        .collect();
    counts.road_types = road_types.len();

    // Segments.
    let segs = json(&file(dir, "network/segments.json"))?;
    let lanes = |v: &Value| -> Vec<tc::LaneSpec> {
        v.as_array()
            .map(|a| {
                a.iter()
                    .map(|l| tc::LaneSpec {
                        lane: u32v(&l["lane"]) as u8,
                        start_param: f32v(&l["start_param"]),
                        stop_param: f32v(&l["stop_param"]),
                    })
                    .collect()
            })
            .unwrap_or_default()
    };
    // CONTRACT 15.5: the segments where a seat group may be reached from either direction.
    let either_segs: HashSet<u32> = segs["segments"]
        .as_array()
        .into_iter()
        .flatten()
        .filter(|s| s["stop_from_either_direction"].as_bool() == Some(true))
        .map(|s| u32v(&s["id"]))
        .collect();
    let segments: Vec<tc::Segment> = segs["segments"]
        .as_array()
        .ok_or("segments")?
        .iter()
        .map(|s| {
            let mut arc = [0f32; 11];
            for (i, p) in s["arc_length_at_param"]
                .as_array()
                .into_iter()
                .flatten()
                .enumerate()
                .take(10)
            {
                arc[i + 1] = f32v(&p[1]);
            }
            tc::Segment {
                id: tc::SegmentId(u32v(&s["id"])),
                junction_a: tc::JunctionId(u32v(&s["junction_a"])),
                junction_b: tc::JunctionId(u32v(&s["junction_b"])),
                curve: curve(&s["bezier"]),
                length_m: f32v(&s["length_m"]),
                arc_length_at_param: arc,
                road_type: tc::RoadTypeId(u32v(&s["road_type"])),
                lanes_a_to_b: lanes(&s["lanes_a_to_b"]),
                lanes_b_to_a: lanes(&s["lanes_b_to_a"]),
            }
        })
        .collect();
    counts.segments = segments.len();

    // Turns, grouped by junction.
    let turns_v = json(&file(dir, "network/turns.json"))?;
    let mut turns_of: HashMap<u32, Vec<tc::Turn>> = HashMap::new();
    for t in turns_v["turns"].as_array().ok_or("turns")? {
        counts.turns += 1;
        turns_of
            .entry(u32v(&t["junction"]))
            .or_default()
            .push(tc::Turn {
                from_segment: tc::SegmentId(u32v(&t["from_segment"])),
                from_direction: direction(t["from_direction"].as_str().unwrap_or("")),
                from_lane: u32v(&t["from_lane"]) as u8,
                to_segment: tc::SegmentId(u32v(&t["to_segment"])),
                to_direction: direction(t["to_direction"].as_str().unwrap_or("")),
                to_lane: u32v(&t["to_lane"]) as u8,
                curve: curve(&t["bezier"]),
                length_m: f32v(&t["length_m"]),
            });
    }

    // Junctions.
    let junc_v = json(&file(dir, "network/junctions.json"))?;
    let mut junctions = Vec::new();
    for j in junc_v["junctions"].as_array().ok_or("junctions")? {
        let id = u32v(&j["id"]);
        if j["has_control_record"].as_bool() == Some(true) {
            counts.controlled += 1;
        }
        let groups: Vec<&Value> = j["signal_groups"]
            .as_array()
            .map(|a| a.iter().collect())
            .unwrap_or_default();
        let approaches = j["approaches"]
            .as_array()
            .into_iter()
            .flatten()
            .map(|a| {
                let ctl = a["control"].as_str().unwrap_or("");
                *counts
                    .approaches_by_control
                    .entry(ctl.to_string())
                    .or_default() += 1;
                let seg = u32v(&a["segment"]);
                let group = groups.iter().position(|g| {
                    g["approach_segments"]
                        .as_array()
                        .is_some_and(|s| s.iter().any(|x| u32v(x) == seg))
                });
                tc::Approach {
                    segment: tc::SegmentId(seg),
                    end: end(a["end"].as_str().unwrap_or("")),
                    control: control(ctl),
                    signal_group: group.map(|g| g as u8),
                }
            })
            .collect();
        let signal = (groups.len() == 2).then(|| {
            [0, 1].map(|g| tc::SignalTimingHint {
                green_s: groups[g]["green_s"].as_f64().map(|x| x as f32),
                yellow_s: groups[g]["yellow_s"].as_f64().map(|x| x as f32),
            })
        });
        if !groups.is_empty() && groups.len() != 2 {
            notes.push(format!(
                "junction {id}: {} signal groups (the contract has two)",
                groups.len()
            ));
        }
        counts.signalled += signal.is_some() as usize;
        junctions.push(tc::Junction {
            id: tc::JunctionId(id),
            position: v3(&j["position"]),
            legs: j["legs"]
                .as_array()
                .into_iter()
                .flatten()
                .map(|l| tc::Leg {
                    segment: tc::SegmentId(u32v(&l["segment"])),
                    end: end(l["end"].as_str().unwrap_or("")),
                    heading_deg: f32v(&l["heading_deg"]),
                })
                .collect(),
            approaches,
            signal,
            turns: turns_of.remove(&id).unwrap_or_default(),
        });
    }
    counts.junctions = junctions.len();

    // Lots.
    let lots_v = json(&file(dir, "lots/lots.json"))?;
    let car_road_type = u32v(&lots_v["car_road_type"]);
    let snap_m = lots_v["snap_radius_m"].as_f64().unwrap_or(f64::NAN);
    if snap_m != 320.0 {
        notes.push(format!(
            "lots.json: snap_radius_m is {snap_m} (CONTRACT 10.4 says 320)"
        ));
    }
    let mut lots = Vec::new();
    let mut lot_of_building: HashMap<u32, u32> = HashMap::new();
    let mut shapes = HashSet::new();
    // CONTRACT 0.10, 15.6: where a trip starts, per building: (segment, param, the world
    // point it comes from, for the side).
    let mut first_exit: HashMap<u32, (tc::RoadPoint, [f32; 2])> = HashMap::new();
    let mut lot_centre: HashMap<u32, [f32; 2]> = HashMap::new();
    for b in lots_v["buildings"].as_array().ok_or("lots")? {
        let building = u32v(&b["building"]);
        shapes.insert(u32v(&b["lot_shape"]));
        let road_point = |m: &Value| tc::RoadPoint {
            segment: tc::SegmentId(u32v(&m["segment"])),
            param: f32v(&m["param"]),
        };
        let mut connectors = Vec::new();
        for c in b["connectors"].as_array().into_iter().flatten() {
            counts.lot_connectors += 1;
            for k in ["entry_meets_road", "exit_meets_road"] {
                if c[k]["distance_m"].as_f64().unwrap_or(f64::INFINITY) > snap_m {
                    counts.connector_ends_far += 1;
                }
            }
            let serves_cars = u32v(&c["road_type"]) == car_road_type;
            let exit_d = c["exit_meets_road"]["distance_m"]
                .as_f64()
                .unwrap_or(f64::INFINITY);
            if serves_cars && exit_d <= snap_m {
                let m = &c["exit_meets_road"];
                let end = b["curves"]
                    .as_array()
                    .into_iter()
                    .flatten()
                    .find(|cv| cv["curve"] == m["curve"])
                    .map(|cv| {
                        let k = if u32v(&m["curve_end"]) == 0 { 0 } else { 3 };
                        [f32v(&cv["bezier"][k][0]), f32v(&cv["bezier"][k][1])]
                    });
                if let Some(end) = end {
                    first_exit
                        .entry(building)
                        .or_insert_with(|| (road_point(m), end));
                }
            }
            connectors.push(tc::LotConnector {
                entry_curve: u32v(&c["entry_curve"]) as u16,
                entry_road: road_point(&c["entry_meets_road"]),
                exit_curve: u32v(&c["exit_curve"]) as u16,
                exit_road: road_point(&c["exit_meets_road"]),
                serves_cars,
            });
        }
        let curves: Vec<tc::LotCurve> = b["curves"]
            .as_array()
            .into_iter()
            .flatten()
            .map(|c| {
                let cv = curve(&c["bezier"]);
                tc::LotCurve {
                    nodes: [u32v(&c["nodes"][0]) as u16, u32v(&c["nodes"][1]) as u16],
                    connector: u32v(&c["connector"]) as u16,
                    length_m: curve_length(&cv),
                    curve: cv,
                }
            })
            .collect();
        counts.lot_curves += curves.len();
        let nodes: Vec<[f32; 2]> = b["nodes"]
            .as_array()
            .into_iter()
            .flatten()
            .map(|n| [f32v(&n[0]), f32v(&n[1])])
            .collect();
        if !nodes.is_empty() {
            let k = nodes.len() as f32;
            lot_centre.insert(
                building,
                [
                    nodes.iter().map(|n| n[0]).sum::<f32>() / k,
                    nodes.iter().map(|n| n[1]).sum::<f32>() / k,
                ],
            );
        }
        lot_of_building.insert(building, lots.len() as u32);
        lots.push(tc::Lot {
            building: tc::BuildingId(building),
            shape: tc::LotShapeId(u32v(&b["lot_shape"])),
            nodes: b["nodes"]
                .as_array()
                .into_iter()
                .flatten()
                .map(v3)
                .collect(),
            curves,
            connectors,
        });
    }
    counts.lot_buildings = lots.len();
    counts.lot_shapes = shapes.len();

    // Seat groups and destinations.
    let dest_rows = csv(&file(
        dir,
        if opts.day_e {
            "destinations/destinations_e.csv"
        } else if opts.days_c_d {
            "destinations/destinations_c_d.csv"
        } else {
            "destinations/destinations.csv"
        },
    ))?;
    counts.seat_rows = dest_rows.len();
    let mut seat_groups = Vec::new();
    let mut row_of: HashMap<(u32, u32, u32), u32> = HashMap::new();
    let mut groups_of_dest: BTreeMap<u32, Vec<u32>> = BTreeMap::new();
    let mut first_curb: HashMap<u32, tc::CurbAccess> = HashMap::new();
    for (i, r) in dest_rows.iter().enumerate() {
        let (d, b, g) = (
            int(r, "destination_id"),
            int(r, "building"),
            int(r, "seat_group"),
        );
        // data-v0.2: side 0 is the kerb of a_to_b, side 1 the kerb of b_to_a.
        let curb = tc::CurbAccess {
            segment: tc::SegmentId(int(r, "segment")),
            direction: if (int(r, "side") == 1) != opts.flip_side {
                tc::Direction::BToA
            } else {
                tc::Direction::AToB
            },
            param: num(r, "param") as f32,
        };
        first_curb.entry(b).or_insert(curb);
        row_of.insert((d, b, g), i as u32);
        groups_of_dest.entry(d).or_default().push(i as u32);
        seat_groups.push(tc::SeatGroup {
            id: tc::SeatGroupId(i as u32),
            building: tc::BuildingId(b),
            curb,
            either_direction: !opts.one_side_only && either_segs.contains(&curb.segment.0),
        });
    }
    let ids = csv(&file(dir, "destinations/destination_ids.csv"))?;
    counts.destination_ids = ids.len();
    counts.ids_without_seats = ids.iter().filter(|r| int(r, "seat_groups") == 0).count();
    let no_seat_ids: HashSet<u32> = ids
        .iter()
        .filter(|r| int(r, "seat_groups") == 0)
        .map(|r| int(r, "destination_id"))
        .collect();
    // CONTRACT 26.4 (data-v0.6): per destination id, the road types its vehicles may use.
    let mut road_types_of: HashMap<u32, Vec<tc::RoadTypeId>> = HashMap::new();
    let rt_path = file(dir, "destinations/destination_road_types.csv");
    if rt_path.exists() {
        for r in csv(&rt_path)? {
            road_types_of.insert(
                int(&r, "destination_id"),
                r.get("road_types_admitted")
                    .map(|v| {
                        v.split_whitespace()
                            .filter_map(|x| x.parse().ok())
                            .map(tc::RoadTypeId)
                            .collect()
                    })
                    .unwrap_or_default(),
            );
        }
        notes.push(format!(
            "{}: road types per destination id, {} ids",
            rt_path.display(),
            road_types_of.len()
        ));
    }
    let destinations: Vec<tc::Destination> = ids
        .iter()
        .map(|r| {
            let d = int(r, "destination_id");
            tc::Destination {
                id: tc::DestinationId(d),
                seat_groups: groups_of_dest.get(&d).cloned().unwrap_or_default(),
                road_types: road_types_of.get(&d).cloned().unwrap_or_default(),
            }
        })
        .collect();

    // Buildings.
    let brows = csv(&file(dir, "buildings.csv"))?;
    counts.buildings = brows.len();
    counts.buildings_with_lot_no_geometry = brows
        .iter()
        .filter(|r| int(r, "has_lot") == 1 && int(r, "lot_geometry") != 1)
        .count();
    let buildings: Vec<tc::Building> = brows
        .iter()
        .map(|r| {
            let id = int(r, "building");
            // CONTRACT 0.10, 15.6: the road point of a connector of the building's lot; else
            // the nearest point of the nearest segment to the lot; else (no lot) the
            // building's first seat group.
            let start = first_exit.get(&id).copied().or_else(|| {
                lot_centre
                    .get(&id)
                    .and_then(|&c| nearest_road_point(&segments, c).map(|p| (p, c)))
            });
            let start = start.filter(|_| !opts.start_at_seat_group);
            let curb = match start {
                Some((p, from)) => {
                    segments
                        .iter()
                        .find(|s| s.id == p.segment)
                        .map(|s| tc::CurbAccess {
                            segment: p.segment,
                            direction: side_of(&s.curve, p.param, from, opts.flip_side),
                            param: p.param,
                        })
                }
                None => first_curb.get(&id).copied(),
            };
            tc::Building {
                id: tc::BuildingId(id),
                lot: lot_of_building.get(&id).copied(),
                curb,
            }
        })
        .collect();

    // Vehicle types.
    let vt = csv(&file(dir, "vehicles/vehicle_types.csv"))?;
    counts.vehicle_types = vt.len();
    // A type without shape or dynamics (seen only as a poll-day trip's type) has observed 0.
    let vehicle_types: Vec<(tc::VehicleType, u32)> = vt
        .iter()
        .map(|r| {
            let known = opt(r, "length_m").is_some();
            (
                tc::VehicleType {
                    id: tc::VehicleTypeId(int(r, "vehicle_type")),
                    length_m: opt(r, "length_m").unwrap_or(0.0) as f32,
                    front_m: opt(r, "front_m").unwrap_or(0.0) as f32,
                    acceleration_m_s2: opt(r, "accel_mean_m_s2").unwrap_or(0.0) as f32,
                    braking_m_s2: opt(r, "braking_mean_m_s2").unwrap_or(0.0) as f32,
                    top_speed_m_s: opt(r, "top_speed_mean_m_s").unwrap_or(0.0) as f32,
                },
                if known { int(r, "observed") } else { 0 },
            )
        })
        .collect();
    counts.vehicle_types_observed = vehicle_types.iter().filter(|v| v.1 > 0).count();

    let network = tc::Network {
        road_types,
        segments,
        junctions,
        lots,
        buildings,
        seat_groups,
        destinations,
    };

    // Days.
    let total_obs: u64 = vehicle_types.iter().map(|v| v.1 as u64).sum();
    let draw = |day: &str, row: u32| -> tc::VehicleType {
        // CONTRACT 10.2: by the observed counts, with a hashed random number.
        let h = day.bytes().fold(0xDA7A_u64 ^ opts.type_seed, |h, b| {
            crate::rng::mix64(h ^ b as u64)
        });
        let mut k = crate::rng::mix64(h ^ ((row as u64) << 8)) % total_obs.max(1);
        for (t, n) in &vehicle_types {
            if k < *n as u64 {
                return *t;
            }
            k -= *n as u64;
        }
        tc::VehicleType::default()
    };
    let type_of: HashMap<u32, (tc::VehicleType, bool)> = vehicle_types
        .iter()
        .map(|(t, n)| (t.id.0, (*t, *n > 0)))
        .collect();
    // data-v0.2: the poll days' types per origin building, for the baseline days' draw.
    let mut shares: HashMap<u32, Vec<(u32, u64)>> = HashMap::new();
    let shares_path = file(dir, "vehicles/vehicle_type_shares_by_origin.csv");
    if shares_path.exists() {
        for r in csv(&shares_path)? {
            shares
                .entry(int(&r, "origin_building"))
                .or_default()
                .push((int(&r, "vehicle_type"), int(&r, "trips") as u64));
        }
    }
    // A type by the origin's shares (hashed), with numbers: its own, or drawn by the
    // observed counts when the type has none (ASSUMED, as for the poll days).
    let draw_by_origin = |day: &str, row: u32, origin: u32| -> Option<(tc::VehicleType, bool)> {
        let list = shares.get(&origin)?;
        let total: u64 = list.iter().map(|x| x.1).sum();
        let h = day.bytes().fold(0x5_4A7E_u64 ^ opts.type_seed, |h, b| {
            crate::rng::mix64(h ^ b as u64)
        });
        let mut k = crate::rng::mix64(h ^ ((row as u64) << 8)) % total.max(1);
        for &(t, n) in list {
            if k < n {
                return Some(match type_of.get(&t) {
                    Some(&(ty, true)) => (ty, true),
                    _ => (
                        tc::VehicleType {
                            id: tc::VehicleTypeId(t),
                            ..draw(day, row)
                        },
                        false,
                    ),
                });
            }
            k -= n;
        }
        None
    };
    let seatless_ids: HashSet<u32> = no_seat_ids.clone();
    let has_curb: HashSet<u32> = network
        .buildings
        .iter()
        .filter(|b| b.curb.is_some())
        .map(|b| b.id.0)
        .collect();
    let mut days = Vec::new();
    let day_names: &[&str] = if opts.day_e {
        &DAY_E
    } else if opts.days_c_d {
        &DAYS_C_D
    } else {
        &DAYS
    };
    for &day in day_names {
        let path = file(dir, format!("trips/{day}.csv.gz"));
        if !path.exists() {
            notes.push(format!("{}: missing, day skipped", path.display()));
            continue;
        }
        let rows = csv(&path)?;
        let mut dc = DayCounts {
            name: day.to_string(),
            rows: rows.len(),
            ..Default::default()
        };
        let mut trips = Vec::new();
        let mut created_at = Vec::new();
        let mut inputs = Vec::new();
        let (mut row_of_trip, mut recorded, mut never_seen) = (Vec::new(), Vec::new(), Vec::new());
        let mut same_segment = Vec::new();
        for (ri, r) in rows.iter().enumerate() {
            let sighting = r
                .get("first_sighting_s")
                .and_then(|x| x.parse::<f64>().ok());
            if opts.start_at_sighting && sighting.is_none() {
                dc.no_sighting += 1;
                continue;
            }
            let flags = r.get("flags").map_or("", |s| s.as_str());
            let mut cands: Vec<u32> = r
                .get("candidate_destination_ids")
                .map(|s| {
                    s.split_whitespace()
                        .filter_map(|x| x.parse().ok())
                        .collect()
                })
                .unwrap_or_default();
            if cands.is_empty() {
                dc.empty += 1;
                continue;
            }
            dc.inferred += flags.contains("candidates_inferred_list") as usize;
            dc.single_from_sighting +=
                flags.contains("candidates_single_from_first_sighting") as usize;
            dc.from_sighting_list += flags.contains("candidates_from_first_sighting_list") as usize;
            let rec = !(flags.contains("candidates_inferred_list")
                || flags.contains("candidates_single_from_first_sighting")
                || flags.contains("candidates_from_first_sighting_list"));
            dc.any_seatless += cands.iter().any(|c| seatless_ids.contains(c)) as usize;
            dc.all_seatless += cands.iter().all(|c| seatless_ids.contains(c)) as usize;
            if opts.drop_seatless && cands.iter().any(|c| !seatless_ids.contains(c)) {
                cands.retain(|c| !seatless_ids.contains(c));
            }
            if cands.len() > tc::MAX_CANDIDATES {
                dc.too_many += 1;
            }
            let origin = int(r, "origin_building");
            if !has_curb.contains(&origin) {
                dc.no_origin += 1;
            }
            let vehicle = match r
                .get("vehicle_type")
                .and_then(|s| s.parse::<u32>().ok())
                .and_then(|id| type_of.get(&id))
            {
                Some(&(t, true)) => {
                    dc.type_recorded += 1;
                    t
                }
                Some(&(t, false)) => {
                    dc.type_without_numbers += 1;
                    tc::VehicleType {
                        id: t.id,
                        ..draw(day, ri as u32)
                    }
                }
                None => {
                    dc.type_drawn += 1;
                    match (!opts.type_by_counts)
                        .then(|| draw_by_origin(day, ri as u32, origin))
                        .flatten()
                    {
                        Some((t, _)) => {
                            dc.type_by_origin += 1;
                            t
                        }
                        None => draw(day, ri as u32),
                    }
                }
            };
            let mut candidates = [tc::DestinationId(0); tc::MAX_CANDIDATES];
            for (c, &d) in candidates.iter_mut().zip(&cands) {
                *c = tc::DestinationId(d);
            }
            // CONTRACT 22.3: the start place where the day records it: `origin_kind` (`curb`:
            // the kerb; `lot`: the lot of `origin_lot_building` when that was read, else not
            // given), else not given.
            let start = match r.get("origin_kind").map(|s| s.as_str()) {
                Some("curb") => {
                    dc.start_kerb += 1;
                    tc::TripStart::Kerb
                }
                Some("lot") => match r
                    .get("origin_lot_building")
                    .and_then(|s| s.parse::<u32>().ok())
                {
                    Some(b) => {
                        if b == origin {
                            dc.start_own_lot += 1;
                        } else {
                            dc.start_other_lot += 1;
                        }
                        tc::TripStart::Lot(tc::BuildingId(b))
                    }
                    None => {
                        dc.start_not_given += 1;
                        tc::TripStart::Own
                    }
                },
                _ => {
                    dc.start_not_given += 1;
                    tc::TripStart::Own
                }
            };
            let id = trips.len() as u32;
            let at_s = match sighting {
                Some(t) if opts.start_at_sighting => t,
                _ => num(r, "created_s"),
            };
            let at = tc::SimTime((at_s * 1e6) as u64);
            trips.push(tc::TripSpec {
                trip: tc::TripId(id),
                origin: tc::BuildingId(origin),
                vehicle,
                candidates,
                candidate_count: cands.len().min(tc::MAX_CANDIDATES) as u8,
                start,
                // CONTRACT 22.11: the direction of the first sighting (data-v0.5 on).
                start_on: r
                    .get("first_sighting_segment")
                    .and_then(|x| x.parse::<u32>().ok())
                    .and_then(|seg| {
                        let d = match r.get("first_sighting_direction").map(|s| s.as_str()) {
                            Some("a_to_b") => tc::Direction::AToB,
                            Some("b_to_a") => tc::Direction::BToA,
                            _ => return None,
                        };
                        Some((tc::SegmentId(seg), d))
                    }),
            });
            created_at.push(at);
            inputs.push((at, Input::AddTrip(id)));
            row_of_trip.push(ri as u32);
            recorded.push(rec);
            dc.recorded_lists += rec as usize;
            never_seen.push(r.get("origin_kind").is_some_and(|k| k == "unknown"));
            same_segment.push(
                r.get("first_candidate_on_origin_segment")
                    .is_some_and(|k| k == "1"),
            );
        }
        // Seats: the poll days have none of their own (ASSUMED: baseline_a's). The first
        // instant gives the initial free seats; later instants are inputs.
        let seats_from = if day.starts_with("poll") {
            "baseline_a"
        } else {
            day
        };
        let seats = csv(&file(
            dir,
            format!("destinations/seats_{seats_from}.csv.gz"),
        ))?;
        let mut initial_free = vec![0u32; network.seat_groups.len()];
        if let Some(first) = seats.first() {
            let mut instants: Vec<(u64, String)> = first
                .keys()
                .filter_map(|k| {
                    k.strip_prefix("free_at_")
                        .and_then(|t| t.parse().ok())
                        .map(|t: u64| (t, k.clone()))
                })
                .collect();
            instants.sort();
            for r in &seats {
                let Some(&g) = row_of.get(&(
                    int(r, "destination_id"),
                    int(r, "building"),
                    int(r, "seat_group"),
                )) else {
                    continue;
                };
                for (i, (t, k)) in instants.iter().enumerate() {
                    let free = int(r, k);
                    if i == 0 {
                        initial_free[g as usize] = free;
                    } else {
                        inputs.push((
                            tc::SimTime(t * 1_000_000),
                            Input::SetFreeSeats {
                                seat_group: g,
                                free,
                            },
                        ));
                    }
                }
            }
        }
        inputs.sort_by_key(|x| x.0);
        let baseline_path = file(dir, format!("baseline/{day}.json"));
        let baseline = baseline_path
            .exists()
            .then(|| json(&baseline_path))
            .transpose()?;
        let window_s = match baseline.as_ref().map(|b| &b["window_s"]) {
            Some(w) if w.is_array() => (w[0].as_f64().unwrap_or(0.0), w[1].as_f64().unwrap_or(0.0)),
            // A poll day: 24 hours from the minute of its first trip.
            _ => {
                let first = created_at.first().map_or(0.0, |t| t.as_secs_f64());
                let start = (first / 60.0).floor() * 60.0;
                (start, start + 86_400.0)
            }
        };
        dc.loaded = trips.len();
        counts.days.push(dc);
        days.push(Day {
            name: day.to_string(),
            script: Script {
                trips,
                created_at,
                inputs,
                initial_free,
            },
            row: row_of_trip,
            recorded,
            never_seen,
            window_s,
            seats_from: seats_from.to_string(),
            baseline,
            same_segment,
        });
    }

    Ok(Dataset {
        network,
        vehicle_types,
        days,
        counts,
        notes,
    })
}

/// The loader's report: the counts next to `validate.py`'s, the assumptions, the unmapped.
pub fn report(d: &Dataset) -> Report {
    let c = &d.counts;
    let mut r = Report::new("The loader of the test city (data-v0.2)");
    r.para("Generated by `cargo run --release -p traffic-bench --bin bench -- data`. The loader is `crates/traffic-bench/src/loader.rs`; it reads `data-v0.2/` into `traffic_contract::Network` and one `Script` per day (baseline_a, baseline_b, poll_a).");
    r.heading("Counts");
    let mut t = Table::new(&["item", "loaded", "data-v0.2/README.md"]);
    let rows: Vec<(String, String, &str)> = vec![
        ("road types".into(), c.road_types.to_string(), "27"),
        ("segments".into(), c.segments.to_string(), "429"),
        ("junctions".into(), c.junctions.to_string(), "377"),
        (
            "junctions with a control record".into(),
            c.controlled.to_string(),
            "150",
        ),
        (
            "signalled junctions (two groups)".into(),
            c.signalled.to_string(),
            "107",
        ),
        (
            "approaches by control".into(),
            format!("{:?}", c.approaches_by_control),
            "signal 353, yield 86, all_way_stop 13",
        ),
        ("turning curves".into(), c.turns.to_string(), "4436"),
        ("buildings".into(), c.buildings.to_string(), "702"),
        (
            "buildings with lot geometry".into(),
            c.lot_buildings.to_string(),
            "701",
        ),
        ("lot shapes".into(), c.lot_shapes.to_string(), "271"),
        ("lot curves".into(), c.lot_curves.to_string(), "2768"),
        (
            "lot connectors".into(),
            c.lot_connectors.to_string(),
            "1780",
        ),
        (
            "connector ends beyond the snap radius (320 m)".into(),
            c.connector_ends_far.to_string(),
            "30",
        ),
        (
            "buildings with a lot but no geometry".into(),
            c.buildings_with_lot_no_geometry.to_string(),
            "1",
        ),
        (
            "destination ids".into(),
            c.destination_ids.to_string(),
            "383 (374 with seats + 9 without)",
        ),
        (
            "destination ids without seats".into(),
            c.ids_without_seats.to_string(),
            "9",
        ),
        (
            "seat groups (rows of destinations.csv)".into(),
            c.seat_rows.to_string(),
            "13440",
        ),
        ("vehicle types".into(), c.vehicle_types.to_string(), "89"),
        (
            "vehicle types with shape and dynamics".into(),
            c.vehicle_types_observed.to_string(),
            "34",
        ),
    ];
    for (a, b, v) in &rows {
        t.row(&[a.as_str(), b.as_str(), v]);
    }
    for dc in &c.days {
        let (vn, ve, vs) = match dc.name.as_str() {
            "baseline_a" => ("38778", "1679", "5260"),
            "baseline_b" => ("40983", "1473", "6366"),
            "poll_a" => ("31576", "221", "4747"),
            _ => ("-", "-", "-"),
        };
        let day = &dc.name;
        for (what, got, want) in [
            ("trips", dc.rows.to_string(), vn.to_string()),
            (
                "lists still empty (left out)",
                dc.empty.to_string(),
                ve.to_string(),
            ),
            (
                "lists inferred / one id from a sighting / a list from a sighting",
                format!(
                    "{} / {} / {}",
                    dc.inferred, dc.single_from_sighting, dc.from_sighting_list
                ),
                "-".to_string(),
            ),
            (
                "lists recorded at creation",
                dc.recorded_lists.to_string(),
                "-".to_string(),
            ),
            (
                "naming a destination without seats (all candidates without)",
                format!("{} ({})", dc.any_seatless, dc.all_seatless),
                vs.to_string(),
            ),
            (
                "more than 6 candidates",
                dc.too_many.to_string(),
                "-".to_string(),
            ),
            (
                "vehicle type recorded / recorded without numbers / drawn (of them by the origin's shares)",
                format!(
                    "{} / {} / {} ({})",
                    dc.type_recorded, dc.type_without_numbers, dc.type_drawn, dc.type_by_origin
                ),
                "-".to_string(),
            ),
            (
                "origin without a kerb point",
                dc.no_origin.to_string(),
                "-".to_string(),
            ),
            (
                "start place (CONTRACT 22.3): kerb / own lot / another building's lot / not given",
                format!(
                    "{} / {} / {} / {}",
                    dc.start_kerb, dc.start_own_lot, dc.start_other_lot, dc.start_not_given
                ),
                "-".to_string(),
            ),
            ("loaded as TripSpec", dc.loaded.to_string(), "-".to_string()),
        ] {
            t.row(&[format!("{day}: {what}"), got, want]);
        }
    }
    r.table(&t);
    if !d.notes.is_empty() {
        r.heading("Notes");
        for n in &d.notes {
            r.para(&format!("- {n}"));
        }
    }
    r.heading("What in data/ has no place in the contract's types");
    let mut t = Table::new(&["data", "why / what the loader does"]);
    for (a, b) in UNMAPPED {
        t.row(&[a, b]);
    }
    r.table(&t);
    r
}
