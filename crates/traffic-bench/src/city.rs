//! The generator of synthetic cities.
//!
//! A grid of streets with blocks of mixed length (about one block in eight shorter than
//! 80 m), 1 to 3 lanes per direction, signals with two groups on the main streets, stops or
//! yields elsewhere, a turning curve for every movement and lane in every box, highway stubs
//! at the edge whose far ends are exits, one corridor with a left-turn pocket before a
//! signal, and buildings along the streets (with a lot, or at the kerb) holding seats.
//!
//! The city is built in the bench's own plain model ([`City`]); `to_contract` converts it to
//! the contract's types. Sizes run from about 100 to about 7,000 segments, by a seed.

// Grid code reads best with (i, j) indices.
#![allow(clippy::needless_range_loop)]

use crate::geom::{Bezier, P2};
use crate::rng::Rng;
use std::ops::{Add, Sub};

pub const LANE_WIDTH_M: f64 = 3.5;
/// Lots and kerb places keep this far from a stop line or a lane start.
const BUILDING_MARGIN_M: f64 = 6.0;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum Dir {
    AtoB = 0,
    BtoA = 1,
}

impl Dir {
    pub const BOTH: [Dir; 2] = [Dir::AtoB, Dir::BtoA];
    pub fn idx(self) -> usize {
        self as usize
    }
    pub fn rev(self) -> Dir {
        match self {
            Dir::AtoB => Dir::BtoA,
            Dir::BtoA => Dir::AtoB,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum End {
    A,
    B,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RoadClass {
    Minor,
    Main,
    Highway,
}

/// The control of one approach (an incoming segment end) at a junction.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Control {
    Signal,
    AllWayStop,
    Yield,
    /// The approach has right of way over yielding approaches (no sign).
    Priority,
    /// A junction of two segments, a dead end or the map's edge: no control.
    Uncontrolled,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Turn {
    Straight,
    Right,
    Left,
    UTurn,
}

#[derive(Clone, Debug)]
pub struct LaneEnds {
    /// Centre-line param where the lane ends before the junction ahead.
    pub stop_param: f64,
    /// Centre-line param where the lane begins after the junction behind.
    pub start_param: f64,
}

#[derive(Clone, Debug)]
pub struct Segment {
    /// The segment's position in `City::segments`; every reference in the city uses it.
    pub id: u32,
    /// The host's id of the segment. Equal to `id` until a road edit replaces the segment.
    pub host_id: u32,
    pub junction_a: u32,
    pub junction_b: u32,
    pub class: RoadClass,
    pub curve: Bezier,
    pub length_m: f64,
    /// Lanes per direction, `[a_to_b, b_to_a]`. They differ only on the pocket segment.
    pub lanes: [u8; 2],
    /// Per direction, per lane (0 is innermost).
    pub lane_ends: [Vec<LaneEnds>; 2],
    /// True for the direction whose innermost lane is a left-turn pocket.
    pub pocket: [bool; 2],
}

impl Segment {
    /// The junction a direction arrives at.
    pub fn head(&self, d: Dir) -> u32 {
        match d {
            Dir::AtoB => self.junction_b,
            Dir::BtoA => self.junction_a,
        }
    }
    /// The junction a direction leaves from.
    pub fn tail(&self, d: Dir) -> u32 {
        match d {
            Dir::AtoB => self.junction_a,
            Dir::BtoA => self.junction_b,
        }
    }
    /// The point of lane `lane` of direction `d` at centre-line param `t`.
    pub fn lane_point(&self, d: Dir, lane: u8, t: f64) -> P2 {
        let mut tan = self.curve.tangent(t).norm();
        if d == Dir::BtoA {
            tan = tan.scale(-1.0);
        }
        self.curve
            .at(t)
            .add(tan.right().scale(LANE_WIDTH_M * (lane as f64 + 0.5)))
    }
    /// The direction of travel of `d` at param `t`.
    pub fn travel_dir(&self, d: Dir, t: f64) -> P2 {
        let tan = self.curve.tangent(t).norm();
        if d == Dir::BtoA {
            tan.scale(-1.0)
        } else {
            tan
        }
    }
    /// Metres along direction `d` from the tail junction's centre at centre-line param `t`
    /// (straight segments only, which is all the generator makes).
    pub fn dist_along(&self, d: Dir, t: f64) -> f64 {
        match d {
            Dir::AtoB => t * self.length_m,
            Dir::BtoA => (1.0 - t) * self.length_m,
        }
    }
}

#[derive(Clone, Debug)]
pub struct Leg {
    pub segment: u32,
    pub end: End,
    /// The direction in which the segment leaves the junction.
    pub heading: f64,
    pub control: Control,
}

#[derive(Clone, Debug)]
pub struct Movement {
    pub from_segment: u32,
    pub from_dir: Dir,
    pub from_lane: u8,
    pub to_segment: u32,
    pub to_dir: Dir,
    pub to_lane: u8,
    pub turn: Turn,
    pub curve: Bezier,
    pub length_m: f64,
}

#[derive(Clone, Debug)]
pub struct Junction {
    pub id: u32,
    pub pos: P2,
    pub legs: Vec<Leg>,
    /// For a signalled junction: the legs (indices into `legs`) of each of the two groups.
    pub signal_groups: Option<[Vec<usize>; 2]>,
    pub movements: Vec<Movement>,
    /// Half the size of the box.
    pub box_radius_m: f64,
}

/// A lot design in its own coordinates: x along the road in the direction of travel, y
/// away from the road. The entry curve starts at (0, 0) on the kerb lane; the exit curve
/// ends at (`exit_x`, 0) on the kerb lane.
#[derive(Clone, Debug)]
pub struct LotShape {
    pub id: u32,
    pub nodes: Vec<P2>,
    /// (from node, to node, curve in local coordinates).
    pub curves: Vec<(u32, u32, Bezier)>,
    pub entry_curve: u32,
    pub exit_curve: u32,
    pub exit_x: f64,
}

#[derive(Clone, Debug)]
pub struct Lot {
    pub shape: u32,
    /// The building's transform: the local origin and the local x axis in world space.
    pub origin: P2,
    pub x_axis: P2,
}

impl Lot {
    pub fn to_world(&self, p: P2) -> P2 {
        // Local y is away from the road, which is the right of the direction of travel.
        let y_axis = self.x_axis.right();
        self.origin
            .add(self.x_axis.scale(p.x))
            .add(y_axis.scale(p.y))
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BuildingKind {
    Ordinary,
    /// The far end of a highway stub: vehicles leave the map here, and come in.
    Exit,
}

#[derive(Clone, Debug)]
pub struct Building {
    pub id: u32,
    pub kind: BuildingKind,
    /// Where the building meets the road: the segment, the direction whose kerb lane it
    /// faces, and the centre-line param of its entry (of its kerb place without a lot).
    pub segment: u32,
    pub dir: Dir,
    pub param: f64,
    /// Centre-line param where vehicles leave the lot onto the road.
    pub exit_param: f64,
    pub lot: Option<Lot>,
    pub seats: u32,
}

#[derive(Clone, Debug)]
pub struct Destination {
    pub id: u32,
    pub buildings: Vec<u32>,
}

/// Where the turn-pocket corridor is, for the trace.
#[derive(Clone, Debug)]
pub struct PocketCorridor {
    /// The segment before the pocket (normal lanes), its direction toward the signal.
    pub upstream_segment: u32,
    /// The pocket segment, its direction toward the signal, and the signalled junction.
    pub pocket_segment: u32,
    pub dir: Dir,
    pub signal_junction: u32,
    /// The bend junction where the pocket opens.
    pub split_junction: u32,
}

#[derive(Clone, Debug)]
pub struct City {
    pub seed: u64,
    pub segments: Vec<Segment>,
    pub junctions: Vec<Junction>,
    pub lot_shapes: Vec<LotShape>,
    pub buildings: Vec<Building>,
    pub destinations: Vec<Destination>,
    /// The destination id that stands for every exit at the map's edge.
    pub exit_destination: u32,
    pub pocket: Option<PocketCorridor>,
}

#[derive(Clone, Debug)]
pub struct CityParams {
    /// About how many two-way segments.
    pub target_segments: u32,
    /// Fraction of blocks shorter than 80 m.
    pub short_block_frac: f64,
    /// Every n-th grid line is a main street.
    pub main_every: u32,
    /// Fraction of buildings that have a lot (the rest are kerb-only).
    pub lot_frac: f64,
    /// Fraction of interior minor segments removed (to make T junctions).
    pub removed_frac: f64,
    /// Number of highway stubs (exits) at the edge.
    pub exits: u32,
}

impl CityParams {
    pub fn sized(target_segments: u32) -> Self {
        CityParams {
            target_segments,
            short_block_frac: 0.12,
            main_every: 4,
            lot_frac: 0.75,
            removed_frac: 0.05,
            exits: (2 + target_segments / 400).min(16),
        }
    }
}

/// Summary numbers of a city, for reports and tests.
#[derive(Clone, Debug, Default)]
pub struct CitySummary {
    pub segments: usize,
    pub junctions: usize,
    pub signalled: usize,
    pub all_way_stop: usize,
    pub yield_junctions: usize,
    pub movements: usize,
    pub lanes_hist: [usize; 5],
    pub short_segments: usize,
    pub buildings: usize,
    pub with_lot: usize,
    pub lot_shapes: usize,
    pub seats: u64,
    pub destinations: usize,
    pub lane_km: f64,
}

impl City {
    pub fn summary(&self) -> CitySummary {
        let mut s = CitySummary {
            segments: self.segments.len(),
            junctions: self.junctions.len(),
            buildings: self.buildings.len(),
            lot_shapes: self.lot_shapes.len(),
            destinations: self.destinations.len(),
            ..Default::default()
        };
        for seg in &self.segments {
            s.lanes_hist[seg.lanes[0].max(seg.lanes[1]) as usize] += 1;
            s.short_segments += (seg.length_m < 80.0) as usize;
            s.lane_km += seg.length_m * (seg.lanes[0] + seg.lanes[1]) as f64 / 1000.0;
        }
        for j in &self.junctions {
            s.movements += j.movements.len();
            s.signalled += j.signal_groups.is_some() as usize;
            s.all_way_stop += j.legs.iter().any(|l| l.control == Control::AllWayStop) as usize;
            s.yield_junctions += j.legs.iter().any(|l| l.control == Control::Yield) as usize;
        }
        for b in &self.buildings {
            s.with_lot += b.lot.is_some() as usize;
            s.seats += b.seats as u64;
        }
        s
    }

    /// The lanes that leave a segment direction at its head junction (movements from it).
    pub fn movements_from(&self, seg: u32, d: Dir) -> impl Iterator<Item = &Movement> {
        let j = &self.junctions[self.segments[seg as usize].head(d) as usize];
        j.movements
            .iter()
            .filter(move |m| m.from_segment == seg && m.from_dir == d)
    }

    /// True when every segment direction can reach every other one by movements.
    pub fn strongly_connected(&self) -> bool {
        let n = self.segments.len() * 2;
        let node = |s: u32, d: Dir| s as usize * 2 + d.idx();
        let mut fwd = vec![Vec::new(); n];
        let mut back = vec![Vec::new(); n];
        for j in &self.junctions {
            for m in &j.movements {
                let a = node(m.from_segment, m.from_dir);
                let b = node(m.to_segment, m.to_dir);
                fwd[a].push(b);
                back[b].push(a);
            }
        }
        let reach = |adj: &Vec<Vec<usize>>| {
            let mut seen = vec![false; n];
            let mut stack = vec![0usize];
            seen[0] = true;
            while let Some(x) = stack.pop() {
                for &y in &adj[x] {
                    if !seen[y] {
                        seen[y] = true;
                        stack.push(y);
                    }
                }
            }
            seen.iter().all(|&s| s)
        };
        n > 0 && reach(&fwd) && reach(&back)
    }
}

// ---------------------------------------------------------------------------------------
// Generation.

struct Builder {
    segments: Vec<Segment>,
    junctions: Vec<Junction>,
}

impl Builder {
    fn add_junction(&mut self, pos: P2) -> u32 {
        let id = self.junctions.len() as u32;
        self.junctions.push(Junction {
            id,
            pos,
            legs: Vec::new(),
            signal_groups: None,
            movements: Vec::new(),
            box_radius_m: 0.0,
        });
        id
    }

    fn add_segment(&mut self, a: u32, b: u32, class: RoadClass, lanes: u8) -> u32 {
        let id = self.segments.len() as u32;
        let pa = self.junctions[a as usize].pos;
        let pb = self.junctions[b as usize].pos;
        let curve = Bezier::line(pa, pb);
        self.segments.push(Segment {
            id,
            host_id: id,
            junction_a: a,
            junction_b: b,
            class,
            length_m: curve.length(),
            curve,
            lanes: [lanes, lanes],
            lane_ends: [Vec::new(), Vec::new()],
            pocket: [false, false],
        });
        id
    }
}

/// Generate a city. Deterministic for `(params, seed)`.
pub fn generate(params: &CityParams, seed: u64) -> City {
    let root = Rng::new(seed);
    let mut b = Builder {
        segments: Vec::new(),
        junctions: Vec::new(),
    };

    // Grid size: an n×n grid has 2n(n-1) segments.
    let t = params.target_segments.max(40) as f64;
    let n = (((1.0 + (1.0 + 2.0 * t).sqrt()) / 2.0).round() as usize).max(4);
    let (nx, ny) = (n, n);

    // Block lengths per column and per row. The pocket corridor needs one long block.
    let block = |rng: &mut Rng| -> f64 {
        if rng.chance(params.short_block_frac) {
            rng.range_f64(55.0, 79.0)
        } else {
            rng.range_f64(95.0, 230.0)
        }
    };
    let mut rng = root.fork(2);
    let main_x: Vec<bool> = (0..nx)
        .map(|i| i % params.main_every as usize == 1 || rng.chance(0.05))
        .collect();
    let main_y: Vec<bool> = (0..ny)
        .map(|j| j % params.main_every as usize == 1 || rng.chance(0.05))
        .collect();
    // The block before the first interior main column (from column 2 on) is kept long, so
    // that the pocket corridor always fits.
    let pocket_col = (2..nx - 1).find(|&i| main_x[i]);
    let mut xs = vec![0.0];
    for i in 1..nx {
        let l = if Some(i) == pocket_col {
            rng.range_f64(160.0, 230.0)
        } else {
            block(&mut rng)
        };
        xs.push(xs.last().unwrap() + l);
    }
    let mut ys = vec![0.0];
    for _ in 1..ny {
        let l = block(&mut rng);
        ys.push(ys.last().unwrap() + l);
    }
    let main_lanes_x: Vec<u8> = (0..nx).map(|_| rng.range_u32(2, 3) as u8).collect();
    let main_lanes_y: Vec<u8> = (0..ny).map(|_| rng.range_u32(2, 3) as u8).collect();

    let gid = |i: usize, j: usize| (j * nx + i) as u32;
    for j in 0..ny {
        for i in 0..nx {
            b.add_junction(P2::new(xs[i], ys[j]));
        }
    }

    // Horizontal segments lie on row j (main if main_y[j]); vertical on column i.
    let mut removable = Vec::new();
    for j in 0..ny {
        for i in 0..nx - 1 {
            let (class, lanes) = if main_y[j] {
                (RoadClass::Main, main_lanes_y[j])
            } else {
                (RoadClass::Minor, if rng.chance(0.2) { 2 } else { 1 })
            };
            let s = b.add_segment(gid(i, j), gid(i + 1, j), class, lanes);
            if class == RoadClass::Minor && j > 0 && j < ny - 1 {
                removable.push(s);
            }
        }
    }
    for i in 0..nx {
        for j in 0..ny - 1 {
            let (class, lanes) = if main_x[i] {
                (RoadClass::Main, main_lanes_x[i])
            } else {
                (RoadClass::Minor, if rng.chance(0.2) { 2 } else { 1 })
            };
            let s = b.add_segment(gid(i, j), gid(i, j + 1), class, lanes);
            if class == RoadClass::Minor && i > 0 && i < nx - 1 {
                removable.push(s);
            }
        }
    }

    // Remove some interior minor segments (T junctions), keeping every junction at degree
    // >= 2 and the grid connected.
    let mut removed = vec![false; b.segments.len()];
    let want = (removable.len() as f64 * params.removed_frac) as usize;
    rng.shuffle(&mut removable);
    let mut degree = vec![0u32; b.junctions.len()];
    for s in &b.segments {
        degree[s.junction_a as usize] += 1;
        degree[s.junction_b as usize] += 1;
    }
    let mut done = 0;
    for &s in &removable {
        if done >= want {
            break;
        }
        let (ja, jb) = (
            b.segments[s as usize].junction_a as usize,
            b.segments[s as usize].junction_b as usize,
        );
        if degree[ja] <= 3 || degree[jb] <= 3 {
            continue;
        }
        removed[s as usize] = true;
        if !undirected_connected(&b, &removed) {
            removed[s as usize] = false;
            continue;
        }
        degree[ja] -= 1;
        degree[jb] -= 1;
        done += 1;
    }
    compact_segments(&mut b, &removed);

    // Highway stubs at the edge: from edge junctions of main streets, outward.
    let mut exits = Vec::new();
    {
        let mut candidates: Vec<(usize, usize, P2)> = Vec::new();
        for i in 0..nx {
            if main_x[i] {
                candidates.push((i, 0, P2::new(0.0, -1.0)));
                candidates.push((i, ny - 1, P2::new(0.0, 1.0)));
            }
        }
        for j in 0..ny {
            if main_y[j] {
                candidates.push((0, j, P2::new(-1.0, 0.0)));
                candidates.push((nx - 1, j, P2::new(1.0, 0.0)));
            }
        }
        rng.shuffle(&mut candidates);
        for &(i, j, out) in candidates.iter().take(params.exits as usize) {
            let from = gid(i, j);
            let len = rng.range_f64(250.0, 450.0);
            let to = b.add_junction(b.junctions[from as usize].pos.add(out.scale(len)));
            let s = b.add_segment(from, to, RoadClass::Highway, 2);
            exits.push((s, to));
        }
    }

    // The pocket corridor: on a main row, a long block whose east end is a signalled
    // junction (main × main), not at the edge; split it 45 m before the signal.
    let pocket = make_pocket(&mut b, &main_x, &main_y, nx, ny, &gid);

    build_legs(&mut b);
    assign_controls(&mut b, &mut rng);
    size_boxes_and_lanes(&mut b);
    build_movements(&mut b);

    let mut rng_b = root.fork(3);
    let (lot_shapes, buildings, destinations, exit_destination) =
        make_buildings(&b, params, &exits, &mut rng_b);

    City {
        seed,
        segments: b.segments,
        junctions: b.junctions,
        lot_shapes,
        buildings,
        destinations,
        exit_destination,
        pocket,
    }
}

/// A hand-made network for controlled tests: straight segments between given junctions,
/// all of one road class, with no lots.
#[derive(Clone, Debug, Default)]
pub struct Layout {
    pub junctions: Vec<P2>,
    /// (junction a, junction b, lanes per direction).
    pub segments: Vec<(u32, u32, u8)>,
    /// Junctions with an all-way stop on every approach (two-leg junctions too).
    pub stops: Vec<u32>,
    /// Signalled junctions: two groups, the horizontal legs and the others.
    pub signals: Vec<u32>,
    /// Kerb places, each a building and a seat group: (segment, direction whose kerb lane
    /// it faces, centre-line param, seats). Every other approach is uncontrolled.
    pub places: Vec<(u32, Dir, f64, u32)>,
    /// Each destination's places (indices into `places`).
    pub destinations: Vec<Vec<u32>>,
    /// Segments whose a-to-b direction has one more lane, a left-turn pocket on the inside,
    /// as the generator's pocket corridor makes it (lane 3's S1).
    pub pockets: Vec<u32>,
}

/// The city of a [`Layout`]: legs, boxes, lanes and turning curves as the generator makes
/// them; building `k` is place `k`.
pub fn from_layout(l: &Layout) -> City {
    let mut b = Builder {
        segments: Vec::new(),
        junctions: Vec::new(),
    };
    for &p in &l.junctions {
        b.add_junction(p);
    }
    for &(a, z, lanes) in &l.segments {
        b.add_segment(a, z, RoadClass::Minor, lanes);
    }
    for &s in &l.pockets {
        let seg = &mut b.segments[s as usize];
        seg.lanes[0] += 1;
        seg.pocket = [true, false];
    }
    build_legs(&mut b);
    for j in &mut b.junctions {
        if l.signals.contains(&j.id) {
            let mut groups = [Vec::new(), Vec::new()];
            for (k, leg) in j.legs.iter_mut().enumerate() {
                leg.control = Control::Signal;
                groups[if is_horizontal(leg.heading) { 0 } else { 1 }].push(k);
            }
            assert!(
                !groups[0].is_empty() && !groups[1].is_empty(),
                "a signal needs legs on both axes"
            );
            j.signal_groups = Some(groups);
        } else if l.stops.contains(&j.id) {
            for leg in &mut j.legs {
                leg.control = Control::AllWayStop;
            }
        }
    }
    size_boxes_and_lanes(&mut b);
    build_movements(&mut b);
    let buildings = l
        .places
        .iter()
        .enumerate()
        .map(|(k, &(segment, dir, param, seats))| Building {
            id: k as u32,
            kind: BuildingKind::Ordinary,
            segment,
            dir,
            param,
            exit_param: param,
            lot: None,
            seats,
        })
        .collect();
    let destinations = l
        .destinations
        .iter()
        .enumerate()
        .map(|(k, p)| Destination {
            id: k as u32,
            buildings: p.clone(),
        })
        .collect();
    City {
        seed: 0,
        segments: b.segments,
        junctions: b.junctions,
        lot_shapes: Vec::new(),
        buildings,
        destinations,
        exit_destination: 0,
        pocket: None,
    }
}

/// After a road edit changed segments in place: rebuild legs, boxes and turning curves,
/// keeping every approach's control and the signal groups.
pub fn rebuild_after_edit(c: &mut City) {
    let mut b = Builder {
        segments: std::mem::take(&mut c.segments),
        junctions: std::mem::take(&mut c.junctions),
    };
    let saved: Vec<Vec<(u32, End, Control)>> = b
        .junctions
        .iter()
        .map(|j| {
            j.legs
                .iter()
                .map(|l| (l.segment, l.end, l.control))
                .collect()
        })
        .collect();
    build_legs(&mut b);
    for (j, legs) in b.junctions.iter_mut().zip(&saved) {
        for l in &mut j.legs {
            if let Some(&(_, _, ctl)) = legs.iter().find(|(s, e, _)| *s == l.segment && *e == l.end)
            {
                l.control = ctl;
            }
        }
    }
    size_boxes_and_lanes(&mut b);
    build_movements(&mut b);
    c.segments = b.segments;
    c.junctions = b.junctions;
}

fn undirected_connected(b: &Builder, removed: &[bool]) -> bool {
    let n = b.junctions.len();
    let mut adj = vec![Vec::new(); n];
    for (k, s) in b.segments.iter().enumerate() {
        if !removed[k] {
            adj[s.junction_a as usize].push(s.junction_b as usize);
            adj[s.junction_b as usize].push(s.junction_a as usize);
        }
    }
    let mut seen = vec![false; n];
    let mut stack = vec![0];
    seen[0] = true;
    while let Some(x) = stack.pop() {
        for &y in &adj[x] {
            if !seen[y] {
                seen[y] = true;
                stack.push(y);
            }
        }
    }
    seen.iter().all(|&s| s)
}

fn compact_segments(b: &mut Builder, removed: &[bool]) {
    let segs = std::mem::take(&mut b.segments);
    for (k, mut s) in segs.into_iter().enumerate() {
        if !removed[k] {
            s.id = b.segments.len() as u32;
            s.host_id = s.id;
            b.segments.push(s);
        }
    }
}

fn make_pocket(
    b: &mut Builder,
    main_x: &[bool],
    main_y: &[bool],
    nx: usize,
    ny: usize,
    gid: &dyn Fn(usize, usize) -> u32,
) -> Option<PocketCorridor> {
    for j in 1..ny - 1 {
        if !main_y[j] {
            continue;
        }
        for i in 2..nx - 1 {
            if !main_x[i] {
                continue;
            }
            let (ja, jb) = (gid(i - 1, j), gid(i, j));
            let Some(s) = b
                .segments
                .iter()
                .position(|s| s.junction_a == ja && s.junction_b == jb)
            else {
                continue;
            };
            if b.segments[s].length_m < 130.0 {
                continue;
            }
            // Split: s becomes ja → P (upstream), a new segment P → jb is the pocket.
            let lanes = b.segments[s].lanes[0];
            let pa = b.junctions[ja as usize].pos;
            let pb = b.junctions[jb as usize].pos;
            let len = b.segments[s].length_m;
            let split = pa.add(pb.sub(pa).scale((len - 45.0) / len));
            let p = b.add_junction(split);
            let up = &mut b.segments[s];
            up.junction_b = p;
            up.curve = Bezier::line(pa, split);
            up.length_m = up.curve.length();
            let pk = b.add_segment(p, jb, RoadClass::Main, lanes);
            let seg = &mut b.segments[pk as usize];
            seg.lanes = [lanes + 1, lanes];
            seg.pocket = [true, false];
            return Some(PocketCorridor {
                upstream_segment: s as u32,
                pocket_segment: pk,
                dir: Dir::AtoB,
                signal_junction: jb,
                split_junction: p,
            });
        }
    }
    None
}

fn build_legs(b: &mut Builder) {
    for j in &mut b.junctions {
        j.legs.clear();
    }
    for s in &b.segments {
        for (end, jid, t) in [(End::A, s.junction_a, 0.0), (End::B, s.junction_b, 1.0)] {
            let mut h = s.curve.tangent(t).norm();
            if end == End::B {
                h = h.scale(-1.0);
            }
            b.junctions[jid as usize].legs.push(Leg {
                segment: s.id,
                end,
                heading: h.heading(),
                control: Control::Uncontrolled,
            });
        }
    }
    for j in &mut b.junctions {
        // Ring order: counter-clockwise by heading.
        j.legs.sort_by(|a, c| a.heading.total_cmp(&c.heading));
    }
}

fn is_horizontal(h: f64) -> bool {
    h.cos().abs() > 0.7
}

fn assign_controls(b: &mut Builder, rng: &mut Rng) {
    let segs = &b.segments;
    for j in &mut b.junctions {
        j.signal_groups = None;
        if j.legs.len() < 3 {
            for l in &mut j.legs {
                l.control = Control::Uncontrolled;
            }
            continue;
        }
        let main = |l: &Leg| segs[l.segment as usize].class != RoadClass::Minor;
        let main_h = j.legs.iter().any(|l| main(l) && is_horizontal(l.heading));
        let main_v = j.legs.iter().any(|l| main(l) && !is_horizontal(l.heading));
        let any_main = main_h || main_v;
        let signal = (main_h && main_v) || (any_main && rng.chance(0.25));
        if signal {
            let mut groups = [Vec::new(), Vec::new()];
            for (k, l) in j.legs.iter_mut().enumerate() {
                l.control = Control::Signal;
                groups[if is_horizontal(l.heading) { 0 } else { 1 }].push(k);
            }
            if groups[0].is_empty() || groups[1].is_empty() {
                // A junction whose legs all lie on one axis cannot use two groups well;
                // split by ring order instead.
                groups = [vec![0], (1..j.legs.len()).collect()];
            }
            j.signal_groups = Some(groups);
        } else if any_main {
            for l in &mut j.legs {
                l.control = if main(l) {
                    Control::Priority
                } else {
                    Control::Yield
                };
            }
        } else if rng.chance(0.4) {
            for l in &mut j.legs {
                l.control = Control::AllWayStop;
            }
        } else {
            // Minor × minor: the horizontal street has priority.
            for l in &mut j.legs {
                l.control = if is_horizontal(l.heading) {
                    Control::Priority
                } else {
                    Control::Yield
                };
            }
        }
    }
}

fn size_boxes_and_lanes(b: &mut Builder) {
    for j in &mut b.junctions {
        let widest = j
            .legs
            .iter()
            .map(|l| {
                let s = &b.segments[l.segment as usize];
                s.lanes[0].max(s.lanes[1]) as f64 * LANE_WIDTH_M
            })
            .fold(0.0, f64::max);
        j.box_radius_m = if j.legs.len() <= 2 { 1.0 } else { widest + 2.0 };
    }
    for s in &mut b.segments {
        let ra = b.junctions[s.junction_a as usize].box_radius_m / s.length_m;
        let rb = b.junctions[s.junction_b as usize].box_radius_m / s.length_m;
        for d in Dir::BOTH {
            let (stop, start) = match d {
                Dir::AtoB => (1.0 - rb, ra),
                Dir::BtoA => (ra, 1.0 - rb),
            };
            s.lane_ends[d.idx()] = (0..s.lanes[d.idx()])
                .map(|_| LaneEnds {
                    stop_param: stop,
                    start_param: start,
                })
                .collect();
        }
    }
}

fn classify(in_dir: P2, out_dir: P2) -> Turn {
    let c = in_dir.cross(out_dir);
    let d = in_dir.dot(out_dir);
    if d > 0.7 {
        Turn::Straight
    } else if d < -0.9 {
        Turn::UTurn
    } else if c < 0.0 {
        Turn::Right
    } else {
        Turn::Left
    }
}

fn build_movements(b: &mut Builder) {
    let segs = &b.segments;
    for j in &mut b.junctions {
        j.movements.clear();
        let dead_end = j.legs.len() == 1;
        for lin in &j.legs {
            let sin = &segs[lin.segment as usize];
            // Arriving here: a leg at end B arrives in direction AtoB.
            let din = if lin.end == End::B {
                Dir::AtoB
            } else {
                Dir::BtoA
            };
            let nin = sin.lanes[din.idx()];
            if nin == 0 {
                continue;
            }
            let pocket_in = sin.pocket[din.idx()];
            for lout in &j.legs {
                let same = lout.segment == lin.segment && lout.end == lin.end;
                if same && !dead_end {
                    continue;
                }
                let sout = &segs[lout.segment as usize];
                let dout = if lout.end == End::A {
                    Dir::AtoB
                } else {
                    Dir::BtoA
                };
                let nout = sout.lanes[dout.idx()];
                let tin = sin.lane_ends[din.idx()][0].stop_param;
                let tout = sout.lane_ends[dout.idx()][0].start_param;
                let vin = sin.travel_dir(din, tin);
                let vout = sout.travel_dir(dout, tout);
                let turn = if same {
                    Turn::UTurn
                } else {
                    classify(vin, vout)
                };
                let pairs: Vec<(u8, u8)> = if j.legs.len() == 2 && !same {
                    // A bend or the pocket's opening: lanes carry on; a lane added on the
                    // left (the pocket) is fed from the innermost lane.
                    if nout > nin {
                        let shift = nout - nin;
                        let mut v: Vec<(u8, u8)> = (0..nin).map(|i| (i, i + shift)).collect();
                        v.push((0, 0));
                        v
                    } else {
                        (0..nin).map(|i| (i, i.min(nout - 1))).collect()
                    }
                } else if pocket_in {
                    // The pocket (lane 0) only turns left; the other lanes do the rest.
                    match turn {
                        Turn::Left => vec![(0, 0)],
                        Turn::Straight => (1..nin).map(|i| (i, (i - 1).min(nout - 1))).collect(),
                        Turn::Right => vec![(nin - 1, nout - 1)],
                        Turn::UTurn => vec![],
                    }
                } else {
                    match turn {
                        Turn::Straight => (0..nin).map(|i| (i, i.min(nout - 1))).collect(),
                        Turn::Right => vec![(nin - 1, nout - 1)],
                        Turn::Left | Turn::UTurn => vec![(0, 0)],
                    }
                };
                for (fl, tl) in pairs {
                    let a = sin.lane_point(din, fl, tin);
                    let z = sout.lane_point(dout, tl, tout);
                    let curve = if a.dist(z) < 1e-6 {
                        Bezier::line(a, a.add(vin.scale(0.01)))
                    } else {
                        Bezier::hermite(a, vin, z, vout)
                    };
                    j.movements.push(Movement {
                        from_segment: sin.id,
                        from_dir: din,
                        from_lane: fl,
                        to_segment: sout.id,
                        to_dir: dout,
                        to_lane: tl,
                        turn,
                        length_m: curve.length(),
                        curve,
                    });
                }
            }
        }
    }
}

fn lot_shape(id: u32, rng: &mut Rng) -> LotShape {
    let depth = rng.range_f64(8.0, 18.0);
    let width = rng.range_f64(12.0, 30.0);
    let nodes = vec![
        P2::new(0.0, 0.0),
        P2::new(3.0, depth),
        P2::new(width - 3.0, depth),
        P2::new(width, 0.0),
    ];
    let mut curves = vec![
        (
            0,
            1,
            Bezier::hermite(nodes[0], P2::new(1.0, 0.3), nodes[1], P2::new(0.2, 1.0)),
        ),
        (1, 2, Bezier::line(nodes[1], nodes[2])),
        (
            2,
            3,
            Bezier::hermite(nodes[2], P2::new(0.2, -1.0), nodes[3], P2::new(1.0, -0.3)),
        ),
    ];
    // Some designs have a second aisle (a loop back to the first node).
    if rng.chance(0.4) {
        let back = P2::new(width / 2.0, depth + rng.range_f64(6.0, 12.0));
        let mut ns = nodes.clone();
        ns.push(back);
        curves.push((
            2,
            4,
            Bezier::hermite(nodes[2], P2::new(0.0, 1.0), back, P2::new(-1.0, 0.0)),
        ));
        curves.push((
            4,
            1,
            Bezier::hermite(back, P2::new(-1.0, 0.0), nodes[1], P2::new(0.0, -1.0)),
        ));
        return LotShape {
            id,
            nodes: ns,
            curves,
            entry_curve: 0,
            exit_curve: 2,
            exit_x: width,
        };
    }
    LotShape {
        id,
        nodes,
        curves,
        entry_curve: 0,
        exit_curve: 2,
        exit_x: width,
    }
}

type Buildings = (Vec<LotShape>, Vec<Building>, Vec<Destination>, u32);

fn make_buildings(
    b: &Builder,
    params: &CityParams,
    exits: &[(u32, u32)],
    rng: &mut Rng,
) -> Buildings {
    let shapes: Vec<LotShape> = (0..12).map(|k| lot_shape(k, rng)).collect();
    let mut buildings = Vec::new();
    let mut destinations = Vec::new();
    let mut run: Vec<u32> = Vec::new();
    let mut run_len = 0;

    for s in &b.segments {
        if s.class == RoadClass::Highway {
            continue;
        }
        for d in Dir::BOTH {
            let kerb = s.lanes[d.idx()] - 1;
            let ends = &s.lane_ends[d.idx()][kerb as usize];
            // Usable metres along the direction, from the lane start to the stop line.
            let from = s.dist_along(d, ends.start_param) + BUILDING_MARGIN_M;
            let to = s.dist_along(d, ends.stop_param) - BUILDING_MARGIN_M;
            let mut x = from + rng.range_f64(0.0, 10.0);
            loop {
                let lot = rng.chance(params.lot_frac);
                let shape = rng.below(shapes.len() as u32);
                let width = if lot {
                    shapes[shape as usize].exit_x
                } else {
                    6.0
                };
                if x + width > to {
                    break;
                }
                let param_of = |m: f64| match d {
                    Dir::AtoB => m / s.length_m,
                    Dir::BtoA => 1.0 - m / s.length_m,
                };
                let param = param_of(x);
                let exit_param = param_of(x + width);
                let lot = lot.then(|| {
                    let kerb_pt = s.lane_point(d, kerb, param);
                    let x_axis = s.travel_dir(d, param);
                    // Place the lot beside the kerb lane, outside the road.
                    Lot {
                        shape,
                        origin: kerb_pt.add(x_axis.right().scale(LANE_WIDTH_M * 0.5)),
                        x_axis,
                    }
                });
                let id = buildings.len() as u32;
                buildings.push(Building {
                    id,
                    kind: BuildingKind::Ordinary,
                    segment: s.id,
                    dir: d,
                    param,
                    exit_param,
                    lot,
                    seats: rng.range_u32(2, 30),
                });
                run.push(id);
                if run_len == 0 {
                    run_len = rng.range_u32(1, 4) as usize;
                }
                if run.len() >= run_len {
                    destinations.push(Destination {
                        id: destinations.len() as u32,
                        buildings: std::mem::take(&mut run),
                    });
                    run_len = 0;
                }
                x += width + rng.range_f64(8.0, 40.0);
            }
        }
    }
    if !run.is_empty() {
        destinations.push(Destination {
            id: destinations.len() as u32,
            buildings: std::mem::take(&mut run),
        });
    }

    // Exits: a kerb place near the far end of each highway stub, facing the outbound lane.
    let mut exit_buildings = Vec::new();
    for &(s, _) in exits {
        let seg = &b.segments[s as usize];
        let id = buildings.len() as u32;
        buildings.push(Building {
            id,
            kind: BuildingKind::Exit,
            segment: s,
            dir: Dir::AtoB,
            param: 0.8,
            exit_param: 0.8,
            lot: None,
            seats: 5000,
        });
        let _ = seg;
        exit_buildings.push(id);
    }
    let exit_destination = destinations.len() as u32;
    destinations.push(Destination {
        id: exit_destination,
        buildings: exit_buildings,
    });
    (shapes, buildings, destinations, exit_destination)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sizes_span_100_to_7000() {
        for target in [100, 430, 1700, 7000] {
            let c = generate(&CityParams::sized(target), 11);
            let n = c.segments.len() as f64;
            assert!(
                n > target as f64 * 0.85 && n < target as f64 * 1.2,
                "target {target}: {n}"
            );
        }
    }

    #[test]
    fn deterministic() {
        let a = generate(&CityParams::sized(300), 5);
        let b = generate(&CityParams::sized(300), 5);
        assert_eq!(format!("{:?}", a.summary()), format!("{:?}", b.summary()));
        let c = generate(&CityParams::sized(300), 6);
        assert_ne!(format!("{:?}", a.summary()), format!("{:?}", c.summary()));
    }

    #[test]
    fn features_present() {
        for seed in 0..6 {
            let c = generate(&CityParams::sized(430), seed);
            let s = c.summary();
            assert!(
                s.signalled > 0 && s.all_way_stop > 0 && s.yield_junctions > 0,
                "{s:?}"
            );
            assert!(
                s.lanes_hist[1] > 0 && s.lanes_hist[2] > 0 && s.lanes_hist[3] > 0,
                "{s:?}"
            );
            let short = s.short_segments as f64 / s.segments as f64;
            assert!(short > 0.03 && short < 0.25, "short {short}");
            assert!(s.with_lot > 0 && s.with_lot < s.buildings);
            assert!(c.pocket.is_some(), "seed {seed}: no pocket corridor");
            assert!(c.strongly_connected(), "seed {seed}");
            // Every segment direction has a way out of its head junction.
            for seg in &c.segments {
                for d in Dir::BOTH {
                    assert!(
                        c.movements_from(seg.id, d).next().is_some(),
                        "seg {} {:?}",
                        seg.id,
                        d
                    );
                }
            }
            // Every signalled junction has two non-empty groups covering every leg.
            for j in &c.junctions {
                if let Some(g) = &j.signal_groups {
                    assert!(!g[0].is_empty() && !g[1].is_empty());
                    assert_eq!(g[0].len() + g[1].len(), j.legs.len());
                }
            }
        }
    }

    #[test]
    fn pocket_lane_only_turns_left() {
        let c = generate(&CityParams::sized(430), 3);
        let p = c.pocket.as_ref().unwrap();
        let ms: Vec<_> = c.movements_from(p.pocket_segment, p.dir).collect();
        assert!(ms
            .iter()
            .all(|m| (m.from_lane == 0) == (m.turn == Turn::Left)));
        // And the bend feeds the pocket from the innermost lane.
        let feed: Vec<_> = c.movements_from(p.upstream_segment, p.dir).collect();
        assert!(feed.iter().any(|m| m.from_lane == 0 && m.to_lane == 0));
        assert!(feed.iter().any(|m| m.from_lane == 0 && m.to_lane == 1));
    }

    #[test]
    fn turn_curves_join_lane_ends() {
        let c = generate(&CityParams::sized(200), 1);
        for j in &c.junctions {
            for m in &j.movements {
                let sin = &c.segments[m.from_segment as usize];
                let sout = &c.segments[m.to_segment as usize];
                let a = sin.lane_point(
                    m.from_dir,
                    m.from_lane,
                    sin.lane_ends[m.from_dir.idx()][0].stop_param,
                );
                let z = sout.lane_point(
                    m.to_dir,
                    m.to_lane,
                    sout.lane_ends[m.to_dir.idx()][0].start_param,
                );
                assert!(m.curve.at(0.0).dist(a) < 1e-6);
                if m.turn != Turn::UTurn || m.length_m > 0.1 {
                    assert!(m.curve.at(1.0).dist(z) < 1e-6);
                }
            }
        }
    }
}
