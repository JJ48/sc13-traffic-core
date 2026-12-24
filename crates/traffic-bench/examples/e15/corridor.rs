//! L2 (2026-12-08): the corridor `28:0 -> 123:1 -> 29:0 -> 30:0 -> 124:0 -> 31:0 -> 125:1 ->
//! 32:0 -> 33:0 -> 126:0 -> 128:0 -> junction 131`, read in the mock host (`e15_host`):
//!
//! - `--links SEG:DIR,...`: every 600 s of the day, per segment direction (0 a to b): the
//!   vehicles handed back on it by lane, how many stand (slower than 0.05 m/s), and since
//!   the last line the vehicles that entered it, left it and changed lane on it
//!   (`LINKS t SEG:DIR n/stand[l0 l1 l2] e x lc`).
//! - `--stand-links SEG:DIR,...`: every 600 s, the vehicles there that have stood 600 s or
//!   more; of them those with a lane beside them moving (a vehicle within 60 m along, at
//!   more than 0.5 m/s), and what their lane change is (`Core::lane_want`: no wish, free,
//!   or refused by which test) (`STAND`, `STANDX` examples).
//! - `--heads SEG:DIR,...`: every 600 s, the frontmost vehicle of each lane, with what the
//!   step says of it (`EmbeddedStep::why`) (`HEAD`).
//! - `--sig-watch J,SEG:DIR`: every phase change of junction J's signal, with the
//!   controller's clocks before it and the vehicles on SEG:DIR (`SIG`).
//!
//! Bench only; reads the core, changes nothing.

use std::collections::HashMap;
use std::fmt::Write as _;

use traffic_contract::embedded::{EmbeddedStep, Handback};
use traffic_contract::{Direction, Place, TripId};
use traffic_core::net::Net;
use traffic_core::state::Phase;
use traffic_core::Core;

pub fn parse_links(x: &str) -> Vec<(u32, usize)> {
    x.split(',')
        .map(|y| {
            let (s, d) = y.split_once(':').expect("SEG:DIR");
            (s.parse().unwrap(), d.parse().unwrap())
        })
        .collect()
}

fn dir_of(d: usize) -> Direction {
    if d == 0 {
        Direction::AToB
    } else {
        Direction::BToA
    }
}

fn on_link(p: Place) -> Option<(u32, usize, u8)> {
    match p {
        Place::Road {
            segment,
            direction,
            lane,
            ..
        } => Some((segment, direction.index(), lane)),
        _ => None,
    }
}

#[derive(Default)]
pub struct Corridor {
    pub links: Vec<(u32, usize)>,
    pub stand_links: Vec<(u32, usize)>,
    pub heads: Vec<(u32, usize)>,
    /// Per link since the last line: entered, left, lane changes.
    pub acc: Vec<[u32; 3]>,
    /// The last frame's place of every vehicle handed back on a road.
    pub prev: HashMap<u32, (u32, usize, u8)>,
    /// The hand-back of the frame before (for `--no-lc-carry`).
    pub prev_hb: HashMap<u32, Handback>,
}

impl Corridor {
    pub fn active(&self) -> bool {
        !self.links.is_empty() || !self.stand_links.is_empty() || !self.heads.is_empty()
    }

    /// The frame's end: its hand-back; at a 600 s mark the lines.
    pub fn frame(&mut self, a: &Core, hb: &[Handback], end_s: f64) {
        self.acc.resize(self.links.len(), [0; 3]);
        let mut now: HashMap<u32, (u32, usize, u8)> = HashMap::with_capacity(hb.len());
        for h in hb {
            if let Some(p) = on_link(h.place) {
                now.insert(h.trip.0, p);
            }
        }
        for (k, &(s, d)) in self.links.iter().enumerate() {
            for (t, &(s1, d1, l1)) in &now {
                let was = self.prev.get(t);
                let here = s1 == s && d1 == d;
                match was {
                    Some(&(s0, d0, l0)) if s0 == s && d0 == d => {
                        if here && l0 != l1 {
                            self.acc[k][2] += 1;
                        }
                    }
                    _ if here => self.acc[k][0] += 1,
                    _ => {}
                }
            }
            for (t, &(s0, d0, _)) in &self.prev {
                if s0 == s && d0 == d && now.get(t).is_none_or(|&(s1, d1, _)| s1 != s || d1 != d) {
                    self.acc[k][1] += 1;
                }
            }
        }
        self.prev = now;
        if (end_s % 600.0).abs() > 1e-9 {
            return;
        }
        if !self.links.is_empty() {
            let mut line = format!("LINKS {end_s:.0}");
            for (k, &(s, d)) in self.links.iter().enumerate() {
                let (mut n, mut st, mut by) = (0u32, 0u32, [0u32; 4]);
                for h in hb {
                    if let Some((s1, d1, l)) = on_link(h.place) {
                        if s1 == s && d1 == d {
                            n += 1;
                            st += u32::from(h.speed_m_s < 0.05);
                            by[(l as usize).min(3)] += 1;
                        }
                    }
                }
                let [e, x, lc] = self.acc[k];
                let _ = write!(
                    line,
                    " {s}:{d} {n}/{st}[{} {} {}] {e} {x} {lc}",
                    by[0], by[1], by[2]
                );
                self.acc[k] = [0; 3];
            }
            println!("{line}");
        }
        for &(s, d) in &self.stand_links {
            stand_line(a, s, d, end_s);
        }
        for &(s, d) in &self.heads {
            head_lines(a, s, d, end_s);
        }
    }
}

/// The vehicles of node `node` by lane number: (slot, s, v, stand_s).
fn on_node(a: &Core, node: u32) -> Vec<Vec<(usize, f32, f32, f32)>> {
    let n = a.net.node_lanes[node as usize] as usize;
    let lanes: Vec<u32> = (0..n as u8).map(|k| a.net.lane_of(node, k)).collect();
    let mut by = vec![Vec::new(); n];
    for (i, v) in a.veh.iter().enumerate() {
        if v.phase == Phase::Free {
            continue;
        }
        if let Some(k) = lanes.iter().position(|&l| l == v.lane) {
            by[k].push((i, v.s, v.v, v.stand_s));
        }
    }
    by
}

fn stand_line(a: &Core, s: u32, d: usize, end_s: f64) {
    let node = Net::node_of(s as usize, dir_of(d));
    let by = on_node(a, node);
    // [long, beside moving, no wish, free, refused by code 1..=9, other]
    let mut c = [0u32; 14];
    let mut ex = String::new();
    let mut nex = 0;
    for (k, lane) in by.iter().enumerate() {
        for &(i, si, _, st) in lane {
            if st < 600.0 {
                continue;
            }
            c[0] += 1;
            let moving = |kk: usize| {
                by[kk]
                    .iter()
                    .any(|&(_, sj, vj, _)| (sj - si).abs() < 60.0 && vj > 0.5)
            };
            let beside = (k > 0 && moving(k - 1)) || (k + 1 < by.len() && moving(k + 1));
            if !beside {
                continue;
            }
            c[1] += 1;
            let (want, why, who) = a.lane_want(i);
            let slot = if want == 0 {
                2
            } else if why == 0 {
                3
            } else if (1..=9).contains(&why) {
                3 + why as usize
            } else {
                13
            };
            c[slot] += 1;
            if nex < 4 {
                nex += 1;
                let (wv, wst) = if (who as usize) < a.veh.len() {
                    (a.veh[who as usize].v, a.veh[who as usize].stand_s)
                } else {
                    (f32::NAN, f32::NAN)
                };
                let _ = write!(
                    ex,
                    " | trip {} lane {k} s {si:.0} stood {st:.0} want {want} why {why} who {} v {wv:.2} stood {wst:.0}",
                    a.veh[i].trip.trip.0,
                    if (who as usize) < a.veh.len() { a.veh[who as usize].trip.trip.0 } else { u32::MAX },
                );
            }
        }
    }
    println!(
        "STAND {end_s:.0} {s}:{d} long {} beside {} nowish {} free {} refused {:?}{ex}",
        c[0],
        c[1],
        c[2],
        c[3],
        &c[4..14]
    );
}

fn head_lines(a: &Core, s: u32, d: usize, end_s: f64) {
    let node = Net::node_of(s as usize, dir_of(d));
    let by = on_node(a, node);
    for (k, lane) in by.iter().enumerate() {
        let Some(&(i, si, vi, st)) = lane.iter().max_by(|x, y| x.1.total_cmp(&y.1)) else {
            continue;
        };
        let l = a.net.lane_of(node, k as u8);
        let trip = a.veh[i].trip.trip;
        let w = a.why(TripId(trip.0));
        let (leader, request) = w.map_or((None, String::new()), |w| {
            (w.leader, format!("{:?}", w.request))
        });
        let (want, why, who) = a.lane_want(i);
        println!(
            "HEAD {end_s:.0} {s}:{d} lane {k} n {} trip {} s {si:.1} of {:.1} v {vi:.2} stood {st:.0} leader {leader:?} lc {want}/{why}/{who} req {request}",
            lane.len(),
            trip.0,
            a.net.lanes[l as usize].length,
        );
    }
}

/// `--sig-watch J,SEG:DIR`: a tick hook printing every phase change of junction J's signal.
pub fn sig_hook(a: &Core, junction: u32, count: (u32, usize), s0: f64) -> traffic_core::TickHook {
    let k = (0..a.net.junction_ids.len())
        .find(|&k| a.net.junction_ids[k] == junction)
        .expect("--sig-watch: the junction");
    let sig = a.net.junctions[k].signal as usize;
    assert!(
        sig < a.sig.len(),
        "--sig-watch: junction {junction} has no signal"
    );
    let node = Net::node_of(count.0 as usize, dir_of(count.1));
    let mut last = a.sig[sig];
    Box::new(move |c: &Core| {
        let st = c.sig[sig];
        if st.phase != last.phase {
            let by = on_node(c, node);
            let n: usize = by.iter().map(Vec::len).sum();
            let standing: usize = by
                .iter()
                .map(|l| l.iter().filter(|x| x.2 < 0.05).count())
                .sum();
            println!(
                "SIG {:.0} {:?} -> {:?} in_phase {:.0} since {:.0} {:.0} latched {} {} on {}:{} {n}/{standing}",
                c.now().as_secs_f64() + s0,
                last.phase,
                st.phase,
                last.in_phase_s,
                last.since_presence_s[0],
                last.since_presence_s[1],
                last.latched[0].0,
                last.latched[1].0,
                count.0,
                count.1,
            );
        }
        last = st;
    })
}

/// The trips of the frontmost vehicle of each lane of `seg:dir`.
pub fn heads_of(a: &Core, s: u32, d: usize) -> Vec<u32> {
    let node = Net::node_of(s as usize, dir_of(d));
    on_node(a, node)
        .iter()
        .filter_map(|lane| {
            lane.iter()
                .max_by(|x, y| x.1.total_cmp(&y.1))
                .map(|&(i, ..)| a.veh[i].trip.trip.0)
        })
        .collect()
}

/// `--green-heads`: per junction id, the lane heads standing (slower than 0.05 m/s) within
/// 5 m of their signalled line while their group is green, and the frames with any.
/// `at`: a head counts within `at.0` m of its line and below `at.1` m/s.
pub fn green_heads(a: &Core, tally: &mut HashMap<u32, (u64, u64)>, at: (f32, f32)) {
    let mut head: HashMap<u32, (f32, f32)> = HashMap::new();
    for v in &a.veh {
        if v.phase == Phase::Free || v.lane as usize >= a.net.lanes.len() {
            continue;
        }
        let e = head.entry(v.lane).or_insert((f32::NEG_INFINITY, 0.0));
        if v.s > e.0 {
            *e = (v.s, v.v);
        }
    }
    let mut seen: HashMap<u32, u64> = HashMap::new();
    for (&l, &(s, v)) in &head {
        let ln = &a.net.lanes[l as usize];
        if ln.node == u32::MAX || ln.junction == u32::MAX || v >= at.1 || s < ln.length - at.0 {
            continue;
        }
        if a.net.node_control[ln.node as usize] != traffic_contract::Control::Signal {
            continue;
        }
        let sig = a.net.junctions[ln.junction as usize].signal;
        if sig as usize >= a.sig.len() {
            continue;
        }
        let g = a.net.node_group[ln.node as usize] as usize;
        if a.sig[sig as usize].lights[g.min(1)] == traffic_contract::Light::Green {
            *seen
                .entry(a.net.junction_ids[ln.junction as usize])
                .or_default() += 1;
        }
    }
    for (j, n) in seen {
        let e = tally.entry(j).or_default();
        e.0 += n;
        e.1 += 1;
    }
}

/// L2 (the mock against its recording): vehicle-frames on the roads, by place, by hour, by
/// trip and by segment direction (`--long-cut`). Places: 0 segments 31 and 28 in direction
/// a to b (the region's entry points); 1 the same segments the other way; 2 a road lane
/// ending at junction 158, 131, 314, 136 or 137; 3 any other road lane; 4 a junction's box.
/// A vehicle on a lot curve is not counted.
#[derive(Default)]
pub struct LongCut {
    pub frames: u64,
    pub by_hour: Vec<[u64; 5]>,
    pub standing_by_hour: Vec<u64>,
    pub last100_by_hour: Vec<u64>,
    pub by_trip: HashMap<u32, [u32; 5]>,
    pub by_trip_node: HashMap<(u32, u32), u32>,
    /// Trips waiting at their origin (off the road), summed over frames by hour: those that
    /// start on 31 a to b, on 28 a to b, elsewhere.
    pub wait_by_hour: Vec<[u64; 4]>,
}

pub const LONG_CUT_FIVE: [u32; 5] = [158, 131, 314, 136, 137];

impl LongCut {
    /// One frame's end at time `t` (s).
    pub fn frame(&mut self, a: &Core, t: f64) {
        self.frames += 1;
        let h = ((t - 21_600.0) / 3600.0).floor().max(0.0) as usize;
        if self.by_hour.len() <= h {
            self.by_hour.resize(h + 1, [0; 5]);
            self.standing_by_hour.resize(h + 1, 0);
            self.last100_by_hour.resize(h + 1, 0);
        }
        for v in &a.veh {
            if v.phase == Phase::Free || v.lane as usize >= a.net.lanes.len() {
                continue;
            }
            let ln = &a.net.lanes[v.lane as usize];
            if ln.is_lot() {
                continue;
            }
            let trip = v.trip.trip.0;
            let (place, node) = if ln.is_box() {
                (4, u32::MAX)
            } else {
                let seg = a.net.segment_ids[a.net.node_segment[ln.node as usize] as usize];
                let dir = ln.node % 2;
                let j = if ln.junction == u32::MAX {
                    u32::MAX
                } else {
                    a.net.junction_ids[ln.junction as usize]
                };
                let p = if seg == 31 || seg == 28 {
                    dir as usize
                } else if LONG_CUT_FIVE.contains(&j) {
                    if v.s >= ln.length - 100.0 {
                        self.last100_by_hour[h] += 1;
                    }
                    2
                } else {
                    3
                };
                (p, ln.node)
            };
            self.by_hour[h][place] += 1;
            if v.v < 0.1 {
                self.standing_by_hour[h] += 1;
            }
            self.by_trip.entry(trip).or_default()[place] += 1;
            *self.by_trip_node.entry((trip, node)).or_default() += 1;
        }
    }

    /// One frame's waiting trips at time `t` (s).
    pub fn waiting(&mut self, t: f64, w: [u32; 4]) {
        let h = ((t - 21_600.0) / 3600.0).floor().max(0.0) as usize;
        if self.wait_by_hour.len() <= h {
            self.wait_by_hour.resize(h + 1, [0; 4]);
        }
        for i in 0..4 {
            self.wait_by_hour[h][i] += w[i] as u64;
        }
    }

    /// The tables, `dt` s a frame.
    pub fn report(&self, a: &Core, dt: f64) -> String {
        let mut s = String::new();
        let vh = |f: u64| f as f64 * dt / 3600.0;
        let names = [
            "entry31_28_ab",
            "seg31_28_ba",
            "approach_five",
            "elsewhere",
            "box",
        ];
        let mut tot = [0u64; 5];
        for r in &self.by_hour {
            for i in 0..5 {
                tot[i] += r[i];
            }
        }
        let all: u64 = tot.iter().sum();
        let stand: u64 = self.standing_by_hour.iter().sum();
        let _ = writeln!(
            s,
            "LONGCUT vehicle_hours {:.0} standing_share {:.3} | {}",
            vh(all),
            stand as f64 / all.max(1) as f64,
            (0..5)
                .map(|i| format!("{} {:.0}", names[i], vh(tot[i])))
                .collect::<Vec<_>>()
                .join(" ")
        );
        let per_h = 3600.0 / dt;
        for (h, r) in self.by_hour.iter().enumerate() {
            let n: u64 = r.iter().sum();
            let _ = writeln!(
                s,
                "LONGCUT_HOUR {:02} on_road {:.0} standing {:.0} | {} | last100_five {:.0}",
                (6 + h) % 24,
                n as f64 / per_h,
                self.standing_by_hour[h] as f64 / per_h,
                r.iter()
                    .map(|&x| format!("{:.0}", x as f64 / per_h))
                    .collect::<Vec<_>>()
                    .join(" "),
                self.last100_by_hour[h] as f64 / per_h
            );
        }
        let mut wt = [0u64; 4];
        for (h, r) in self.wait_by_hour.iter().enumerate() {
            for i in 0..4 {
                wt[i] += r[i];
            }
            let _ = writeln!(
                s,
                "LONGCUT_WAIT {:02} start_31_ab {:.0} start_28_ab {:.0} other {:.0} | no_seat {:.0}",
                (6 + h) % 24,
                r[0] as f64 / per_h,
                r[1] as f64 / per_h,
                r[2] as f64 / per_h,
                r[3] as f64 / per_h
            );
        }
        let _ = writeln!(
            s,
            "LONGCUT_WAIT_VH start_31_ab {:.0} start_28_ab {:.0} other {:.0} | no_seat {:.0}",
            vh(wt[0]),
            vh(wt[1]),
            vh(wt[2]),
            vh(wt[3])
        );
        let mut times: Vec<u64> = self
            .by_trip
            .values()
            .map(|x| x.iter().map(|&y| y as u64).sum())
            .collect();
        times.sort_unstable();
        let n = times.len().max(1);
        let q = |f: f64| times[((f * n as f64) as usize).min(n - 1)] as f64 * dt;
        let _ = writeln!(
            s,
            "LONGCUT_TRIPS {} time_on_road_s p50 {:.0} p90 {:.0} p99 {:.0} mean {:.0}",
            times.len(),
            q(0.5),
            q(0.9),
            q(0.99),
            all as f64 * dt / n as f64
        );
        for lim in [3600.0, 7200.0, 14_400.0] {
            let mut cnt = 0;
            let mut by = [0u64; 5];
            for x in self.by_trip.values() {
                let f: u64 = x.iter().map(|&y| y as u64).sum();
                if f as f64 * dt > lim {
                    cnt += 1;
                    for i in 0..5 {
                        by[i] += x[i] as u64;
                    }
                }
            }
            let b: u64 = by.iter().sum();
            let _ = writeln!(
                s,
                "LONGCUT_LONG >{}h trips {} ({:.1} %) their_vh {:.0} ({:.1} %) | {}",
                lim / 3600.0,
                cnt,
                100.0 * cnt as f64 / n as f64,
                vh(b),
                100.0 * b as f64 / all.max(1) as f64,
                (0..5)
                    .map(|i| format!("{} {:.0}", names[i], vh(by[i])))
                    .collect::<Vec<_>>()
                    .join(" ")
            );
        }
        let mut node_all: HashMap<u32, u64> = HashMap::new();
        let mut node_long: HashMap<u32, u64> = HashMap::new();
        for (&(trip, node), &f) in &self.by_trip_node {
            *node_all.entry(node).or_default() += f as u64;
            let tf: u64 = self.by_trip[&trip].iter().map(|&y| y as u64).sum();
            if tf as f64 * dt > 7200.0 {
                *node_long.entry(node).or_default() += f as u64;
            }
        }
        let name = |node: u32| {
            if node == u32::MAX {
                "box".to_string()
            } else {
                let seg = a.net.segment_ids[a.net.node_segment[node as usize] as usize];
                format!(
                    "({seg}, {})",
                    if node.is_multiple_of(2) { "ab" } else { "ba" }
                )
            }
        };
        let mut v: Vec<(u32, u64)> = node_all.into_iter().collect();
        v.sort_by(|x, y| y.1.cmp(&x.1).then(x.0.cmp(&y.0)));
        for (node, f) in v.iter().take(15) {
            let _ = writeln!(
                s,
                "LONGCUT_TOP {} {:.0} vh ({:.1} %) long {:.0}",
                name(*node),
                vh(*f),
                100.0 * *f as f64 / all.max(1) as f64,
                vh(node_long.get(node).copied().unwrap_or(0))
            );
        }
        s
    }
}
