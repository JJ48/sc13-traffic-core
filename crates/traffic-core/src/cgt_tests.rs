//! Continuous Green T (N1, `mov_cgt`) on a T-junction with a three-lane avenue
//! (`tests/common/tee.rs`): the live v1.0 city had avenue cars run a red through the side
//! road's green left turn, lane after lane of them, because a movement that the stem's left
//! only crosses passed for one it only merges with.
use traffic_contract::{embedded::*, *};

use crate::rules::Rules;
use crate::state::Phase;
use crate::{Config, Core};

#[path = "../tests/common/tee.rs"]
mod tee;

use tee::{Shape, EAST, STEM, WEST};
use Direction::{AToB, BToA};

fn core(s: Shape, flow_pack: u8) -> (Core, Network) {
    let net = tee::network(s);
    let mut c = Core::new(Config::host_default(1, 1024, 1), Rules::host_default());
    c.p.flow_pack = flow_pack;
    c.p.s_queue = 2.0;
    c.set_own_routes(12);
    c.set_hold_arrivals(true);
    c.set_own_signals(&tee::signals(&net));
    c.build_embedded(&net, &LaneLengths::default());
    c.take_over(c.clock(), &[]);
    (c, net)
}

/// The avenue's movements at the signal: (approach, lane, exit) of those with CGT.
fn cgt_of(c: &Core, s: Shape) -> Vec<(u32, u8, u32)> {
    let of = |n: u32| {
        [WEST, EAST, STEM]
            .into_iter()
            .find(|&r| tee::ix(s, r) == n / 2)
    };
    let mut v: Vec<_> = (0..c.net.movements.len())
        .filter(|&m| c.mov_cgt[m])
        .map(|m| {
            let mv = &c.net.movements[m];
            let (f, t) = (
                &c.net.lanes[mv.from_lane as usize],
                &c.net.lanes[mv.to_lane as usize],
            );
            (of(f.node).unwrap(), f.lane_no, of(t.node).unwrap())
        })
        .collect();
    v.sort_unstable();
    v
}

#[test]
fn only_what_nothing_out_of_the_stem_meets_is_cgt() {
    // The stem's left ends in the first westbound lane: the second and the third are clear of
    // it, and so is the right turn into the stem. No eastbound lane goes straight on: the left
    // crosses all three.
    let s = Shape::default();
    let right = (WEST, 2, STEM);
    assert_eq!(
        cgt_of(&core(s, 1).0, s),
        [right, (EAST, 1, WEST), (EAST, 2, WEST)]
    );
    // A second left into the second lane takes that one too.
    let s = Shape {
        dual_left: true,
        ..s
    };
    assert_eq!(cgt_of(&core(s, 1).0, s), [right, (EAST, 2, WEST)]);
}

#[derive(Debug, Default)]
struct Seen {
    /// Fronts over the avenue's line while the stem was green, eastbound and westbound, by lane.
    in_stem_green: [[u32; 3]; 2],
    /// Stem cars through the junction, and the longest one stood on its green, s.
    stem_through: u32,
    stem_stood_s: f32,
}

/// A steady avenue both ways in every lane, a car every `stem_s` out of the stem's inner lane
/// for the left turn, for `secs`.
fn run(flow_pack: u8, stem_s: u32, secs: u32) -> (Seen, Core) {
    let s = Shape::default();
    let (mut c, _net) = core(s, flow_pack);
    let mut out = Seen::default();
    let mut id = 1;
    let mut lane_of = std::collections::HashMap::new();
    let mut stood = std::collections::HashMap::new();
    let (east, west, stem) = (
        tee::node(s, WEST, AToB),
        tee::node(s, EAST, BToA),
        tee::node(s, STEM, AToB),
    );
    let mut hb = Vec::new();
    for t in (0..secs).step_by(2) {
        c.begin_frame(&[], &[]);
        for h in &hb {
            let h: &Handback = h;
            if let Place::Road {
                segment,
                offset_m,
                direction,
                ..
            } = h.place
            {
                let out_e = segment == tee::ix(s, EAST) && direction == AToB;
                let out_w = segment == tee::ix(s, WEST) && direction == BToA;
                if (out_e || out_w) && offset_m > 100.0 {
                    c.take_off(h.trip);
                }
            }
        }
        let mut put = |c: &mut Core, from: (u32, Direction, u8, f32), to| {
            let l = c.net.lane_of(tee::node(s, from.0, from.1), from.2);
            let clear = c.veh.iter().all(|v| {
                v.phase != Phase::Driving || v.lane != l || v.s - v.trip.vehicle.length_m > 16.0
            });
            if clear {
                c.put(&tee::vehicle(s, id, 5.78, from, to)).unwrap();
                id += 1;
            }
        };
        if t % 12 == 0 {
            for k in 0..3 {
                put(&mut c, (WEST, AToB, k, 8.0), (EAST, AToB, 250.0));
                put(&mut c, (EAST, BToA, k, 8.0), (WEST, BToA, 250.0));
            }
        }
        if t % stem_s == 0 {
            put(&mut c, (STEM, AToB, 0, 8.0), (WEST, BToA, 250.0));
        }
        let green = c.sig[0].lights[1] == Light::Green;
        c.advance(SimDuration(2_000_000));
        c.check_invariants().unwrap();
        hb.clear();
        c.handback(&mut hb);
        for v in c.veh.iter().filter(|v| v.phase == Phase::Driving) {
            let l = &c.net.lanes[v.lane as usize];
            let was = lane_of.insert(v.trip.trip.0, v.lane);
            if l.is_box() && was != Some(v.lane) {
                let from = &c.net.lanes[c.net.movements[l.movement as usize].from_lane as usize];
                if from.node == stem {
                    out.stem_through += 1;
                } else if green {
                    let way = usize::from(from.node == west);
                    assert!(way == 1 || from.node == east);
                    out.in_stem_green[way][from.lane_no as usize] += 1;
                }
            }
            if l.node == stem {
                let x = stood.entry(v.trip.trip.0).or_insert(0.0f32);
                let head = l.length - v.s < c.p.stop_zone_m && v.v < c.p.standing_speed;
                *x = if head && green { *x + 2.0 } else { 0.0 };
                out.stem_stood_s = out.stem_stood_s.max(*x);
            }
        }
    }
    (out, c)
}

/// No car crosses the stem's green left turn, none keeps it waiting; the two westbound lanes
/// it never meets go on. Before, with a stem car every 30 s, 30 eastbound cars went through its
/// green in 100 minutes (none counted on red), and a stem car stood 126 s on it.
#[test]
fn the_side_roads_green_belongs_to_its_left_turn() {
    for stem_s in [10, 30, 60, 90] {
        let (r, c) = run(1, stem_s, 6000);
        let [east, west] = r.in_stem_green;
        let st = &c.output().stats;
        println!("every {stem_s} s: {r:?}, {} under CGT", st.cgt_entries);
        assert_eq!(east, [0; 3], "through the stem's green left turn: {r:?}");
        assert_eq!(west[0], 0, "into the lane it ends in: {r:?}");
        assert!(west[1] > 50 && west[2] > 50, "{r:?}");
        assert_eq!(st.red_crossings, 0);
        assert!(st.cgt_entries >= u64::from(west[1] + west[2]));
        assert!(r.stem_through >= (4800 / stem_s).min(180), "{r:?}");
        assert!(r.stem_stood_s <= 4.0, "{r:?}");
    }
}

/// Without the flow pack there is no CGT, and nothing is counted as it.
#[test]
fn without_the_flow_pack_there_is_none() {
    let (r, c) = run(2, 10, 3000);
    assert_eq!(r.in_stem_green, [[0; 3]; 2]);
    let st = &c.output().stats;
    assert_eq!((st.cgt_entries, st.red_crossings), (0, 0));
}

/// Under a box hold a CGT movement is an entry on red as any other: none is given.
#[test]
fn a_box_hold_stops_it() {
    let (_, mut c) = run(1, 10, 600);
    let m = (0..c.mov_cgt.len() as u32)
        .find(|&m| c.mov_cgt[m as usize])
        .unwrap();
    c.sig[0].lights = [Light::Red, Light::Green];
    assert!(c.cgt_open(m) && c.cgt_keeps(m));
    c.sig_hold[0] = true;
    assert!(!c.cgt_open(m) && !c.cgt_keeps(m));
}

/// CONTRACT 23.47: a right given before the light turns, for the green to come (a left released
/// in the all-red, 17.3), keeps that green: its holder asks no more, and is still to be served.
#[test]
fn a_right_for_the_green_to_come_keeps_the_road_waiting() {
    let shape = Shape::default();
    let (mut c, _) = core(shape, 1);
    let stem = tee::node(shape, STEM, AToB);
    let m = c.net.movements_of_lane(c.net.lane_of(stem, 0))[0] as usize;
    assert!(!c.approached(0, 1));
    c.lists.occupants[m] = 1;
    assert!(c.approached(0, 1) && !c.approached(0, 0));
    // A Continuous Green T movement needs no green.
    c.lists.occupants[m] = 0;
    let through = c.mov_cgt.iter().position(|&x| x).unwrap();
    c.lists.occupants[through] = 1;
    assert!(!c.approached(0, 0));
}
