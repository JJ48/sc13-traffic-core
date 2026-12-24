//! A side road's green for nobody (the live v1.0 city): its one car stood at the red, called the
//! signal, turned right on the red, and 32 s of green came for the empty road. The demand of a
//! red group now lasts while someone is there for it, and a green that ended for one who has
//! left since comes back (flow pack). The T-junction of `common/tee.rs`.
#[path = "common/tee.rs"]
mod tee;

use tee::{Shape, EAST, STEM, WEST};
use traffic_contract::{embedded::*, *};
use traffic_core::rules::Rules;
use traffic_core::state::Phase;
use traffic_core::{Config, Core};
use Direction::{AToB, BToA};

struct Seen {
    /// The stem's greens: cars that went into the junction in each (its yellow included).
    greens: Vec<u32>,
    on_red: u64,
    avenue: u32,
}

/// An avenue car every `avenue_s` in each lane but the eastbound kerb lane, and the stem's cars:
/// (at s, right turn).
fn run(flow_pack: u8, avenue_s: u32, stem: &[(u32, bool)], secs: u32) -> Seen {
    let s = Shape::default();
    let net = tee::network(s);
    let mut c = Core::new(Config::host_default(1, 1024, 1), Rules::host_default());
    c.p.flow_pack = flow_pack;
    c.p.s_queue = 2.0;
    c.set_own_routes(12);
    c.set_hold_arrivals(true);
    c.set_own_signals(&tee::signals(&net));
    c.build_embedded(&net, &LaneLengths::default());
    c.take_over(c.clock(), &[]);
    let mut out = Seen {
        greens: Vec::new(),
        on_red: 0,
        avenue: 0,
    };
    let (mut id, mut was, mut hb) = (1, Light::Red, Vec::<Handback>::new());
    let stem_node = tee::node(s, STEM, AToB);
    let mut in_box = std::collections::HashSet::new();
    for t in (0..secs).step_by(2) {
        c.begin_frame(&[], &[]);
        for h in &hb {
            let Place::Road {
                segment,
                direction,
                offset_m,
                ..
            } = h.place
            else {
                continue;
            };
            let away = [(EAST, AToB), (WEST, BToA)].map(|(r, d)| (tee::ix(s, r), d));
            if away.contains(&(segment, direction)) && offset_m > 100.0 {
                c.take_off(h.trip);
            }
        }
        let mut put = |from, to| {
            c.put(&tee::vehicle(s, id, 5.78, from, to)).unwrap();
            id += 1;
        };
        if t % avenue_s == 0 {
            for k in 0..3 {
                if k < 2 {
                    put((WEST, AToB, k, 8.0), (EAST, AToB, 250.0));
                }
                put((EAST, BToA, k, 8.0), (WEST, BToA, 250.0));
            }
        }
        for &(_, right) in stem.iter().filter(|x| x.0 / 2 * 2 == t) {
            let to = if right {
                (EAST, AToB, 250.0)
            } else {
                (WEST, BToA, 250.0)
            };
            put((STEM, AToB, u8::from(right), 180.0), to);
        }
        c.advance(SimDuration(2_000_000));
        c.check_invariants().unwrap();
        hb.clear();
        c.handback(&mut hb);
        let now = c.sig[0].lights[1];
        if now == Light::Green && was != Light::Green {
            out.greens.push(0);
        }
        was = now;
        for v in c.veh.iter().filter(|v| v.phase == Phase::Driving) {
            let l = &c.net.lanes[v.lane as usize];
            if l.is_box() && in_box.insert(v.trip.trip.0) {
                let from = c.net.movements[l.movement as usize].from_lane;
                if c.net.lanes[from as usize].node != stem_node {
                    out.avenue += 1;
                } else if now != Light::Red {
                    let g = out.greens.last_mut().unwrap();
                    *g += 1;
                }
            }
        }
    }
    let st = &c.output().stats;
    assert_eq!(st.red_crossings, 0);
    out.on_red = st.right_turns_on_red;
    out
}

#[test]
fn one_that_turned_right_on_red_leaves_no_green_behind() {
    for avenue_s in [12, 16, 24] {
        let r = run(1, avenue_s, &[(60, true), (500, true)], 1200);
        assert_eq!(r.on_red, 2);
        assert_eq!(r.greens, [], "an avenue car every {avenue_s} s");
        assert!(r.avenue > 200);
        // Without the flow pack the call stays, as before.
        let r = run(2, avenue_s, &[(60, true), (500, true)], 1200);
        assert!(r.greens.contains(&0), "{:?}", r.greens);
    }
}

#[test]
fn one_that_still_waits_gets_its_green() {
    // A left turn alone, then one beside a right turn that goes on the red.
    let r = run(1, 12, &[(60, false), (500, true), (500, false)], 1200);
    assert_eq!(r.on_red, 1);
    assert_eq!(r.greens, [1, 1]);
}
