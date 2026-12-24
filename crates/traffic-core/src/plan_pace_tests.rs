//! Route pacing (`FLOW_PLAN_PACE`), with the step's own state:
//!
//! - Every ask's order key is its own tick less a bounded lead (`tick::pace_key`): a steady
//!   stream of lot asks, more than the pace serves, cannot hold an older origin or road ask
//!   back without end. Before, every lot ask was keyed 0 and such an ask waited for ever.
//! - Only a vehicle standing at the end of its lot's exit curve is in the first class; one
//!   still driving along the curve counts as moving (`Core::lot_exit_blocked`).
//! - `Core::pace_held`, the held ticks in a row, is per ask: it goes back to 0 when the ask
//!   stops being eligible, when the trip ends, and when its slot is taken by a new trip.
use traffic_contract::*;

use crate::rear_hold_tests::common;

use crate::rules::Rules;
use crate::state::{flag, Phase};
use crate::tick::{pace_key, PACE_LOT_EXIT, PACE_MOVING, PACE_ORIGIN};
use crate::{Config, Core, FLOW_PLAN_PACE};

/// A pacing tick as `schedule_jobs` makes it, on `(key, id)` pairs: the `pace` least go.
fn serve(asks: &mut Vec<(u64, u64, u8)>, pace: usize) -> Vec<(u64, u64, u8)> {
    asks.sort_unstable_by_key(|&(k, id, _)| (k, id));
    let n = pace.min(asks.len());
    asks.drain(..n).collect()
}

/// `LOT_RATE` lot asks a tick (more than the pace serves) from tick `T0` on; one origin ask
/// and one moving ask made at `T0`. The ticks until each of those two is served, under the
/// key `key(asked, class)`, if within `limit` ticks.
fn stream(key: impl Fn(u64, u8) -> u64, limit: u64) -> (Option<u64>, Option<u64>) {
    const T0: u64 = 1_000;
    const LOT_RATE: u64 = 30;
    let mut asks: Vec<(u64, u64, u8)> = Vec::new();
    let mut next_id = 1_000_000u64;
    // The two watched asks have the highest ids: ties go against them.
    asks.push((key(T0, PACE_ORIGIN), u64::MAX, PACE_ORIGIN));
    asks.push((key(T0, PACE_MOVING), u64::MAX - 1, PACE_MOVING));
    let (mut origin, mut moving) = (None, None);
    for t in T0..T0 + limit {
        for _ in 0..LOT_RATE {
            asks.push((key(t, PACE_LOT_EXIT), next_id, PACE_LOT_EXIT));
            next_id += 1;
        }
        for (_, id, _) in serve(&mut asks, FLOW_PLAN_PACE) {
            if id == u64::MAX {
                origin.get_or_insert(t - T0);
            } else if id == u64::MAX - 1 {
                moving.get_or_insert(t - T0);
            }
        }
        if origin.is_some() && moving.is_some() {
            break;
        }
    }
    (origin, moving)
}

#[test]
fn a_steady_stream_of_lot_asks_cannot_hold_an_older_ask_back_for_ever() {
    let lead = 30u64; // `PLAN_PACE_LEAD_S` at 1 s ticks
    let (origin, moving) = stream(|t, c| pace_key(t, c, lead), 5_000);
    println!("bounded keys: origin served after {origin:?} ticks, moving after {moving:?}");
    // The lot asks keyed before the origin ask are those made less than `2 * lead` ticks after
    // it (`2 * lead * 30` of them), `FLOW_PLAN_PACE` a tick; the moving ask's, `lead` ticks.
    let bound = |l: u64| (l * 30).div_ceil(FLOW_PLAN_PACE as u64) + 1;
    let origin = origin.expect("the origin ask is served");
    let moving = moving.expect("the moving ask is served");
    assert!(origin <= bound(2 * lead), "origin waited {origin} ticks");
    assert!(moving <= bound(lead), "moving waited {moving} ticks");
    // The negative check: the earlier rule (every lot ask keyed 0, a moving one `lead` ticks
    // early) never serves either while the stream lasts.
    let old = |t: u64, c: u8| match c {
        PACE_LOT_EXIT => 0,
        PACE_MOVING => t.saturating_sub(lead),
        _ => t,
    };
    let (o, m) = stream(old, 2_000);
    println!("the old keys: origin {o:?}, moving {m:?}");
    assert_eq!((o, m), (None, None), "the old rule starves them");
}

#[test]
fn the_keys_keep_the_old_order_otherwise() {
    // At one tick: a blocked lot exit first, then a moving vehicle, then an origin.
    let (t, lead) = (500u64, 30u64);
    assert!(pace_key(t, PACE_LOT_EXIT, lead) < pace_key(t, PACE_MOVING, lead));
    assert!(pace_key(t, PACE_MOVING, lead) < pace_key(t, PACE_ORIGIN, lead));
    // A moving ask `lead` older than a lot ask goes first; an origin ask `2 * lead` older.
    assert!(pace_key(t - lead - 1, PACE_MOVING, lead) < pace_key(t, PACE_LOT_EXIT, lead));
    assert!(pace_key(t - 2 * lead - 1, PACE_ORIGIN, lead) < pace_key(t, PACE_LOT_EXIT, lead));
}

/// A 4 x 4 grid, lots at every building, `n` trips added at once (each from a lot), flow pack
/// on, pacing `pace`.
fn burst(n: u32, pace: usize) -> Core {
    let mut g = common::grid(4, 4, 124.0, 1, &[], false);
    common::add_lots(&mut g.net, 1);
    let mut core = Core::new(
        Config {
            tick_s: 1.0,
            threads: 1,
            max_vehicles: 256,
            ..Config::default()
        },
        Rules::standin(),
    );
    core.p.flow_pack = 1;
    core.plan_pace = pace;
    core.rebuild(&g.net);
    for gi in 0..g.net.seat_groups.len() as u32 {
        core.set_free_seats(SimTime(0), gi, 50).unwrap();
    }
    let nb = g.net.buildings.len() as u32;
    for k in 0..n {
        let (o, d) = (k % nb, (k * 7 + 3) % nb);
        core.add_trip(
            SimTime(0),
            &common::trip(k, o, &[if d == o { (d + 1) % nb } else { d }], 12.0),
        )
        .unwrap();
    }
    core
}

fn tick(core: &mut Core) {
    core.step(SimDuration::from_secs_f64(1.0), &mut common::AcceptAll);
    if let Err(e) = core.check_invariants() {
        panic!("{e}");
    }
    common::remove_ended(core);
}

/// The slot held longest by the pacing, and its count.
fn most_held(core: &Core) -> (usize, u16) {
    let (i, &h) = core
        .pace_held
        .iter()
        .enumerate()
        .max_by_key(|&(i, &h)| (h, std::cmp::Reverse(i)))
        .expect("slots");
    (i, h)
}

#[test]
fn the_held_count_is_per_ask() {
    // One job a tick: the burst's asks are held tick after tick.
    let mut core = burst(40, 1);
    for _ in 0..5 {
        tick(&mut core);
    }
    let (i, h) = most_held(&core);
    assert!(h >= 4, "asks held: {h}");
    assert!(core.veh[i].flags & flag::NEEDS_PLAN != 0);

    // (a) The ask stops being eligible (its plan is no longer wanted): its count goes.
    core.veh[i].flags &= !flag::NEEDS_PLAN;
    tick(&mut core);
    assert_eq!(core.pace_held[i], 0, "an ask no longer made is not held");

    // (b) A held trip ends (taken off by the host) and its slot is taken by a new trip: the
    // new trip's ask starts from 0, not from the old trip's count.
    let (j, h) = most_held(&core);
    assert!(h >= 4);
    let trip = core.veh[j].trip.trip.0;
    let now = core.now();
    core.remove_trip(now, VehicleSlot(j as u32)).unwrap();
    tick(&mut core);
    assert!(
        core.veh[j].phase == Phase::Free || core.veh[j].trip.trip.0 != trip,
        "the trip was taken off"
    );
    assert_eq!(core.pace_held[j], 0, "the freed slot keeps no count");
    let nb = 32u32;
    let s = core
        .add_trip(core.now(), &common::trip(9_999, 0, &[nb / 2], 12.0))
        .unwrap();
    assert_eq!(s.0 as usize, j, "the new trip takes the freed slot");
    tick(&mut core);
    assert!(
        core.pace_held[j] <= 1,
        "a new trip's ask starts from 0: {}",
        core.pace_held[j]
    );
}

#[test]
fn only_a_vehicle_standing_at_its_exit_curves_end_goes_first() {
    let mut core = burst(1, FLOW_PLAN_PACE);
    // Its lot's exit curve: driving along it, then standing at its end.
    let mut seen = (false, false);
    for _ in 0..200 {
        tick(&mut core);
        let Some(i) = core
            .veh
            .iter()
            .position(|v| v.trip.trip.0 == 0 && v.phase == Phase::InLot)
        else {
            continue;
        };
        let v = core.veh[i];
        let l = &core.net.lanes[v.lane as usize];
        let blocked = core.lot_exit_blocked(&v);
        if v.v >= core.p.standing_speed || l.length - v.s >= core.p.stop_zone_m {
            assert!(!blocked, "still driving along the curve: not blocked");
            seen.0 = true;
        } else {
            assert!(blocked, "standing at the curve's end: blocked");
            seen.1 = true;
        }
    }
    assert!(seen.0, "the vehicle was seen driving along its exit curve");
}
