//! CONTRACT 19.6 corrected (2026-12-08): a ring's edge is judged by the head that waits, not
//! by the asker. The case is the mock host's day a, seed 1, with the writer
//! (`docs/l2/embedded_day.md`, "Why 19.6 did not stop the two-lane ring from closing"): at
//! 50,890 s trip 1629 on 133:BA:0 asked straight at junction 135 into 132:BA:0 (B). The
//! grant would leave B 5.4 m. 1629 needs 5.2 m, so 19.6 as first built made no walk. B's head
//! 5500 waits for 132:AB:0 (A: 2.5 m left, it needs 9.0 m), and A's head 12145 waits for B and
//! needs 8.9 m: the grant closes the two-lane ring and must be refused.
use traffic_core::junction::{ring_walk, ring_walk_due, WalkHead};
use traffic_core::rules::NONE;
use traffic_core::StepParams;

/// Lanes: 0 is 132:AB:0 (A), 1 is 132:BA:0 (B), 2 is the asker's 133:BA:0.
const A: u32 = 0;
const B: u32 = 1;
const ASKER_LANE: u32 = 2;
/// 132's lanes are 26.6 m long.
const LANE_M: f32 = 26.6;

fn heads(b_head_stops: bool) -> impl Fn(u32) -> Option<WalkHead> {
    move |l| match l {
        // B's head 5500 wants A: 2.5 m left, it needs 9.0 m.
        B => Some(WalkHead {
            stops: b_head_stops,
            wants: A,
            room: 2.5,
            need: 9.0,
        }),
        // A's head 12145 wants B and needs 8.9 m; B's room now is before the grant.
        A => Some(WalkHead {
            stops: false,
            wants: B,
            room: 9.0 + 5.2,
            need: 8.9,
        }),
        _ => None,
    }
}

/// The asker as the mock host's standing gap gives it (3.0 m): 1629 needs 5.2 m, a 2.2 m
/// vehicle.
fn params() -> StepParams {
    StepParams {
        s_queue: 3.0,
        ..StepParams::default()
    }
}

#[test]
fn the_grant_at_50890_is_walked_and_refused() {
    let p = params();
    let asker_m = 5.2 - p.s_queue;
    let after = 5.4;
    // As first built: walked only if no room is left for the asker's own length.
    assert!(after >= asker_m + p.s_queue, "the old test made no walk");
    // Corrected: walked while less room is left than the longest vehicle needs.
    assert!(ring_walk_due(&p, asker_m, LANE_M, after));
    let mut out = [NONE; 4];
    let n = ring_walk(B, B, after, &mut out, heads(false)).expect("the walk comes back to B");
    assert_eq!(&out[..n], &[A]);
    // The asker's own lane is not on the ring: the grant closes it from outside: refused.
    assert!(!out[..n].contains(&ASKER_LANE));
}

/// Four seconds before (50,886) trip 1614 was granted the same movement, leaving 9.1 m: room
/// for 12145 (8.9 m). The walk is made (9.1 m is less than the longest vehicle needs) and
/// does not close: the grant stands.
#[test]
fn the_grant_at_50886_leaves_room_for_the_waiting_head() {
    let p = params();
    assert!(ring_walk_due(&p, 8.8 - p.s_queue, LANE_M, 9.1));
    let mut out = [NONE; 4];
    assert_eq!(ring_walk(B, B, 9.1, &mut out, heads(false)), None);
}

/// The stops found right by 19.6's text stay: B's head holding a grant (leaving) stops the
/// walk (50,850: trip 5500's right turn into 132:BA:0 while 1627 left for 128).
#[test]
fn a_head_holding_a_grant_stops_the_walk() {
    let mut out = [NONE; 4];
    assert_eq!(ring_walk(B, B, 1.8, &mut out, heads(true)), None);
}

/// No walk when the grant leaves room for the longest vehicle (12.1 m and the gap), and never
/// more asked of a lane than its length.
#[test]
fn the_walk_is_due_below_the_longest_vehicle() {
    let p = params();
    assert!(!ring_walk_due(&p, 2.2, LANE_M, 15.2));
    assert!(ring_walk_due(&p, 2.2, LANE_M, 15.0));
    assert!(ring_walk_due(&p, 2.2, 10.0, 9.9));
    assert!(!ring_walk_due(&p, 2.2, 10.0, 10.0));
    // An asker longer than the table's longest: its own need.
    assert!(ring_walk_due(&p, 14.0, 40.0, 16.9));
}
