//! The lots' release rule (CONTRACT.md 14.7 and 14.8): by which exit a building's next
//! waiting trip leaves, and whether it may leave now. The road's own room is not decided
//! here: a vehicle on an exit curve joins the road only when the road gives it room (the
//! same test as a launch at the kerb), so a full road fills the exit curves and stops the
//! releases, and a burst leaves as a steady stream.

use traffic_contract::Hold;

/// Parameters, simulated seconds and metres.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ReleaseParams {
    /// Least time between two releases onto one exit curve, seconds.
    pub headway_s: f32,
    /// Most vehicles on one exit curve at once.
    pub max_on_exit: u16,
    /// Room kept behind the last vehicle on an exit curve beyond the new one's length,
    /// metres.
    pub start_gap_m: f32,
    /// A vehicle refused at the end of an entry curve asks again after this, seconds.
    pub refused_retry_s: f32,
    /// The zipper: after a vehicle from an exit joins the road, the road vehicle that was
    /// behind the join point passes it before slow road traffic keeps the spot clear for the
    /// exit's next vehicle (off: slow traffic always keeps it clear, and a burst from a lot
    /// can hold the road behind it for as long as the burst lasts).
    pub zipper: bool,
}

impl Default for ReleaseParams {
    fn default() -> Self {
        Self {
            headway_s: 2.0,
            max_on_exit: 8,
            start_gap_m: 1.0,
            refused_retry_s: 30.0,
            zipper: true,
        }
    }
}

/// Whether a vehicle waiting at the end of an exit curve may have slow road traffic keep the
/// join point clear for it: always without the zipper; with it, only once the road vehicle
/// that was behind the join point at the exit's last join (`owed_passed`: it has passed the
/// point or left the lane, or there was none) has gone by.
pub fn keep_clear(p: &ReleaseParams, owed_passed: bool) -> bool {
    !p.zipper || owed_passed
}

/// One exit curve as the rule sees it.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ExitView {
    /// Vehicles on it now.
    pub on_curve: u16,
    /// Metres free at its start (to the rear of the last vehicle on it; its length if none).
    pub start_free_m: f32,
    /// Seconds since the last release onto it (`f32::INFINITY`: none yet).
    pub since_release_s: f32,
}

/// The exit a vehicle of length `len_m` leaves by: of the exits with room at the start and
/// their headway passed, the one with the fewest vehicles on it, then the longest since its
/// last release, then the first. `Err` says why none: every exit is full (`ExitFull`), or
/// one has room but its headway has not passed (`Release`).
pub fn choose_exit(p: &ReleaseParams, exits: &[ExitView], len_m: f32) -> Result<usize, Hold> {
    let mut best: Option<usize> = None;
    let mut why = Hold::ExitFull;
    for (k, e) in exits.iter().enumerate() {
        if e.on_curve >= p.max_on_exit || e.start_free_m < len_m + p.start_gap_m {
            continue;
        }
        if e.since_release_s < p.headway_s {
            why = Hold::Release;
            continue;
        }
        best = match best {
            Some(b)
                if (exits[b].on_curve, -exits[b].since_release_s)
                    <= (e.on_curve, -e.since_release_s) =>
            {
                Some(b)
            }
            _ => Some(k),
        };
    }
    best.ok_or(why)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Would prove it wrong: with the zipper, the spot kept clear for the exit before the
    /// road vehicle owed a turn has passed; without it, ever refused.
    #[test]
    fn zipper_alternates_exit_and_road() {
        let z = ReleaseParams::default();
        assert!(z.zipper);
        assert!(keep_clear(&z, true));
        assert!(!keep_clear(&z, false));
        let free = ReleaseParams { zipper: false, ..z };
        assert!(keep_clear(&free, false) && keep_clear(&free, true));
    }

    fn ex(on: u16, free: f32, since: f32) -> ExitView {
        ExitView {
            on_curve: on,
            start_free_m: free,
            since_release_s: since,
        }
    }

    #[test]
    fn spreads_over_exits_and_waits_for_room() {
        let p = ReleaseParams::default();
        // The emptier exit first.
        assert_eq!(
            choose_exit(&p, &[ex(2, 20.0, 10.0), ex(1, 20.0, 10.0)], 4.5),
            Ok(1)
        );
        // Equal: the longest since its last release.
        assert_eq!(
            choose_exit(&p, &[ex(1, 20.0, 3.0), ex(1, 20.0, 9.0)], 4.5),
            Ok(1)
        );
        // No room at either start.
        assert_eq!(
            choose_exit(&p, &[ex(1, 2.0, 10.0), ex(1, 5.0, 10.0)], 4.5),
            Err(Hold::ExitFull)
        );
        // Room, but the headway has not passed.
        assert_eq!(
            choose_exit(&p, &[ex(0, 20.0, 0.0)], 4.5),
            Err(Hold::Release)
        );
    }
}
