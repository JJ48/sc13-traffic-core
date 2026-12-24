//! The turn at a junction: which of the permitted turns a vehicle takes, given each turn's
//! time to go (its own measured time plus the table's time beyond it).
//!
//! **Why not simply the minimum.** Following the minimum of one fixed table cannot loop
//! (the time to go falls at every junction), but the table changes between two of a
//! vehicle's junctions, and every vehicle reads the same table: a route that becomes the
//! fastest draws the whole stream at once, fills, and at the next rebuild the other one is
//! the fastest. So a vehicle keeps the turn it is committed to unless another is better by
//! a margin, changes its mind at most once per dwell, does not turn back onto the segment
//! it has just left while another turn is permitted, and adds a small term of its own to
//! each turn's time so that equal alternatives are shared out.
//!
//! **Hysteresis drawn per trip.** Each trip draws its own margin and dwell once, from a
//! band around the base values (hashed from seed and trip: deterministic, independent of
//! threads and frames). Vehicles of one stream then do not all cross their threshold at the
//! same rebuild: a turn that becomes a little better draws the few with the smallest
//! margins, one that becomes much better draws most.
//!
//! The rule is pure: the step keeps the committed turn and the tick of the last change.

use super::{TurnChoice, TurnQuery, TurnTiming, NONE};
use crate::rng;

/// The parameter table. Simulated seconds (CONTRACT.md 2.5).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TurnParams {
    /// A turn must be better than the committed one by at least this much. At 3 to 6.5 m/s
    /// a segment and its junction take 20 to 40 s, and a red lasts 20 to 60 s (the
    /// actuated controller's greens): when a vehicle reaches the next light is uncertain by
    /// about half a cycle, so two routes closer than 30 s are equal within that noise.
    pub margin_abs_s: f32,
    /// ... and by this share of the committed turn's time to go: the smoothed costs move
    /// by a quarter of a sample's difference per vehicle (`RouteParams::sample_weight`),
    /// so one slow vehicle moves a 10-minute route by several per cent.
    pub margin_rel: f32,
    /// At most one change of mind per this many seconds: the table toward a target is
    /// rebuilt about once a minute (`TableParams`), and an edge's smoothed time takes up a
    /// change after about four vehicles (a minute at a busy approach). After 120 s the
    /// table has seen what the last change did to the road.
    pub dwell_s: f32,
    /// Each trip's margin (both parts) is the base times `1 + spread x u`, `u` uniform in
    /// [-1, 1) hashed from seed and trip. Uniform: a bounded band (no trip with no margin,
    /// none that never changes), and the share of a stream that switches grows linearly
    /// with the gain across the band: half the base draws nobody, 1.5 x the base draws all.
    pub margin_spread: f32,
    /// The same for the dwell, drawn independently.
    pub dwell_spread: f32,
    /// A per-trip term added to each turn's time, uniform in [-jitter, jitter) hashed from
    /// seed, trip and edge: small against the margin (a sixth of it), so it only decides
    /// between turns that are equal within the table's noise.
    pub jitter_s: f32,
    /// No turn back onto the segment just left while another permitted turn reaches the
    /// target (a U-turn is what a table that changed under a vehicle sends it into).
    pub avoid_back: bool,
    /// Once committed at a junction, look again only if the committed turn got worse than
    /// it was when the vehicle committed, by the margin: an alternative that only became
    /// better for a moment (a queue's oldest vehicle leaving resets a node's jam time) does
    /// not pull a vehicle that is still on the time it was promised.
    pub only_if_worse: bool,
    /// Ask again this often while the frontier junction stays the same, seconds
    /// (`f32::INFINITY`: only at a new frontier, about every segment entry). Half a segment
    /// at 4 m/s: a jam that forms ahead is seen before the vehicle is committed.
    pub reconsider_s: f32,
    /// The first vehicle standing at a stop line looks again at most once per this many
    /// seconds (`f32::INFINITY`: never).
    pub stop_look_s: f32,
    /// At a junction's first look (a new frontier), the turn the stored route holds is not
    /// a commitment: the vehicle takes the best turn with its own per-trip term, and the
    /// margin and dwell hold it only after that. (The stored route is the plan's minimum of
    /// one table at launch, the same for every vehicle planned then.)
    pub fresh_first: bool,
}

impl Default for TurnParams {
    fn default() -> Self {
        Self {
            margin_abs_s: 30.0,
            margin_rel: 0.10,
            dwell_s: 120.0,
            margin_spread: 0.5,
            dwell_spread: 0.5,
            jitter_s: 5.0,
            avoid_back: true,
            only_if_worse: true,
            reconsider_s: 16.0,
            stop_look_s: f32::INFINITY,
            fresh_first: false,
        }
    }
}

/// Hash purposes of this rule.
const P_MARGIN: u64 = 0x7475_726e_6d61_7267; // "turnmarg"
const P_DWELL: u64 = 0x7475_726e_6477_656c; // "turndwel"
const P_JITTER: u64 = 0x7475_726e_6a69_7474; // "turnjitt"

/// Keep the committed turn unless another is better by a margin (per trip), at most one
/// change per dwell (per trip), never back while another turn is permitted, a small
/// per-trip term per turn.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Hysteresis {
    pub params: TurnParams,
}

impl Hysteresis {
    /// "Take the minimum": no margin, no dwell, no term of its own, turns back allowed.
    pub fn plain_minimum() -> Self {
        Self {
            params: TurnParams {
                margin_abs_s: 0.0,
                margin_rel: 0.0,
                dwell_s: 0.0,
                margin_spread: 0.0,
                dwell_spread: 0.0,
                jitter_s: 0.0,
                avoid_back: false,
                only_if_worse: false,
                ..TurnParams::default()
            },
        }
    }

    /// The base margin and dwell for every vehicle alike, no term of its own.
    pub fn fixed() -> Self {
        Self {
            params: TurnParams {
                margin_spread: 0.0,
                dwell_spread: 0.0,
                jitter_s: 0.0,
                ..TurnParams::default()
            },
        }
    }

    /// An earlier tuning: an absolute margin only, drawn per trip uniformly from
    /// 20 to 60 s; no dwell; asked at every segment entry and not in between, except that
    /// the first vehicle standing at a stop line looks again at most once per 240 s. The
    /// margin alone holds a vehicle (no `only_if_worse`); the per-trip term and no turn back
    /// as in the default.
    pub fn earlier_drawn() -> Self {
        Self {
            params: TurnParams {
                margin_abs_s: 40.0,
                margin_rel: 0.0,
                margin_spread: 0.5,
                dwell_s: 0.0,
                dwell_spread: 0.0,
                only_if_worse: false,
                reconsider_s: f32::INFINITY,
                stop_look_s: 240.0,
                ..TurnParams::default()
            },
        }
    }

    /// The earlier tuning with a fixed margin of 100 s for every vehicle.
    pub fn earlier_fixed() -> Self {
        let mut r = Self::earlier_drawn();
        r.params.margin_abs_s = 100.0;
        r.params.margin_spread = 0.0;
        r
    }

    /// A preset by name (`minimum`, `fixed`, `random`, `earlier`, `earlier100`) with
    /// overrides, for runs: `random+abs=40+rel=0` (keys: abs, rel, spread, dwell, dspread,
    /// jitter, back, worse, reconsider, look, fresh; `inf` for never).
    pub fn from_spec(spec: &str) -> Result<Self, String> {
        let mut parts = spec.split('+');
        let mut h = match parts.next().unwrap_or("") {
            "minimum" => Self::plain_minimum(),
            "fixed" => Self::fixed(),
            "random" => Self::default(),
            "earlier" => Self::earlier_drawn(),
            "earlier100" => Self::earlier_fixed(),
            x => return Err(format!("unknown preset {x}")),
        };
        for kv in parts {
            let (k, v) = kv.split_once('=').ok_or(format!("not key=value: {kv}"))?;
            let x: f32 = if v == "inf" {
                f32::INFINITY
            } else {
                v.parse().map_err(|_| format!("not a number: {v}"))?
            };
            let p = &mut h.params;
            match k {
                "abs" => p.margin_abs_s = x,
                "rel" => p.margin_rel = x,
                "spread" => p.margin_spread = x,
                "dwell" => p.dwell_s = x,
                "dspread" => p.dwell_spread = x,
                "jitter" => p.jitter_s = x,
                "back" => p.avoid_back = x != 0.0,
                "worse" => p.only_if_worse = x != 0.0,
                "reconsider" => p.reconsider_s = x,
                "look" => p.stop_look_s = x,
                "fresh" => p.fresh_first = x != 0.0,
                _ => return Err(format!("unknown key {k}")),
            }
        }
        Ok(h)
    }

    /// `u` in [-1, 1) for this trip and purpose.
    fn signed(trip_hash: u64, a: u64, purpose: u64) -> f32 {
        2.0 * rng::unit(trip_hash, a, 0, purpose) - 1.0
    }

    /// The trip's margin factor and dwell (seconds).
    pub fn drawn(&self, trip_hash: u64) -> (f32, f32) {
        let p = &self.params;
        let fm = 1.0 + p.margin_spread * Self::signed(trip_hash, 0, P_MARGIN);
        let dw = p.dwell_s * (1.0 + p.dwell_spread * Self::signed(trip_hash, 0, P_DWELL));
        (fm, dw)
    }
}

impl TurnChoice for Hysteresis {
    fn timing(&self) -> TurnTiming {
        TurnTiming {
            reconsider_s: self.params.reconsider_s,
            stop_look_s: self.params.stop_look_s,
        }
    }

    fn choose(&self, q: &TurnQuery) -> u32 {
        let p = &self.params;
        let n = q.options.len();
        let back = q.back as usize;
        let other = q
            .options
            .iter()
            .enumerate()
            .any(|(k, o)| k != back && o.time_s.is_finite());
        let eligible =
            |k: usize| q.options[k].time_s.is_finite() && !(p.avoid_back && k == back && other);
        let score = |k: usize| {
            let o = &q.options[k];
            if p.jitter_s > 0.0 {
                o.time_s + p.jitter_s * Self::signed(q.trip_hash, o.edge as u64, P_JITTER)
            } else {
                o.time_s
            }
        };
        let mut best = NONE;
        let mut best_s = f32::INFINITY;
        for k in 0..n {
            if !eligible(k) {
                continue;
            }
            let s = score(k);
            if best == NONE || s < best_s {
                best = k as u32;
                best_s = s;
            }
        }
        let first_look = !q.committed_seen_s.is_finite();
        let c = if p.fresh_first && first_look {
            NONE as usize
        } else {
            q.committed as usize
        };
        if best == NONE || c >= n || !eligible(c) || best as usize == c {
            return best;
        }
        let (fm, dwell) = self.drawn(q.trip_hash);
        if q.since_change_s < dwell {
            return c as u32;
        }
        let tc = q.options[c].time_s;
        let margin = (p.margin_abs_s * fm).max(p.margin_rel * fm * tc);
        if p.only_if_worse && q.committed_seen_s.is_finite() && tc <= q.committed_seen_s + margin {
            return c as u32;
        }
        if best_s < score(c) - margin {
            best
        } else {
            c as u32
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::rules::TurnOption;

    fn q(opts: &[TurnOption], committed: u32, back: u32, since: f32, h: u64) -> TurnQuery<'_> {
        TurnQuery {
            options: opts,
            committed,
            back,
            since_change_s: since,
            committed_seen_s: f32::INFINITY,
            trip_hash: h,
        }
    }

    fn o(edge: u32, t: f32) -> TurnOption {
        TurnOption { edge, time_s: t }
    }

    #[test]
    fn plain_minimum_takes_the_minimum() {
        let r = Hysteresis::plain_minimum();
        let opts = [o(0, 300.0), o(1, 299.0), o(2, f32::INFINITY)];
        assert_eq!(r.choose(&q(&opts, 0, NONE, 0.0, 1)), 1);
        // Back allowed in the plain minimum.
        assert_eq!(r.choose(&q(&opts, 0, 1, 0.0, 1)), 1);
        // Ties keep the lower index; none reachable gives NONE.
        let tie = [o(0, 5.0), o(1, 5.0)];
        assert_eq!(
            r.choose(&q(&tie, 1, NONE, 0.0, 1)),
            1,
            "a tie keeps the committed"
        );
        let none = [o(0, f32::INFINITY)];
        assert_eq!(r.choose(&q(&none, 0, NONE, 0.0, 1)), NONE);
    }

    #[test]
    fn margin_dwell_and_back() {
        let r = Hysteresis::fixed();
        // Committed 0 at 600 s; 1 better by 50 s: margin is max(30, 60) = 60 s: keep.
        let opts = [o(0, 600.0), o(1, 550.0)];
        assert_eq!(r.choose(&q(&opts, 0, NONE, f32::INFINITY, 1)), 0);
        // Better by 70 s: change, unless within the dwell.
        let opts = [o(0, 600.0), o(1, 530.0)];
        assert_eq!(r.choose(&q(&opts, 0, NONE, f32::INFINITY, 1)), 1);
        assert_eq!(r.choose(&q(&opts, 0, NONE, 100.0, 1)), 0);
        // No committed turn: the best.
        assert_eq!(r.choose(&q(&opts, NONE, NONE, 0.0, 1)), 1);
        // Back is left out while another turn reaches the target ...
        let opts = [o(0, 600.0), o(1, 100.0)];
        assert_eq!(r.choose(&q(&opts, NONE, 1, 0.0, 1)), 0);
        // ... and taken when it is the only one.
        let opts = [o(0, f32::INFINITY), o(1, 100.0)];
        assert_eq!(r.choose(&q(&opts, NONE, 1, 0.0, 1)), 1);
    }

    #[test]
    fn drawn_hysteresis_spreads_the_switch() {
        // A stream of trips committed to turn 0 (600 s); turn 1 gets better by `gain`.
        // The share that switches must grow with the gain: none at half the base margin,
        // all at 1.5 x the base (60 s here: 10 % of 600 s), in between in between; the
        // per-trip term moves each by up to 10 s.
        let r = Hysteresis::default();
        let share = |gain: f32| {
            let opts = [o(0, 600.0), o(1, 600.0 - gain)];
            let n = 4000u64;
            let k = (0..n)
                .filter(|&t| r.choose(&q(&opts, 0, NONE, f32::INFINITY, t * 7919 + 3)) == 1)
                .count();
            k as f64 / n as f64
        };
        let (a, b, c, d) = (share(15.0), share(60.0), share(80.0), share(105.0));
        assert!(a < 0.01, "{a}");
        assert!(b > 0.3 && b < 0.7, "{b}");
        assert!(c > b && d > 0.99, "{c} {d}");
        // Deterministic per trip.
        let opts = [o(0, 600.0), o(1, 540.0)];
        for t in 0..100 {
            let x = r.choose(&q(&opts, 0, NONE, f32::INFINITY, t));
            assert_eq!(x, r.choose(&q(&opts, 0, NONE, f32::INFINITY, t)));
        }
        // The dwell is drawn too: 60 .. 180 s.
        let (mut lo, mut hi) = (f32::INFINITY, 0.0f32);
        for t in 0..1000 {
            let d = r.drawn(t).1;
            lo = lo.min(d);
            hi = hi.max(d);
        }
        assert!(
            (60.0..65.0).contains(&lo) && hi < 180.0 && hi > 175.0,
            "{lo} {hi}"
        );
    }

    #[test]
    fn earlier_tuning() {
        // An absolute margin only, 20 to 60 s per trip; no dwell; asked at segment entries
        // and at the stop line every 240 s.
        let r = Hysteresis::earlier_drawn();
        let t = r.timing();
        assert!(t.reconsider_s.is_infinite() && t.stop_look_s == 240.0);
        let (mut lo, mut hi) = (f32::INFINITY, 0.0f32);
        for h in 0..2000 {
            let (fm, dw) = r.drawn(h);
            lo = lo.min(40.0 * fm);
            hi = hi.max(40.0 * fm);
            assert_eq!(dw, 0.0);
        }
        assert!(
            (20.0..21.0).contains(&lo) && (59.0..60.0).contains(&hi),
            "{lo} {hi}"
        );
        // Far from the target the margin does not grow: 1,200 s against 1,150 s changes
        // for a trip whose margin is under 50 s minus its per-turn terms; the default's
        // 10 % (120 s) keeps everyone.
        let opts = [o(0, 1200.0), o(1, 1130.0)];
        let earlier = (0..2000u64)
            .filter(|&h| r.choose(&q(&opts, 0, NONE, 0.0, h)) == 1)
            .count();
        let fixed = Hysteresis::fixed();
        assert!(earlier > 1000, "{earlier}");
        assert_eq!(fixed.choose(&q(&opts, 0, NONE, f32::INFINITY, 1)), 0);
        let f100 = Hysteresis::earlier_fixed();
        assert_eq!(f100.choose(&q(&opts, 0, NONE, 0.0, 1)), 0);
        assert_eq!(Hysteresis::default().timing(), TurnTiming::default());
    }

    #[test]
    fn equal_alternatives_are_shared_out() {
        let r = Hysteresis::default();
        let opts = [o(10, 400.0), o(11, 400.0)];
        let k = (0..2000u64)
            .filter(|&t| r.choose(&q(&opts, NONE, NONE, 0.0, t)) == 1)
            .count();
        assert!((800..1200).contains(&k), "{k}");
    }
}
