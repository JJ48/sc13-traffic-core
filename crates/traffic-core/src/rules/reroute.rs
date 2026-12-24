//! The re-route on a jam (CONTRACT.md 8.2): when a vehicle should look for another route.
//! A sealed jam stays standing; nothing here removes a vehicle. A vehicle plans again when
//! it is not yet committed through the junction ahead, has not planned for a while, and
//! either has stood longer than any red light can explain, or has been on its node far
//! longer than the planner's cost of that node said. Each "yes" is one re-route; the step
//! counts them (`StepStats::reroutes`), and [`RerouteCounters`] splits them by reason.

use super::{RerouteInput, RerouteRule};

/// The parameter table. Simulated seconds.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RerouteParams {
    /// Standing longer than a full signal cycle with both groups at their maximum
    /// (2 x (90 + 30 + 10) = 260 s, `signal_core::SignalTiming`) is not a red light; a
    /// queue of cars would have moved in that time. Rounded up to 5 min.
    pub jam_stand_s: f32,
    /// "Far slower than planned": on the node longer than this many times its cost...
    pub slow_factor: f32,
    /// ... plus one full signal cycle (260 s), so one red light never triggers it.
    pub slow_slack_s: f32,
    /// At most one re-route per this many seconds per vehicle: the time the planner's
    /// costs need to move (a few traversals of the jammed road at about 4 samples) and the
    /// same 5 min, so a vehicle in a sealed jam asks again at most every 5 min.
    pub min_since_plan_s: f32,
}

impl Default for RerouteParams {
    fn default() -> Self {
        Self {
            jam_stand_s: 300.0,
            slow_factor: 3.0,
            slow_slack_s: 260.0,
            min_since_plan_s: 300.0,
        }
    }
}

/// Why a re-route was asked for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RerouteReason {
    Standing,
    Slow,
}

/// The rule.
pub fn reroute_reason(p: &RerouteParams, i: &RerouteInput) -> Option<RerouteReason> {
    if i.committed || i.since_plan_s < p.min_since_plan_s {
        return None;
    }
    if i.standing_s >= p.jam_stand_s {
        return Some(RerouteReason::Standing);
    }
    if i.node_cost_s.is_finite() && i.on_node_s >= p.slow_factor * i.node_cost_s + p.slow_slack_s {
        return Some(RerouteReason::Slow);
    }
    None
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct JamReroute {
    pub params: RerouteParams,
}

impl RerouteRule for JamReroute {
    fn wants_reroute(&self, input: &RerouteInput) -> bool {
        reroute_reason(&self.params, input).is_some()
    }
}

/// How often it happened, by reason (serial commit: `count(reroute_reason(..))`).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct RerouteCounters {
    pub standing: u64,
    pub slow: u64,
}

impl RerouteCounters {
    pub fn count(&mut self, reason: Option<RerouteReason>) {
        match reason {
            Some(RerouteReason::Standing) => self.standing += 1,
            Some(RerouteReason::Slow) => self.slow += 1,
            None => {}
        }
    }
    pub fn total(&self) -> u64 {
        self.standing + self.slow
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Would prove it wrong: a re-route while committed, more often than every
    /// `min_since_plan_s`, for a vehicle waiting out one red light (a full cycle, 260 s),
    /// or none for a vehicle standing in a jam (5 min) or crawling far behind its cost;
    /// and, simulated over 2 hours of a sealed jam at a 2 s tick, more re-routes than
    /// 7200 / 300 = 24.
    #[test]
    fn when_to_reroute() {
        let r = JamReroute::default();
        let p = r.params;
        let base = RerouteInput {
            standing_s: 0.0,
            since_plan_s: 1000.0,
            on_node_s: 10.0,
            node_cost_s: 40.0,
            committed: false,
        };
        assert!(!r.wants_reroute(&base));
        let red = RerouteInput {
            standing_s: 260.0,
            on_node_s: 300.0,
            ..base
        };
        assert!(!r.wants_reroute(&red), "one red light");
        let jam = RerouteInput {
            standing_s: 300.0,
            ..base
        };
        assert_eq!(reroute_reason(&p, &jam), Some(RerouteReason::Standing));
        assert!(!r.wants_reroute(&RerouteInput {
            committed: true,
            ..jam
        }));
        assert!(!r.wants_reroute(&RerouteInput {
            since_plan_s: 299.0,
            ..jam
        }));
        let slow = RerouteInput {
            on_node_s: 3.0 * 40.0 + 260.0,
            ..base
        };
        assert_eq!(reroute_reason(&p, &slow), Some(RerouteReason::Slow));

        // A sealed jam for 2 hours.
        let mut c = RerouteCounters::default();
        let (mut since_plan, mut stand) = (0.0f32, 0.0f32);
        for _ in 0..3600 {
            since_plan += 2.0;
            stand += 2.0;
            let i = RerouteInput {
                standing_s: stand,
                since_plan_s: since_plan,
                on_node_s: stand,
                node_cost_s: 40.0,
                committed: false,
            };
            let why = reroute_reason(&p, &i);
            if why.is_some() {
                since_plan = 0.0;
            }
            c.count(why);
        }
        assert!(c.total() <= 24 && c.total() >= 20, "{c:?}");
    }
}
