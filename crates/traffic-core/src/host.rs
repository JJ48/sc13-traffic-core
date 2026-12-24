//! CONTRACT 23.36: one constructor for hosts, and the record of what the step runs.
//!
//! The mock host's reference day is measured with exactly what [`Core::host_default`] builds;
//! a host that builds through it runs the same thing by construction, and
//! [`traffic_contract::embedded::EmbeddedStep::step_record`] shows it (one digest over the
//! whole rule set and parameters, and the fields a host could set differently).

use core::fmt::{self, Write};

use traffic_contract::embedded::{EmbeddedStep, StepRecord};

use crate::rules::following::{Idm, IdmParams};
use crate::rules::{Rules, SignalKind};
use crate::{Config, Core, StepParams};

/// The tick the host's frames are cut into, s (frames of 8 s are four ticks).
pub const HOST_TICK_S: f64 = 2.0;
/// The standing gap, m: the following law's jam spacing and the queue's `s_queue` (the host's
/// standing gap, 23.23).
pub const HOST_JAM_M: f32 = 3.0;
/// The host's route record, segments (23.32 (h)): the step's own routes.
pub const HOST_ROUTE_RECORD: u8 = 12;

impl Rules {
    /// The rules a host runs: lane 3's with the actuated controller at its default timing
    /// (25.1) and the following law's standing gap the host's ([`HOST_JAM_M`]).
    pub fn host_default() -> Self {
        let mut r = Self::lane3(SignalKind::Actuated);
        r.following = Box::new(Idm {
            params: IdmParams {
                jam_spacing_m: HOST_JAM_M,
                ..Default::default()
            },
        });
        r
    }
}

impl StepParams {
    /// The step's parameters a host runs: the defaults, with the queue's standing gap the
    /// host's ([`HOST_JAM_M`]).
    pub fn host_default() -> Self {
        Self {
            s_queue: HOST_JAM_M,
            ..Default::default()
        }
    }
}

impl Config {
    /// The configuration a host runs: ticks of [`HOST_TICK_S`], and lots joining into any
    /// lane while a chain of short lanes is joined as one (`join_chain`, the default). The
    /// host's own choices are its arguments.
    pub fn host_default(threads: usize, max_vehicles: usize, seed: u64) -> Self {
        let mut c = Self {
            tick_s: HOST_TICK_S,
            threads,
            max_vehicles,
            seed,
            ..Default::default()
        };
        c.net.lot_min_lane_m = if StepParams::host_default().join_chain {
            0.0
        } else {
            15.0
        };
        c
    }
}

impl Core {
    /// The step as a host builds it: [`Config::host_default`], [`StepParams::host_default`],
    /// [`Rules::host_default`], the step's own routes for a record of [`HOST_ROUTE_RECORD`]
    /// segments, and the arrivals held (23.34). The host then gives its own junctions
    /// (`set_own_signals`) and calls `build_embedded`, and writes `step_record` to its log.
    pub fn host_default(threads: usize, max_vehicles: usize, seed: u64) -> Self {
        let mut c = Self::with_params(
            Config::host_default(threads, max_vehicles, seed),
            StepParams::host_default(),
            Rules::host_default(),
        );
        c.set_own_routes(HOST_ROUTE_RECORD);
        c.set_hold_arrivals(true);
        c
    }

    /// The record of what the step runs (no allocation: the digests are taken over each
    /// value's `Debug` text as it is written).
    pub(crate) fn host_record(
        &self,
        own_signals: u32,
        own_routes: u8,
        hold_arrivals: bool,
    ) -> StepRecord {
        let r = &self.rules;
        let rules_digest = digest(|h| {
            write!(
                h,
                "{:?}|{:?}|{:?}|{:?}|{:?}|{:?}",
                r.following, r.signals, r.planner, r.chooser, r.reroute, r.turns
            )
        });
        let params_digest = digest(|h| write!(h, "{:?}", self.p));
        let config_digest = digest(|h| write!(h, "{:?}|{:?}", self.cfg.tick_s, self.cfg.net));
        let all = digest(|h| {
            write!(
                h,
                "{rules_digest:016x}|{params_digest:016x}|{config_digest:016x}|{own_routes}|{hold_arrivals}"
            )
        });
        let t = r.signals.timing();
        let tf =
            |f: fn(&crate::rules::signal_core::SignalTiming) -> f32| t.as_ref().map_or(f32::NAN, f);
        StepRecord {
            core: concat!("traffic-core ", env!("CARGO_PKG_VERSION")),
            signals: r.signals.name(),
            min_green_s: tf(|t| t.min_green_s),
            max_green_s: tf(|t| t.max_green_s),
            yellow_s: tf(|t| t.yellow_s),
            all_red_s: tf(|t| t.all_red_s),
            gap_s: tf(|t| t.gap_s),
            gap_queue: self.p.gap_queue,
            tick_s: self.cfg.tick_s,
            s_queue_m: self.p.s_queue,
            lot_min_lane_m: self.cfg.net.lot_min_lane_m,
            own_signals,
            own_routes,
            hold_arrivals,
            threads: self.cfg.threads as u32,
            max_vehicles: self.cfg.max_vehicles as u32,
            seed: self.cfg.seed,
            rules_digest,
            params_digest,
            config_digest,
            digest: all,
        }
    }
}

/// FNV-1a over what is written into it.
struct Fnv(u64);

impl Write for Fnv {
    fn write_str(&mut self, s: &str) -> fmt::Result {
        for b in s.bytes() {
            self.0 = (self.0 ^ u64::from(b)).wrapping_mul(0x0000_0100_0000_01b3);
        }
        Ok(())
    }
}

fn digest(f: impl FnOnce(&mut Fnv) -> fmt::Result) -> u64 {
    let mut h = Fnv(0xcbf2_9ce4_8422_2325);
    // Writing into the hasher cannot fail.
    let _ = f(&mut h);
    h.0
}
