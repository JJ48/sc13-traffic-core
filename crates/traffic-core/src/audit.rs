//! CONTRACT 24.2 (F1, measures only): every speed drop beyond the vehicle type's braking, by
//! cause, with its size; and the speed gained per tick by vehicles that nothing holds, as a
//! share of the type's acceleration. Off by default (`Core::audit.on`); it changes nothing the
//! step does. Its arrays are sized when it is switched on (`SpeedAudit::enable`).

/// The causes of a drop (`SpeedAudit::drops`).
pub mod cause {
    /// A state the step did not make: the vehicle (or the one ahead of it) was put by the host
    /// in this frame.
    pub const PUT: usize = 0;
    /// The same, taken over (imported) at this frame's start.
    pub const TAKE: usize = 1;
    /// The vehicle ahead on its lane changed into the lane within the last 2 ticks.
    pub const LC_FRONT: usize = 2;
    /// The vehicle itself changed lane within the last 2 ticks.
    pub const LC_OWN: usize = 3;
    /// The vehicle ahead joined the road (a launch from a kerb or a lot) within the last
    /// `JOIN_TICKS` ticks.
    pub const JOIN: usize = 4;
    /// The vehicle ahead braked beyond its own limit the tick before.
    pub const LEADER_HARD: usize = 5;
    /// Following the vehicle ahead, none of the above.
    pub const FOLLOW: usize = 6;
    /// Its stop line, after it gave a grant back.
    pub const GAVE_BACK: usize = 7;
    /// Its stop line, at a light that is not green.
    pub const LIGHT: usize = 8;
    /// Its stop line, refused at its last request (not at a light).
    pub const REFUSED: usize = 9;
    /// Its stop line, none of the above.
    pub const LINE: usize = 10;
    /// Its stop at the kerb or a lot connector, or a keep-clear spot.
    pub const STOP: usize = 11;
    /// Another vehicle ahead on its path (one that left a lane of it).
    pub const OTHER: usize = 12;
    /// On a lot curve.
    pub const LOT: usize = 13;
    /// Seen at the tick's end with no hard brake planned by the following (a later pass set
    /// the speed).
    pub const OUTSIDE: usize = 14;
    pub const N: usize = 15;
    pub const NAMES: [&str; N] = [
        "put by the host this frame",
        "taken over this frame",
        "a lane change in front",
        "its own lane change",
        "a join in front",
        "the leader's own over-limit brake",
        "following, none of these",
        "a grant given back",
        "a light not green",
        "refused at its request",
        "its line, none of these",
        "its stop or a keep-clear spot",
        "another vehicle on its path",
        "on a lot curve",
        "set outside the following",
    ];
}

/// The acceleration classes (`why::FREE_HEAD`, `why::FREE_BEHIND`).
pub const HEAD: usize = 0;
pub const BEHIND: usize = 1;

/// How long a join counts as the cause of a follower's drop, ticks.
pub const JOIN_TICKS: u64 = 30;

/// A leader holds a follower when the law with it gives at least this share of one tick's
/// acceleration less than the law with nothing ahead.
pub const HOLD_SHARE: f32 = 0.05;

/// The examples kept per cause (`SpeedAudit::samples`).
pub const SAMPLES_PER_CAUSE: usize = 40;

/// What `SpeedAudit::pre` holds: the why (with the clamp bit), its place on its lane, lane,
/// grants held, the leader's trip, speed, planned speed, the gap to its rear (-1 not on its
/// lane, the following's own), the leader's last insertion kind and ticks since, the vehicle's
/// flags, the light at its frontier (0 none, 1 red, 2 green, 3 yellow), whether it followed
/// the same vehicle at the last tick (1) or another (0) or none (-1), and the gap then; F2:
/// where the vehicle it brakes for was at the last tick (`WHERE`), its lane then, and the braking
/// vehicle's own lane then; F2 step 3B: the lane the vehicle braked for is on now, its place on
/// the braking vehicle's path (0 its lane, then each box and lane of its path in order, -1 not
/// on it), when it is in a box the lane that box's movement leaves (-1 otherwise), and the
/// braking vehicle's grants held at the last tick.
pub const SAMPLE_PRE: [&str; PRE_N] = [
    "why",
    "s",
    "lane",
    "ncommit",
    "lead_trip",
    "lead_v",
    "lead_v_next",
    "gap",
    "lead_ins",
    "lead_ins_age",
    "flags",
    "light",
    "same_lead",
    "gap_prev",
    "lead_where_prev",
    "lead_lane_prev",
    "own_lane_prev",
    "lead_lane_now",
    "lead_path_pos",
    "lead_box_from",
    "ncommit_prev",
];

/// The number of fields of `SAMPLE_PRE`; a sample is 6 + `PRE_N` numbers.
pub const PRE_N: usize = 21;

/// F2: where the vehicle braked for was at the last tick (`lead_where_prev`): -1 none followed,
/// 0 another road lane, 1 ahead on the braking vehicle's own lane of then, 2 on the braking
/// vehicle's lane of now, 3 in a box whose exit is that lane or the exit of the box the braking
/// vehicle is in (two movements into one lane), 4 in another box, 5 on a lot curve,
/// 6 not on the road; 7 (step 3A) in a sibling box: a box whose movement leaves the same lane as
/// the braking vehicle's box, or as the lane the braking vehicle was on at the last tick (11.9).
pub const WHERE: [&str; 9] = [
    "none followed",
    "another road lane",
    "on its own lane of the last tick",
    "on the lane it is on now",
    "in another box onto its lane or its own box's exit",
    "in another box",
    "on a lot curve",
    "not on the road",
    "in a sibling box out of the same lane",
];

/// The kinds of a slot's last insertion (`SpeedAudit::inserted`).
pub mod ev {
    pub const LANE_CHANGE: u8 = 1;
    pub const JOIN: u8 = 2;
    pub const PUT: u8 = 3;
}

/// Drop sizes: multiples of one tick's braking at the type's limit, in bins of 0.01 from 1.
const DROP_BINS: usize = 2_000;
/// Acceleration shares: bins of 0.005 from -2 to +2.
const ACC_BINS: usize = 800;

#[derive(Clone, Debug, Default)]
pub struct SpeedAudit {
    pub on: bool,
    /// Per slot: the speed and trip at the start of the motion, and the cause planned then.
    pub(crate) v0: Vec<f32>,
    pub(crate) trip0: Vec<u32>,
    pub(crate) cause: Vec<u8>,
    /// Per slot, written before the motion for a planned over-limit brake only: what it saw
    /// (`SAMPLE_PRE`).
    pub(crate) pre: Vec<[f32; PRE_N]>,
    /// Per slot: its lane and phase (0 not on the road, 1 driving, 2 on a lot curve) at the
    /// last tick's start of the motion (F2).
    pub(crate) where_prev: Vec<[u32; 2]>,
    /// Per slot: its grants held at the last tick's start of the motion (F2 step 3B).
    pub(crate) ncommit_prev: Vec<u8>,
    /// Per slot: the vehicle it followed at the last tick and the gap then (`f32` bits).
    pub(crate) lead_prev: Vec<[u32; 2]>,
    /// Examples of drops, the first `SAMPLES_PER_CAUSE` of each cause: tick, trip, cause, speed
    /// before, after, `b·τ`, then `pre` (zeros when no over-limit brake was planned).
    pub samples: Vec<[f64; 6 + PRE_N]>,
    /// Per slot: it dropped beyond its limit at the last tick.
    pub(crate) hard_prev: Vec<bool>,
    /// Per slot: the tick and kind (1 lane change, 2 join) of its last insertion into a lane.
    pub(crate) ins_tick: Vec<u64>,
    pub(crate) ins_kind: Vec<u8>,
    /// Per slot, written by the following when on: the vehicle it followed, and whether it
    /// was free (0 no, 1 + `HEAD` or `BEHIND`), and the gap to it (`f32` bits).
    pub(crate) tap: Vec<[u32; 3]>,
    /// A take-over since the last frame began; the current frame is the first after one.
    pub(crate) take_pending: bool,
    pub(crate) take_frame: bool,
    /// Drops beyond the limit, by cause, and their sizes (histogram, and the largest).
    pub drops: [u64; cause::N],
    drop_hist: Vec<u32>,
    pub drop_max: [f32; cause::N],
    /// Vehicle-ticks below their target speed that nothing holds, by class, and their gain
    /// as a share of the type's acceleration (histogram).
    pub free_n: [u64; 2],
    acc_hist: Vec<u64>,
    /// Vehicle-ticks measured (Driving or on a lot curve, the same trip at both ends).
    pub ticks_seen: u64,
}

impl SpeedAudit {
    /// Switches it on for `slots` vehicle slots (allocates once).
    pub fn enable(&mut self, slots: usize) {
        self.on = true;
        self.v0 = vec![0.0; slots];
        self.trip0 = vec![u32::MAX; slots];
        self.cause = vec![u8::MAX; slots];
        self.pre = vec![[0.0; PRE_N]; slots];
        self.where_prev = vec![[u32::MAX, 0]; slots];
        self.ncommit_prev = vec![0; slots];
        self.hard_prev = vec![false; slots];
        self.ins_tick = vec![u64::MAX; slots];
        self.ins_kind = vec![0; slots];
        self.tap = vec![[u32::MAX, 0, 0]; slots];
        self.lead_prev = vec![[u32::MAX, 0]; slots];
        self.drop_hist = vec![0; cause::N * (DROP_BINS + 1)];
        self.acc_hist = vec![0; 2 * ACC_BINS];
    }

    pub(crate) fn inserted(&mut self, i: usize, tick: u64, kind: u8) {
        if self.on {
            self.ins_tick[i] = tick;
            self.ins_kind[i] = kind;
        }
    }

    /// Slot `j`'s last insertion was of `kind`, at most `within` ticks before `now`.
    pub(crate) fn recent(&self, j: usize, kind: u8, within: u64, now: u64) -> bool {
        self.ins_kind[j] == kind && self.ins_tick[j] <= now && now - self.ins_tick[j] <= within
    }

    /// Adds another run's counts (the tables of several seeds).
    pub fn merge(&mut self, o: &SpeedAudit) {
        if !o.on {
            return;
        }
        if self.drop_hist.is_empty() {
            self.drop_hist = vec![0; cause::N * (DROP_BINS + 1)];
            self.acc_hist = vec![0; 2 * ACC_BINS];
        }
        self.on = true;
        for c in 0..cause::N {
            self.drops[c] += o.drops[c];
            self.drop_max[c] = self.drop_max[c].max(o.drop_max[c]);
        }
        for (a, b) in self.drop_hist.iter_mut().zip(&o.drop_hist) {
            *a += b;
        }
        for (a, b) in self.acc_hist.iter_mut().zip(&o.acc_hist) {
            *a += b;
        }
        self.free_n[0] += o.free_n[0];
        self.free_n[1] += o.free_n[1];
        self.ticks_seen += o.ticks_seen;
        self.samples.extend(o.samples.iter().copied());
    }

    pub(crate) fn count_drop(&mut self, c: usize, size: f32) {
        self.drops[c] += 1;
        let b = (((size - 1.0) / 0.01).max(0.0) as usize).min(DROP_BINS);
        self.drop_hist[c * (DROP_BINS + 1) + b] += 1;
        if size > self.drop_max[c] {
            self.drop_max[c] = size;
        }
    }

    pub(crate) fn count_gain(&mut self, class: usize, share: f32) {
        self.free_n[class] += 1;
        let b = (((share + 2.0) / 0.005).max(0.0) as usize).min(ACC_BINS - 1);
        self.acc_hist[class * ACC_BINS + b] += 1;
    }

    /// The drop sizes of cause `c` at quantile `q` (multiples of b·τ; bin lower edges).
    pub fn drop_q(&self, c: usize, q: f64) -> f32 {
        let h = &self.drop_hist[c * (DROP_BINS + 1)..(c + 1) * (DROP_BINS + 1)];
        1.0 + 0.01 * quantile(h.iter().map(|&x| x as u64), self.drops[c], q) as f32
    }

    /// The gain shares of `class` at quantile `q` (bin centres).
    pub fn gain_q(&self, class: usize, q: f64) -> f32 {
        let h = &self.acc_hist[class * ACC_BINS..(class + 1) * ACC_BINS];
        -2.0 + 0.005 * (quantile(h.iter().copied(), self.free_n[class], q) as f32 + 0.5)
    }

    /// Its counts as text, to be added up over runs.
    pub fn dump(&self) -> String {
        use std::fmt::Write as _;
        let mut o = String::new();
        let _ = writeln!(o, "ticks_seen {}", self.ticks_seen);
        let _ = writeln!(o, "free_n {} {}", self.free_n[0], self.free_n[1]);
        for x in &self.samples {
            let _ = write!(o, "sample");
            for y in x {
                let _ = write!(o, " {y}");
            }
            let _ = writeln!(o);
        }
        for c in 0..cause::N {
            let _ = writeln!(o, "drops {c} {} {}", self.drops[c], self.drop_max[c]);
        }
        for (k, &x) in self.drop_hist.iter().enumerate() {
            if x != 0 {
                let _ = writeln!(o, "dh {} {} {x}", k / (DROP_BINS + 1), k % (DROP_BINS + 1));
            }
        }
        for (k, &x) in self.acc_hist.iter().enumerate() {
            if x != 0 {
                let _ = writeln!(o, "ah {} {} {x}", k / ACC_BINS, k % ACC_BINS);
            }
        }
        o
    }

    /// The tables, in Markdown.
    pub fn report(&self) -> String {
        use std::fmt::Write as _;
        let mut o = String::new();
        let all: u64 = self.drops.iter().sum();
        let _ = writeln!(
            o,
            "Speed drops beyond the type's braking (CONTRACT 24.2): {all} in {} vehicle-ticks. \
             Size: the drop over one tick's braking at the type's limit.\n",
            self.ticks_seen
        );
        let _ = writeln!(
            o,
            "| cause | drops | size p50 | p99 | max |\n|---|---|---|---|---|"
        );
        for c in 0..cause::N {
            if self.drops[c] == 0 {
                continue;
            }
            let _ = writeln!(
                o,
                "| {} | {} | {:.2} | {:.2} | {:.2} |",
                cause::NAMES[c],
                self.drops[c],
                self.drop_q(c, 0.5),
                self.drop_q(c, 0.99),
                self.drop_max[c]
            );
        }
        let _ = writeln!(
            o,
            "\nSpeed gained per tick by vehicles below their target that no leader, line, stop or \
             turn holds, as a share of the type's acceleration (the host's: 1.00).\n\n\
             | vehicle | vehicle-ticks | p10 | p50 | p90 |\n|---|---|---|---|---|"
        );
        for (k, name) in [
            "a queue's head (none ahead on its lane)",
            "behind another on its lane",
        ]
        .iter()
        .enumerate()
        {
            let _ = writeln!(
                o,
                "| {name} | {} | {:.3} | {:.3} | {:.3} |",
                self.free_n[k],
                self.gain_q(k, 0.1),
                self.gain_q(k, 0.5),
                self.gain_q(k, 0.9)
            );
        }
        o
    }
}

/// The bin of quantile `q` in a histogram of `n` counts.
fn quantile(h: impl Iterator<Item = u64>, n: u64, q: f64) -> usize {
    if n == 0 {
        return 0;
    }
    let want = ((n as f64 - 1.0) * q).round() as u64;
    let mut acc = 0u64;
    let mut last = 0;
    for (b, x) in h.enumerate() {
        if x == 0 {
            continue;
        }
        acc += x;
        last = b;
        if acc > want {
            return b;
        }
    }
    last
}
