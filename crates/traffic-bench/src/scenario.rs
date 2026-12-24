//! Ready-made scenarios: a synthetic city, its network, a road edit and a script.

use crate::city::{self, City, CityParams};
use crate::driver::Scenario;
use crate::network;
use crate::trips::{self, TripParams};

#[derive(Clone, Debug)]
pub struct ScenarioParams {
    pub target_segments: u32,
    /// Vehicles the trip rate aims to hold on the roads at once.
    pub vehicles: u32,
    /// The trip duration the rate assumes (Little's law), simulated seconds.
    pub mean_trip_s: f64,
    /// Simulated seconds of the run.
    pub end_s: f64,
    /// When the road edit happens (simulated seconds), if any.
    pub edit_at_s: Option<f64>,
    pub refuse_p: f64,
    pub seed: u64,
    /// Pedestrian calls and "end now" at signals. CONTRACT 6.2 reads them once per frame
    /// (at the frame's first tick), so a run with them depends on the frames by definition:
    /// frame-independence comparisons leave them out.
    pub signal_requests: bool,
}

impl ScenarioParams {
    pub fn small(seed: u64) -> Self {
        ScenarioParams {
            target_segments: 200,
            vehicles: 300,
            mean_trip_s: 300.0,
            end_s: 1200.0,
            edit_at_s: Some(600.0),
            refuse_p: 0.1,
            seed,
            signal_requests: true,
        }
    }
}

pub struct Built {
    pub city: City,
    pub edited: Option<City>,
    pub scenario: Scenario,
}

pub fn build(p: &ScenarioParams) -> Built {
    let city = city::generate(&CityParams::sized(p.target_segments), p.seed);
    let mut tp = TripParams::holding(p.vehicles, p.mean_trip_s, p.end_s);
    if !p.signal_requests {
        tp.ped_calls_per_s = 0.0;
    }
    let script = trips::generate(&city, &tp, p.seed);
    let (edited, edit) = match p.edit_at_s {
        Some(t) => {
            let seg = network::pick_edit_segment(&city);
            let (e, _) = network::upgrade_segment(&city, seg);
            let n = network::to_network(&e);
            (Some(e), Some((t, n)))
        }
        None => (None, None),
    };
    let scenario = Scenario {
        network: network::to_network(&city),
        edit,
        script,
        end_s: p.end_s,
        refuse_p: p.refuse_p,
        host_seed: p.seed ^ 0xA5A5,
    };
    Built {
        city,
        edited,
        scenario,
    }
}
