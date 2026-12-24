//! The offline harness of traffic-core: synthetic cities, trips, a mock host, a frame
//! driver and the instruments of the deciding tests.

pub mod alloc;
pub mod checks;
pub mod city;
pub mod digest;
pub mod driver;
pub mod frames;
pub mod geom;
pub mod hash;
pub mod host;
pub mod loader;
pub mod measures;
pub mod network;
pub mod null_step;
pub mod report;
pub mod rng;
pub mod scenario;
pub mod stats;
pub mod tcgeom;
pub mod ticks;
pub mod trips;
pub mod viz;
