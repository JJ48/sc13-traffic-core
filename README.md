# traffic-core

A clean-slate road-traffic step and traffic-signal controller for a host simulation.

- `CONTRACT.md`: what the host gives, what the step must leave, the calls between them, the hard limits, the goals and the decisions already taken. It is the only specification.
- `crates/traffic-contract`: the contract as plain types and one interface.
- `crates/traffic-core`: the step.
- `crates/traffic-bench`: the offline harness: it replays a recorded day on the test network and measures cost and traffic.
- `data/`: the neutral dataset of the test city (network, lots, destinations, trips, the baseline numbers to beat).

Source comments cite working notes and reports under `docs/` that are not published. The examples write their reports there.

## Licence

SC13 Traffic Core is source-available under the PolyForm Noncommercial License 1.0.0: you may read, build, change and share it for any noncommercial purpose. See `LICENSE-POLYFORM-NONCOMMERCIAL-1.0.0.txt`.

Required Notice: Copyright (c) 2026 JJ48 (https://github.com/JJ48/sc13-traffic-core)
