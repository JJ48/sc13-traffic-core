//! Stand-ins until the real rules land (lane 3): a fixed-time signal, routes by length at
//! free speed, the first candidate with a free seat, a re-route after standing long.
//! Simple on purpose; each honours its trait's contract.

use super::*;

// ---------------------------------------------------------------------------------------
// Fixed-time signal
// ---------------------------------------------------------------------------------------

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FixedTimeParams {
    pub green_s: f32,
    pub yellow_s: f32,
    pub all_red_s: f32,
}

impl Default for FixedTimeParams {
    fn default() -> Self {
        Self {
            green_s: 240.0,
            yellow_s: 30.0,
            all_red_s: 10.0,
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct FixedTime {
    pub params: FixedTimeParams,
}

/// Sets `lights` and `timers` from `phase` and `in_phase_s` (shared by controllers).
pub fn publish(state: &mut SignalState, green_s: f32, yellow_s: f32, all_red_s: f32) {
    let left = |d: f32| (d - state.in_phase_s).max(0.0);
    let (lights, timers) = match state.phase {
        SignalPhase::Green0 => {
            let t = left(green_s);
            ([Light::Green, Light::Red], [t, t + yellow_s + all_red_s])
        }
        SignalPhase::Green1 => {
            let t = left(green_s);
            ([Light::Red, Light::Green], [t + yellow_s + all_red_s, t])
        }
        SignalPhase::Yellow0 => {
            let t = left(yellow_s);
            ([Light::Yellow, Light::Red], [t, t + all_red_s])
        }
        SignalPhase::Yellow1 => {
            let t = left(yellow_s);
            ([Light::Red, Light::Yellow], [t + all_red_s, t])
        }
        SignalPhase::AllRed { next } => {
            let t = left(all_red_s);
            let mut timers = [t + yellow_s + green_s; 2];
            timers[next as usize] = t;
            ([Light::Red, Light::Red], timers)
        }
    };
    state.lights = lights;
    state.timers = timers;
}

impl SignalController for FixedTime {
    fn name(&self) -> &'static str {
        "FixedTime"
    }

    fn reset(&self, s: &mut SignalState) {
        *s = SignalState {
            phase: SignalPhase::Green0,
            ..Default::default()
        };
        let p = &self.params;
        publish(s, p.green_s, p.yellow_s, p.all_red_s);
    }

    fn update(&self, s: &mut SignalState, i: &SignalInputs) {
        let p = &self.params;
        s.in_phase_s += i.dt_s;
        let next = match s.phase {
            SignalPhase::Green0 | SignalPhase::Green1 => {
                let g = if s.phase == SignalPhase::Green0 { 0 } else { 1 };
                if i.box_hold || i.end_now[g] || s.in_phase_s >= p.green_s {
                    Some(if g == 0 {
                        SignalPhase::Yellow0
                    } else {
                        SignalPhase::Yellow1
                    })
                } else {
                    None
                }
            }
            SignalPhase::Yellow0 | SignalPhase::Yellow1 => {
                let g = if s.phase == SignalPhase::Yellow0 {
                    0
                } else {
                    1
                };
                (s.in_phase_s >= p.yellow_s).then_some(SignalPhase::AllRed { next: 1 - g })
            }
            SignalPhase::AllRed { next } => {
                (!i.box_hold && s.in_phase_s >= p.all_red_s).then_some(if next == 0 {
                    SignalPhase::Green0
                } else {
                    SignalPhase::Green1
                })
            }
        };
        if let Some(n) = next {
            s.phase = n;
            s.in_phase_s = 0.0;
        }
        publish(s, p.green_s, p.yellow_s, p.all_red_s);
    }
}

// ---------------------------------------------------------------------------------------
// A label-setting search over stop lines, shared by planners
// ---------------------------------------------------------------------------------------

fn heap_push(heap: &mut Vec<HeapItem>, item: HeapItem) {
    debug_assert!(heap.len() < heap.capacity(), "plan heap would grow");
    heap.push(item);
    let mut i = heap.len() - 1;
    while i > 0 {
        let p = (i - 1) / 2;
        if heap[p].cost <= heap[i].cost {
            break;
        }
        heap.swap(p, i);
        i = p;
    }
}

fn heap_pop(heap: &mut Vec<HeapItem>) -> Option<HeapItem> {
    let n = heap.len();
    if n == 0 {
        return None;
    }
    heap.swap(0, n - 1);
    let top = heap.pop();
    let n = heap.len();
    let mut i = 0;
    loop {
        let l = 2 * i + 1;
        let r = l + 1;
        let mut m = i;
        if l < n && heap[l].cost < heap[m].cost {
            m = l;
        }
        if r < n && heap[r].cost < heap[m].cost {
            m = r;
        }
        if m == i {
            break;
        }
        heap.swap(i, m);
        i = m;
    }
    top
}

/// Labels every node with the time to reach its stop line (`scratch.cost`, `f32::INFINITY`
/// if unreached), from `source`. `edge_s(e)` is the time from the stop line of
/// `edge_from[e]` to the stop line of `edge_to[e]`; `rest_s(n, offset)` the time from
/// `offset` on node `n` to its stop line. Ties break on node index (deterministic).
pub fn search_stop_lines(
    graph: &RoadGraph,
    scratch: &mut PlanScratch,
    source: &PlanSource,
    edge_s: impl Fn(usize) -> f32,
    rest_s: impl Fn(u32, f32) -> f32,
) {
    scratch.generation = scratch.generation.wrapping_add(1);
    if scratch.generation == 0 {
        scratch.stamp.iter_mut().for_each(|s| *s = 0);
        scratch.generation = 1;
    }
    let gen = scratch.generation;
    scratch.heap.clear();
    scratch.source_node = source.node;
    scratch.source_offset_m = source.offset_m;
    scratch.source_cost_s = source.cost_s;
    scratch.source_first_edges.clear();
    for &e in source
        .first_edges
        .iter()
        .take(scratch.source_first_edges.capacity())
    {
        scratch.source_first_edges.push(e);
    }
    let src = source.node as usize;
    if src >= graph.node_count() {
        return;
    }
    let c0 = source.cost_s + rest_s(source.node, source.offset_m);
    scratch.cost[src] = c0;
    scratch.parent_edge[src] = NONE;
    scratch.stamp[src] = gen;
    let mut first = true;
    heap_push(
        &mut scratch.heap,
        HeapItem {
            cost: c0,
            node: source.node,
        },
    );
    while let Some(HeapItem { cost, node }) = heap_pop(&mut scratch.heap) {
        let n = node as usize;
        if scratch.stamp[n] != gen || cost > scratch.cost[n] {
            continue;
        }
        let restrict = first && !source.first_edges.is_empty();
        first = false;
        let from_open = graph.open(n, source.mask);
        for e in graph.out_edges(node) {
            if restrict && !source.first_edges.contains(&(e as u32)) {
                continue;
            }
            let to = graph.edge_to[e] as usize;
            // No node closed to the route (CONTRACT 26.1, 26.4) but from another.
            let Some(closed_s) = graph.entry_s(from_open, to, source.mask) else {
                continue;
            };
            let c = cost + edge_s(e) + closed_s;
            let better = scratch.stamp[to] != gen
                || c < scratch.cost[to]
                || (c == scratch.cost[to] && (e as u32) < scratch.parent_edge[to]);
            if to != src && better {
                scratch.stamp[to] = gen;
                scratch.cost[to] = c;
                scratch.parent_edge[to] = e as u32;
                heap_push(
                    &mut scratch.heap,
                    HeapItem {
                        cost: c,
                        node: to as u32,
                    },
                );
            }
        }
    }
}

/// Reached cost of node `n` in the last search, `f32::INFINITY` if not reached.
pub fn reached(scratch: &PlanScratch, n: u32) -> f32 {
    if scratch.stamp[n as usize] == scratch.generation {
        scratch.cost[n as usize]
    } else {
        f32::INFINITY
    }
}

/// The best way into node `node` at `offset_m`: `(arrival, entry edge)`; entry edge `NONE`
/// means straight ahead on the source node. `enter_s(e)` is the time from the stop line of
/// `edge_from[e]` to the start of `edge_to[e]`; `along_s(n, a, b)` the time from offset `a`
/// to offset `b` on node `n`.
pub fn best_arrival(
    graph: &RoadGraph,
    scratch: &PlanScratch,
    node: u32,
    offset_m: f32,
    enter_s: impl Fn(usize) -> f32,
    along_s: impl Fn(u32, f32, f32) -> f32,
) -> (f32, u32) {
    if (node as usize) >= graph.node_count() || scratch.source_node == NONE {
        return (f32::INFINITY, NONE);
    }
    let mut best = (f32::INFINITY, NONE);
    if node == scratch.source_node && offset_m >= scratch.source_offset_m {
        best = (
            scratch.source_cost_s + along_s(node, scratch.source_offset_m, offset_m),
            NONE,
        );
    }
    for &e in graph.in_edge_list(node) {
        let from = graph.edge_from[e as usize];
        if from == scratch.source_node
            && !scratch.source_first_edges.is_empty()
            && !scratch.source_first_edges.contains(&e)
        {
            continue;
        }
        let c = reached(scratch, from) + enter_s(e as usize) + along_s(node, 0.0, offset_m);
        if c < best.0 || (c == best.0 && best.1 != NONE && e < best.1) {
            best = (c, e);
        }
    }
    best
}

/// Writes the node sequence from the source to `node`, entered by `entry` (`NONE`: the
/// source node itself), into `out`; returns the count (see `RoutePlanner::path`).
pub fn write_path(
    graph: &RoadGraph,
    scratch: &PlanScratch,
    node: u32,
    entry: u32,
    out: &mut [u32],
) -> usize {
    if out.is_empty() {
        return 0;
    }
    if entry == NONE {
        out[0] = node;
        return 1;
    }
    // Count: node, then the chain back from edge_from[entry] to the source.
    let mut len = 1usize;
    let mut n = graph.edge_from[entry as usize];
    loop {
        len += 1;
        if n == scratch.source_node {
            break;
        }
        let e = scratch.parent_edge[n as usize];
        if e == NONE || len > graph.node_count() + 1 {
            return 0;
        }
        n = graph.edge_from[e as usize];
    }
    let cap = out.len();
    let mut i = len - 1;
    if i < cap {
        out[i] = node;
    }
    let mut n = graph.edge_from[entry as usize];
    loop {
        i -= 1;
        if i < cap {
            out[i] = n;
        }
        if i == 0 {
            break;
        }
        n = graph.edge_from[scratch.parent_edge[n as usize] as usize];
    }
    len.min(cap)
}

// ---------------------------------------------------------------------------------------
// Shortest length at free speed
// ---------------------------------------------------------------------------------------

/// Routes by length at free speed; ignores the measured times.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ShortestLength;

fn free_time(g: &RoadGraph, n: u32, metres: f32) -> f32 {
    metres / g.node_free_speed[n as usize].max(0.1)
}

impl RoutePlanner for ShortestLength {
    fn applies_sets(&self) -> bool {
        true
    }
    fn init_costs(&self, g: &RoadGraph, t: &mut CostTable) {
        for (e, c) in t.edge_s.iter_mut().enumerate() {
            let to = g.edge_to[e];
            *c = free_time(g, to, g.edge_box_length_m[e] + g.node_length_m[to as usize]);
        }
        for (n, c) in t.node_s.iter_mut().enumerate() {
            *c = free_time(g, n as u32, g.node_length_m[n]);
        }
    }
    fn record(&self, _: &RoadGraph, _: &mut CostTable, _: Traversal) {}
    fn refresh(&self, _: &RoadGraph, _: &LiveView, _: &mut CostTable, _: f32) {}

    fn search(&self, g: &RoadGraph, t: &CostTable, s: &mut PlanScratch, src: &PlanSource) {
        // Track 2f: no search kept across this one (`PlanScratch::keyed_gen`).
        s.keyed_gen = 0;
        search_stop_lines(
            g,
            s,
            src,
            |e| t.edge_s[e],
            |n, off| free_time(g, n, (g.node_length_m[n as usize] - off).max(0.0)),
        );
    }

    fn arrival(
        &self,
        g: &RoadGraph,
        _: &CostTable,
        s: &mut PlanScratch,
        node: u32,
        off: f32,
    ) -> f32 {
        best_arrival(
            g,
            s,
            node,
            off,
            |e| free_time(g, g.edge_to[e], g.edge_box_length_m[e]),
            |n, a, b| free_time(g, n, b - a),
        )
        .0
    }

    fn path(
        &self,
        g: &RoadGraph,
        _: &CostTable,
        s: &mut PlanScratch,
        node: u32,
        off: f32,
        out: &mut [u32],
    ) -> usize {
        let (c, entry) = best_arrival(
            g,
            s,
            node,
            off,
            |e| free_time(g, g.edge_to[e], g.edge_box_length_m[e]),
            |n, a, b| free_time(g, n, b - a),
        );
        if !c.is_finite() {
            return 0;
        }
        write_path(g, s, node, entry, out)
    }
}

// ---------------------------------------------------------------------------------------
// First candidate with a free seat
// ---------------------------------------------------------------------------------------

/// The first candidate (in the trip's order) that has a reachable seat group with a free
/// seat; within it the seat group reached soonest (ties: lower index).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct FirstWithSeat;

impl DestinationChooser for FirstWithSeat {
    fn choose(&self, q: &ChooseQuery, seats: &SeatView, arr: &mut dyn Arrivals) -> Choice {
        let mut any_reachable = false;
        for &d in q.candidates {
            if d == NONE {
                continue;
            }
            let mut best: Option<(f32, u32)> = None;
            for &g in seats.groups_of(d) {
                let gi = g as usize;
                if g == q.exclude || seats.group_node[gi] == NONE {
                    continue;
                }
                let a = arr.arrival(seats.group_node[gi], seats.group_offset_m[gi]);
                if !a.is_finite() {
                    continue;
                }
                any_reachable = true;
                let has_seat = g == q.held || seats.taken[gi] < seats.free[gi];
                if has_seat && best.is_none_or(|(ba, bg)| a < ba || (a == ba && g < bg)) {
                    best = Some((a, g));
                }
            }
            if let Some((a, g)) = best {
                return Choice::Seat {
                    group: g,
                    arrival_s: a,
                };
            }
        }
        if any_reachable {
            Choice::NoFreeSeat
        } else {
            Choice::Unreachable
        }
    }
}

// ---------------------------------------------------------------------------------------
// Re-route after standing long
// ---------------------------------------------------------------------------------------

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StandTooLong {
    pub standing_s: f32,
    pub min_since_plan_s: f32,
}

impl Default for StandTooLong {
    fn default() -> Self {
        Self {
            standing_s: 600.0,
            min_since_plan_s: 600.0,
        }
    }
}

impl RerouteRule for StandTooLong {
    fn wants_reroute(&self, i: &RerouteInput) -> bool {
        !i.committed && i.standing_s >= self.standing_s && i.since_plan_s >= self.min_since_plan_s
    }
}
