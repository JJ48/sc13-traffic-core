//! The targeted planner: the same measured costs as [`MeasuredTimes`], searched toward
//! each target only (A* with landmark lower bounds, "ALT"), instead of over the whole
//! network for every vehicle.
//!
//! **Lower bounds.** Every edge costs at least `min_sample_share` x its free-flow time
//! (`RouteParams::min_sample_share`: samples are clamped to it, the jam bound only adds,
//! relaxation moves toward free flow). On that floor metric the planner keeps, per
//! landmark L, the distance from L to every node and from every node to L, computed at a
//! rebuild only. By the triangle inequality `d(n, T) >= d(L, T) - d(L, n)` and
//! `d(n, T) >= d(n, L) - d(T, L)`; the largest of these over the landmarks is a consistent
//! heuristic, valid however the measured costs move, so the routes are exactly the
//! shortest under the current costs (the same as a full search, up to ties).
//!
//! **One job, many targets.** A job (one vehicle) asks for several seat groups. Labels a
//! search has settled are exact whatever the target, so a job keeps them: a new target
//! only re-keys the open set (its heuristic changes) and the search goes on from there. A
//! target already settled costs nothing. The chooser asks `arrival_bound` first (the
//! landmark bound, no search) and searches only toward groups that can still win.
//!
//! **Memory.** `CostTable::aux` holds, after the measured costs' per-edge numbers, `2 x
//! landmarks x nodes` floats, node-major: with 8 landmarks 64 bytes per node (0.9 MB at
//! 13,700 nodes).

use super::route::{
    arrival_via_labels, free_edge_s, heap_pop, heap_push, heapify, rest_floor_s, speed, write_path,
    MeasuredTimes,
};
use super::{
    CostTable, HeapItem, LiveView, PlanScratch, PlanSource, RoadGraph, RoutePlanner, Traversal,
    NONE,
};

/// The parameter table.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TargetParams {
    /// Landmarks. Each costs 8 bytes per node and two searches at a rebuild; the search
    /// work falls steeply up to about 8 on grid-like cities and little after (measured:
    /// `docs/m2_routes.md`).
    pub landmarks: u8,
    /// The heuristic is multiplied by this, so rounding in the f32 sums can never make it
    /// overestimate (consistency); costs one part in a thousand of its pull.
    pub h_safety: f32,
}

impl Default for TargetParams {
    fn default() -> Self {
        Self {
            landmarks: 8,
            h_safety: 0.999,
        }
    }
}

/// Routes by measured times, searched toward each target.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Targeted {
    pub costs: MeasuredTimes,
    pub params: TargetParams,
}

/// Where the landmark tables lie in `aux`: after the measured costs' own numbers,
/// node-major (node `n`'s forward distances from each landmark, then its backward ones,
/// side by side: one or two cache lines per heuristic).
#[derive(Clone, Copy)]
struct Layout {
    edges: usize,
    marks: usize,
}

impl Layout {
    fn of(g: &RoadGraph, t: &CostTable) -> Self {
        let edges = MeasuredTimes::aux_len(g);
        let nodes = g.node_count();
        // A planner that keeps more in `aux` (the tables of `route_table.rs`) states the
        // landmark count in `aux_idx[0]`.
        let marks = if nodes == 0 {
            0
        } else if let Some(&m) = t.aux_idx.first() {
            m as usize
        } else {
            t.aux.len().saturating_sub(edges) / (2 * nodes)
        };
        Layout { edges, marks }
    }
    /// d(L_l -> n); d(n -> L_l) is `marks` further.
    fn fwd(&self, l: usize, n: usize) -> usize {
        self.edges + n * 2 * self.marks + l
    }
}

/// Stamps: `2 g` labelled (open), `2 g + 1` settled, for the job's generation `g`.
fn open_stamp(s: &PlanScratch) -> u32 {
    s.generation.wrapping_mul(2)
}
fn settled_stamp(s: &PlanScratch) -> u32 {
    open_stamp(s) + 1
}

impl Targeted {
    /// The floor metric's edge weight.
    fn floor(&self, g: &RoadGraph, e: usize) -> f32 {
        free_edge_s(g, e) * self.costs.params.min_sample_share
    }

    /// A lower bound of the cost from node `n`'s stop line to node `target`'s stop line.
    pub fn heuristic(&self, g: &RoadGraph, t: &CostTable, n: u32, target: u32) -> f32 {
        let lay = Layout::of(g, t);
        let (n, tg) = (n as usize, target as usize);
        if n == tg {
            return 0.0;
        }
        let mut h = 0.0f32;
        let m2 = 2 * lay.marks;
        let (an, at) = (lay.fwd(0, n), lay.fwd(0, tg));
        let (xn, xt) = (&t.aux[an..an + m2], &t.aux[at..at + m2]);
        for l in 0..lay.marks {
            let (ln, lt) = (xn[l], xt[l]);
            if lt.is_finite() {
                if !ln.is_finite() {
                    // L reaches the target but not n: no bound from this landmark.
                } else {
                    h = h.max(lt - ln);
                }
            } else if ln.is_finite() {
                // L reaches n but not the target: n cannot reach the target.
                return f32::INFINITY;
            }
            let (nl, tl) = (xn[lay.marks + l], xt[lay.marks + l]);
            if tl.is_finite() {
                if !nl.is_finite() {
                    // The target reaches L but n does not: n cannot reach the target.
                    return f32::INFINITY;
                }
                h = h.max(nl - tl);
            }
        }
        h * self.params.h_safety
    }

    /// Settles nodes until `target` is settled (or nothing is left). Returns the work.
    fn settle_until(&self, g: &RoadGraph, t: &CostTable, s: &mut PlanScratch, target: u32) {
        let (open, done) = (open_stamp(s), settled_stamp(s));
        let ti = target as usize;
        if s.source_node == NONE || ti >= g.node_count() || s.stamp[ti] == done {
            return;
        }
        if s.target != target {
            // Re-key the open set for the new target.
            s.target = target;
            s.work += s.heap.len() as u64;
            let mut k = 0;
            for i in 0..s.heap.len() {
                let n = s.heap[i].node;
                if s.stamp[n as usize] == open {
                    let h = self.heuristic(g, t, n, target);
                    s.heap[k] = HeapItem {
                        cost: s.cost[n as usize] + h,
                        node: n,
                    };
                    k += 1;
                }
            }
            s.heap.truncate(k);
            heapify(&mut s.heap);
        }
        let p = &self.costs.params;
        let src = s.source_node as usize;
        let restricted = !s.source_first_edges.is_empty();
        let horizon = p.horizon_s + s.source_cost_s;
        while let Some(item) = heap_pop(&mut s.heap) {
            if item.cost == f32::INFINITY {
                // Only nodes that cannot reach this target are left: keep them open for
                // the job's next target (their labels are not final yet).
                heap_push(&mut s.heap, item);
                break;
            }
            let node = item.node;
            s.work += 1;
            let n = node as usize;
            if s.stamp[n] != open {
                continue; // settled already (a duplicate entry)
            }
            s.stamp[n] = done;
            let g_n = s.cost[n];
            let restrict = n == src && restricted;
            for e in g.out_edges(node) {
                if restrict && !s.source_first_edges.contains(&(e as u32)) {
                    continue;
                }
                let to = g.edge_to[e] as usize;
                if to == src || g.node_lanes[to] == 0 || s.stamp[to] == done {
                    continue;
                }
                s.work += 1;
                let c = g_n + self.costs.cost(t, e);
                if c > horizon || c.is_nan() {
                    continue;
                }
                let better = s.stamp[to] != open
                    || c < s.cost[to]
                    || (c == s.cost[to] && (e as u32) < s.parent_edge[to]);
                if better {
                    s.stamp[to] = open;
                    s.cost[to] = c;
                    s.parent_edge[to] = e as u32;
                    // An infinite key (cannot reach this target) stays in the open set for
                    // the job's later targets.
                    let h = self.heuristic(g, t, to as u32, target);
                    heap_push(
                        &mut s.heap,
                        HeapItem {
                            cost: c + h,
                            node: to as u32,
                        },
                    );
                }
            }
            if n == ti {
                break;
            }
        }
    }

    /// The settled label of `n`, `f32::INFINITY` if it is not settled.
    fn settled_cost(s: &PlanScratch, n: u32) -> f32 {
        if s.stamp[n as usize] == settled_stamp(s) {
            s.cost[n as usize]
        } else {
            f32::INFINITY
        }
    }

    /// Settles what `arrival_via_labels` reads for `node`: the node itself, or, for the
    /// source node, the tails of its in-edges (a loop).
    fn settle_for(&self, g: &RoadGraph, t: &CostTable, s: &mut PlanScratch, node: u32) {
        if node == s.source_node {
            let (a, b) = (
                g.in_offsets[node as usize] as usize,
                g.in_offsets[node as usize + 1] as usize,
            );
            for k in a..b {
                let from = g.edge_from[g.in_edges[k] as usize];
                self.settle_until(g, t, s, from);
            }
        } else {
            self.settle_until(g, t, s, node);
        }
    }

    fn best(
        &self,
        g: &RoadGraph,
        t: &CostTable,
        s: &mut PlanScratch,
        node: u32,
        off: f32,
    ) -> (f32, u32) {
        if (node as usize) >= g.node_count() {
            return (f32::INFINITY, NONE);
        }
        self.settle_for(g, t, s, node);
        let s: &PlanScratch = s;
        arrival_via_labels(&self.costs, g, t, s, node, off, |n| {
            Self::settled_cost(s, n)
        })
    }

    /// Landmarks and their distances on the floor metric (rebuild only: allocates).
    fn build_landmarks(&self, g: &RoadGraph, t: &mut CostTable) {
        let n = g.node_count();
        let e = g.edge_count();
        let want = self.params.landmarks as usize;
        let mut fwd: Vec<Vec<f32>> = Vec::new();
        let mut bwd: Vec<Vec<f32>> = Vec::new();
        let exists = |i: usize| g.node_lanes[i] > 0;
        // Farthest first: start from the first node that exists; each next landmark is the
        // node farthest (out and back, on the floor metric) from all chosen so far.
        let mut score = vec![f32::INFINITY; n];
        let mut next = (0..n).find(|&i| exists(i));
        while let Some(l) = next {
            if fwd.len() >= want {
                break;
            }
            let f = self.floor_dijkstra(g, l as u32, true);
            let b = self.floor_dijkstra(g, l as u32, false);
            for i in 0..n {
                let d = f[i] + b[i];
                score[i] = score[i].min(if d.is_finite() { d } else { 0.0 });
            }
            score[l] = 0.0;
            fwd.push(f);
            bwd.push(b);
            next = (0..n)
                .filter(|&i| exists(i) && score[i] > 0.0)
                .max_by(|&a, &b| score[a].total_cmp(&score[b]).then(b.cmp(&a)));
        }
        let marks = fwd.len();
        let base = MeasuredTimes::aux_len(g);
        let _ = e;
        t.aux.truncate(base);
        t.aux.reserve_exact(2 * marks * n);
        for i in 0..n {
            for f in &fwd {
                t.aux.push(f[i]);
            }
            for b in &bwd {
                t.aux.push(b[i]);
            }
        }
    }

    /// Distances on the floor metric from `root` (`forward`) or to it (backward).
    fn floor_dijkstra(&self, g: &RoadGraph, root: u32, forward: bool) -> Vec<f32> {
        use std::cmp::Reverse;
        use std::collections::BinaryHeap;
        struct K(f32);
        impl PartialEq for K {
            fn eq(&self, o: &Self) -> bool {
                self.cmp(o).is_eq()
            }
        }
        impl Eq for K {}
        impl PartialOrd for K {
            fn partial_cmp(&self, o: &Self) -> Option<std::cmp::Ordering> {
                Some(self.cmp(o))
            }
        }
        impl Ord for K {
            fn cmp(&self, o: &Self) -> std::cmp::Ordering {
                self.0.total_cmp(&o.0)
            }
        }
        let n = g.node_count();
        let mut d = vec![f32::INFINITY; n];
        let mut h = BinaryHeap::new();
        d[root as usize] = 0.0;
        h.push(Reverse((K(0.0), root)));
        while let Some(Reverse((K(c), u))) = h.pop() {
            if c > d[u as usize] {
                continue;
            }
            let mut relax = |e: usize, v: u32| {
                if g.node_lanes[v as usize] == 0 {
                    return;
                }
                let nc = c + self.floor(g, e);
                if nc < d[v as usize] {
                    d[v as usize] = nc;
                    h.push(Reverse((K(nc), v)));
                }
            };
            if forward {
                for e in g.out_edges(u) {
                    relax(e, g.edge_to[e]);
                }
            } else {
                for &e in g.in_edge_list(u) {
                    relax(e as usize, g.edge_from[e as usize]);
                }
            }
        }
        d
    }
}

impl RoutePlanner for Targeted {
    /// Rebuild only: the measured costs as [`MeasuredTimes`], then the landmarks.
    fn init_costs(&self, g: &RoadGraph, t: &mut CostTable) {
        self.costs.init_costs(g, t);
        self.build_landmarks(g, t);
    }

    fn record(&self, g: &RoadGraph, t: &mut CostTable, sample: Traversal) {
        self.costs.record(g, t, sample);
    }

    fn refresh(&self, g: &RoadGraph, live: &LiveView, t: &mut CostTable, dt_s: f32) {
        self.costs.refresh(g, live, t, dt_s);
    }

    /// Starts a job: labels the source, searches nothing yet.
    fn search(&self, g: &RoadGraph, _t: &CostTable, s: &mut PlanScratch, src: &PlanSource) {
        // Track 2f: no search kept across this one (`PlanScratch::keyed_gen`).
        s.keyed_gen = 0;
        s.generation = s.generation.wrapping_add(1);
        if s.generation == 0 || s.generation >= u32::MAX / 2 {
            s.stamp.iter_mut().for_each(|x| *x = 0);
            s.generation = 1;
        }
        s.heap.clear();
        s.work = 0;
        s.target = NONE;
        s.source_node = src.node;
        s.source_offset_m = src.offset_m;
        s.source_cost_s = src.cost_s;
        s.resume.mask = src.mask;
        s.source_first_edges.clear();
        let cap = s.source_first_edges.capacity();
        for &e in src.first_edges.iter().take(cap) {
            s.source_first_edges.push(e);
        }
        let si = src.node as usize;
        if si >= g.node_count() || g.node_lanes[si] == 0 {
            s.source_node = NONE;
            return;
        }
        let c0 = src.cost_s + (g.node_length_m[si] - src.offset_m).max(0.0) / speed(g, src.node);
        s.cost[si] = c0;
        s.parent_edge[si] = NONE;
        s.stamp[si] = open_stamp(s);
        // Keyed for no target yet; re-keyed on the first target.
        heap_push(
            &mut s.heap,
            HeapItem {
                cost: c0,
                node: src.node,
            },
        );
    }

    fn arrival(
        &self,
        g: &RoadGraph,
        t: &CostTable,
        s: &mut PlanScratch,
        node: u32,
        off: f32,
    ) -> f32 {
        self.best(g, t, s, node, off).0
    }

    /// The landmark bound, without searching: `h(source, node)` less the floor time of the
    /// node beyond the point (as `arrival_via_labels`).
    fn arrival_bound(
        &self,
        g: &RoadGraph,
        t: &CostTable,
        s: &PlanScratch,
        node: u32,
        off: f32,
    ) -> f32 {
        let src = s.source_node;
        if src == NONE || (node as usize) >= g.node_count() {
            return f32::INFINITY;
        }
        if node == src {
            return s.source_cost_s;
        }
        let si = src as usize;
        let c0 =
            s.source_cost_s + (g.node_length_m[si] - s.source_offset_m).max(0.0) / speed(g, src);
        let h = self.heuristic(g, t, src, node);
        if !h.is_finite() {
            return f32::INFINITY;
        }
        c0 + (h - rest_floor_s(&self.costs, g, node, off)).max(0.0)
    }

    fn path(
        &self,
        g: &RoadGraph,
        t: &CostTable,
        s: &mut PlanScratch,
        node: u32,
        off: f32,
        out: &mut [u32],
    ) -> usize {
        let (c, entry) = self.best(g, t, s, node, off);
        if !c.is_finite() {
            return 0;
        }
        write_path(g, s, node, entry, out)
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use crate::rules::destination::TimeAndSeats;
    use crate::rules::route::testnet::Graph;
    use crate::rules::signal_core::testkit::mix;
    use crate::rules::{
        test_alloc, Choice, ChooseQuery, DestinationChooser, FnArrivals, PlanArrivals, SeatView,
    };

    pub(crate) fn table(g: &RoadGraph, p: &dyn RoutePlanner) -> CostTable {
        let mut t = CostTable {
            edge_s: vec![f32::NAN; g.edge_count()],
            node_s: vec![f32::NAN; g.node_count()],
            aux: Vec::new(),
            aux_idx: Vec::new(),
            habit: Vec::new(),
        };
        p.init_costs(g, &mut t);
        t
    }

    /// Measured costs between 1 and 3 times free flow, and some jammed nodes.
    pub(crate) fn congest(g: &RoadGraph, p: &dyn RoutePlanner, t: &mut CostTable, seed: u64) {
        for e in 0..g.edge_count() {
            let f = free_edge_s(g, e);
            let k = 1.0 + (mix(seed ^ e as u64) % 2000) as f32 / 1000.0;
            for _ in 0..8 {
                p.record(
                    g,
                    t,
                    Traversal {
                        edge: e as u32,
                        seconds: f * k,
                    },
                );
            }
        }
        let n = g.node_count();
        let standing: Vec<u16> = (0..n)
            .map(|i| {
                if mix(seed ^ (i as u64 + 77)).is_multiple_of(50) {
                    6
                } else {
                    0
                }
            })
            .collect();
        let oldest: Vec<f32> = (0..n)
            .map(|i| (mix(i as u64 ^ seed) % 1500) as f32)
            .collect();
        let live = LiveView {
            vehicles: &standing,
            standing: &standing,
            oldest_s: &oldest,
            target_demand: &[],
        };
        p.refresh(g, &live, t, 2.0);
    }

    fn path_cost(m: &MeasuredTimes, g: &RoadGraph, t: &CostTable, path: &[u32]) -> f32 {
        let mut c = 0.0;
        for w in path.windows(2) {
            let e = g
                .out_edges(w[0])
                .filter(|&e| g.edge_to[e] == w[1])
                .map(|e| m.edge_cost(g, t, e))
                .fold(f32::INFINITY, f32::min);
            c += e;
        }
        c
    }

    /// Would prove the targeted planner wrong: on hand-built networks (a diamond, a ring
    /// with a loop back to the source, a dead end) and on 12 x 12 and 30 x 30 grids with
    /// congested costs and jams, for 3,000 (source, offset, first-edge restriction,
    /// target, offset) cases: an arrival that differs from the full search's by more than
    /// 1e-4 relative (f32 sums along one path are the same sums, so they should agree to
    /// the bit unless the two searches took different but equally short paths); a first
    /// turn that differs from the full search's where the two routes' costs differ by more
    /// than that; reachability that differs.
    #[test]
    fn same_routes_as_the_full_search() {
        let mut nets = [
            Graph::new(
                &[100.0, 100.0, 300.0, 100.0],
                &[(0, 1, 10.0), (0, 2, 10.0), (1, 3, 10.0), (2, 3, 10.0)],
            ),
            Graph::new(
                &[100.0, 100.0, 100.0, 100.0, 50.0],
                &[
                    (0, 1, 10.0),
                    (1, 2, 10.0),
                    (2, 0, 10.0),
                    (0, 2, 10.0),
                    (2, 4, 5.0),
                ],
            ),
            Graph::grid(12, 12, 120.0),
            Graph::grid(30, 30, 90.0),
        ];
        nets[3].lanes[17] = 0; // a closed node
        let full = MeasuredTimes::default();
        let tg = Targeted::default();
        let mut cases = 0;
        let mut first_turn_ties = 0;
        for (k, gg) in nets.iter().enumerate() {
            let g = gg.view();
            let mut t = table(&g, &tg);
            congest(&g, &tg, &mut t, k as u64);
            let mut sf = PlanScratch::new(g.node_count(), g.edge_count());
            let mut st = PlanScratch::new(g.node_count(), g.edge_count());
            let n = g.node_count() as u64;
            for q in 0..1000u64 {
                let r = |x: u64| mix(q * 31 + x + k as u64 * 1_000_003);
                let src_node = (r(1) % n) as u32;
                let len = g.node_length_m[src_node as usize];
                let first: Vec<u32> = if r(2) % 4 == 0 {
                    g.out_edges(src_node).take(1).map(|e| e as u32).collect()
                } else {
                    Vec::new()
                };
                let src = PlanSource {
                    node: src_node,
                    offset_m: (r(3) % 1000) as f32 / 1000.0 * len,
                    cost_s: (r(4) % 30) as f32,
                    first_edges: &first,
                    mask: u64::MAX,
                };
                full.search(&g, &t, &mut sf, &src);
                tg.search(&g, &t, &mut st, &src);
                // Several targets per job, as the chooser asks them.
                for j in 0..4u64 {
                    let node = if j == 3 {
                        src_node
                    } else {
                        (r(10 + j) % n) as u32
                    };
                    let off = (r(20 + j) % 1000) as f32 / 1000.0 * g.node_length_m[node as usize];
                    let af = full.arrival(&g, &t, &mut sf, node, off);
                    let b = tg.arrival_bound(&g, &t, &st, node, off);
                    let at = tg.arrival(&g, &t, &mut st, node, off);
                    cases += 1;
                    assert_eq!(af.is_finite(), at.is_finite(), "net {k} q {q} target {node} off {off} src {src_node} {} first {first:?} j {j}", src.offset_m);
                    assert!(
                        b <= at + 1e-3 * at.abs().max(1.0),
                        "bound {b} > arrival {at}"
                    );
                    if !af.is_finite() {
                        assert!(!b.is_finite() || b <= at);
                        continue;
                    }
                    assert!(
                        (af - at).abs() <= 1e-4 * af.abs().max(1.0),
                        "net {k} q {q}: full {af} targeted {at}"
                    );
                    let mut pf = [0u32; 256];
                    let mut pt = [0u32; 256];
                    let nf = full.path(&g, &t, &mut sf, node, off, &mut pf);
                    let nt = tg.path(&g, &t, &mut st, node, off, &mut pt);
                    assert!(nf > 0 && nt > 0);
                    if nf.min(nt) > 1 && pf[1] != pt[1] {
                        first_turn_ties += 1;
                        let (cf, ct) = (
                            path_cost(&full, &g, &t, &pf[..nf]),
                            path_cost(&full, &g, &t, &pt[..nt]),
                        );
                        assert!((cf - ct).abs() <= 1e-4 * cf.max(1.0), "{cf} vs {ct}");
                    }
                }
            }
        }
        eprintln!("{cases} cases, {first_turn_ties} first turns differing on equal-cost routes");
    }

    /// One synthetic job's candidates, like the bench's trips: 1 to 6 destination ids,
    /// each 1 to 3 seat groups on one node, some groups full.
    pub(crate) struct Demand {
        pub dest_off: Vec<u32>,
        pub groups: Vec<u32>,
        pub node: Vec<u32>,
        pub offset: Vec<f32>,
        pub taken: Vec<u32>,
        pub free: Vec<u32>,
    }

    impl Demand {
        pub fn new(g: &RoadGraph, dests: u32, seed: u64) -> Self {
            let n = g.node_count() as u64;
            let mut d = Demand {
                dest_off: vec![0],
                groups: Vec::new(),
                node: Vec::new(),
                offset: Vec::new(),
                taken: Vec::new(),
                free: Vec::new(),
            };
            for k in 0..dests as u64 {
                let node = (mix(seed ^ k) % n) as u32;
                for j in 0..1 + mix(k + seed) % 3 {
                    let gi = d.node.len() as u32;
                    d.groups.push(gi);
                    d.node.push(node);
                    let len = g.node_length_m[node as usize];
                    d.offset.push((mix(k * 7 + j) % 1000) as f32 / 1000.0 * len);
                    d.free.push(4);
                    d.taken.push(if mix(k ^ j ^ 99).is_multiple_of(5) {
                        4
                    } else {
                        1
                    });
                }
                d.dest_off.push(d.groups.len() as u32);
            }
            d
        }
        pub fn view(&self) -> SeatView<'_> {
            SeatView {
                dest_offsets: &self.dest_off,
                dest_groups: &self.groups,
                group_node: &self.node,
                group_offset_m: &self.offset,
                group_node2: &[],
                group_offset2_m: &[],
                group_building: &[],
                taken: &self.taken,
                free: &self.free,
                group_cross: &[],
                cross_price_s: &[],
                group_turn: &[],
                turn_price_s: &[],
                no_cross: false,
                no_turn_at: NONE,
            }
        }
        pub fn candidates(&self, q: u64) -> ([u32; 6], usize) {
            let k = match mix(q) % 100 {
                0..=29 => 1,
                30..=49 => 2,
                50..=69 => 3,
                70..=84 => 4,
                85..=94 => 5,
                _ => 6,
            };
            let mut c = [NONE; 6];
            for (i, x) in c.iter_mut().enumerate().take(k) {
                *x = (mix(q * 13 + i as u64) % (self.dest_off.len() as u64 - 1)) as u32;
            }
            (c, k)
        }
    }

    /// Would prove the pruning wrong: any job whose choice (group and arrival) with the
    /// targeted planner and the landmark bounds differs from the choice with the full
    /// search and no bound, over 2,000 jobs on a congested 30 x 30 grid.
    #[test]
    fn same_choice_as_the_full_search() {
        let gg = Graph::grid(30, 30, 90.0);
        let g = gg.view();
        let full = MeasuredTimes::default();
        let tg = Targeted::default();
        let mut t = table(&g, &tg);
        congest(&g, &tg, &mut t, 5);
        let dem = Demand::new(&g, 800, 3);
        let seats = dem.view();
        let c = TimeAndSeats::default();
        let mut sf = PlanScratch::new(g.node_count(), g.edge_count());
        let mut st = PlanScratch::new(g.node_count(), g.edge_count());
        let n = g.node_count() as u64;
        let mut differ_tie = 0;
        for q in 0..2000u64 {
            let src = PlanSource {
                node: (mix(q ^ 0xABC) % n) as u32,
                offset_m: 10.0,
                cost_s: 0.0,
                first_edges: &[],
                mask: u64::MAX,
            };
            let (cand, k) = dem.candidates(q);
            let query = ChooseQuery {
                candidates: &cand[..k],
                exclude: NONE,
                held: NONE,
                origin: NONE,
            };
            full.search(&g, &t, &mut sf, &src);
            let a = {
                let sf = &mut sf;
                let mut arr = FnArrivals {
                    bound: |_: u32, _: f32| 0.0,
                    arrival: |nd: u32, o: f32| full.arrival(&g, &t, sf, nd, o),
                };
                c.choose(&query, &seats, &mut arr)
            };
            tg.search(&g, &t, &mut st, &src);
            let b = {
                let mut arr = PlanArrivals {
                    planner: &tg,
                    graph: &g,
                    table: &t,
                    scratch: &mut st,
                };
                c.choose(&query, &seats, &mut arr)
            };
            match (a, b) {
                (
                    Choice::Seat {
                        group: ga,
                        arrival_s: aa,
                    },
                    Choice::Seat {
                        group: gb,
                        arrival_s: ab,
                    },
                ) => {
                    if ga != gb {
                        // Only an equal-time tie may differ.
                        differ_tie += 1;
                        assert!(
                            (aa - ab).abs() <= 1e-4 * aa.max(1.0),
                            "q {q}: {a:?} vs {b:?}"
                        );
                    }
                }
                _ => assert_eq!(a, b, "q {q}"),
            }
        }
        assert!(differ_tie <= 2, "{differ_tie} ties");
    }

    /// Measures the work per job (heap pops plus relaxations) of the full search and of
    /// the targeted one, on congested grids of the test city's size (15 x 15) and of 16
    /// times it (60 x 60), with jobs like the bench's (1 to 6 candidates of 1 to 3 seat
    /// groups, the choice, then the path). Prints p50 / p95 / p99 and the time per job.
    #[test]
    fn measure_work_per_job() {
        for w in [15u32, 60] {
            let gg = Graph::grid(w, w, 120.0);
            let g = gg.view();
            let full = MeasuredTimes::default();
            let tg = Targeted::default();
            let mut t = table(&g, &tg);
            congest(&g, &tg, &mut t, 9);
            let dem = Demand::new(&g, (g.node_count() as u32).max(400), 11);
            let seats = dem.view();
            let c = TimeAndSeats::default();
            let n = g.node_count() as u64;
            let mut s = PlanScratch::new(g.node_count(), g.edge_count());
            let mut out = [0u32; 32];
            let mut row = |name: &str, p: &dyn RoutePlanner, full_search: bool| {
                let mut work = Vec::new();
                let mut ns = Vec::new();
                for q in 0..400u64 {
                    let src = PlanSource {
                        node: (mix(q ^ 0x5EED) % n) as u32,
                        offset_m: 5.0,
                        cost_s: 0.0,
                        first_edges: &[],
                        mask: u64::MAX,
                    };
                    let (cand, k) = dem.candidates(q);
                    let query = ChooseQuery {
                        candidates: &cand[..k],
                        exclude: NONE,
                        held: NONE,
                        origin: NONE,
                    };
                    let t0 = std::time::Instant::now();
                    let w0 = if full_search {
                        full.search_counted(&g, &t, &mut s, &src)
                    } else {
                        p.search(&g, &t, &mut s, &src);
                        0
                    };
                    let ch = {
                        let mut arr = PlanArrivals {
                            planner: p,
                            graph: &g,
                            table: &t,
                            scratch: &mut s,
                        };
                        c.choose(&query, &seats, &mut arr)
                    };
                    if let Choice::Seat { group, .. } = ch {
                        let gi = group as usize;
                        p.path(&g, &t, &mut s, dem.node[gi], dem.offset[gi], &mut out);
                    }
                    ns.push(t0.elapsed().as_nanos() as f64);
                    work.push(w0 + s.work);
                }
                work.sort_unstable();
                ns.sort_by(|a, b| a.total_cmp(b));
                let pc = |v: &[u64], f: f64| v[((v.len() - 1) as f64 * f) as usize];
                let pt = |v: &[f64], f: f64| v[((v.len() - 1) as f64 * f) as usize] / 1000.0;
                eprintln!(
                    "{w}x{w} ({} nodes) {name}: work p50 {} p95 {} p99 {}; us p50 {:.1} p95 {:.1} p99 {:.1}",
                    g.node_count(),
                    pc(&work, 0.5),
                    pc(&work, 0.95),
                    pc(&work, 0.99),
                    pt(&ns, 0.5),
                    pt(&ns, 0.95),
                    pt(&ns, 0.99)
                );
            };
            row("full search", &full, true);
            row("targeted", &tg, false);
        }
    }

    /// Would prove it wrong: any heap allocation in a job (search, bounds, arrivals,
    /// choice, path), in `record` or in `refresh`.
    #[test]
    fn no_allocation_in_steady_state() {
        let gg = Graph::grid(20, 20, 100.0);
        let g = gg.view();
        let tg = Targeted::default();
        let mut t = table(&g, &tg);
        congest(&g, &tg, &mut t, 1);
        let dem = Demand::new(&g, 300, 2);
        let seats = dem.view();
        let c = TimeAndSeats::default();
        let mut s = PlanScratch::new(g.node_count(), g.edge_count());
        let n = g.node_count() as u64;
        let zeros = vec![0u16; g.node_count()];
        let olds = vec![0.0f32; g.node_count()];
        let mut out = [0u32; 32];
        let before = test_alloc::allocations();
        for q in 0..500u64 {
            let src = PlanSource {
                node: (mix(q) % n) as u32,
                offset_m: 1.0,
                cost_s: 0.0,
                first_edges: &[],
                mask: u64::MAX,
            };
            tg.search(&g, &t, &mut s, &src);
            let (cand, k) = dem.candidates(q);
            let query = ChooseQuery {
                candidates: &cand[..k],
                exclude: NONE,
                held: NONE,
                origin: NONE,
            };
            let ch = {
                let mut arr = PlanArrivals {
                    planner: &tg,
                    graph: &g,
                    table: &t,
                    scratch: &mut s,
                };
                c.choose(&query, &seats, &mut arr)
            };
            if let Choice::Seat { group, arrival_s } = ch {
                let gi = group as usize;
                tg.path(&g, &t, &mut s, dem.node[gi], dem.offset[gi], &mut out);
                tg.record(
                    &g,
                    &mut t,
                    Traversal {
                        edge: (q % 50) as u32,
                        seconds: arrival_s,
                    },
                );
            }
            let live = LiveView {
                vehicles: &zeros,
                standing: &zeros,
                oldest_s: &olds,
                target_demand: &[],
            };
            tg.refresh(&g, &live, &mut t, 2.0);
        }
        assert_eq!(test_alloc::allocations(), before);
    }
}
