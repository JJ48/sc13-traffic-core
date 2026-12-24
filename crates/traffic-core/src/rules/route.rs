//! The route planner: routes by travel times the step measures itself (CONTRACT.md 8.1).
//!
//! **Costs.** One smoothed time per edge (a segment direction entered through one
//! movement: from the stop line it leaves to the next stop line), `CostTable::edge_s`.
//! Each measured traversal moves it a share `sample_weight` toward the sample. An edge that
//! has had no sample for `quiet_s` relaxes toward its free-flow time with the time constant
//! `relax_tau_s`, so a road once jammed is tried again. A sealed jam produces no samples, so
//! the live view is folded in every tick into `CostTable::node_s`, the node's current cost
//! (seconds from its start to its stop line): its free-flow time, or, when vehicles stand on
//! it, the time its oldest vehicle has already spent on it if that is longer. An edge into a
//! node whose cost is above free flow costs at least its box plus that node cost. The step's
//! re-route rule compares a vehicle's time on its node with `node_s`.
//!
//! **Search.** A label-setting search (Dijkstra) over segment directions, from the vehicle
//! to every node, with fixed working memory (`PlanScratch`, sized at rebuild; the heap never
//! grows) and two bounds: at most `max_settled` nodes, no label beyond `horizon_s`. Its work
//! (heap pops plus edge relaxations) is at most [`search_work_bound`]. Ties break on the
//! node index and the edge index, so a search is a pure function of the cost table and its
//! source: deterministic, and the same whatever thread runs it.
//!
//! **Work per tick.** [`PlanQueue`] holds the vehicles that asked, first come first served
//! (a tick's askers in the step's order, by trip id); [`PlanBudget`] says how many searches
//! a tick may run so that their work stays under `work_per_tick`. The cost table changes
//! only in the serial commit, so every search of one tick sees the same costs: a vehicle's
//! route does not depend on how many others asked in the same tick, only on when it is
//! served. A vehicle waits at most `ceil(position / searches_per_tick)` ticks.
//!
//! **How a route reaches a vehicle, and how stale it may be.** The search runs in the
//! parallel phase into the job's scratch; `path` writes the node list into the job and the
//! serial commit gives it to the vehicle, which drives it from the next tick. The route's
//! costs are those of the tick before the search (one tick old when it starts). The vehicle
//! keeps it until it plans again: when the stored route runs out (`ROUTE_MAX` nodes), when
//! the re-route rule fires (`reroute.rs`: standing in a jam or far slower than the cost
//! said), or after a road edit. So a route is at most as old as the vehicle's last plan
//! plus its wait in the queue; nothing re-plans a vehicle that keeps moving at the planned
//! pace (it would cost work and change nothing).

use super::{CostTable, HeapItem, LiveView, PlanScratch, PlanSource, RoadGraph, RoutePlanner};
use super::{Traversal, NONE};

/// The parameter table. Simulated seconds.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RouteParams {
    /// Share a new sample moves the smoothed time (an average over about the last 4
    /// vehicles: a queue that forms or clears shows in the cost within a few vehicles).
    pub sample_weight: f32,
    /// A sample is clamped to at least this share of the free-flow time. Free flow is
    /// reckoned at the network's free speed (5 m/s until road types carry one, CONTRACT
    /// 9.7); the fastest vehicle type drives 6.45 m/s, 1.29 times that, so a real
    /// traversal can take 1 / 1.29 = 0.78 of free flow; 0.75 leaves a margin. Every edge
    /// cost is then at least 0.75 x free flow, which the targeted planner's lower bounds
    /// rely on.
    pub min_sample_share: f32,
    /// An edge with no sample for this long relaxes toward its target (below): 120 s, with
    /// `relax_tau_s` 120 s. The setting that met every criterion of both studies together with
    /// `habit_blend` 0.25; until then 1800 s, one median trip.
    pub quiet_s: f32,
    /// The relaxation's time constant (see `quiet_s`).
    pub relax_tau_s: f32,
    /// Relax an edge only while no vehicle is on the node it enters. Without a sample, an
    /// edge is either empty (its number is stale: relax) or holds vehicles that have not
    /// come out yet (its number is, if anything, too low: hold). Off by default.
    pub relax_only_empty: bool,
    /// Relax a quiet edge toward its habit (its long-run mean, `habit_samples`) instead of
    /// toward free flow (CONTRACT 13: a quiet road returns to its usual time), blended by
    /// `habit_blend`. On by default.
    pub relax_to_habit: bool,
    /// The habit's span in samples: the plain mean of the first `habit_samples`, then an
    /// average moving a share 1 / `habit_samples` per sample. See `docs/h3_predictions.md`
    /// for the derivation of 32.
    pub habit_samples: f32,
    /// With `relax_to_habit`: the quiet edge's target is `free + habit_blend * (habit -
    /// free)`. 1 is the habit, 0 is free flow; the default 0.25 keeps a
    /// quarter of a quiet road's usual delay.
    pub habit_blend: f32,
    /// A node counts as jammed for the live bound with at least this many vehicles standing
    /// (one standing vehicle is a car waiting at a red light).
    pub jam_min_standing: u16,
    /// Most nodes a search settles (`u32::MAX`: the whole graph).
    pub max_settled: u32,
    /// No label beyond this many seconds. Default: none (`f32::INFINITY`). CONTRACT 0.10,
    /// 15.2: a seat is reachable when a route exists, however long it takes, so a choice must
    /// not fall to a later id because its first lies beyond a horizon (`docs/d1_report.md`:
    /// the former 21,600 s sent a fifth of the choices to a later id).
    pub horizon_s: f32,
    /// CONTRACT 19.4 (lane 1's K1c; a switch until I2): an edge that turns back into the
    /// segment it leaves (the other direction of the same segment), at a junction where that
    /// node has another exit, costs this much more, s: more than any route of a day. A route
    /// then takes it only when no other route exists: in a first plan, a re-plan and a launch
    /// alike.
    pub turn_back_penalty_s: f32,
}

impl Default for RouteParams {
    fn default() -> Self {
        Self {
            sample_weight: 0.25,
            min_sample_share: 0.75,
            quiet_s: 120.0,
            relax_tau_s: 120.0,
            relax_only_empty: false,
            relax_to_habit: true,
            habit_samples: 32.0,
            habit_blend: 0.25,
            jam_min_standing: 2,
            max_settled: u32::MAX,
            horizon_s: f32::INFINITY,
            turn_back_penalty_s: 100_000.0,
        }
    }
}

/// Whether edge `e` turns back into the segment it leaves (nodes are segment directions,
/// `segment * 2 + direction`) at a node with another exit (CONTRACT 19.4).
pub fn turn_back_avoidable(g: &RoadGraph, e: usize) -> bool {
    let (from, to) = (g.edge_from[e], g.edge_to[e]);
    from / 2 == to / 2 && from != to && g.out_edges(from).len() > 1
}

/// Routes by measured travel times.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct MeasuredTimes {
    pub params: RouteParams,
}

pub(crate) fn speed(g: &RoadGraph, n: u32) -> f32 {
    g.node_free_speed[n as usize].max(0.1)
}

/// Free-flow seconds of edge `e`: its box, then the whole node it enters.
pub fn free_edge_s(g: &RoadGraph, e: usize) -> f32 {
    let to = g.edge_to[e];
    (g.edge_box_length_m[e] + g.node_length_m[to as usize]) / speed(g, to)
}

/// Free-flow seconds of node `n`, start to stop line.
pub fn free_node_s(g: &RoadGraph, n: u32) -> f32 {
    g.node_length_m[n as usize] / speed(g, n)
}

/// The most work (heap pops plus relaxations) one search can do on `g`.
pub fn search_work_bound(g: &RoadGraph, p: &RouteParams) -> u64 {
    let e = g.edge_count() as u64;
    let n = g.node_count() as u64;
    let max_out = (0..g.node_count())
        .map(|i| g.out_edges(i as u32).len() as u64)
        .max()
        .unwrap_or(0);
    let relax = e.min((p.max_settled as u64).min(n).saturating_mul(max_out));
    // Every push follows a relaxation (plus the source), so pops <= relax + 1.
    2 * relax + 1
}

impl MeasuredTimes {
    /// Entries of `aux` this planner keeps: per edge the seconds since its last sample,
    /// then per edge its current cost (`edge_cost`, kept in step by `record`, `refresh`
    /// and `init_costs`, so a search reads one number per edge); then, computed once in
    /// `init_costs` for `refresh` and `record`: per edge its free-flow seconds, per node its
    /// free-flow seconds, per edge 1 if it is an avoidable turn back (else 0).
    pub fn aux_len(g: &RoadGraph) -> usize {
        4 * g.edge_count() + g.node_count()
    }

    /// Whether `t.aux` holds the numbers computed once (see [`Self::aux_len`]).
    #[inline]
    fn has_pre(t: &CostTable) -> bool {
        t.aux.len() >= 4 * t.edge_s.len() + t.node_s.len()
    }

    /// [`Self::edge_cost`] from the numbers computed once (`Self::has_pre`): the same
    /// arithmetic on the same inputs, so the same bits.
    #[inline]
    fn edge_cost_pre(&self, g: &RoadGraph, t: &CostTable, e: usize) -> f32 {
        let (ne, nn) = (t.edge_s.len(), t.node_s.len());
        let to = g.edge_to[e];
        let node = t.node_s[to as usize];
        let c = if node > t.aux[3 * ne + to as usize] {
            t.edge_s[e].max(g.edge_box_length_m[e] / speed(g, to) + node)
        } else {
            t.edge_s[e]
        };
        if t.aux[3 * ne + nn + e] != 0.0 {
            c + self.params.turn_back_penalty_s
        } else {
            c
        }
    }

    /// `refresh` from the numbers computed once (`Self::has_pre`): the same arithmetic, in
    /// the same order, without the per-tick divisions and turn-back tests.
    fn refresh_pre(&self, g: &RoadGraph, live: &LiveView, t: &mut CostTable, dt_s: f32) {
        let p = &self.params;
        let (ne, nn) = (t.edge_s.len(), t.node_s.len());
        debug_assert_eq!(nn, g.node_count());
        for n in 0..nn {
            let free = t.aux[3 * ne + n];
            let standing = live.standing.get(n).copied().unwrap_or(0);
            t.node_s[n] = if standing >= p.jam_min_standing {
                free.max(live.oldest_s.get(n).copied().unwrap_or(0.0))
            } else {
                free
            };
        }
        let k = (dt_s / p.relax_tau_s).clamp(0.0, 1.0);
        let hk = Self::HABIT_K;
        for e in 0..ne {
            t.aux[e] += dt_s;
            let age = t.aux[e];
            let held = p.relax_only_empty
                && live
                    .vehicles
                    .get(g.edge_to[e] as usize)
                    .is_some_and(|&v| v > 0);
            if age >= p.quiet_s && !held {
                let free = t.aux[2 * ne + e];
                let to = if p.relax_to_habit {
                    let habit = match t.habit.get(e * hk..e * hk + hk) {
                        Some(&[m, n]) if n > 0.0 && m.is_finite() => m,
                        _ => free,
                    };
                    free + p.habit_blend * (habit - free)
                } else {
                    free
                };
                let c = &mut t.edge_s[e];
                *c += (to - *c) * k;
            }
            t.aux[ne + e] = self.edge_cost_pre(g, t, e);
        }
    }

    /// Entries of `CostTable::habit` per edge: the long-run mean, then the samples it has
    /// seen (capped at `habit_samples`).
    pub const HABIT_K: usize = 2;

    /// Edge `e`'s habit: its long-run mean, or its free flow if it has never been sampled.
    pub fn habit_s(&self, g: &RoadGraph, t: &CostTable, e: usize) -> f32 {
        let k = Self::HABIT_K;
        match t.habit.get(e * k..e * k + k) {
            Some(&[m, n]) if n > 0.0 && m.is_finite() => m,
            _ => free_edge_s(g, e),
        }
    }

    /// The cost of taking edge `e` now, from the cache (see [`Self::aux_len`]).
    #[inline]
    pub fn cost(&self, t: &CostTable, e: usize) -> f32 {
        t.aux[t.edge_s.len() + e]
    }

    /// The cost of taking edge `e` now: the smoothed time, or, if the node it enters is
    /// jammed (its cost above free flow), its box plus that node cost if that is higher.
    pub fn edge_cost(&self, g: &RoadGraph, t: &CostTable, e: usize) -> f32 {
        let to = g.edge_to[e];
        let node = t.node_s[to as usize];
        let c = if node > free_node_s(g, to) {
            t.edge_s[e].max(g.edge_box_length_m[e] / speed(g, to) + node)
        } else {
            t.edge_s[e]
        };
        if turn_back_avoidable(g, e) {
            c + self.params.turn_back_penalty_s
        } else {
            c
        }
    }

    fn rest_s(&self, g: &RoadGraph, n: u32, offset: f32) -> f32 {
        (g.node_length_m[n as usize] - offset).max(0.0) / speed(g, n)
    }

    /// The search, returning its work (heap pops plus relaxations).
    pub fn search_counted(
        &self,
        g: &RoadGraph,
        t: &CostTable,
        s: &mut PlanScratch,
        src: &PlanSource,
    ) -> u64 {
        let p = &self.params;
        // A whole search: nothing left to resume, and nothing kept (Track 2f).
        s.resume.active = false;
        s.resume.mask = src.mask;
        s.keyed_gen = 0;
        // The steady cost: a stop at the one node asked for after (not the source: its arrival
        // may loop back in by an in-edge, whose label is any node's).
        let stop = s
            .stop_at
            .take()
            .filter(|&n| n != src.node && (n as usize) < g.node_count());
        // CONTRACT 23.38: a second node asked for; the source among them: no stop at all.
        let also = core::mem::replace(&mut s.stop_also, NONE);
        let stop = if also != NONE && (also == src.node || also as usize >= g.node_count()) {
            None
        } else {
            stop
        };
        s.generation = s.generation.wrapping_add(1);
        if s.generation == 0 {
            s.stamp.iter_mut().for_each(|x| *x = 0);
            s.generation = 1;
        }
        let gen = s.generation;
        s.heap.clear();
        s.source_node = src.node;
        s.source_offset_m = src.offset_m;
        s.source_cost_s = src.cost_s;
        s.source_first_edges.clear();
        let cap = s.source_first_edges.capacity();
        for &e in src.first_edges.iter().take(cap) {
            s.source_first_edges.push(e);
        }
        let srci = src.node as usize;
        if srci >= g.node_count() || !g.exists(srci) {
            s.source_node = NONE;
            return 0;
        }
        let c0 = src.cost_s + self.rest_s(g, src.node, src.offset_m);
        s.cost[srci] = c0;
        s.parent_edge[srci] = NONE;
        s.stamp[srci] = gen;
        heap_push(
            &mut s.heap,
            HeapItem {
                cost: c0,
                node: src.node,
            },
        );
        let mut work = 0u64;
        let mut settled = 0u32;
        let mut first = true;
        let restricted = !s.source_first_edges.is_empty();
        while let Some(HeapItem { cost, node }) = heap_pop(&mut s.heap) {
            // Every node no costlier than the stop is settled (ties included): its label and
            // its parents are final; nothing popped from now on can lower them.
            if let Some(k) = stop {
                let k = k as usize;
                if s.stamp[k] == gen
                    && cost > s.cost[k]
                    && (also == NONE
                        || (s.stamp[also as usize] == gen && cost > s.cost[also as usize]))
                {
                    break;
                }
            }
            work += 1;
            let n = node as usize;
            if s.stamp[n] != gen || cost > s.cost[n] {
                continue;
            }
            if settled >= p.max_settled {
                break;
            }
            settled += 1;
            let restrict = first && restricted;
            first = false;
            let from_open = g.open(n, src.mask);
            for e in g.out_edges(node) {
                if restrict && !s.source_first_edges.contains(&(e as u32)) {
                    continue;
                }
                let to = g.edge_to[e] as usize;
                if to == srci {
                    continue;
                }
                let Some(closed_s) = g.entry_s(from_open, to, src.mask) else {
                    continue;
                };
                work += 1;
                let c = cost + self.cost(t, e) + closed_s;
                if c > p.horizon_s + src.cost_s || c.is_nan() {
                    continue;
                }
                let better = s.stamp[to] != gen
                    || c < s.cost[to]
                    || (c == s.cost[to] && (e as u32) < s.parent_edge[to]);
                if better {
                    s.stamp[to] = gen;
                    s.cost[to] = c;
                    s.parent_edge[to] = e as u32;
                    heap_push(
                        &mut s.heap,
                        HeapItem {
                            cost: c,
                            node: to as u32,
                        },
                    );
                }
            }
        }
        work
    }

    /// The search's start only (the source's label and the heap), resumed by
    /// [`Self::settle`] as `arrival` and `path` ask (speed C, `docs/perf/speed_c.md`). The
    /// pops of a resumed search are a prefix of the whole search's, in its order (the heap's
    /// order is strict), so each node settled has the whole search's label and way. The
    /// stop asked for (`stop_at`, `stop_also`) is taken and needs nothing more: only what
    /// is asked for is settled.
    /// Track 2f: whether `s` holds a search [`RoutePlanner::search`] may keep for `src` (see
    /// there): the same source node, offset, cost and road types (as bits), the same first
    /// edges, and no other search since.
    #[inline]
    fn same_source(s: &PlanScratch, src: &PlanSource) -> bool {
        s.reuse
            && s.keyed_gen != 0
            && s.keyed_gen == s.generation
            && s.source_node == src.node
            && s.source_offset_m.to_bits() == src.offset_m.to_bits()
            && s.source_cost_s.to_bits() == src.cost_s.to_bits()
            && s.resume.mask == src.mask
            && s.resume.cost_s.to_bits() == src.cost_s.to_bits()
            && src.first_edges.len() <= s.source_first_edges.capacity()
            && s.source_first_edges[..] == *src.first_edges
    }

    fn search_start(&self, g: &RoadGraph, s: &mut PlanScratch, src: &PlanSource) {
        s.stop_at = None;
        s.stop_also = NONE;
        s.resume.active = false;
        s.work = 0;
        s.generation = s.generation.wrapping_add(1);
        if s.generation == 0 {
            s.stamp.iter_mut().for_each(|x| *x = 0);
            s.generation = 1;
        }
        let gen = s.generation;
        s.kheap.clear();
        s.source_node = src.node;
        s.source_offset_m = src.offset_m;
        s.source_cost_s = src.cost_s;
        s.source_first_edges.clear();
        let cap = s.source_first_edges.capacity();
        for &e in src.first_edges.iter().take(cap) {
            s.source_first_edges.push(e);
        }
        let srci = src.node as usize;
        if srci >= g.node_count() || !g.exists(srci) {
            s.source_node = NONE;
            return;
        }
        let c0 = src.cost_s + self.rest_s(g, src.node, src.offset_m);
        s.cost[srci] = c0;
        s.parent_edge[srci] = NONE;
        s.stamp[srci] = gen;
        kheap_push(
            &mut s.kheap,
            heap_key(&HeapItem {
                cost: c0,
                node: src.node,
            }),
        );
        s.resume = super::Resume {
            active: true,
            first: true,
            settled: 0,
            mask: src.mask,
            cost_s: src.cost_s,
        };
    }

    /// One pop of the resumed search, as [`Self::search_counted`]'s loop makes it: the pop,
    /// and if the node is settled now, its relaxations. False once the search has ended (the
    /// heap empty, or `max_settled` reached). Its work is added to `PlanScratch::work`.
    #[inline(always)]
    fn step(&self, g: &RoadGraph, t: &CostTable, s: &mut PlanScratch) -> bool {
        let p = &self.params;
        let Some(HeapItem { cost, node }) = kheap_pop(&mut s.kheap).map(key_item) else {
            s.resume.active = false;
            return false;
        };
        let gen = s.generation;
        let mut work = 1u64;
        let n = node as usize;
        if s.stamp[n] != gen || cost > s.cost[n] {
            s.work += work;
            return true;
        }
        if s.resume.settled >= p.max_settled {
            s.resume.active = false;
            s.work += work;
            return false;
        }
        s.resume.settled += 1;
        let restrict = s.resume.first && !s.source_first_edges.is_empty();
        s.resume.first = false;
        let srci = s.source_node as usize;
        let (mask, cost_s) = (s.resume.mask, s.resume.cost_s);
        let from_open = g.open(n, mask);
        for e in g.out_edges(node) {
            if restrict && !s.source_first_edges.contains(&(e as u32)) {
                continue;
            }
            let to = g.edge_to[e] as usize;
            if to == srci {
                continue;
            }
            let Some(closed_s) = g.entry_s(from_open, to, mask) else {
                continue;
            };
            work += 1;
            let c = cost + self.cost(t, e) + closed_s;
            if c > p.horizon_s + cost_s || c.is_nan() {
                continue;
            }
            let better = s.stamp[to] != gen
                || c < s.cost[to]
                || (c == s.cost[to] && (e as u32) < s.parent_edge[to]);
            if better {
                s.stamp[to] = gen;
                s.cost[to] = c;
                s.parent_edge[to] = e as u32;
                kheap_push(
                    &mut s.kheap,
                    heap_key(&HeapItem {
                        cost: c,
                        node: to as u32,
                    }),
                );
            }
        }
        s.work += work;
        true
    }

    /// Whether `node`'s label is final now: the search has ended, or the next pop is costlier
    /// than its label (every node no costlier than it is settled, ties included).
    #[inline]
    fn is_settled(s: &PlanScratch, node: u32) -> bool {
        if !s.resume.active {
            return true;
        }
        let n = node as usize;
        match s.kheap.first() {
            None => true,
            Some(&top) => s.stamp[n] == s.generation && key_item(top).cost > s.cost[n],
        }
    }

    /// Resumes the search until `node` is settled: every node no costlier than it is (ties
    /// included), so its label and way are final. The pops are [`Self::search_counted`]'s,
    /// except that the next is looked at before it is taken.
    fn settle(&self, g: &RoadGraph, t: &CostTable, s: &mut PlanScratch, node: u32) {
        if !s.resume.active || node as usize >= g.node_count() {
            return;
        }
        while !Self::is_settled(s, node) {
            if !self.step(g, t, s) {
                break;
            }
        }
    }

    /// Nodes one [`RoutePlanner::advance`] settles (the step of the chooser's rounds; the
    /// result does not depend on it, only the work does).
    const ADVANCE_NODES: u32 = 48;
    /// Settles what an arrival at `node` reads: the node itself, or, at the source, the
    /// nodes of its in-edges (a loop back in).
    fn settle_for(&self, g: &RoadGraph, t: &CostTable, s: &mut PlanScratch, node: u32) {
        if !s.resume.active || node as usize >= g.node_count() {
            return;
        }
        if node != s.source_node {
            self.settle(g, t, s, node);
            return;
        }
        for &e in g.in_edge_list(node) {
            self.settle(g, t, s, g.edge_from[e as usize]);
        }
    }

    /// The best way to `offset_m` on `node`: (seconds, entry edge; `NONE` = straight
    /// ahead on the source node). See [`arrival_via_labels`].
    fn best_arrival(
        &self,
        g: &RoadGraph,
        t: &CostTable,
        s: &PlanScratch,
        node: u32,
        offset_m: f32,
    ) -> (f32, u32) {
        let gen = s.generation;
        arrival_via_labels(self, g, t, s, node, offset_m, |n| {
            if s.stamp[n as usize] == gen {
                s.cost[n as usize]
            } else {
                f32::INFINITY
            }
        })
    }
}

/// The arrival at `offset_m` on `node` from a search's labels (`reached(n)`: the label of
/// node `n`'s stop line, `f32::INFINITY` if none), and the edge it enters by (`NONE`:
/// straight ahead on the source node).
///
/// - `node` is the source: straight ahead if the point lies ahead, else (or if better) a
///   loop back in by one of its in-edges (never one from an open road when the source is
///   closed to the route, `RoadGraph::entry_s`).
/// - any other node: its own label (its stop line), less the floor time of the part of the
///   node beyond the point (`min_sample_share` x free flow, so never below the label of
///   the node before). So the arrival is a function of the node's label alone, the same
///   for a full search, for one that stopped as soon as the node was settled, and for a
///   table of times to go toward the node (`route_table.rs`), whatever the point's offset.
pub(crate) fn arrival_via_labels(
    m: &MeasuredTimes,
    g: &RoadGraph,
    t: &CostTable,
    s: &PlanScratch,
    node: u32,
    offset_m: f32,
    reached: impl Fn(u32) -> f32,
) -> (f32, u32) {
    if (node as usize) >= g.node_count() || s.source_node == NONE {
        return (f32::INFINITY, NONE);
    }
    let rest = rest_floor_s(m, g, node, offset_m);
    let via = |e: u32| -> f32 {
        let ei = e as usize;
        let r = reached(g.edge_from[ei]);
        if !r.is_finite() {
            return f32::INFINITY;
        }
        r + (m.cost(t, ei) - rest).max(0.0)
    };
    if node != s.source_node {
        let e = s.parent_edge[node as usize];
        if e == NONE || !reached(node).is_finite() {
            return (f32::INFINITY, NONE);
        }
        return (via(e), e);
    }
    let mut best = (f32::INFINITY, NONE);
    if offset_m >= s.source_offset_m {
        best = (
            s.source_cost_s + (offset_m - s.source_offset_m) / speed(g, node),
            NONE,
        );
    }
    let mask = s.resume.mask;
    let closed = !g.open(node as usize, mask);
    for &e in g.in_edge_list(node) {
        let from = g.edge_from[e as usize];
        if closed && g.open(from as usize, mask) {
            continue;
        }
        // Out of the source node only by one of the search's first edges.
        if from == s.source_node
            && !s.source_first_edges.is_empty()
            && !s.source_first_edges.contains(&e)
        {
            continue;
        }
        let c = via(e);
        if c < best.0 || (c == best.0 && best.1 != NONE && e < best.1) {
            best = (c, e);
        }
    }
    best
}

/// The floor time of the part of `node` beyond `offset_m`: what an arrival at the point
/// saves against the node's stop line. Every edge into `node` costs at least the floor time
/// of its box and the whole node, so the difference is never negative.
pub(crate) fn rest_floor_s(m: &MeasuredTimes, g: &RoadGraph, node: u32, offset_m: f32) -> f32 {
    let len = g.node_length_m[node as usize];
    m.params.min_sample_share * (len - offset_m.clamp(0.0, len)) / speed(g, node)
}

/// Writes the node path from the source to `node`, entered by `entry` (`NONE`: the source
/// node itself), into `out`; returns the count (see `RoutePlanner::path`).
pub(crate) fn write_path(
    g: &RoadGraph,
    s: &PlanScratch,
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
    // Length: `node`, then the chain from edge_from[entry] back to the source.
    let mut len = 1usize;
    let mut n = g.edge_from[entry as usize];
    loop {
        len += 1;
        if n == s.source_node {
            break;
        }
        let e = s.parent_edge[n as usize];
        if e == NONE || len > g.node_count() + 1 {
            return 0;
        }
        n = g.edge_from[e as usize];
    }
    let cap = out.len();
    let mut i = len - 1;
    if i < cap {
        out[i] = node;
    }
    let mut n = g.edge_from[entry as usize];
    loop {
        i -= 1;
        if i < cap {
            out[i] = n;
        }
        if i == 0 {
            break;
        }
        n = g.edge_from[s.parent_edge[n as usize] as usize];
    }
    len.min(cap)
}

impl RoutePlanner for MeasuredTimes {
    fn applies_sets(&self) -> bool {
        true
    }
    /// Rebuild only (allocation allowed): new entries get free flow; `aux` becomes one
    /// "seconds since the last sample" per edge.
    fn init_costs(&self, g: &RoadGraph, t: &mut CostTable) {
        for (e, c) in t.edge_s.iter_mut().enumerate() {
            let free = free_edge_s(g, e);
            if !c.is_finite() {
                *c = free;
            }
            // A carried-over number never below the floor of the new geometry.
            *c = c.max(free * self.params.min_sample_share);
        }
        for (n, c) in t.node_s.iter_mut().enumerate() {
            if !c.is_finite() {
                *c = free_node_s(g, n as u32);
            }
        }
        let e = g.edge_count();
        let k = Self::HABIT_K;
        if t.habit.len() != e * k {
            t.habit.clear();
            t.habit.resize(e * k, f32::NAN);
        }
        for b in t.habit.chunks_exact_mut(k) {
            if !b[0].is_finite() || !b[1].is_finite() {
                b[0] = 0.0;
                b[1] = 0.0;
            }
        }
        if t.aux.len() != Self::aux_len(g) {
            t.aux.clear();
            t.aux.resize(Self::aux_len(g), 0.0);
        }
        // The numbers computed once, always anew (the geometry may have changed).
        let n = g.node_count();
        for k in 0..e {
            t.aux[2 * e + k] = free_edge_s(g, k);
            t.aux[3 * e + n + k] = if turn_back_avoidable(g, k) { 1.0 } else { 0.0 };
        }
        for k in 0..n {
            t.aux[3 * e + k] = free_node_s(g, k as u32);
        }
        for k in 0..e {
            t.aux[e + k] = self.edge_cost(g, t, k);
        }
    }

    fn record(&self, g: &RoadGraph, t: &mut CostTable, sample: Traversal) {
        let e = sample.edge as usize;
        if e >= t.edge_s.len() || !sample.seconds.is_finite() {
            return;
        }
        let pre = Self::has_pre(t);
        let free = if pre {
            t.aux[2 * t.edge_s.len() + e]
        } else {
            free_edge_s(g, e)
        };
        let x = sample.seconds.max(free * self.params.min_sample_share);
        let c = &mut t.edge_s[e];
        *c = if c.is_finite() {
            *c + self.params.sample_weight * (x - *c)
        } else {
            x
        };
        if let Some(a) = t.aux.get_mut(e) {
            *a = 0.0;
        }
        let k = Self::HABIT_K;
        if let Some(b) = t.habit.get_mut(e * k..e * k + k) {
            let n = (b[1] + 1.0).min(self.params.habit_samples.max(1.0));
            b[0] += (x - b[0]) / n;
            b[1] = n;
        }
        let c = if pre {
            self.edge_cost_pre(g, t, e)
        } else {
            self.edge_cost(g, t, e)
        };
        if let Some(a) = t.aux.get_mut(t.edge_s.len() + e) {
            *a = c;
        }
    }

    fn refresh(&self, g: &RoadGraph, live: &LiveView, t: &mut CostTable, dt_s: f32) {
        if Self::has_pre(t) {
            self.refresh_pre(g, live, t, dt_s);
            return;
        }
        let p = &self.params;
        for (n, c) in t.node_s.iter_mut().enumerate() {
            let free = free_node_s(g, n as u32);
            let standing = live.standing.get(n).copied().unwrap_or(0);
            *c = if standing >= p.jam_min_standing {
                free.max(live.oldest_s.get(n).copied().unwrap_or(0.0))
            } else {
                free
            };
        }
        let k = (dt_s / p.relax_tau_s).clamp(0.0, 1.0);
        let ne = t.edge_s.len();
        if t.aux.len() < 2 * ne {
            return;
        }
        for e in 0..ne {
            t.aux[e] += dt_s;
            let age = t.aux[e];
            let held = p.relax_only_empty
                && live
                    .vehicles
                    .get(g.edge_to[e] as usize)
                    .is_some_and(|&v| v > 0);
            if age >= p.quiet_s && !held {
                let free = free_edge_s(g, e);
                let to = if p.relax_to_habit {
                    free + p.habit_blend * (self.habit_s(g, t, e) - free)
                } else {
                    free
                };
                let c = &mut t.edge_s[e];
                *c += (to - *c) * k;
            }
            t.aux[ne + e] = self.edge_cost(g, t, e);
        }
    }

    fn search(&self, g: &RoadGraph, _t: &CostTable, s: &mut PlanScratch, src: &PlanSource) {
        // Track 2f: inside one run of the plan jobs (`s.reuse`: the cost table is borrowed
        // whole, so it cannot change), a search from the same source as the one this scratch
        // holds is kept as it is. Its labels and its heap are a function of the source, the
        // graph and the table only, and its pops so far are a prefix of the whole search's
        // (speed C), so what `arrival` and `path` read next is the same, bit for bit; only
        // the work counted (measures) is less. The search kept must be this planner's own
        // (`keyed_gen`: no other search has run on the scratch since).
        if Self::same_source(s, src) {
            s.stop_at = None;
            s.stop_also = NONE;
            s.work = 0;
            return;
        }
        // Speed C: the start only; `arrival` and `path` settle what they read. The job's
        // work (`PlanJob::work`, measures) is what was settled, in `s.work`.
        self.search_start(g, s, src);
        s.keyed_gen = if s.reuse && s.source_node != NONE {
            s.generation
        } else {
            0
        };
    }

    fn arrival(
        &self,
        g: &RoadGraph,
        t: &CostTable,
        s: &mut PlanScratch,
        node: u32,
        off: f32,
    ) -> f32 {
        self.settle_for(g, t, s, node);
        self.best_arrival(g, t, s, node, off).0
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
        self.settle_for(g, t, s, node);
        let (c, entry) = self.best_arrival(g, t, s, node, off);
        if !c.is_finite() {
            return 0;
        }
        write_path(g, s, node, entry, out)
    }

    /// What `arrival` at `node` reads is final: the node's label (or, at the source, the
    /// labels of its in-edges' nodes).
    fn arrival_known(&self, g: &RoadGraph, _t: &CostTable, s: &PlanScratch, node: u32) -> bool {
        if !s.resume.active || node as usize >= g.node_count() {
            return true;
        }
        if node != s.source_node {
            return Self::is_settled(s, node);
        }
        g.in_edge_list(node)
            .iter()
            .all(|&e| Self::is_settled(s, g.edge_from[e as usize]))
    }

    fn advance(&self, g: &RoadGraph, t: &CostTable, s: &mut PlanScratch) -> bool {
        if !s.resume.active {
            return false;
        }
        let target = s.resume.settled.saturating_add(Self::ADVANCE_NODES);
        while s.resume.settled < target {
            if !self.step(g, t, s) {
                break;
            }
        }
        true
    }

    /// Speed C: from the search as far as it has gone. A node not settled yet has a final
    /// label of at least the next pop's cost `h`, so its arrival (its label, less at most the
    /// floor time of the node beyond the point, and never below the label it is entered
    /// from) is at least `h - rest`, here less a margin far above the rounding of these sums.
    /// A settled node: its arrival itself.
    fn arrival_bound(
        &self,
        g: &RoadGraph,
        t: &CostTable,
        s: &PlanScratch,
        node: u32,
        off: f32,
    ) -> f32 {
        if node as usize >= g.node_count() || s.source_node == NONE {
            return f32::INFINITY;
        }
        if self.arrival_known(g, t, s, node) {
            return self.best_arrival(g, t, s, node, off).0;
        }
        if node == s.source_node {
            // Straight ahead or round by a loop: never before the source's own cost.
            return s.source_cost_s;
        }
        let h = match s.kheap.first() {
            Some(&top) => key_item(top).cost,
            None => return self.best_arrival(g, t, s, node, off).0,
        };
        let b = h - rest_floor_s(self, g, node, off);
        b - (b.abs() + h.abs()) * 1e-4 - 1e-2
    }
}

/// [`less`] as one integer: `heap_key(a) < heap_key(b)` exactly when `less(a, b)`, for every
/// cost that is not NaN (the f32 order mapped onto the unsigned one, -0 and +0 the same, then
/// the node). Speed C: one compare, no branch.
#[inline(always)]
fn heap_key(a: &HeapItem) -> u64 {
    let b = a.cost.to_bits();
    let k = if b & 0x7fff_ffff == 0 {
        0x8000_0000
    } else if b >> 31 != 0 {
        !b
    } else {
        b | 0x8000_0000
    };
    (u64::from(k) << 32) | u64::from(a.node)
}

/// Track 2f: the item of key `k` ([`heap_key`]). The cost's bits come back exactly for every
/// cost but -0, which comes back +0 (the two compare the same, and no search cost is -0: a
/// sum of times and the source's rest, `x + y` is -0 only when both are).
#[inline(always)]
fn key_item(k: u64) -> HeapItem {
    let m = (k >> 32) as u32;
    let b = if m & 0x8000_0000 != 0 {
        m & 0x7fff_ffff
    } else {
        !m
    };
    HeapItem {
        cost: f32::from_bits(b),
        node: k as u32,
    }
}

/// [`heap_push`] on the keys themselves (`PlanScratch::kheap`, Track 2f; speed C kept the items
/// and made the key at each compare): the same places, the hole moving up.
#[inline]
fn kheap_push(heap: &mut Vec<u64>, k: u64) {
    if heap.len() == heap.capacity() {
        debug_assert!(false, "plan heap full");
        return;
    }
    let mut i = heap.len();
    heap.push(k);
    while i > 0 {
        let p = (i - 1) / 2;
        if k >= heap[p] {
            break;
        }
        heap[i] = heap[p];
        i = p;
    }
    heap[i] = k;
}

/// [`heap_pop`] on the keys themselves, bottom-up: the hole at the top goes down to a leaf by
/// the lesser child (one compare a level), then the last key rises into it. With the order
/// strict, every correct heap pops the same sequence (keys that compare equal are equal), so
/// this changes no result. No NaN cost may share the heap with another item (the searches
/// never push one).
#[inline]
fn kheap_pop(heap: &mut Vec<u64>) -> Option<u64> {
    let top = *heap.first()?;
    let last = heap.pop()?;
    let n = heap.len();
    if n == 0 {
        return Some(top);
    }
    let mut i = 0;
    loop {
        let c = 2 * i + 1;
        if c >= n {
            break;
        }
        let m = if c + 1 < n && heap[c + 1] < heap[c] {
            c + 1
        } else {
            c
        };
        heap[i] = heap[m];
        i = m;
    }
    while i > 0 {
        let p = (i - 1) / 2;
        if last >= heap[p] {
            break;
        }
        heap[i] = heap[p];
        i = p;
    }
    heap[i] = last;
    Some(top)
}

pub(crate) fn less(a: &HeapItem, b: &HeapItem) -> bool {
    a.cost < b.cost || (a.cost == b.cost && a.node < b.node)
}

/// The searches' heap: binary, moving a hole instead of swapping (speed A, cut 2; four-ary
/// measured, with and without the hole, and it costs more: `docs/perf/speed_a.md`). With
/// `less` a strict order (ties broken by the node), every correct heap pops the same
/// sequence, so the form changes no result.
const HEAP_D: usize = 2;

/// Push without growth: the heap's capacity (edges + nodes + 1) is more than a search can
/// push (one per relaxation, plus the source).
pub(crate) fn heap_push(heap: &mut Vec<HeapItem>, item: HeapItem) {
    if heap.len() == heap.capacity() {
        debug_assert!(false, "plan heap full");
        return;
    }
    // The hole moves up; the item is written once.
    let mut i = heap.len();
    heap.push(item);
    while i > 0 {
        let p = (i - 1) / HEAP_D;
        if !less(&item, &heap[p]) {
            break;
        }
        heap[i] = heap[p];
        i = p;
    }
    heap[i] = item;
}

/// Moves item `i` down to its place (the hole moves down; the item is written once).
pub(crate) fn sift_down(heap: &mut [HeapItem], mut i: usize) {
    let n = heap.len();
    if i >= n {
        return;
    }
    let item = heap[i];
    loop {
        let first = HEAP_D * i + 1;
        if first >= n {
            break;
        }
        let mut m = first;
        for c in first + 1..(first + HEAP_D).min(n) {
            if less(&heap[c], &heap[m]) {
                m = c;
            }
        }
        if !less(&heap[m], &item) {
            break;
        }
        heap[i] = heap[m];
        i = m;
    }
    heap[i] = item;
}

/// Makes `heap` a heap (every parent first; the leaves need nothing).
pub(crate) fn heapify(heap: &mut [HeapItem]) {
    for i in (0..heap.len().div_ceil(HEAP_D)).rev() {
        sift_down(heap, i);
    }
}

pub(crate) fn heap_pop(heap: &mut Vec<HeapItem>) -> Option<HeapItem> {
    let n = heap.len();
    if n == 0 {
        return None;
    }
    heap.swap(0, n - 1);
    let top = heap.pop();
    sift_down(heap, 0);
    top
}

// ---------------------------------------------------------------------------------------
// Work per tick
// ---------------------------------------------------------------------------------------

/// The work budget of the planner per tick.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PlanBudget {
    /// Heap pops plus relaxations per tick, all searches together. Measured (test
    /// profile, opt-level 3, x86-64 under WSL): about 15 ns per unit, so 60,000 units are
    /// about 0.9 ms of one core per tick, 3.6 ms per frame at the fastest setting (4 ticks
    /// of 2 s), spread over the worker threads. On a network of the test city's size one
    /// search does about 3,200 units (bound 4,700): 12 searches per tick, 6 per simulated
    /// second, against about 0.4 new trips per simulated second in the recorded days. At 16
    /// times the city a full search does about 56,000 units (0.9 ms): the budget then
    /// allows one search per tick; see `docs/lane3-rules.md`.
    pub work_per_tick: u64,
}

impl Default for PlanBudget {
    fn default() -> Self {
        Self {
            work_per_tick: 60_000,
        }
    }
}

impl PlanBudget {
    /// Searches one tick may run on `g` (at least 1, so the queue always moves).
    pub fn searches_per_tick(&self, g: &RoadGraph, p: &RouteParams) -> usize {
        (self.work_per_tick / search_work_bound(g, p).max(1)).max(1) as usize
    }
}

/// The vehicles waiting for a search, first come first served, fixed memory (one slot per
/// vehicle slot; a vehicle is in the queue at most once).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct PlanQueue {
    ring: Vec<u32>,
    head: usize,
    len: usize,
    queued: Vec<bool>,
}

impl PlanQueue {
    /// At construction or rebuild only.
    pub fn new(vehicle_slots: usize) -> Self {
        Self {
            ring: vec![NONE; vehicle_slots],
            head: 0,
            len: 0,
            queued: vec![false; vehicle_slots],
        }
    }
    pub fn len(&self) -> usize {
        self.len
    }
    pub fn is_empty(&self) -> bool {
        self.len == 0
    }
    /// Asks for a search; false if already waiting (or out of range).
    pub fn push(&mut self, veh: u32) -> bool {
        let v = veh as usize;
        if v >= self.queued.len() || self.queued[v] {
            return false;
        }
        self.queued[v] = true;
        let at = (self.head + self.len) % self.ring.len();
        self.ring[at] = veh;
        self.len += 1;
        true
    }
    /// Drops a vehicle's request (removed trip): its slot is skipped when it comes up.
    pub fn cancel(&mut self, veh: u32) {
        if let Some(q) = self.queued.get_mut(veh as usize) {
            *q = false;
        }
    }
    /// Takes up to `out.len()` waiting vehicles, oldest request first. Returns the count.
    pub fn admit(&mut self, out: &mut [u32]) -> usize {
        let mut k = 0;
        while k < out.len() && self.len > 0 {
            let v = self.ring[self.head];
            self.head = (self.head + 1) % self.ring.len();
            self.len -= 1;
            if self.queued[v as usize] {
                self.queued[v as usize] = false;
                out[k] = v;
                k += 1;
            }
        }
        k
    }
}

#[cfg(test)]
pub(crate) mod testnet {
    //! Hand-built road graphs for the planner and chooser tests.

    use super::super::RoadGraph;

    /// A graph in owned arrays.
    #[derive(Clone, Debug, Default)]
    pub struct Graph {
        pub len: Vec<f32>,
        pub lanes: Vec<u8>,
        pub speed: Vec<f32>,
        pub off: Vec<u32>,
        pub from: Vec<u32>,
        pub to: Vec<u32>,
        pub junction: Vec<u32>,
        pub bx: Vec<f32>,
        pub in_off: Vec<u32>,
        pub in_edges: Vec<u32>,
    }

    impl Graph {
        /// Nodes with lengths, and edges (from, to, box length), any order.
        pub fn new(lengths: &[f32], edges: &[(u32, u32, f32)]) -> Self {
            let n = lengths.len();
            let mut es: Vec<(u32, u32, f32)> = edges.to_vec();
            es.sort_by_key(|e| e.0);
            let mut g = Graph {
                len: lengths.to_vec(),
                lanes: vec![1; n],
                speed: vec![5.0; n],
                ..Default::default()
            };
            g.off = vec![0; n + 1];
            for e in &es {
                g.off[e.0 as usize + 1] += 1;
            }
            for i in 0..n {
                g.off[i + 1] += g.off[i];
            }
            for e in &es {
                g.from.push(e.0);
                g.to.push(e.1);
                g.junction.push(0);
                g.bx.push(e.2);
            }
            g.in_off = vec![0; n + 1];
            for e in &es {
                g.in_off[e.1 as usize + 1] += 1;
            }
            for i in 0..n {
                g.in_off[i + 1] += g.in_off[i];
            }
            let mut fill = g.in_off.clone();
            g.in_edges = vec![0; es.len()];
            for (i, e) in es.iter().enumerate() {
                g.in_edges[fill[e.1 as usize] as usize] = i as u32;
                fill[e.1 as usize] += 1;
            }
            g
        }

        /// A `w` x `h` grid of junctions, two-way roads of `seg` metres between neighbours,
        /// every movement allowed except the U-turn (kept at the grid's corners and edges
        /// only when it is the sole way out).
        pub fn grid(w: u32, h: u32, seg: f32) -> Self {
            // Segments: horizontal then vertical; node = segment * 2 + dir (0: a->b).
            let mut ends: Vec<(u32, u32)> = Vec::new(); // (junction a, junction b)
            let j = |x: u32, y: u32| y * w + x;
            for y in 0..h {
                for x in 0..w - 1 {
                    ends.push((j(x, y), j(x + 1, y)));
                }
            }
            for y in 0..h - 1 {
                for x in 0..w {
                    ends.push((j(x, y), j(x, y + 1)));
                }
            }
            let nodes = ends.len() * 2;
            // Per junction: arriving nodes and leaving nodes.
            let jn = (w * h) as usize;
            let mut arrive: Vec<Vec<u32>> = vec![Vec::new(); jn];
            let mut leave: Vec<Vec<u32>> = vec![Vec::new(); jn];
            for (s, &(a, b)) in ends.iter().enumerate() {
                let ab = (s * 2) as u32;
                let ba = ab + 1;
                arrive[b as usize].push(ab);
                leave[a as usize].push(ab);
                arrive[a as usize].push(ba);
                leave[b as usize].push(ba);
            }
            let mut edges = Vec::new();
            for k in 0..jn {
                for &i in &arrive[k] {
                    for &o in &leave[k] {
                        let uturn = i / 2 == o / 2;
                        if !uturn || leave[k].len() == 1 {
                            edges.push((i, o, 15.0));
                        }
                    }
                }
            }
            Self::new(&vec![seg; nodes], &edges)
        }

        pub fn view(&self) -> RoadGraph<'_> {
            RoadGraph {
                node_length_m: &self.len,
                node_lanes: &self.lanes,
                node_free_speed: &self.speed,
                edge_offsets: &self.off,
                edge_from: &self.from,
                edge_to: &self.to,
                edge_junction: &self.junction,
                edge_box_length_m: &self.bx,
                in_offsets: &self.in_off,
                in_edges: &self.in_edges,
                node_bit: &[],
                closed_lanes: &[],
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::testnet::Graph;
    use super::*;
    use crate::rules::signal_core::testkit::mix;
    use crate::rules::test_alloc;

    /// Speed C, Track 2f: the heap of keys pops what the plain one pops, pushes and pops
    /// interleaved, with ties of cost (broken by node), duplicates, zeros of both signs,
    /// negatives and infinity, and each key gives its item back. Would prove it wrong: one
    /// item popped out of `less`'s order, or a cost other than -0 not coming back bit for bit.
    #[test]
    fn keyed_heap_pops_the_plain_heaps_sequence() {
        let costs = [
            0.0f32,
            -0.0,
            1.0,
            1.0,
            2.5,
            -3.0,
            f32::INFINITY,
            7.25,
            1e30,
            1e-30,
        ];
        for seed in 0..200u64 {
            let (mut a, mut b) = (Vec::with_capacity(4096), Vec::with_capacity(4096));
            let mut popped = 0;
            for k in 0..3000u64 {
                let r = mix(seed * 7919 + k);
                if r.is_multiple_of(3) {
                    let (x, y) = (heap_pop(&mut a), kheap_pop(&mut b).map(key_item));
                    match (x, y) {
                        (Some(x), Some(y)) => {
                            assert!(!less(&x, &y) && !less(&y, &x), "{x:?} vs {y:?}");
                            assert_eq!(x.node, y.node);
                            popped += 1;
                        }
                        (None, None) => {}
                        _ => panic!("one heap empty"),
                    }
                } else {
                    let c = costs[(r >> 8) as usize % costs.len()] * ((r >> 16) % 4) as f32;
                    // -0.0 only on its own nodes, so equal items are equal bits.
                    let node = ((r >> 24) % 64) as u32 * 2 + u32::from(c.is_sign_negative());
                    let it = HeapItem { cost: c, node };
                    if it.cost.is_nan() {
                        continue;
                    }
                    heap_push(&mut a, it);
                    kheap_push(&mut b, heap_key(&it));
                }
            }
            while let Some(x) = heap_pop(&mut a) {
                let y = kheap_pop(&mut b).map(key_item).expect("same length");
                assert!(!less(&x, &y) && !less(&y, &x));
                assert_eq!(x.node, y.node);
                popped += 1;
            }
            assert!(kheap_pop(&mut b).is_none());
            assert!(popped > 1000);
        }
        // Every cost but -0 comes back bit for bit (the node too); -0 comes back +0.
        for k in 0..200_000u64 {
            let r = mix(k);
            let c = f32::from_bits(r as u32);
            if c.is_nan() {
                continue;
            }
            let it = key_item(heap_key(&HeapItem {
                cost: c,
                node: (r >> 32) as u32,
            }));
            assert_eq!(it.node, (r >> 32) as u32);
            let want = if c.to_bits() == 0x8000_0000 {
                0
            } else {
                c.to_bits()
            };
            assert_eq!(it.cost.to_bits(), want, "{c:e}");
        }
        assert_eq!(
            key_item(heap_key(&HeapItem {
                cost: -0.0,
                node: 3
            }))
            .cost
            .to_bits(),
            0
        );
    }

    fn table(g: &RoadGraph) -> CostTable {
        table_for(g, &MeasuredTimes::default())
    }

    /// The table as planner `p` starts it (its edge costs are cached in `aux`).
    fn table_for(g: &RoadGraph, p: &MeasuredTimes) -> CostTable {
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

    fn src(node: u32) -> PlanSource<'static> {
        PlanSource {
            node,
            offset_m: 0.0,
            cost_s: 0.0,
            first_edges: &[],
            mask: u64::MAX,
        }
    }

    /// Two ways from node 0 to node 3: via 1 (short) or via 2 (long).
    fn diamond() -> Graph {
        Graph::new(
            &[100.0, 100.0, 300.0, 100.0],
            &[(0, 1, 10.0), (0, 2, 10.0), (1, 3, 10.0), (2, 3, 10.0)],
        )
    }

    /// Would prove it wrong: the route not following the measured times (it keeps the
    /// short way after vehicles measured it far slower, or does not come back once the
    /// short way has been quiet long enough to relax to free flow).
    #[test]
    fn follows_measured_times_and_relaxes() {
        let gg = diamond();
        let g = gg.view();
        // The relaxation to free flow (the default before `docs/h3_blend.md`).
        let p = MeasuredTimes {
            params: RouteParams {
                quiet_s: 1800.0,
                relax_tau_s: 1800.0,
                relax_to_habit: false,
                // The diamond's node ids are not `segment * 2 + direction`: 0 -> 1 would read
                // as a turn back (CONTRACT 19.4), which is not what this test is about.
                turn_back_penalty_s: 0.0,
                ..RouteParams::default()
            },
        };
        let mut t = table_for(&g, &p);
        let mut s = PlanScratch::new(g.node_count(), g.edge_count());
        let mut out = [0u32; 8];
        p.search(&g, &t, &mut s, &src(0));
        let n = p.path(&g, &t, &mut s, 3, 50.0, &mut out);
        assert_eq!(&out[..n], &[0, 1, 3], "free flow: the short way");
        // Edge 0 -> 1 is edge index 0 (sorted by from, stable): measured very slow.
        for _ in 0..20 {
            p.record(
                &g,
                &mut t,
                Traversal {
                    edge: 0,
                    seconds: 900.0,
                },
            );
        }
        p.search(&g, &t, &mut s, &src(0));
        let n = p.path(&g, &t, &mut s, 3, 50.0, &mut out);
        assert_eq!(&out[..n], &[0, 2, 3], "measured slow: the long way");
        // Quiet for a long time: relaxes, and the short way returns.
        let live = LiveView {
            vehicles: &[0; 4],
            standing: &[0; 4],
            oldest_s: &[0.0; 4],
            target_demand: &[],
        };
        for _ in 0..6000 {
            p.refresh(&g, &live, &mut t, 2.0);
        }
        p.search(&g, &t, &mut s, &src(0));
        let n = p.path(&g, &t, &mut s, 3, 50.0, &mut out);
        assert_eq!(&out[..n], &[0, 1, 3], "relaxed: the short way again");
    }

    /// Would prove it wrong: with `relax_to_habit`, a quiet edge relaxing to free flow (or
    /// staying jammed) instead of to its long-run mean; the habit not being the plain mean
    /// of its first samples.
    #[test]
    fn relaxes_to_its_habit() {
        let gg = diamond();
        let g = gg.view();
        let p = MeasuredTimes {
            params: RouteParams {
                quiet_s: 120.0,
                relax_tau_s: 120.0,
                relax_to_habit: true,
                habit_blend: 1.0,
                ..RouteParams::default()
            },
        };
        let mut t = table(&g);
        let free = free_edge_s(&g, 0);
        let usual = 3.0 * free;
        for _ in 0..32 {
            p.record(
                &g,
                &mut t,
                Traversal {
                    edge: 0,
                    seconds: usual,
                },
            );
        }
        assert!((p.habit_s(&g, &t, 0) - usual).abs() < 1e-3 * usual);
        // A jam: four very slow samples move the live time far, the habit less.
        for _ in 0..4 {
            p.record(
                &g,
                &mut t,
                Traversal {
                    edge: 0,
                    seconds: 20.0 * free,
                },
            );
        }
        let habit = p.habit_s(&g, &t, 0);
        // usual + (1 - (31/32)^4) * (20 - 3) * free = 1.67 x usual.
        assert!(habit > 1.6 * usual && habit < 1.75 * usual, "habit {habit}");
        assert!(t.edge_s[0] > 10.0 * free);
        let live = LiveView {
            vehicles: &[0; 4],
            standing: &[0; 4],
            oldest_s: &[0.0; 4],
            target_demand: &[],
        };
        for _ in 0..1000 {
            p.refresh(&g, &live, &mut t, 2.0);
        }
        assert!(
            (t.edge_s[0] - habit).abs() < 0.01 * habit,
            "relaxed to the habit"
        );
        // An edge never sampled relaxes to free flow.
        assert_eq!(p.habit_s(&g, &t, 1), free_edge_s(&g, 1));
        // A blend of one half relaxes halfway from free flow to the habit.
        let half = MeasuredTimes {
            params: RouteParams {
                habit_blend: 0.5,
                ..p.params
            },
        };
        for _ in 0..1000 {
            half.refresh(&g, &live, &mut t, 2.0);
        }
        let mid = free + 0.5 * (habit - free);
        assert!((t.edge_s[0] - mid).abs() < 0.01 * mid, "blended halfway");
    }

    /// Would prove it wrong: with `relax_only_empty`, an edge relaxing while vehicles are
    /// on the node it enters, or not relaxing once that node is empty.
    #[test]
    fn relaxes_only_when_empty() {
        let gg = diamond();
        let g = gg.view();
        let p = MeasuredTimes {
            params: RouteParams {
                quiet_s: 120.0,
                relax_tau_s: 120.0,
                relax_only_empty: true,
                relax_to_habit: false,
                ..RouteParams::default()
            },
        };
        let mut t = table(&g);
        for _ in 0..20 {
            p.record(
                &g,
                &mut t,
                Traversal {
                    edge: 0,
                    seconds: 900.0,
                },
            );
        }
        let slow = t.edge_s[0];
        // Edge 0 enters node 1: one vehicle on it, moving, for 2,000 s.
        let busy = LiveView {
            vehicles: &[0, 1, 0, 0],
            standing: &[0, 0, 0, 0],
            oldest_s: &[0.0; 4],
            target_demand: &[],
        };
        for _ in 0..1000 {
            p.refresh(&g, &busy, &mut t, 2.0);
        }
        assert_eq!(t.edge_s[0], slow, "held while occupied");
        let empty = LiveView {
            vehicles: &[0; 4],
            ..busy
        };
        for _ in 0..600 {
            p.refresh(&g, &empty, &mut t, 2.0);
        }
        assert!(
            t.edge_s[0] < 1.01 * free_edge_s(&g, 0),
            "relaxed once empty"
        );
    }

    /// Would prove it wrong: a sealed jam (no traversal ever measured) not raising the
    /// cost of the jammed node, so the route keeps going into it.
    #[test]
    fn live_view_steers_around_a_sealed_jam() {
        let gg = diamond();
        let g = gg.view();
        // As above: the diamond's 0 -> 1 is no turn back (CONTRACT 19.4's cost 0 for it).
        let p = MeasuredTimes {
            params: RouteParams {
                turn_back_penalty_s: 0.0,
                ..RouteParams::default()
            },
        };
        let mut t = table_for(&g, &p);
        let mut s = PlanScratch::new(4, 4);
        let live = LiveView {
            vehicles: &[0, 12, 0, 0],
            standing: &[0, 12, 0, 0],
            oldest_s: &[0.0, 1200.0, 0.0, 0.0],
            target_demand: &[],
        };
        p.refresh(&g, &live, &mut t, 2.0);
        p.search(&g, &t, &mut s, &src(0));
        let mut out = [0u32; 8];
        let n = p.path(&g, &t, &mut s, 3, 50.0, &mut out);
        assert_eq!(&out[..n], &[0, 2, 3]);
        // A single car waiting at a light is not a jam.
        let live = LiveView {
            vehicles: &[0, 1, 0, 0],
            standing: &[0, 1, 0, 0],
            oldest_s: &[0.0, 1200.0, 0.0, 0.0],
            target_demand: &[],
        };
        p.refresh(&g, &live, &mut t, 2.0);
        p.search(&g, &t, &mut s, &src(0));
        let n = p.path(&g, &t, &mut s, 3, 50.0, &mut out);
        assert_eq!(&out[..n], &[0, 1, 3]);
    }

    /// Would prove it wrong: a destination behind the vehicle on its own node, or a
    /// restricted first edge, not honoured; an unreachable node reported reachable.
    #[test]
    fn loops_first_edges_and_unreachable() {
        // A ring 0 -> 1 -> 2 -> 0, and 3 unreachable.
        let gg = Graph::new(
            &[100.0, 100.0, 100.0, 100.0],
            &[(0, 1, 10.0), (1, 2, 10.0), (2, 0, 10.0), (0, 2, 10.0)],
        );
        let g = gg.view();
        let p = MeasuredTimes::default();
        let t = table(&g);
        let mut s = PlanScratch::new(4, 4);
        let mut out = [0u32; 8];
        let source = PlanSource {
            node: 0,
            offset_m: 60.0,
            cost_s: 0.0,
            first_edges: &[],
            mask: u64::MAX,
        };
        p.search(&g, &t, &mut s, &source);
        let n = p.path(&g, &t, &mut s, 0, 20.0, &mut out);
        assert_eq!(&out[..n], &[0, 2, 0], "behind on its own node: a loop");
        let n = p.path(&g, &t, &mut s, 0, 80.0, &mut out);
        assert_eq!(&out[..n], &[0], "ahead on its own node");
        assert!(!p.arrival(&g, &t, &mut s, 3, 0.0).is_finite());
        assert_eq!(p.path(&g, &t, &mut s, 3, 0.0, &mut out), 0);
        // Only edge 0 -> 1 (index 0) allowed first.
        let first = [0u32];
        let source = PlanSource {
            first_edges: &first,
            mask: u64::MAX,
            ..source
        };
        p.search(&g, &t, &mut s, &source);
        let n = p.path(&g, &t, &mut s, 2, 50.0, &mut out);
        assert_eq!(&out[..n], &[0, 1, 2]);
    }

    /// The steady cost (E19, 2026-12-08). Would prove it wrong: a search told to stop at a
    /// node (`PlanScratch::stop_at`) giving that node an arrival or a path other than the
    /// whole search's, bit for bit, on a 20 x 20 grid with measured costs, one set with many
    /// equal costs (ties); or not doing less work in sum; or the stop outliving its search.
    #[test]
    fn a_search_stopped_at_its_target_gives_the_whole_search_answer() {
        let gg = Graph::grid(20, 20, 120.0);
        let g = gg.view();
        let p = MeasuredTimes::default();
        let nn = g.node_count() as u64;
        for ties in [false, true] {
            let mut t = table(&g);
            for e in 0..g.edge_count() {
                let x = if ties {
                    30.0 + (mix(e as u64) % 3) as f32 * 10.0
                } else {
                    30.0 + (mix(e as u64) % 200) as f32
                };
                p.record(
                    &g,
                    &mut t,
                    Traversal {
                        edge: e as u32,
                        seconds: x,
                    },
                );
            }
            let mut s = PlanScratch::new(g.node_count(), g.edge_count());
            let (mut a, mut b) = ([0u32; 64], [0u32; 64]);
            let (mut whole, mut stopped) = (0u64, 0u64);
            for k in 0..400u64 {
                let from = (mix(k) % nn) as u32;
                let to = if k % 50 == 0 {
                    from
                } else {
                    (mix(k ^ 0x5eed) % nn) as u32
                };
                let off = (mix(k ^ 7) % 100) as f32;
                whole += p.search_counted(&g, &t, &mut s, &src(from));
                let ca = p.arrival(&g, &t, &mut s, to, off);
                let na = p.path(&g, &t, &mut s, to, off, &mut a);
                s.stop_at = Some(to);
                stopped += p.search_counted(&g, &t, &mut s, &src(from));
                assert_eq!(s.stop_at, None, "the search takes the stop");
                let cb = p.arrival(&g, &t, &mut s, to, off);
                let nb = p.path(&g, &t, &mut s, to, off, &mut b);
                assert_eq!(ca.to_bits(), cb.to_bits(), "ties {ties}: {from} -> {to}");
                assert_eq!(&a[..na], &b[..nb], "ties {ties}: {from} -> {to}");
            }
            println!("ties {ties}: work whole {whole}, stopped {stopped}");
            assert!(stopped < whole, "{stopped} / {whole}");
        }
    }

    /// Track 2f: would prove it wrong: a search kept for a job from the same source
    /// (`PlanScratch::reuse`) reading any arrival, path or settled check other than a fresh
    /// search's, bit for bit (20 x 20 grid, measured costs with and without ties, a few
    /// sources repeated, the kept search advanced further than a fresh one would be); a search
    /// kept across a different source, offset, cost, mask or first edges,
    /// across a whole search (`search_counted`) or outside `reuse`; or no search kept at all.
    #[test]
    fn a_kept_search_reads_as_a_fresh_one() {
        let gg = Graph::grid(20, 20, 120.0);
        let g = gg.view();
        let p = MeasuredTimes::default();
        let nn = g.node_count() as u64;
        for ties in [false, true] {
            let mut t = table(&g);
            for e in 0..g.edge_count() {
                let x = if ties {
                    30.0 + (mix(e as u64) % 3) as f32 * 10.0
                } else {
                    30.0 + (mix(e as u64) % 200) as f32
                };
                p.record(
                    &g,
                    &mut t,
                    Traversal {
                        edge: e as u32,
                        seconds: x,
                    },
                );
            }
            let mut kept = PlanScratch::new(g.node_count(), g.edge_count());
            kept.reuse = true;
            let mut fresh = PlanScratch::new(g.node_count(), g.edge_count());
            let (mut a, mut b) = ([0u32; 64], [0u32; 64]);
            let mut hits = 0u32;
            for k in 0..600u64 {
                // Runs of three jobs from one start (four sources, two offsets, two costs,
                // two masks, two first-edge sets); a run often differs from the one before
                // in one of them only.
                let j = k / 3;
                let from = (mix((j / 8) % 4) % nn) as u32;
                let fe_buf = [g.out_edges(from).start as u32];
                let fe: &[u32] = if j % 11 == 0 { &fe_buf } else { &[] };
                let src_k = PlanSource {
                    node: from,
                    offset_m: if j % 3 == 0 { 25.0 } else { 0.0 },
                    cost_s: if j % 5 == 0 { 3.5 } else { 0.0 },
                    first_edges: fe,
                    mask: if j % 7 == 0 { u64::MAX - 1 } else { u64::MAX },
                };
                let to = (mix(k ^ 0x5eed) % nn) as u32;
                let off = (mix(k ^ 7) % 100) as f32;
                p.search(&g, &t, &mut kept, &src_k);
                // Kept: it has settled nodes already (a fresh start has settled none).
                if kept.resume.settled > 0 {
                    hits += 1;
                }
                p.search(&g, &t, &mut fresh, &src_k);
                // The kept search sometimes runs ahead of anything this job reads.
                if k % 3 == 0 {
                    p.advance(&g, &t, &mut kept);
                }
                for node in [to, (to + 17) % nn as u32] {
                    assert!(
                        !p.arrival_known(&g, &t, &fresh, node)
                            || p.arrival_known(&g, &t, &kept, node),
                        "a kept search is at least as far"
                    );
                    let ca = p.arrival(&g, &t, &mut fresh, node, off);
                    let cb = p.arrival(&g, &t, &mut kept, node, off);
                    assert_eq!(
                        ca.to_bits(),
                        cb.to_bits(),
                        "ties {ties} k {k}: {from} -> {node}"
                    );
                    let na = p.path(&g, &t, &mut fresh, node, off, &mut a);
                    let nb = p.path(&g, &t, &mut kept, node, off, &mut b);
                    assert_eq!(&a[..na], &b[..nb], "ties {ties} k {k}: {from} -> {node}");
                }
                // A whole search on the scratch: the next is a fresh start.
                if k % 41 == 0 {
                    p.search_counted(&g, &t, &mut kept, &src_k);
                    p.search(&g, &t, &mut kept, &src_k);
                    assert_eq!(
                        kept.resume.settled, 0,
                        "after a whole search: a fresh start"
                    );
                }
            }
            assert!(hits > 300, "ties {ties}: kept {hits} of 600");
            // Outside `reuse`: never kept.
            fresh.reuse = false;
            p.search(&g, &t, &mut fresh, &src(1));
            assert_eq!(fresh.keyed_gen, 0);
            p.search(&g, &t, &mut fresh, &src(1));
            assert_eq!(fresh.resume.settled, 0, "outside reuse: a fresh start");
        }
    }

    fn path_hash(out: &[u32], arrival: f32) -> u64 {
        let mut h = arrival.to_bits() as u64;
        for &n in out {
            h = mix(h ^ n as u64);
        }
        h
    }

    /// Would prove it wrong, with 10,000 vehicles asking in one tick, on a 15 x 15 grid
    /// (420 two-way segments, the test city's size) and a 60 x 60 grid (7,080, about 16
    /// times it): any tick whose search work
    /// exceeds `work_per_tick`; a vehicle not served within ceil(10,000 / searches per tick)
    /// ticks; a vehicle's route that differs from the one it gets when it asks alone, or
    /// when the tick's searches are split over 4 threads instead of 1.
    #[test]
    fn work_per_tick_bounded_with_10k_asking_test_city_size() {
        work_per_tick_bounded(15, 15);
    }

    #[test]
    fn work_per_tick_bounded_with_10k_asking_16x_size() {
        work_per_tick_bounded(60, 60);
    }

    fn work_per_tick_bounded(w: u32, h: u32) {
        let gg = Graph::grid(w, h, 120.0);
        let g = gg.view();
        let p = MeasuredTimes::default();
        let mut t = table(&g);
        // Some measured costs, so the routes are not all free-flow ties.
        for e in 0..g.edge_count() {
            let x = 30.0 + (mix(e as u64) % 200) as f32;
            p.record(
                &g,
                &mut t,
                Traversal {
                    edge: e as u32,
                    seconds: x,
                },
            );
        }
        let nodes = g.node_count() as u64;
        let budget = PlanBudget::default();
        let bound = search_work_bound(&g, &p.params);
        let k = budget.searches_per_tick(&g, &p.params);
        let vehicles = 10_000usize;
        let src_of = |v: usize| (mix(v as u64 * 3 + 1) % nodes) as u32;
        let dst_of = |v: usize| (mix(v as u64 * 3 + 2) % nodes) as u32;

        let run = |threads: usize| -> (Vec<u64>, u64, usize) {
            let mut q = PlanQueue::new(vehicles);
            for v in 0..vehicles {
                assert!(q.push(v as u32));
            }
            assert!(!q.push(17), "a vehicle waits at most once");
            let mut hashes = vec![0u64; vehicles];
            let mut scratch: Vec<PlanScratch> = (0..threads)
                .map(|_| PlanScratch::new(g.node_count(), g.edge_count()))
                .collect();
            let mut admitted = vec![0u32; k];
            let mut worst = 0u64;
            let mut ticks = 0usize;
            while !q.is_empty() {
                let m = q.admit(&mut admitted);
                ticks += 1;
                let jobs = &admitted[..m];
                let chunk = m.div_ceil(threads);
                let results: Vec<(u64, Vec<(usize, u64)>)> = std::thread::scope(|sc| {
                    let mut hs = Vec::new();
                    for (part, sc_) in jobs.chunks(chunk.max(1)).zip(scratch.iter_mut()) {
                        let (g, t, p) = (&g, &t, &p);
                        hs.push(sc.spawn(move || {
                            let mut work = 0;
                            let mut res = Vec::new();
                            let mut out = [0u32; 64];
                            for &v in part {
                                let v = v as usize;
                                work += p.search_counted(g, t, sc_, &src(src_of(v)));
                                let a = p.arrival(g, t, sc_, dst_of(v), 10.0);
                                let n = p.path(g, t, sc_, dst_of(v), 10.0, &mut out);
                                res.push((v, path_hash(&out[..n], a)));
                            }
                            (work, res)
                        }));
                    }
                    hs.into_iter().map(|h| h.join().unwrap()).collect()
                });
                let mut tick_work = 0;
                for (w, res) in results {
                    tick_work += w;
                    for (v, h) in res {
                        hashes[v] = h;
                    }
                }
                worst = worst.max(tick_work);
            }
            (hashes, worst, ticks)
        };
        let (h1, worst1, ticks) = run(1);
        let (h4, worst4, _) = run(4);
        eprintln!(
            "grid {w}x{h}: {} nodes, {} edges; bound per search {bound}, {k} searches per \
             tick, worst tick work {worst1} (budget {}), {ticks} ticks for 10,000",
            g.node_count(),
            g.edge_count(),
            budget.work_per_tick
        );
        assert!(worst1 <= budget.work_per_tick && worst4 <= budget.work_per_tick);
        assert_eq!(ticks, vehicles.div_ceil(k));
        assert_eq!(h1, h4, "threads changed a route");
        // Alone: the same route as in the crowd.
        let mut s = PlanScratch::new(g.node_count(), g.edge_count());
        let mut out = [0u32; 64];
        for v in (0..vehicles).step_by(97) {
            p.search(&g, &t, &mut s, &src(src_of(v)));
            let a = p.arrival(&g, &t, &mut s, dst_of(v), 10.0);
            let n = p.path(&g, &t, &mut s, dst_of(v), 10.0, &mut out);
            assert_eq!(h1[v], path_hash(&out[..n], a), "vehicle {v}");
        }
    }

    /// Would prove it wrong: any heap allocation in `search`, `arrival`, `path`, `record`,
    /// `refresh` or the queue after construction.
    #[test]
    fn no_allocation_in_steady_state() {
        let gg = Graph::grid(12, 12, 100.0);
        let g = gg.view();
        let p = MeasuredTimes::default();
        let mut t = table(&g);
        let mut s = PlanScratch::new(g.node_count(), g.edge_count());
        let mut q = PlanQueue::new(256);
        let mut out = [0u32; 32];
        let mut adm = [0u32; 8];
        let nn = g.node_count();
        let zeros = vec![0u16; nn];
        let olds = vec![500.0f32; nn];
        let stand: Vec<u16> = (0..nn).map(|i| (i % 5) as u16).collect();
        let before = test_alloc::allocations();
        for tick in 0..200u64 {
            for v in 0..40u32 {
                q.push((v * 7 + tick as u32) % 256);
            }
            let m = q.admit(&mut adm);
            for &v in &adm[..m] {
                p.search(&g, &t, &mut s, &src(v % nn as u32));
                let a = p.arrival(&g, &t, &mut s, (v * 13) % nn as u32, 5.0);
                let n = p.path(&g, &t, &mut s, (v * 13) % nn as u32, 5.0, &mut out);
                if a.is_finite() && n > 1 {
                    p.record(
                        &g,
                        &mut t,
                        Traversal {
                            edge: v % 100,
                            seconds: a,
                        },
                    );
                }
            }
            let live = LiveView {
                vehicles: &zeros,
                standing: &stand,
                oldest_s: &olds,
                target_demand: &[],
            };
            p.refresh(&g, &live, &mut t, 2.0);
        }
        assert_eq!(
            test_alloc::allocations(),
            before,
            "allocated in steady state"
        );
    }

    /// Measures one search on a 15 x 15 and a 60 x 60 grid (the test profile is optimised,
    /// opt-level 3, with debug assertions): prints the work and ns per work unit, to size
    /// `PlanBudget::work_per_tick`.
    #[test]
    fn measure_search_cost() {
        measure(15);
        measure(60);
    }

    fn measure(w: u32) {
        let gg = Graph::grid(w, w, 120.0);
        let g = gg.view();
        let p = MeasuredTimes::default();
        let t = table(&g);
        let mut s = PlanScratch::new(g.node_count(), g.edge_count());
        let mut samples = Vec::new();
        let mut units = 0u64;
        for v in 0..200u64 {
            let t0 = std::time::Instant::now();
            units = p.search_counted(
                &g,
                &t,
                &mut s,
                &src((mix(v) % g.node_count() as u64) as u32),
            );
            samples.push(t0.elapsed().as_nanos() as f64 / units.max(1) as f64);
        }
        samples.sort_by(|a, b| a.total_cmp(b));
        let q = |f: f64| samples[((samples.len() - 1) as f64 * f) as usize];
        eprintln!(
            "search on {w}x{w} grid: {units} units; ns per unit p50 {:.1} p95 {:.1} p99 {:.1}",
            q(0.5),
            q(0.95),
            q(0.99)
        );
    }
}
