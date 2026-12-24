//! A fixed pool of worker threads for the compute phase. Dispatching a job allocates
//! nothing (CONTRACT.md 5.2); workers have 256 KiB stacks. The caller's thread is worker 0
//! and takes chunks too. Results never depend on which worker ran which chunk: the step
//! gives each chunk disjoint outputs and each worker its own scratch.
//!
//! Failing closed: every chunk runs under
//! `catch_unwind` and is counted done whatever happens, so `run` always waits for every
//! worker to leave the job before it returns; the first panic's payload is then passed on to
//! the caller (`resume_unwind`), with whether a worker or the caller had it
//! ([`Pool::last_panic_in_worker`]). [`Pool::stop_workers`] joins the workers; the pool then
//! runs every chunk on the caller.
//!
//! Placement:
//! - Each participant claims its own contiguous range of a pass's chunks first, then the
//!   others' (`range_of`). The passes over the processing order have the same size, so a
//!   vehicle is read and written by the same core in pass after pass.
//! - [`Pool::new_pinned`] (opt-in): each worker is held to the logical processors of a physical
//!   core of its own (Windows; elsewhere the same as [`Pool::new`]). Unpinned, Windows often
//!   runs two of the step's threads on the two logical processors of one core.
//! - Track 2e+ ([`topo::plan`]): the cores are taken by L3 domain, the largest L3 first (one
//!   CCD of a Ryzen; the 3D V-Cache CCD of a dual-CCD X3D part), and within it the highest
//!   efficiency class first (the P-cores of a hybrid Intel part).

use std::any::Any;
use std::panic::{catch_unwind, resume_unwind, AssertUnwindSafe};
use std::sync::atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering};
use std::sync::{Arc, Condvar, Mutex, MutexGuard, PoisonError};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

type Job = dyn Fn(usize, usize) + Sync;

#[derive(Clone, Copy)]
struct JobPtr(*const Job);
// SAFETY: the pointer is only dereferenced while `Pool::run` keeps the job alive (it waits
// until no worker holds it before returning, on every path: a panicking chunk is caught).
unsafe impl Send for JobPtr {}

struct Ctl {
    epoch: u64,
    job: Option<JobPtr>,
    chunks: usize,
    /// Workers inside the current job.
    active: usize,
    quit: bool,
}

/// The first panic of the current job: its payload and whether a worker (not the caller)
/// had it.
type Caught = Option<(Box<dyn Any + Send>, bool)>;

/// A participant's chunk cursor, alone on its cache line (the others claim from it only once
/// their own range is done).
#[repr(align(128))]
#[derive(Default)]
struct Cursor(AtomicUsize);

/// The chunks a cursor claims past when nothing more may start (a panic): far above any
/// chunk count, and no `fetch_add` from it can wrap.
const STOPPED: usize = usize::MAX / 2;

struct Shared {
    ctl: Mutex<Ctl>,
    start: Condvar,
    done: Condvar,
    /// Per participant (the caller is 0): the next chunk of its own range,
    /// [`range_of`]. Speed C2: a participant runs the same chunks of every pass of the same
    /// size, so the vehicles one pass writes are read by the same core in the next (no line
    /// fetched from another core's cache); it takes the others' chunks only after its own.
    cursors: Box<[Cursor]>,
    done_chunks: AtomicUsize,
    /// Mirrors of `Ctl::epoch`, `Ctl::active` and `Ctl::quit`, read while spinning.
    epoch: AtomicU64,
    active: AtomicUsize,
    quit: AtomicBool,
    panicked: AtomicBool,
    last_in_worker: AtomicBool,
    caught: Mutex<Caught>,
}

/// A lock that a panic elsewhere cannot make unusable (no job runs under these locks, but
/// the pool must work after any panic).
fn lock<T>(m: &Mutex<T>) -> MutexGuard<'_, T> {
    m.lock().unwrap_or_else(PoisonError::into_inner)
}

/// How long a worker (or the caller, waiting for the workers) spins before it blocks: the
/// step dispatches many short jobs per tick, and a wake-up from a condition variable costs
/// tens of microseconds.
const SPIN: Duration = Duration::from_micros(100);

/// Spins until `ready()` or `SPIN` has passed; true if ready.
fn spin_until(ready: impl Fn() -> bool) -> bool {
    let t = Instant::now();
    loop {
        for _ in 0..64 {
            if ready() {
                return true;
            }
            std::hint::spin_loop();
        }
        if t.elapsed() >= SPIN {
            return ready();
        }
    }
}

pub struct Pool {
    threads: usize,
    shared: Arc<Shared>,
    handles: Vec<JoinHandle<()>>,
    /// Workers held to a core of their own ([`Pool::new_pinned`]).
    pinned: usize,
    /// Where [`Pool::new_pinned`] put them ([`topo::plan`]).
    place: topo::PlaceInfo,
}

/// Where the pinned workers go (Speed C2, with Track 2e+'s L3 domains). Pure: the machine's
/// cores and L3 caches in, one mask per worker out; [`place`] reads them from Windows.
/// Set-up only: it allocates.
pub mod topo {
    /// A physical core (`RelationProcessorCore`): its efficiency class (higher is faster: the
    /// P-cores of a hybrid Intel part, Zen 5 against Zen 5c; 0 on every core of a uniform
    /// part) and its logical processors (both SMT siblings).
    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    pub struct CoreInfo {
        pub class: u8,
        pub mask: usize,
    }

    /// A level-3 cache (`RelationCache`, `Level` 3): its size and the logical processors that
    /// share it. One per CCD on Ryzen / EPYC, one LLC on Intel.
    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    pub struct L3Info {
        pub bytes: u32,
        pub mask: usize,
    }

    /// The placement [`plan`] chose, for the host's log: the primary L3 domain (the one the
    /// workers fill first), and the logical processors the workers were given.
    #[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
    pub struct PlaceInfo {
        /// The primary domain's L3 size, bytes (0: none known).
        pub l3_bytes: u32,
        /// L3 domains seen.
        pub domains: u32,
        /// Physical cores in the primary domain.
        pub domain_cores: u32,
        /// Of them, those of the highest efficiency class (the P-cores of a hybrid part; all of
        /// them on a uniform one): how many workers fit before one shares a core or takes a
        /// slower one.
        pub domain_top_cores: u32,
        /// Its logical processors (the process's share).
        pub domain_mask: usize,
        /// The union of the masks given to workers (0: none placed).
        pub worker_mask: usize,
    }

    #[inline]
    fn low(mask: usize) -> u32 {
        mask.trailing_zeros()
    }

    /// Per worker `0..threads` (worker 0, the caller, is never held: 0), the mask of a
    /// physical core of its own, and what was chosen.
    ///
    /// - The cores are grouped by the L3 cache they share. The primary domain is the one with
    ///   the largest L3 (a 3D V-Cache CCD's 96 MB over the other CCD's 32 MB), then the most
    ///   physical cores, then the lowest logical processor. The other domains follow in the
    ///   same order: workers spill onto a second CCD only once the first is full.
    /// - Within a domain: the highest efficiency class first (P-cores before E-cores), then by
    ///   lowest logical processor, except that the system's first core (where the system's
    ///   own work and often the host's thread run) comes last of its class.
    /// - One worker per physical core (a core's mask holds its SMT siblings: no two workers
    ///   share a core) until every core has one; more workers than cores wrap around.
    /// - No L3 known: one domain of every core (the Speed C2 order). Fewer than 2 cores, or
    ///   `threads` < 2: nothing held.
    pub fn plan(threads: usize, cores: &[CoreInfo], l3: &[L3Info]) -> (Vec<usize>, PlaceInfo) {
        let mut out = vec![0usize; threads];
        let mut info = PlaceInfo::default();
        let cores: Vec<(usize, CoreInfo)> = cores
            .iter()
            .copied()
            .enumerate()
            .filter(|(_, c)| c.mask != 0)
            .collect();
        if threads < 2 || cores.len() < 2 {
            return (out, info);
        }
        // The distinct L3 domains that hold at least one core.
        let mut doms: Vec<L3Info> = Vec::new();
        for d in l3 {
            if d.mask != 0
                && !doms.iter().any(|x| x.mask == d.mask)
                && cores.iter().any(|(_, c)| c.mask & d.mask != 0)
            {
                doms.push(*d);
            }
        }
        // Each core in the first domain it shares a processor with; the others in a domain
        // of their own (L3 size 0).
        let mut members: Vec<Vec<(usize, CoreInfo)>> = vec![Vec::new(); doms.len()];
        let mut rest: Vec<(usize, CoreInfo)> = Vec::new();
        for &(i, c) in &cores {
            match doms.iter().position(|d| d.mask & c.mask != 0) {
                Some(k) => members[k].push((i, c)),
                None => rest.push((i, c)),
            }
        }
        let mut groups: Vec<(u32, Vec<(usize, CoreInfo)>)> = doms
            .iter()
            .zip(members)
            .map(|(d, m)| (d.bytes, m))
            .collect();
        if !rest.is_empty() {
            groups.push((0, rest));
        }
        let lowest = |m: &[(usize, CoreInfo)]| m.iter().map(|(_, c)| low(c.mask)).min();
        groups.sort_by(|a, b| {
            b.0.cmp(&a.0)
                .then(b.1.len().cmp(&a.1.len()))
                .then(lowest(&a.1).cmp(&lowest(&b.1)))
        });
        // The system's first core: the first the system lists (Speed C2's "first core").
        let first = cores[0].0;
        let mut order: Vec<usize> = Vec::with_capacity(cores.len());
        for (_, m) in groups.iter_mut() {
            m.sort_by(|a, b| {
                b.1.class
                    .cmp(&a.1.class)
                    .then((a.0 == first).cmp(&(b.0 == first)))
                    .then(low(a.1.mask).cmp(&low(b.1.mask)))
            });
            order.extend(m.iter().map(|(_, c)| c.mask));
        }
        for (w, o) in out.iter_mut().enumerate().skip(1) {
            *o = order[(w - 1) % order.len()];
        }
        let (bytes, prim) = &groups[0];
        let top = prim.iter().map(|(_, c)| c.class).max().unwrap_or(0);
        info = PlaceInfo {
            l3_bytes: *bytes,
            domains: doms.len() as u32,
            domain_cores: prim.len() as u32,
            domain_top_cores: prim.iter().filter(|(_, c)| c.class == top).count() as u32,
            domain_mask: prim.iter().fold(0, |m, (_, c)| m | c.mask),
            worker_mask: out.iter().fold(0, |m, &x| m | x),
        };
        (out, info)
    }

    #[cfg(test)]
    mod tests {
        use super::*;

        /// `n` cores of 2 logical processors each from logical processor `base`, class `class`.
        fn smt(n: usize, base: usize, class: u8) -> Vec<CoreInfo> {
            (0..n)
                .map(|k| CoreInfo {
                    class,
                    mask: 0b11 << (base + 2 * k),
                })
                .collect()
        }

        fn span(from: usize, n: usize) -> usize {
            (usize::MAX >> (usize::BITS as usize - n)) << from
        }

        fn distinct(masks: &[usize]) -> bool {
            let held: Vec<usize> = masks.iter().copied().filter(|&m| m != 0).collect();
            held.iter()
                .enumerate()
                .all(|(i, a)| held[i + 1..].iter().all(|b| a & b == 0))
        }

        /// A 9800X3D (or 7800X3D / 7700X): 8 cores / 16 threads on one CCD.
        #[test]
        fn single_ccd_takes_distinct_cores_of_its_one_l3() {
            let cores = smt(8, 0, 0);
            let l3 = [L3Info {
                bytes: 96 << 20,
                mask: span(0, 16),
            }];
            for threads in [2, 4, 8] {
                let (m, info) = plan(threads, &cores, &l3);
                assert_eq!(m[0], 0, "the caller is never held");
                assert!(distinct(&m), "{threads}: {m:x?}");
                assert_eq!(info.l3_bytes, 96 << 20);
                assert_eq!((info.domains, info.domain_cores), (1, 8));
                assert_eq!(info.domain_top_cores, 8);
                assert_eq!(info.domain_mask, span(0, 16));
                // Cores 1, 2, ... first; core 0 last.
                assert_eq!(m[1], 0b11 << 2);
                assert!(m.iter().all(|&x| x != 0b11) || threads > 8);
            }
            let (m, _) = plan(9, &cores, &l3);
            assert_eq!(m[8], 0b11, "the first core is the last taken");
            // More workers than cores wrap around.
            let (m, _) = plan(10, &cores, &l3);
            assert_eq!(m[9], m[1]);
            // No L3 known: the Speed C2 order (cores 1.. then core 0).
            let (m, info) = plan(9, &cores, &[]);
            assert_eq!(
                m[1..],
                [
                    4 * 3,
                    16 * 3,
                    64 * 3,
                    256 * 3,
                    1024 * 3,
                    4096 * 3,
                    16384 * 3,
                    3
                ]
            );
            assert_eq!(info.l3_bytes, 0);
        }

        /// A 9950X3D (or 7950X3D): CCD 0 with 96 MB of 3D V-Cache, CCD 1 with 32 MB, 8 cores
        /// each. Also with the V-Cache on the second CCD (as listed by some firmware).
        #[test]
        fn dual_ccd_x3d_fills_the_v_cache_ccd_first() {
            for vcache_first in [true, false] {
                let cores = smt(16, 0, 0);
                let (big, small) = if vcache_first { (0, 16) } else { (16, 0) };
                let l3 = [
                    L3Info {
                        bytes: if vcache_first { 96 << 20 } else { 32 << 20 },
                        mask: span(0, 16),
                    },
                    L3Info {
                        bytes: if vcache_first { 32 << 20 } else { 96 << 20 },
                        mask: span(16, 16),
                    },
                ];
                for threads in [2, 4, 8] {
                    let (m, info) = plan(threads, &cores, &l3);
                    assert!(distinct(&m));
                    assert_eq!(info.l3_bytes, 96 << 20);
                    assert_eq!((info.domains, info.domain_cores), (2, 8));
                    assert_eq!(info.domain_top_cores, 8);
                    assert_eq!(info.domain_mask, span(big, 16));
                    assert_eq!(
                        info.worker_mask & span(small, 16),
                        0,
                        "{threads} threads, V-Cache first {vcache_first}: {m:x?}"
                    );
                }
                // 9 workers: the whole V-Cache CCD (its first core last if it is core 0),
                // then the other CCD.
                let (m, info) = plan(10, &cores, &l3);
                assert!(distinct(&m));
                assert_eq!(m[1..9].iter().fold(0, |a, &x| a | x), span(big, 16));
                assert_ne!(m[9] & span(small, 16), 0);
                assert_eq!(info.worker_mask & span(big, 16), span(big, 16));
            }
            // The same size on both: the CCD with the lowest processors.
            let cores = smt(16, 0, 0);
            let l3 = [
                L3Info {
                    bytes: 32 << 20,
                    mask: span(16, 16),
                },
                L3Info {
                    bytes: 32 << 20,
                    mask: span(0, 16),
                },
            ];
            let (_, info) = plan(4, &cores, &l3);
            assert_eq!(info.domain_mask, span(0, 16));
        }

        /// A 14900K-like hybrid: 8 P-cores (class 1, SMT) then 16 E-cores (class 0, one
        /// logical processor each), one shared L3.
        #[test]
        fn hybrid_intel_takes_p_cores_only() {
            let mut cores = smt(8, 0, 1);
            cores.extend((0..16).map(|k| CoreInfo {
                class: 0,
                mask: 1 << (16 + k),
            }));
            let l3 = [L3Info {
                bytes: 36 << 20,
                mask: span(0, 32),
            }];
            for threads in [2, 4, 5, 8, 9] {
                let (m, info) = plan(threads, &cores, &l3);
                assert!(distinct(&m));
                assert_eq!((info.domain_cores, info.domain_top_cores), (24, 8));
                assert_eq!(
                    info.worker_mask & !span(0, 16),
                    0,
                    "{threads}: a worker on an E-core: {m:x?}"
                );
            }
            // E-cores listed first by the system: still the P-cores first.
            let mut rev: Vec<CoreInfo> = cores[8..].to_vec();
            rev.extend_from_slice(&cores[..8]);
            let (m, _) = plan(9, &rev, &l3);
            assert!(distinct(&m));
            assert_eq!(m[1..].iter().fold(0, |a, &x| a | x), span(0, 16));
            // The tenth worker goes to an E-core.
            let (m, _) = plan(10, &cores, &l3);
            assert_eq!(m[9].count_ones(), 1);
            assert!(m[9] >= 1 << 16);
        }
    }
}

/// Holding a worker to one physical core (Speed C2). Set-up only: it allocates.
#[cfg(windows)]
mod place {
    use super::topo::{plan, CoreInfo, L3Info, PlaceInfo};

    #[link(name = "kernel32")]
    extern "system" {
        fn GetLogicalProcessorInformationEx(rel: u32, buf: *mut u8, len: *mut u32) -> i32;
        fn GetActiveProcessorGroupCount() -> u16;
        fn GetCurrentProcess() -> isize;
        fn GetCurrentThread() -> isize;
        fn GetProcessAffinityMask(h: isize, process: *mut usize, system: *mut usize) -> i32;
        fn SetThreadAffinityMask(h: isize, mask: usize) -> usize;
    }

    /// `RelationProcessorCore`.
    const REL_CORE: u32 = 0;
    /// `RelationCache`.
    const REL_CACHE: u32 = 2;
    /// `RelationAll`.
    const REL_ALL: u32 = 0xffff;
    const USZ: usize = core::mem::size_of::<usize>();

    /// The system's records of one relation (all of them for `REL_ALL`); empty on failure.
    unsafe fn records(rel: u32) -> Vec<u8> {
        let mut len = 0u32;
        GetLogicalProcessorInformationEx(rel, core::ptr::null_mut(), &mut len);
        if len == 0 {
            return Vec::new();
        }
        let mut buf = vec![0u8; len as usize];
        if GetLogicalProcessorInformationEx(rel, buf.as_mut_ptr(), &mut len) == 0 {
            return Vec::new();
        }
        buf.truncate(len as usize);
        buf
    }

    /// The process's cores and L3 caches (processor group 0, the process's affinity).
    unsafe fn topology(proc_mask: usize) -> (Vec<CoreInfo>, Vec<L3Info>) {
        let buf = records(REL_ALL);
        let (mut cores, mut l3) = (Vec::new(), Vec::new());
        let mut at = 0usize;
        while at + 8 <= buf.len() {
            let rec = buf.as_ptr().add(at);
            let rel = core::ptr::read_unaligned(rec as *const u32);
            let size = core::ptr::read_unaligned(rec.add(4) as *const u32) as usize;
            if size == 0 || at + size > buf.len() {
                break;
            }
            // SYSTEM_LOGICAL_PROCESSOR_INFORMATION_EX: Relationship u32, Size u32, then
            // PROCESSOR_RELATIONSHIP: Flags u8, EfficiencyClass u8, Reserved [u8; 20],
            // GroupCount u16, GroupMask [GROUP_AFFINITY] at 32 (Mask usize, Group u16, ..);
            // or CACHE_RELATIONSHIP: Level u8, Associativity u8, LineSize u16, CacheSize u32,
            // Type u32 (0 unified), Reserved [u8; 18], GroupCount u16 (0 in older systems:
            // one), GroupMask at 40.
            if rel == REL_CORE && size >= 32 + USZ + 2 {
                let class = *rec.add(9);
                let groups = core::ptr::read_unaligned(rec.add(30) as *const u16);
                let mask = core::ptr::read_unaligned(rec.add(32) as *const usize);
                let group = core::ptr::read_unaligned(rec.add(32 + USZ) as *const u16);
                let m = mask & proc_mask;
                if groups == 1 && group == 0 && m != 0 {
                    cores.push(CoreInfo { class, mask: m });
                }
            } else if rel == REL_CACHE && size >= 40 + USZ + 2 && *rec.add(8) == 3 {
                let bytes = core::ptr::read_unaligned(rec.add(12) as *const u32);
                let kind = core::ptr::read_unaligned(rec.add(16) as *const u32);
                let groups = core::ptr::read_unaligned(rec.add(38) as *const u16);
                let mask = core::ptr::read_unaligned(rec.add(40) as *const usize);
                let group = core::ptr::read_unaligned(rec.add(40 + USZ) as *const u16);
                let m = mask & proc_mask;
                if kind == 0 && groups <= 1 && group == 0 && m != 0 {
                    l3.push(L3Info { bytes, mask: m });
                }
            }
            at += size;
        }
        (cores, l3)
    }

    /// Per worker `1..threads`, the mask of a physical core of its own (0: not held), by
    /// [`plan`] over the cores and L3 caches the process may use. Nothing on a machine of
    /// several processor groups, or when the query fails. (On an 8-core desktop, cores 1-3 for 4
    /// threads ran a large city 13 % faster than cores 7-5.)
    pub fn worker_masks(threads: usize) -> (Vec<usize>, PlaceInfo) {
        // SAFETY: plain Win32 calls; the buffers are as long as the calls say.
        unsafe {
            if GetActiveProcessorGroupCount() != 1 {
                return (vec![0; threads], PlaceInfo::default());
            }
            let (mut proc_mask, mut sys_mask) = (0usize, 0usize);
            if GetProcessAffinityMask(GetCurrentProcess(), &mut proc_mask, &mut sys_mask) == 0 {
                return (vec![0; threads], PlaceInfo::default());
            }
            let (cores, l3) = topology(proc_mask);
            plan(threads, &cores, &l3)
        }
    }

    /// Holds the calling thread to `mask`; true if it took.
    pub fn hold(mask: usize) -> bool {
        // SAFETY: a plain Win32 call on the calling thread's pseudo handle.
        mask != 0 && unsafe { SetThreadAffinityMask(GetCurrentThread(), mask) } != 0
    }
}

#[cfg(not(windows))]
mod place {
    use super::topo::PlaceInfo;
    pub fn worker_masks(threads: usize) -> (Vec<usize>, PlaceInfo) {
        (vec![0; threads], PlaceInfo::default())
    }
    pub fn hold(_mask: usize) -> bool {
        false
    }
}

/// Track 2e+: this machine's placement as [`Pool::new_pinned`] would choose it (the primary L3
/// domain, its cores and top-class cores), without starting a thread: for a host that sizes
/// its pool by the cores (a host's automatic setting). Set-up only: it allocates.
/// All 0 where the system does not say (not Windows, several processor groups).
pub fn machine_place() -> topo::PlaceInfo {
    place::worker_masks(2).1
}

/// How long [`Pool::new`] waits for its workers to have started.
const STARTUP_WAIT: Duration = Duration::from_secs(5);

/// Worker stack size (CONTRACT.md 5.2).
pub const STACK_BYTES: usize = 256 * 1024;

/// Participant `w`'s own chunks of `chunks` split among `threads`: `[a, b)`.
#[inline]
fn range_of(w: usize, threads: usize, chunks: usize) -> (usize, usize) {
    (w * chunks / threads, (w + 1) * chunks / threads)
}

fn work(shared: &Shared, job: &(dyn Fn(usize, usize) + Sync), chunks: usize, worker: usize) {
    let threads = shared.cursors.len();
    // Its own range first, then the others' in turn (each chunk claimed once, by one
    // `fetch_add` on the cursor of the range it is in).
    for k in 0..threads {
        let v = (worker + k) % threads;
        let end = range_of(v, threads, chunks).1;
        let cur = &shared.cursors[v].0;
        loop {
            let c = cur.fetch_add(1, Ordering::AcqRel);
            if c >= end {
                break;
            }
            if let Err(p) = catch_unwind(AssertUnwindSafe(|| job(c, worker))) {
                // The first panic is kept; no further chunk is started.
                if !shared.panicked.swap(true, Ordering::AcqRel) {
                    *lock(&shared.caught) = Some((p, worker != 0));
                }
                for x in shared.cursors.iter() {
                    x.0.fetch_max(STOPPED, Ordering::AcqRel);
                }
            }
            shared.done_chunks.fetch_add(1, Ordering::AcqRel);
        }
    }
}

impl Pool {
    pub fn new(threads: usize) -> Pool {
        Self::start(threads, false)
    }

    /// [`Pool::new`] with each worker held to a physical core of its own (Speed C2), where
    /// the system says which logical processors make up each core (Windows, one processor
    /// group); elsewhere the same as [`Pool::new`]. The caller's thread is never held. The
    /// results are the same as unpinned: which worker runs a chunk changes nothing.
    pub fn new_pinned(threads: usize) -> Pool {
        Self::start(threads, true)
    }

    /// Workers held to a core of their own (0 unless [`Pool::new_pinned`] could).
    pub fn pinned(&self) -> usize {
        self.pinned
    }

    /// Where [`Pool::new_pinned`] put the workers: the primary L3 domain and the masks given
    /// (all 0 unpinned or where nothing could be placed).
    pub fn place_info(&self) -> topo::PlaceInfo {
        self.place
    }

    /// Worker threads running (0 after [`Pool::stop_workers`]).
    pub fn running(&self) -> usize {
        self.handles.len()
    }

    fn start(threads: usize, pin: bool) -> Pool {
        let threads = threads.max(1);
        let (masks, place_info) = if pin && threads > 1 {
            place::worker_masks(threads)
        } else {
            (vec![0; threads], topo::PlaceInfo::default())
        };
        let held = Arc::new(AtomicUsize::new(0));
        let started = Arc::new(AtomicUsize::new(0));
        let shared = Arc::new(Shared {
            ctl: Mutex::new(Ctl {
                epoch: 0,
                job: None,
                chunks: 0,
                active: 0,
                quit: false,
            }),
            start: Condvar::new(),
            done: Condvar::new(),
            cursors: (0..threads).map(|_| Cursor::default()).collect(),
            done_chunks: AtomicUsize::new(0),
            epoch: AtomicU64::new(0),
            active: AtomicUsize::new(0),
            quit: AtomicBool::new(false),
            panicked: AtomicBool::new(false),
            last_in_worker: AtomicBool::new(false),
            caught: Mutex::new(None),
        });
        let mut handles = Vec::new();
        for (w, &mask) in masks.iter().enumerate().skip(1) {
            let sh = shared.clone();
            let (held, started) = (held.clone(), started.clone());
            let h = std::thread::Builder::new()
                .name(format!("traffic-worker-{w}"))
                .stack_size(STACK_BYTES)
                .spawn(move || {
                    if place::hold(mask) {
                        held.fetch_add(1, Ordering::AcqRel);
                    }
                    started.fetch_add(1, Ordering::AcqRel);
                    let mut seen = 0u64;
                    loop {
                        spin_until(|| {
                            sh.epoch.load(Ordering::Acquire) != seen
                                || sh.quit.load(Ordering::Acquire)
                        });
                        let (job, chunks) = {
                            let mut c = lock(&sh.ctl);
                            loop {
                                if c.quit {
                                    return;
                                }
                                if c.epoch != seen {
                                    seen = c.epoch;
                                    if let Some(j) = c.job {
                                        c.active += 1;
                                        sh.active.fetch_add(1, Ordering::AcqRel);
                                        break (j, c.chunks);
                                    }
                                }
                                c = sh.start.wait(c).unwrap_or_else(PoisonError::into_inner);
                            }
                        };
                        // SAFETY: `run` does not return while `active > 0`.
                        work(&sh, unsafe { &*job.0 }, chunks, w);
                        let mut c = lock(&sh.ctl);
                        c.active -= 1;
                        sh.active.fetch_sub(1, Ordering::AcqRel);
                        if c.active == 0 {
                            sh.done.notify_all();
                        }
                    }
                })
                .expect("spawn worker");
            handles.push(h);
        }
        // Set-up only: wait until every worker has started (and, pinned, tried to hold its
        // core, so `pinned` is known). A thread's start-up in the runtime may allocate (with
        // the test harness's output capture, a thread-local's destructor is registered); a
        // worker the system started late would do that inside a later call, where nothing may
        // allocate (CONTRACT 23.26). Bounded: a worker not started by then does it later.
        let t = Instant::now();
        while started.load(Ordering::Acquire) < handles.len() && t.elapsed() < STARTUP_WAIT {
            std::thread::yield_now();
        }
        Pool {
            threads,
            shared,
            handles,
            pinned: held.load(Ordering::Acquire),
            place: place_info,
        }
    }

    pub fn threads(&self) -> usize {
        self.threads
    }

    /// Whether the last panic that [`Pool::run`] passed on happened in a worker's chunk
    /// (false: in a chunk the caller ran, or none passed on since the last call). Reading it
    /// clears it, so a later panic outside any pass does not read an earlier one's.
    pub fn take_panic_in_worker(&self) -> bool {
        self.shared.last_in_worker.swap(false, Ordering::AcqRel)
    }

    /// Stops and joins the workers. Safe to call twice and in any state (`&mut self`: never
    /// during a job). Each worker sees `quit` within one spin period (100 µs) or one wake-up
    /// of its condition variable and ends; no job is waited for. Afterwards [`Pool::run`]
    /// runs every chunk on the caller (as worker 0), with the same results.
    pub fn stop_workers(&mut self) {
        {
            let mut c = lock(&self.shared.ctl);
            c.quit = true;
            self.shared.quit.store(true, Ordering::Release);
            self.shared.start.notify_all();
        }
        for h in self.handles.drain(..) {
            let _ = h.join();
        }
    }

    /// Runs `job(chunk, worker)` for every chunk in `0..chunks`, on all workers, and
    /// returns when all are done. `worker` is in `0..threads()`. A panic in any chunk is
    /// passed on to the caller after every worker has left the job (no further chunk starts
    /// once one has panicked).
    pub fn run(&self, chunks: usize, job: &(dyn Fn(usize, usize) + Sync)) {
        if chunks == 0 {
            return;
        }
        if self.threads == 1 || chunks == 1 || self.handles.is_empty() {
            for c in 0..chunks {
                if let Err(p) = catch_unwind(AssertUnwindSafe(|| job(c, 0))) {
                    self.shared.last_in_worker.store(false, Ordering::Release);
                    resume_unwind(p);
                }
            }
            return;
        }
        let sh = &*self.shared;
        sh.panicked.store(false, Ordering::Release);
        // SAFETY: lifetime erased; see JobPtr.
        let ptr: *const Job =
            unsafe { std::mem::transmute::<&(dyn Fn(usize, usize) + Sync), &'static Job>(job) };
        {
            let mut c = lock(&sh.ctl);
            for (w, x) in sh.cursors.iter().enumerate() {
                x.0.store(range_of(w, self.threads, chunks).0, Ordering::Release);
            }
            sh.done_chunks.store(0, Ordering::Release);
            c.job = Some(JobPtr(ptr));
            c.chunks = chunks;
            c.epoch += 1;
            sh.epoch.store(c.epoch, Ordering::Release);
            sh.start.notify_all();
        }
        work(sh, job, chunks, 0);
        // No worker joins after this; then wait for those inside.
        lock(&sh.ctl).job = None;
        // After a panic no further chunk is claimed, so the chunks never started are never
        // counted done: then only the workers inside are waited for.
        let all_done = || {
            sh.done_chunks.load(Ordering::Acquire) >= chunks || sh.panicked.load(Ordering::Acquire)
        };
        let finished = || all_done() && sh.active.load(Ordering::Acquire) == 0;
        if !spin_until(finished) {
            let mut c = lock(&sh.ctl);
            while c.active > 0 || !all_done() {
                c = sh.done.wait(c).unwrap_or_else(PoisonError::into_inner);
            }
        }
        if sh.panicked.load(Ordering::Acquire) {
            if let Some((p, in_worker)) = lock(&sh.caught).take() {
                sh.last_in_worker.store(in_worker, Ordering::Release);
                resume_unwind(p);
            }
        }
    }
}

impl Drop for Pool {
    fn drop(&mut self) {
        self.stop_workers();
    }
}
/// A raw pointer that chunks use to write disjoint elements of one slice.
#[derive(Clone, Copy)]
pub struct SyncPtr<T>(pub *mut T);
// SAFETY: users write disjoint indices only.
unsafe impl<T> Send for SyncPtr<T> {}
unsafe impl<T> Sync for SyncPtr<T> {}

impl<T> SyncPtr<T> {
    pub fn new(s: &mut [T]) -> Self {
        Self(s.as_mut_ptr())
    }
    /// # Safety
    /// `i` in bounds, and no other thread touches element `i` meanwhile.
    #[allow(clippy::mut_from_ref)]
    pub unsafe fn get(&self, i: usize) -> &mut T {
        &mut *self.0.add(i)
    }
    /// # Safety
    /// `a..a + len` in bounds, and no other thread touches it meanwhile.
    #[allow(clippy::mut_from_ref)]
    pub unsafe fn slice(&self, a: usize, len: usize) -> &mut [T] {
        std::slice::from_raw_parts_mut(self.0.add(a), len)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::atomic::AtomicU64;

    /// Track 2e+: this machine's placement (`--run-ignored only --no-capture`).
    #[test]
    #[ignore = "prints this machine's topology"]
    fn this_machines_placement() {
        for threads in [2, 4, 8] {
            let pool = Pool::new_pinned(threads);
            let pi = pool.place_info();
            eprintln!(
                "threads {threads}: {} of {} held; l3 {} MB ({} domains), {} cores, domain mask {:#x}, worker mask {:#x}",
                pool.pinned(),
                threads - 1,
                pi.l3_bytes >> 20,
                pi.domains,
                pi.domain_cores,
                pi.domain_mask,
                pi.worker_mask
            );
        }
    }

    #[test]
    fn every_chunk_runs_once() {
        let pool = Pool::new(4);
        for round in 0..200 {
            let sum = AtomicU64::new(0);
            pool.run(37, &|c, w| {
                assert!(w < 4);
                sum.fetch_add(c as u64 + round, Ordering::Relaxed);
            });
            assert_eq!(
                sum.load(Ordering::Relaxed),
                (0..37).map(|c| c + round).sum::<u64>()
            );
        }
    }

    /// Speed C2: own ranges first, then the others'; pinned or not, every chunk runs exactly
    /// once, for chunk counts below, at and above the thread count.
    #[test]
    fn every_chunk_runs_once_in_ranges_and_pinned() {
        for pool in [Pool::new(4), Pool::new_pinned(4), Pool::new_pinned(3)] {
            assert!(pool.pinned() < pool.threads());
            for chunks in [1usize, 2, 3, 4, 5, 7, 37, 300] {
                let seen: Vec<AtomicU64> = (0..chunks).map(|_| AtomicU64::new(0)).collect();
                pool.run(chunks, &|c, w| {
                    assert!(w < pool.threads());
                    seen[c].fetch_add(1, Ordering::Relaxed);
                });
                assert!(
                    seen.iter().all(|x| x.load(Ordering::Relaxed) == 1),
                    "{chunks}"
                );
            }
        }
    }

    #[test]
    fn ranges_cover_the_chunks_once() {
        for threads in 1..9 {
            for chunks in 0..70 {
                let mut next = 0;
                for w in 0..threads {
                    let (a, b) = range_of(w, threads, chunks);
                    assert_eq!(a, next);
                    assert!(b >= a);
                    next = b;
                }
                assert_eq!(next, chunks);
            }
        }
    }
}
