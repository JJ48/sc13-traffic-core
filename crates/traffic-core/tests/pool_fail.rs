//! The pool fails closed and can be stopped.
//!
//! Would prove it wrong: a panic in a worker's chunk that leaves `Pool::run` waiting; a panic
//! in the caller's own chunk that lets `run` return while workers still run the job (a use
//! after free of the job's closure); `stop_workers` that blocks, or a pool that does not work
//! after it.
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::mpsc;
use std::time::{Duration, Instant};
use traffic_core::pool::Pool;

/// Runs `f` on its own thread; fails if it has not finished within `secs`.
fn within(secs: u64, f: impl FnOnce() + Send + 'static) {
    let (tx, rx) = mpsc::channel();
    std::thread::spawn(move || {
        f();
        let _ = tx.send(());
    });
    assert!(
        rx.recv_timeout(Duration::from_secs(secs)).is_ok(),
        "did not finish within {secs} s (a hang)"
    );
}

#[test]
fn a_panic_in_a_workers_chunk_returns_to_the_caller() {
    within(10, || {
        let pool = Pool::new(4);
        let r = catch_unwind(AssertUnwindSafe(|| {
            pool.run(64, &|c, w| {
                if w != 0 && c % 7 == 3 {
                    panic!("test: a worker's chunk {c}");
                }
                std::thread::sleep(Duration::from_micros(200));
            })
        }));
        let p = r.expect_err("the worker's panic is passed on to the caller");
        assert!(p
            .downcast_ref::<String>()
            .is_some_and(|m| m.starts_with("test: a worker's chunk")));
        // The pool still runs a job after it.
        let n = AtomicUsize::new(0);
        pool.run(16, &|_, _| {
            n.fetch_add(1, Ordering::Relaxed);
        });
        assert_eq!(n.load(Ordering::Relaxed), 16);
    });
}

#[test]
fn a_panic_in_the_callers_chunk_waits_for_the_workers() {
    within(10, || {
        let pool = Pool::new(4);
        let chunks = 32;
        let finished = AtomicUsize::new(0);
        let r = catch_unwind(AssertUnwindSafe(|| {
            pool.run(chunks, &|_, w| {
                if w == 0 {
                    panic!("test: the caller's chunk");
                }
                std::thread::sleep(Duration::from_millis(5));
                finished.fetch_add(1, Ordering::Release);
            })
        }));
        assert!(r.is_err(), "the caller's panic is passed on");
        // No worker may still be inside the job once `run` has returned: every chunk a worker
        // took has finished. (Before the fix `run` unwound at once, with workers mid-chunk.)
        let at_return = finished.load(Ordering::Acquire);
        std::thread::sleep(Duration::from_millis(50));
        assert_eq!(
            at_return,
            finished.load(Ordering::Acquire),
            "workers were still running the job after `run` returned"
        );
    });
}

#[test]
fn stop_workers_twice_then_the_pool_runs_on_the_caller() {
    within(30, || {
        let mut pool = Pool::new(8);
        pool.stop_workers();
        pool.stop_workers();
        let sum = AtomicUsize::new(0);
        pool.run(37, &|c, w| {
            assert_eq!(w, 0, "no worker is left");
            sum.fetch_add(c, Ordering::Relaxed);
        });
        assert_eq!(sum.load(Ordering::Relaxed), (0..37).sum::<usize>());
        // The join's bound: the worst of 1,000 rounds of building 8 threads and stopping them.
        let mut worst = Duration::ZERO;
        for _ in 0..1000 {
            let mut p = Pool::new(8);
            p.run(8, &|_, _| {});
            let t = Instant::now();
            p.stop_workers();
            worst = worst.max(t.elapsed());
        }
        println!("POOL_STOP worst of 1000 stop_workers (7 workers): {worst:?}");
        assert!(worst < Duration::from_secs(1), "a join took {worst:?}");
    });
}
