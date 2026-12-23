#![forbid(unsafe_code)]

//! Closed-loop latency, multi-core throughput, and deterministic hash verification benchmark.

use det_contact_bench::{
    run_batch_parallel, Body, PdParams, Restitution, SimConfig, SimState, SplitMix64,
};
use std::time::Instant;

fn make_scene(seed: u64, bodies: usize, world_len: i64) -> SimState {
    let mut rng = SplitMix64::new(seed);
    let mut bs = Vec::with_capacity(bodies);
    for _ in 0..bodies {
        bs.push(Body {
            pos: rng.range_i64(0, world_len),
            vel: rng.range_i64(-25, 25),
        });
    }
    SimState::new(bs)
}

fn percentile_us(sorted_ns: &[u64], pct: f64) -> f64 {
    if sorted_ns.is_empty() {
        return 0.0;
    }
    let idx = (((sorted_ns.len() - 1) as f64) * pct).round() as usize;
    sorted_ns[idx.min(sorted_ns.len() - 1)] as f64 / 1_000.0
}

fn main() {
    let cfg = SimConfig {
        world_len: 10_000,
        contact_radius: 12,
        restitution: Restitution::Elastic,
        pd: PdParams { kp_num: 3, kd_num: 2, div_scale: 16, max_force: 40 },
    };

    // 1. Single-scene closed-loop step latency distribution (64 bodies, 4,096 ticks).
    let n_bodies = 64;
    let n_ticks = 4_096;
    let mut rng = SplitMix64::new(0x5C1E_5E01);
    let targets: Vec<i64> = (0..n_ticks).map(|_| rng.range_i64(0, cfg.world_len)).collect();
    let mut state = make_scene(0x5C1E_5E02, n_bodies, cfg.world_len);
    let mut latencies_ns = Vec::with_capacity(n_ticks);

    // Warmup
    for &t in targets.iter().take(128) {
        state.step_tick(&cfg, t);
    }
    state = make_scene(0x5C1E_5E02, n_bodies, cfg.world_len);
    for &t in &targets {
        let t0 = Instant::now();
        state.step_tick(&cfg, t);
        latencies_ns.push(t0.elapsed().as_nanos() as u64);
    }
    latencies_ns.sort_unstable();
    let p50 = percentile_us(&latencies_ns, 0.50);
    let p95 = percentile_us(&latencies_ns, 0.95);
    let p99 = percentile_us(&latencies_ns, 0.99);

    // 2. Arbitrary-point snapshot/restore bit-exact check.
    let mut split_state = make_scene(0x5C1E_5E02, n_bodies, cfg.world_len);
    split_state.run_targets(&cfg, &targets[..1337]);
    let snap = split_state.snapshot();
    let mut restored = SimState::restore(&snap).expect("valid snapshot");
    restored.run_targets(&cfg, &targets[1337..]);
    assert_eq!(state.state_hash(), restored.state_hash(), "snapshot replay diverged");

    // 3. Multi-scene sequential vs 4-thread parallel throughput & bit-exact parity.
    let n_scenes = 64;
    let batch_ticks = 1_024;
    let batch_targets = &targets[..batch_ticks];
    let init_scenes: Vec<SimState> = (0..n_scenes)
        .map(|i| make_scene(0xA11CE_0000 + i as u64, 32, cfg.world_len))
        .collect();

    let mut seq = init_scenes.clone();
    let t_seq = Instant::now();
    run_batch_parallel(&mut seq, &cfg, batch_targets, 1);
    let seq_s = t_seq.elapsed().as_secs_f64();

    let mut par = init_scenes;
    let t_par = Instant::now();
    run_batch_parallel(&mut par, &cfg, batch_targets, 4);
    let par_s = t_par.elapsed().as_secs_f64();

    for (a, b) in seq.iter().zip(&par) {
        assert_eq!(a.state_hash(), b.state_hash(), "parallel schedule hash mismatch");
    }

    let total_scene_ticks = (n_scenes * batch_ticks) as f64;
    println!("det-contact-bench summary");
    println!("  single_scene (64 bodies, {n_ticks} ticks): p50={p50:.2}us p95={p95:.2}us p99={p99:.2}us");
    println!("  snapshot_replay_sha256: {} (EXACT MATCH)", state.state_hash_hex());
    println!(
        "  batch_64x1024 (32 bodies): 1T={:.0} scene-ticks/s ({seq_s:.3}s), 4T={:.0} scene-ticks/s ({par_s:.3}s), parity=EXACT",
        total_scene_ticks / seq_s,
        total_scene_ticks / par_s
    );
}
