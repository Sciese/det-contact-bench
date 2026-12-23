#![forbid(unsafe_code)]

//! End-to-end verification suite:
//! 1. Multi-thread schedule invariance (bit-exact SHA-256 across 1T vs 4T);
//! 2. Arbitrary-point snapshot/restore bit-exact parity;
//! 3. 512 randomized multi-tick trajectories (16,384 ticks) verified bit-for-bit against
//!    the compiled Lean 4 differential oracle (`lean/Oracle.lean`);
//! 4. Mandatory fault-injection negative tests ensuring regressions diverge from the oracle.

use det_contact_bench::{
    pd_force, resolve_pair, run_batch_parallel, Body, PdParams, Restitution, SimConfig, SimState,
    SplitMix64,
};
use std::io::Write;
use std::path::PathBuf;
use std::process::{Command, Stdio};

fn format_bodies(bodies: &[Body]) -> String {
    bodies
        .iter()
        .map(|b| format!("{},{}", b.pos, b.vel))
        .collect::<Vec<_>>()
        .join(";")
}

fn format_oracle_case(cfg: &SimConfig, targets: &[i64], init: &[Body]) -> String {
    let el = match cfg.restitution {
        Restitution::Elastic => 1,
        Restitution::Inelastic => 0,
    };
    let t_str = targets
        .iter()
        .map(|t| t.to_string())
        .collect::<Vec<_>>()
        .join(",");
    format!(
        "{} {} {} {} {} {} {} | {} | {}",
        cfg.world_len,
        cfg.contact_radius,
        el,
        cfg.pd.kp_num,
        cfg.pd.kd_num,
        cfg.pd.div_scale,
        cfg.pd.max_force,
        t_str,
        format_bodies(init)
    )
}

fn oracle_binary_path() -> PathBuf {
    let root = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
    let bin = root.join(".lake/build/bin/oracle");
    if bin.exists() {
        return bin;
    }
    let lake = std::env::var("LAKE_BIN").unwrap_or_else(|_| {
        let home = std::env::var("HOME").unwrap_or_default();
        let elan = PathBuf::from(&home).join(".elan/bin/lake");
        if elan.exists() {
            elan.to_string_lossy().into_owned()
        } else {
            "lake".into()
        }
    });
    let status = Command::new(&lake)
        .arg("build")
        .arg("oracle")
        .current_dir(&root)
        .status()
        .expect("failed to invoke `lake build oracle`");
    assert!(status.success(), "`lake build oracle` failed");
    assert!(bin.exists(), "expected compiled Lean oracle at {}", bin.display());
    bin
}

fn query_lean_oracle(cases: &[String]) -> Vec<String> {
    let bin = oracle_binary_path();
    let mut child = Command::new(&bin)
        .arg("--batch")
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .expect("spawn Lean oracle");
    {
        let stdin = child.stdin.as_mut().expect("oracle stdin");
        for line in cases {
            writeln!(stdin, "{line}").expect("write oracle input");
        }
    }
    let output = child.wait_with_output().expect("wait Lean oracle");
    assert!(
        output.status.success(),
        "Lean oracle failed: {}",
        String::from_utf8_lossy(&output.stderr)
    );
    let stdout = String::from_utf8(output.stdout).expect("utf8 oracle output");
    stdout.lines().map(|l| l.to_owned()).collect()
}

#[test]
fn parallel_batch_and_arbitrary_snapshot_are_bit_exact() {
    let cfg = SimConfig {
        world_len: 500,
        contact_radius: 6,
        restitution: Restitution::Inelastic,
        pd: PdParams { kp_num: 2, kd_num: 1, div_scale: 8, max_force: 20 },
    };
    let mut rng = SplitMix64::new(0xDE70_0001);
    let targets: Vec<i64> = (0..256).map(|_| rng.range_i64(0, cfg.world_len)).collect();
    let init: Vec<SimState> = (0..64)
        .map(|_| {
            let bodies = (0..16)
                .map(|_| Body { pos: rng.range_i64(0, cfg.world_len), vel: rng.range_i64(-30, 30) })
                .collect();
            SimState::new(bodies)
        })
        .collect();

    let mut seq = init.clone();
    run_batch_parallel(&mut seq, &cfg, &targets, 1);

    let mut par = init.clone();
    run_batch_parallel(&mut par, &cfg, &targets, 4);

    for (i, (a, b)) in seq.iter().zip(&par).enumerate() {
        assert_eq!(a.state_hash(), b.state_hash(), "scene {i} parallel mismatch");
    }

    // Verify arbitrary-point snapshot/restore equivalence across multiple split points.
    for split in [0usize, 1, 17, 128, 255, 256] {
        let mut s = init[0].clone();
        s.run_targets(&cfg, &targets[..split]);
        let snap = s.snapshot();
        let mut restored = SimState::restore(&snap).expect("valid snapshot");
        restored.run_targets(&cfg, &targets[split..]);
        assert_eq!(
            restored.state_hash(),
            seq[0].state_hash(),
            "snapshot mismatch at split={split}"
        );
    }
}

#[test]
fn rust_matches_lean_oracle_on_boundary_and_512_randomized_trajectories() {
    let mut requests = Vec::with_capacity(513);
    let mut rust_replies = Vec::with_capacity(513);

    // 1. Concrete 5-tick boundary locked by `DetContactSpec.multibody_5tick_boundary_trace`.
    let boundary_cfg = SimConfig {
        world_len: 100,
        contact_radius: 4,
        restitution: Restitution::Elastic,
        pd: PdParams { kp_num: 1, kd_num: 1, div_scale: 4, max_force: 10 },
    };
    let boundary_targets = [50, 50, 20, 80, 50];
    let boundary_init = [
        Body { pos: 20, vel: 4 },
        Body { pos: 34, vel: -8 },
        Body { pos: 95, vel: 25 },
    ];
    requests.push(format_oracle_case(&boundary_cfg, &boundary_targets, &boundary_init));
    let mut b_state = SimState::new(boundary_init.to_vec());
    b_state.run_targets(&boundary_cfg, &boundary_targets);
    rust_replies.push(format!("OK {} {}", b_state.tick, format_bodies(&b_state.bodies)));

    // 2. 512 randomized 32-tick trajectories (16,384 ticks total), zero intermediate feedback.
    let mut rng = SplitMix64::new(0x5C1E_5E20_2612);
    for case_idx in 0..512usize {
        let world_len = rng.range_i64(0, 200);
        let cfg = SimConfig {
            world_len,
            contact_radius: rng.range_i64(0, 10),
            restitution: if case_idx % 2 == 0 {
                Restitution::Elastic
            } else {
                Restitution::Inelastic
            },
            pd: PdParams {
                kp_num: rng.range_i64(0, 8),
                kd_num: rng.range_i64(0, 8),
                div_scale: rng.range_i64(1, 16),
                max_force: rng.range_i64(0, 30),
            },
        };
        let n_bodies = rng.range_i64(1, 8) as usize;
        let init: Vec<Body> = (0..n_bodies)
            .map(|_| Body {
                pos: rng.range_i64(-20, world_len + 20),
                vel: rng.range_i64(-40, 40),
            })
            .collect();
        let targets: Vec<i64> = (0..32).map(|_| rng.range_i64(-10, world_len + 10)).collect();
        requests.push(format_oracle_case(&cfg, &targets, &init));

        let mut st = SimState::new(init);
        st.run_targets(&cfg, &targets);
        // Check physical wall-bound invariant on every final body.
        for b in &st.bodies {
            assert!(
                0 <= b.pos && b.pos <= world_len,
                "case {case_idx}: body out of bounds: {b:?} vs [0, {world_len}]"
            );
        }
        rust_replies.push(format!("OK {} {}", st.tick, format_bodies(&st.bodies)));
    }

    let lean_replies = query_lean_oracle(&requests);
    assert_eq!(lean_replies.len(), rust_replies.len());
    for (idx, (r, l)) in rust_replies.iter().zip(&lean_replies).enumerate() {
        assert_eq!(r, l, "Rust vs Lean oracle divergence at case {idx}");
    }

    // 3. Mandatory fault-injection negative tests: bugs MUST diverge from the Lean oracle.
    let oracle_boundary = &lean_replies[0];

    // (a) Fault 1: drop wall clamp on integration.
    let mut buggy_no_wall = boundary_init.to_vec();
    for &t in &boundary_targets {
        for b in &mut buggy_no_wall {
            let f = pd_force(b.pos, b.vel, t, boundary_cfg.pd);
            b.vel += f;
            b.pos += b.vel; // missing wall reflection
        }
        for i in 0..buggy_no_wall.len() {
            for j in (i + 1)..buggy_no_wall.len() {
                let (ai, aj) = resolve_pair(
                    buggy_no_wall[i],
                    buggy_no_wall[j],
                    boundary_cfg.contact_radius,
                    boundary_cfg.restitution,
                );
                buggy_no_wall[i] = ai;
                buggy_no_wall[j] = aj;
            }
        }
    }
    let buggy_wall_reply = format!("OK 5 {}", format_bodies(&buggy_no_wall));
    assert_ne!(&buggy_wall_reply, oracle_boundary, "dropped wall clamp must diverge");

    // (b) Fault 2: skip pairwise contact resolution.
    let mut buggy_no_contact = boundary_init.to_vec();
    for &t in &boundary_targets {
        for b in &mut buggy_no_contact {
            let f = pd_force(b.pos, b.vel, t, boundary_cfg.pd);
            *b = det_contact_bench::wall_reflect(
                b.pos,
                b.vel.saturating_add(f),
                boundary_cfg.world_len,
                boundary_cfg.restitution,
            );
        }
    }
    let buggy_contact_reply = format!("OK 5 {}", format_bodies(&buggy_no_contact));
    assert_ne!(&buggy_contact_reply, oracle_boundary, "skipped pairwise contact must diverge");
}
