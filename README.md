# `det-contact-bench`

**Deterministic Safe Rust contact simulation & closed-loop PD control micro-benchmark bound to machine-checked Lean 4 proofs and a zero-feedback differential oracle.**

Built by [Sciese Labs](https://sciese.com) as a standalone, dependency-free verification harness for co-optimizing high-throughput multi-core simulation kernels alongside formal safety and conservation invariants.

---

## Core Invariants Verified Automatically

| Layer | Invariant | Verification Mechanism |
| :--- | :--- | :--- |
| **Safe Rust Runtime** (`src/lib.rs`) | `#![forbid(unsafe_code)]`, zero external crates, zero hot-path heap allocations | Rust compiler + release benchmarks |
| **Determinism & Snapshots** | Bit-exact SHA-256 parity across `1T` vs `4T` schedules and arbitrary-point pause/restore | `tests/differential_oracle.rs` (`parallel_batch_and_arbitrary_snapshot_are_bit_exact`) |
| **Formal Proofs** (`lean/DetContactSpec.lean`) | 6 machine-checked Lean 4 theorems, zero `sorry`, zero external Lean dependencies | `lake build DetContactSpec` |
| **Differential Oracle** (`lean/Oracle.lean`) | 0 divergences across 512 randomized 32-tick trajectories (**16,384 ticks**) + fault-injection negative tests | `cargo test --release` |

### Machine-Checked Lean 4 Theorems (`lean/DetContactSpec.lean`)

1. `elastic_pair_momentum_and_energy_conserved` — exact integer momentum (`v1' + v2' = v1 + v2`) and kinetic energy (`v1'^2 + v2'^2 = v1^2 + v2^2`) conservation for all elastic pairwise impulses.
2. `inelastic_pair_momentum_bounded_and_energy_nonincreasing` — exact `|Δp| ≤ 1` momentum bound and unconditional non-increasing kinetic energy (`v1'^2 + v2'^2 ≤ v1^2 + v2^2`) for all integer velocities under truncated integer division.
3. `wall_reflect_in_bounds_and_inward` — unconditional corridor non-penetration (`0 ≤ pos' ≤ max(worldLen, 0)`) and inward boundary velocity at both walls.
4. `pd_force_within_bounds` — unconditional actuator force clamping `[-maxForce, maxForce]` without intermediate overflow.
5. `trace_snapshot_replay_exact` — structural equivalence of uninterrupted multi-tick execution and arbitrary-point snapshot/restore (`runTargets cfg st (a ++ b) = runTargets cfg (runTargets cfg st a) b`).
6. `multibody_5tick_boundary_trace` — concrete 5-tick multi-body contact + wall reflection + PD actuation boundary trace locked via kernel `decide`.

---

## Quick Start

Requirements: Rust (`cargo`) and Lean 4 (`elan` / `lake`, pinned via `lean-toolchain`).

```bash
# 1. Verify all Lean 4 proofs (zero sorry) and compile the native differential oracle
lake build DetContactSpec oracle

# 2. Confirm zero sorry across all Lean sources
! grep -rn '\bsorry\b' lean/

# 3. Run Rust unit tests, parallel/snapshot parity, 16,384-tick Lean differential oracle & fault injections
cargo test --release

# 4. Run closed-loop latency and multi-core throughput micro-benchmark
cargo run --release --bin bench
```

### Reference Local Run (`cargo run --release --bin bench`)

```text
det-contact-bench summary
  single_scene (64 bodies, 4096 ticks): p50=3.31us p95=3.58us p99=3.73us
  snapshot_replay_sha256: d2dcc4d29aa0e0223233e3adb830b083917e9d0d4da7211920cd4c17ad17d984 (EXACT MATCH)
  batch_64x1024 (32 bodies): 1T=579695 scene-ticks/s (0.113s), 4T=1272815 scene-ticks/s (0.051s), parity=EXACT
```

---

## Open Engineering Frontier

The baseline `src/lib.rs` solver uses a straightforward `O(N^2)` canonical pairwise contact sweep to make formal refinement trivial. Scaling this kernel to `N >= 1,024` dense contacts and 3D articulated constraints while simultaneously:

- replacing the `O(N^2)` sweep with spatial hashing / SIMD / GPU work-stealing kernels,
- preserving bit-exact arbitrary-point snapshots and multi-core determinism, and
- maintaining zero-`sorry` Lean 4 refinement proofs and zero differential-oracle drift

is the core automated verification loop we use to evaluate frontier long-horizon coding and formal-verification agents.

---

## License

MIT © 2026 Sciese Labs, Inc. (`thomas@sciese.com`)
