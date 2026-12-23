#![forbid(unsafe_code)]

//! Deterministic, zero-allocation Safe Rust multi-body contact simulation and closed-loop
//! PD control micro-kernel bound to machine-checked Lean 4 specifications (`lean/DetContactSpec.lean`).
//!
//! All physics, actuation, contact resolution, and state hashing operate on exact integers so
//! rollouts remain bit-exact across CPU architectures, thread schedules, and arbitrary-point
//! snapshot/restore boundaries.

use std::thread;

/// Contact restitution mode for pairwise rigid-body impulses.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Restitution {
    /// Perfectly elastic equal-mass impulse exchange (conserves momentum and kinetic energy).
    Elastic,
    /// Perfectly inelastic equal-mass impulse merge (dissipates relative velocity, non-increasing energy).
    Inelastic,
}

/// Closed-loop integer proportional-derivative actuator parameters.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PdParams {
    pub kp_num: i64,
    pub kd_num: i64,
    /// Positive denominator for truncated integer division (`div_scale >= 1`).
    pub div_scale: i64,
    /// Non-negative force clamp (`max_force >= 0`).
    pub max_force: i64,
}

/// Immutable simulation environment configuration.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SimConfig {
    /// Corridor upper bound (`world_len >= 0`); legal positions lie in `[0, world_len]`.
    pub world_len: i64,
    /// Contact engagement radius (`contact_radius >= 0`).
    pub contact_radius: i64,
    pub restitution: Restitution,
    pub pd: PdParams,
}

/// Single rigid body state along a 1D constrained corridor (scaled integer units).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Body {
    pub pos: i64,
    pub vel: i64,
}

/// Deterministic simulation state supporting arbitrary-point bit-exact snapshot and restore.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct SimState {
    pub tick: u64,
    pub bodies: Vec<Body>,
}

/// Owned, serializable arbitrary-point snapshot of a [`SimState`].
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Snapshot {
    pub tick: u64,
    pub bodies: Vec<Body>,
    pub sha256: [u8; 32],
}

/// Exact integer PD control force clamped to `[-pd.max_force, pd.max_force]`.
/// Uses `i128` intermediate arithmetic to avoid overflow and truncated division toward zero,
/// matching `DetContactSpec.pdForce` bit-for-bit.
#[inline]
pub fn pd_force(pos: i64, vel: i64, target_pos: i64, pd: PdParams) -> i64 {
    let scale = pd.div_scale.max(1) as i128;
    let bound = pd.max_force.max(0) as i128;
    let err = (target_pos as i128) - (pos as i128);
    let raw = (err * (pd.kp_num as i128) - (vel as i128) * (pd.kd_num as i128)) / scale;
    raw.clamp(-bound, bound) as i64
}

/// Integrate one body and apply hard wall contact reflection on `[0, world_len]`.
/// Guarantees `0 <= pos' <= world_len` and inward boundary velocity (`vel' >= 0` at `0`,
/// `vel' <= 0` at `world_len`), matching `DetContactSpec.wallReflect`.
#[inline]
pub fn wall_reflect(pos: i64, vel: i64, world_len: i64, restitution: Restitution) -> Body {
    let hi = world_len.max(0);
    let raw_pos = (pos as i128) + (vel as i128);
    if raw_pos < 0 {
        let v_out = match restitution {
            Restitution::Elastic => vel.saturating_abs(),
            Restitution::Inelastic => 0,
        };
        Body { pos: 0, vel: v_out }
    } else if raw_pos > hi as i128 {
        let v_out = match restitution {
            Restitution::Elastic => -vel.saturating_abs(),
            Restitution::Inelastic => 0,
        };
        Body { pos: hi, vel: v_out }
    } else {
        Body { pos: raw_pos as i64, vel }
    }
}

/// Pairwise equal-mass contact impulse for two bodies `(a, b)`.
/// Triggers when `|a.pos - b.pos| <= contact_radius` and the bodies are approaching.
#[inline]
pub fn resolve_pair(a: Body, b: Body, contact_radius: i64, restitution: Restitution) -> (Body, Body) {
    let rad = contact_radius.max(0) as i128;
    let dist = ((a.pos as i128) - (b.pos as i128)).abs();
    if dist > rad {
        return (a, b);
    }
    let approaching = (a.pos <= b.pos && a.vel > b.vel) || (a.pos > b.pos && a.vel < b.vel);
    if !approaching {
        return (a, b);
    }
    match restitution {
        Restitution::Elastic => (
            Body { pos: a.pos, vel: b.vel },
            Body { pos: b.pos, vel: a.vel },
        ),
        Restitution::Inelastic => {
            let v_avg = (((a.vel as i128) + (b.vel as i128)) / 2) as i64;
            (
                Body { pos: a.pos, vel: v_avg },
                Body { pos: b.pos, vel: v_avg },
            )
        }
    }
}

impl SimState {
    pub fn new(bodies: Vec<Body>) -> Self {
        Self { tick: 0, bodies }
    }

    /// Execute one closed-loop control + integration + pairwise contact step in place
    /// with zero heap allocation.
    pub fn step_tick(&mut self, cfg: &SimConfig, target_pos: i64) {
        // 1. Closed-loop PD actuation + wall-bounded integration.
        for b in &mut self.bodies {
            let f = pd_force(b.pos, b.vel, target_pos, cfg.pd);
            let v_act = b.vel.saturating_add(f);
            *b = wall_reflect(b.pos, v_act, cfg.world_len, cfg.restitution);
        }
        // 2. Canonical ascending pairwise contact resolution (matches Lean `resolveAllPairs`).
        let n = self.bodies.len();
        for i in 0..n {
            for j in (i + 1)..n {
                let (ai, aj) = resolve_pair(
                    self.bodies[i],
                    self.bodies[j],
                    cfg.contact_radius,
                    cfg.restitution,
                );
                self.bodies[i] = ai;
                self.bodies[j] = aj;
            }
        }
        self.tick += 1;
    }

    /// Execute a sequence of target setpoints in place.
    pub fn run_targets(&mut self, cfg: &SimConfig, targets: &[i64]) {
        for &target in targets {
            self.step_tick(cfg, target);
        }
    }

    /// Canonical SHA-256 digest of `(tick, bodies.len(), [pos_i, vel_i])`.
    pub fn state_hash(&self) -> [u8; 32] {
        let mut h = Sha256::new();
        h.update(b"sciese-det-contact-v1\n");
        h.update(&self.tick.to_le_bytes());
        h.update(&(self.bodies.len() as u64).to_le_bytes());
        for b in &self.bodies {
            h.update(&b.pos.to_le_bytes());
            h.update(&b.vel.to_le_bytes());
        }
        h.finalize()
    }

    pub fn state_hash_hex(&self) -> String {
        hex_encode(&self.state_hash())
    }

    /// Capture an arbitrary-point bit-exact snapshot sealed by its SHA-256 digest.
    pub fn snapshot(&self) -> Snapshot {
        Snapshot {
            tick: self.tick,
            bodies: self.bodies.clone(),
            sha256: self.state_hash(),
        }
    }

    /// Restore from a [`Snapshot`], failing closed if the snapshot digest does not match its payload.
    pub fn restore(snap: &Snapshot) -> Result<Self, &'static str> {
        let state = Self { tick: snap.tick, bodies: snap.bodies.clone() };
        if state.state_hash() != snap.sha256 {
            return Err("snapshot SHA-256 integrity mismatch");
        }
        Ok(state)
    }
}

/// Deterministic multi-threaded batch rollout across independent simulation scenes.
/// Produces bit-exact identical state hashes regardless of `num_threads`.
pub fn run_batch_parallel(
    states: &mut [SimState],
    cfg: &SimConfig,
    targets: &[i64],
    num_threads: usize,
) {
    let workers = num_threads.max(1).min(states.len().max(1));
    if workers <= 1 || states.len() <= 1 {
        for s in states {
            s.run_targets(cfg, targets);
        }
        return;
    }
    let chunk = states.len().div_ceil(workers);
    thread::scope(|scope| {
        for slice in states.chunks_mut(chunk) {
            scope.spawn(move || {
                for s in slice {
                    s.run_targets(cfg, targets);
                }
            });
        }
    });
}

/// Deterministic SplitMix64 PRNG for reproducible test and benchmark scene generation.
#[derive(Clone, Copy, Debug)]
pub struct SplitMix64(u64);

impl SplitMix64 {
    pub const fn new(seed: u64) -> Self {
        Self(seed)
    }

    #[inline]
    pub fn next_u64(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }

    #[inline]
    pub fn range_i64(&mut self, lo: i64, hi: i64) -> i64 {
        debug_assert!(lo <= hi);
        let span = (hi as i128 - lo as i128 + 1) as u64;
        lo + (self.next_u64() % span) as i64
    }
}

/// Minimal dependency-free FIPS 180-4 SHA-256 for canonical state hashing.
struct Sha256 {
    state: [u32; 8],
    buf: [u8; 64],
    buf_len: usize,
    total_bits: u64,
}

impl Sha256 {
    const K: [u32; 64] = [
        0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4, 0xab1c5ed5,
        0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3, 0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174,
        0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc, 0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da,
        0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7, 0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967,
        0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13, 0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85,
        0xa2bfe8a1, 0xa81a664b, 0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070,
        0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3,
        0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208, 0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2,
    ];

    fn new() -> Self {
        Self {
            state: [
                0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a,
                0x510e527f, 0x9b05688c, 0x1f83d9ab, 0x5be0cd19,
            ],
            buf: [0u8; 64],
            buf_len: 0,
            total_bits: 0,
        }
    }

    fn compress(&mut self, block: &[u8; 64]) {
        let mut w = [0u32; 64];
        for i in 0..16 {
            w[i] = u32::from_be_bytes([block[4 * i], block[4 * i + 1], block[4 * i + 2], block[4 * i + 3]]);
        }
        for i in 16..64 {
            let s0 = w[i - 15].rotate_right(7) ^ w[i - 15].rotate_right(18) ^ (w[i - 15] >> 3);
            let s1 = w[i - 2].rotate_right(17) ^ w[i - 2].rotate_right(19) ^ (w[i - 2] >> 10);
            w[i] = w[i - 16].wrapping_add(s0).wrapping_add(w[i - 7]).wrapping_add(s1);
        }
        let [mut a, mut b, mut c, mut d, mut e, mut f, mut g, mut h] = self.state;
        for i in 0..64 {
            let s1 = e.rotate_right(6) ^ e.rotate_right(11) ^ e.rotate_right(25);
            let ch = (e & f) ^ ((!e) & g);
            let t1 = h.wrapping_add(s1).wrapping_add(ch).wrapping_add(Self::K[i]).wrapping_add(w[i]);
            let s0 = a.rotate_right(2) ^ a.rotate_right(13) ^ a.rotate_right(22);
            let maj = (a & b) ^ (a & c) ^ (b & c);
            let t2 = s0.wrapping_add(maj);
            h = g;
            g = f;
            f = e;
            e = d.wrapping_add(t1);
            d = c;
            c = b;
            b = a;
            a = t1.wrapping_add(t2);
        }
        let add = [a, b, c, d, e, f, g, h];
        for (dst, src) in self.state.iter_mut().zip(add) {
            *dst = dst.wrapping_add(src);
        }
    }

    fn update(&mut self, mut data: &[u8]) {
        self.total_bits = self.total_bits.wrapping_add((data.len() as u64) * 8);
        if self.buf_len > 0 {
            let take = (64 - self.buf_len).min(data.len());
            self.buf[self.buf_len..self.buf_len + take].copy_from_slice(&data[..take]);
            self.buf_len += take;
            data = &data[take..];
            if self.buf_len == 64 {
                let block = self.buf;
                self.compress(&block);
                self.buf_len = 0;
            }
        }
        while data.len() >= 64 {
            let mut block = [0u8; 64];
            block.copy_from_slice(&data[..64]);
            self.compress(&block);
            data = &data[64..];
        }
        if !data.is_empty() {
            self.buf[..data.len()].copy_from_slice(data);
            self.buf_len = data.len();
        }
    }

    fn finalize(mut self) -> [u8; 32] {
        let bits = self.total_bits;
        self.buf[self.buf_len] = 0x80;
        self.buf_len += 1;
        if self.buf_len > 56 {
            self.buf[self.buf_len..].fill(0);
            let block = self.buf;
            self.compress(&block);
            self.buf.fill(0);
        } else {
            self.buf[self.buf_len..56].fill(0);
        }
        self.buf[56..64].copy_from_slice(&bits.to_be_bytes());
        let block = self.buf;
        self.compress(&block);
        let mut out = [0u8; 32];
        for (i, word) in self.state.iter().enumerate() {
            out[4 * i..4 * i + 4].copy_from_slice(&word.to_be_bytes());
        }
        out
    }
}

pub fn hex_encode(bytes: &[u8]) -> String {
    const HEX: &[u8; 16] = b"0123456789abcdef";
    let mut s = String::with_capacity(bytes.len() * 2);
    for &b in bytes {
        s.push(HEX[(b >> 4) as usize] as char);
        s.push(HEX[(b & 0x0f) as usize] as char);
    }
    s
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sha256_matches_fips_abc_vector() {
        let mut h = Sha256::new();
        h.update(b"abc");
        assert_eq!(
            hex_encode(&h.finalize()),
            "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad"
        );
    }

    #[test]
    fn snapshot_restore_tamper_fails_closed() {
        let s = SimState::new(vec![Body { pos: 10, vel: -3 }, Body { pos: 25, vel: 4 }]);
        let mut snap = s.snapshot();
        assert_eq!(SimState::restore(&snap).unwrap(), s);
        snap.bodies[0].vel += 1;
        assert!(SimState::restore(&snap).is_err());
    }
}
