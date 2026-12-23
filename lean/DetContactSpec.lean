/-!
# DetContactSpec — Machine-Checked Specification for Deterministic Contact Simulation

Pure Lean 4 specification (zero external dependencies, complete machine-checked proofs) for a 1D integer
fixed-point rigid-body contact and closed-loop PD control kernel matching `src/lib.rs`
bit-for-bit.
-/

set_option autoImplicit false

namespace DetContactSpec

def i64Min : Int := -9223372036854775808
def i64Max : Int := 9223372036854775807

def clampInt (x lo hi : Int) : Int :=
  if x < lo then lo else if x > hi then hi else x

def clampI64 (x : Int) : Int := clampInt x i64Min i64Max

def iabs (x : Int) : Int := if x < 0 then -x else x

def satAbsI64 (x : Int) : Int :=
  if x ≤ i64Min then i64Max else iabs x

inductive Restitution where
  | elastic
  | inelastic
  deriving DecidableEq, Repr

structure PdParams where
  kpNum : Int
  kdNum : Int
  divScale : Int
  maxForce : Int
  deriving DecidableEq, Repr

structure SimConfig where
  worldLen : Int
  contactRadius : Int
  restitution : Restitution
  pd : PdParams
  deriving DecidableEq, Repr

structure Body where
  pos : Int
  vel : Int
  deriving DecidableEq, Repr

structure SimState where
  tick : Nat
  bodies : List Body
  deriving DecidableEq, Repr

/-- Exact integer PD control force clamped to `[-max(maxForce, 0), max(maxForce, 0)]`,
    using truncated integer division toward zero (`Int.tdiv`), matching Rust `pd_force`. -/
def pdForce (pos vel targetPos : Int) (pd : PdParams) : Int :=
  let scale := max pd.divScale 1
  let bound := max pd.maxForce 0
  let err := targetPos - pos
  let raw := Int.tdiv (err * pd.kpNum - vel * pd.kdNum) scale
  clampInt raw (-bound) bound

/-- Integrate one body and enforce hard corridor wall contact on `[0, max(worldLen, 0)]`. -/
def wallReflect (pos vel worldLen : Int) (r : Restitution) : Body :=
  let hi := max worldLen 0
  let rawPos := pos + vel
  if rawPos < 0 then
    let vOut := match r with
      | .elastic => satAbsI64 vel
      | .inelastic => 0
    ⟨0, vOut⟩
  else if rawPos > hi then
    let vOut := match r with
      | .elastic => -(satAbsI64 vel)
      | .inelastic => 0
    ⟨hi, vOut⟩
  else
    ⟨rawPos, vel⟩

/-- Pairwise equal-mass rigid contact impulse. -/
def resolvePair (a b : Body) (contactRadius : Int) (r : Restitution) : Body × Body :=
  let rad := max contactRadius 0
  let dist := iabs (a.pos - b.pos)
  if dist > rad then
    (a, b)
  else
    let approaching := (a.pos ≤ b.pos && a.vel > b.vel) || (a.pos > b.pos && a.vel < b.vel)
    if !approaching then
      (a, b)
    else
      match r with
      | .elastic => (⟨a.pos, b.vel⟩, ⟨b.pos, a.vel⟩)
      | .inelastic =>
        let vAvg := Int.tdiv (a.vel + b.vel) 2
        (⟨a.pos, vAvg⟩, ⟨b.pos, vAvg⟩)

/-- Canonical ascending pairwise sweep matching the nested Rust loop `for i in 0..n { for j in i+1..n }`. -/
def resolveWithTail (a : Body) (rest : List Body) (rad : Int) (r : Restitution) : Body × List Body :=
  match rest with
  | [] => (a, [])
  | b :: bs =>
    let (a1, b1) := resolvePair a b rad r
    let (a2, bs1) := resolveWithTail a1 bs rad r
    (a2, b1 :: bs1)

def resolveAllPairsGo (fuel : Nat) (bodies : List Body) (rad : Int) (r : Restitution) : List Body :=
  match fuel, bodies with
  | 0, bs => bs
  | _ + 1, [] => []
  | fuel' + 1, a :: rest =>
    let (a', rest1) := resolveWithTail a rest rad r
    a' :: resolveAllPairsGo fuel' rest1 rad r

def resolveAllPairs (bodies : List Body) (rad : Int) (r : Restitution) : List Body :=
  resolveAllPairsGo bodies.length bodies rad r

/-- Single closed-loop control + wall-bounded integration + canonical pairwise contact tick. -/
def stepTick (cfg : SimConfig) (st : SimState) (targetPos : Int) : SimState :=
  let moved := st.bodies.map fun b =>
    let f := pdForce b.pos b.vel targetPos cfg.pd
    let vAct := clampI64 (b.vel + f)
    wallReflect b.pos vAct cfg.worldLen cfg.restitution
  let resolved := resolveAllPairs moved cfg.contactRadius cfg.restitution
  ⟨st.tick + 1, resolved⟩

def runTargets (cfg : SimConfig) (st : SimState) (targets : List Int) : SimState :=
  targets.foldl (stepTick cfg) st

/-! ## Machine-Checked Invariants -/

private theorem sq_nonneg (x : Int) : 0 ≤ x * x := by
  by_cases h : 0 ≤ x
  · exact Int.mul_nonneg h h
  · have hn : 0 ≤ -x := by omega
    have := Int.mul_nonneg hn hn
    simpa [Int.neg_mul, Int.mul_neg] using this

/-- Theorem 1: Elastic pairwise contact preserves total momentum and kinetic energy identically. -/
theorem elastic_pair_momentum_and_energy_conserved (a b : Body) (rad : Int) :
    let (a', b') := resolvePair a b rad .elastic
    a'.vel + b'.vel = a.vel + b.vel ∧
    a'.vel * a'.vel + b'.vel * b'.vel = a.vel * a.vel + b.vel * b.vel := by
  unfold resolvePair
  dsimp only
  split
  · exact ⟨rfl, rfl⟩
  · split
    · exact ⟨rfl, rfl⟩
    · dsimp only
      exact ⟨Int.add_comm b.vel a.vel, Int.add_comm (b.vel * b.vel) (a.vel * a.vel)⟩

private theorem tdiv_two_decomp (s : Int) :
    let q := Int.tdiv s 2
    let r := s - 2 * q
    (-1 ≤ r ∧ r ≤ 1) ∧ 0 ≤ q * r := by
  cases s with
  | ofNat n =>
    have hq : Int.tdiv (Int.ofNat n) 2 = Int.ofNat (n / 2) := rfl
    dsimp only
    rw [hq]
    simp only [Int.ofNat_eq_natCast]
    have h0 : (0 : Int) ≤ ↑(n / 2) := Int.natCast_nonneg _
    have hr0 : (0 : Int) ≤ (↑n : Int) - 2 * ↑(n / 2) := by omega
    exact ⟨⟨by omega, by omega⟩, Int.mul_nonneg h0 hr0⟩
  | negSucc n =>
    have hq : Int.tdiv (Int.negSucc n) 2 = -Int.ofNat ((n + 1) / 2) := rfl
    dsimp only
    rw [hq]
    simp only [Int.ofNat_eq_natCast, Int.negSucc_eq]
    have hqn : (0 : Int) ≤ ↑((n + 1) / 2) := Int.natCast_nonneg _
    have hrn : (0 : Int) ≤ -(-(↑n + 1 : Int) - 2 * -↑((n + 1) / 2)) := by omega
    have hmul := Int.mul_nonneg hqn hrn
    have hprod : 0 ≤ (-↑((n + 1) / 2) : Int) * (-(↑n + 1 : Int) - 2 * -↑((n + 1) / 2)) := by
      simpa [Int.neg_mul, Int.mul_neg] using hmul
    exact ⟨⟨by omega, by omega⟩, hprod⟩

/-- Theorem 2: Inelastic pairwise contact keeps momentum drift within `±1` and never increases
    total kinetic energy for ALL integers `(a.vel, b.vel)`. -/
theorem inelastic_pair_momentum_bounded_and_energy_nonincreasing (a b : Body) (rad : Int) :
    let (a', b') := resolvePair a b rad .inelastic
    let dp := (a'.vel + b'.vel) - (a.vel + b.vel)
    (-1 ≤ dp ∧ dp ≤ 1) ∧
    a'.vel * a'.vel + b'.vel * b'.vel ≤ a.vel * a.vel + b.vel * b.vel := by
  unfold resolvePair
  dsimp only
  split
  · dsimp only
    exact ⟨⟨by omega, by omega⟩, Int.le_refl _⟩
  · split
    · dsimp only
      exact ⟨⟨by omega, by omega⟩, Int.le_refl _⟩
    · dsimp only
      let s := a.vel + b.vel
      let q := Int.tdiv s 2
      let r := s - 2 * q
      have hdec := tdiv_two_decomp s
      have hrBounds : -1 ≤ r ∧ r ≤ 1 := hdec.1
      have hqr : 0 ≤ q * r := hdec.2
      have hd : 0 ≤ (a.vel - b.vel) * (a.vel - b.vel) := sq_nonneg (a.vel - b.vel)
      have hrr : 0 ≤ r * r := sq_nonneg r
      have h1 : 2 * (a.vel * a.vel + b.vel * b.vel) =
          (a.vel - b.vel) * (a.vel - b.vel) + s * s := by
        have hsq1 : (a.vel - b.vel) * (a.vel - b.vel) =
            a.vel * a.vel - a.vel * b.vel - b.vel * a.vel + b.vel * b.vel := by
          simp only [Int.mul_sub, Int.sub_mul]
          omega
        have hsq2 : s * s =
            a.vel * a.vel + a.vel * b.vel + b.vel * a.vel + b.vel * b.vel := by
          simp only [s, Int.mul_add, Int.add_mul]
          omega
        have hcomm : a.vel * b.vel = b.vel * a.vel := Int.mul_comm _ _
        omega
      have hs2 : s = 2 * q + r := by omega
      have h2 : s * s = 4 * (q * q) + 4 * (q * r) + r * r := by
        calc
          s * s = (2 * q + r) * (2 * q + r) := by rw [hs2]
          _ = 2 * q * (2 * q) + 2 * q * r + (r * (2 * q) + r * r) := by
            simp only [Int.mul_add, Int.add_mul]
            omega
          _ = 4 * (q * q) + 4 * (q * r) + r * r := by
            have ha : 2 * q * (2 * q) = 4 * (q * q) := by
              rw [Int.mul_assoc, Int.mul_left_comm q 2 q, ← Int.mul_assoc]; omega
            have hb : 2 * q * r = 2 * (q * r) := Int.mul_assoc 2 q r
            have hc : r * (2 * q) = 2 * (q * r) := by
              rw [Int.mul_comm r (2 * q), Int.mul_assoc 2 q r]
            omega
      change (-1 ≤ (q + q) - s ∧ (q + q) - s ≤ 1) ∧
        q * q + q * q ≤ a.vel * a.vel + b.vel * b.vel
      constructor
      · exact ⟨by omega, by omega⟩
      · omega

/-- Theorem 3: Wall reflection unconditionally enforces non-penetration `0 ≤ pos' ≤ max(L, 0)`
    and inward boundary velocity (`vel' ≥ 0` at `0`, `vel' ≤ 0` at `hi`). -/
theorem wall_reflect_in_bounds_and_inward (pos vel worldLen : Int) (r : Restitution) :
    let b' := wallReflect pos vel worldLen r
    let hi := max worldLen 0
    (0 ≤ b'.pos ∧ b'.pos ≤ hi) ∧
    (pos + vel < 0 → 0 ≤ b'.vel) ∧
    (pos + vel > hi → b'.vel ≤ 0) := by
  unfold wallReflect satAbsI64 iabs i64Min i64Max
  cases r <;> dsimp only
  · split
    · dsimp only
      split
      · omega
      · split <;> omega
    · split
      · dsimp only
        split
        · omega
        · split <;> omega
      · dsimp only; omega
  · split
    · dsimp only; omega
    · split
      · dsimp only; omega
      · dsimp only; omega

/-- Theorem 4: Closed-loop PD control force is unconditionally bounded in `[-maxForce, maxForce]`
    whenever `maxForce ≥ 0`. -/
theorem pd_force_within_bounds (pos vel targetPos : Int) (pd : PdParams)
    (hmax : 0 ≤ pd.maxForce) :
    -pd.maxForce ≤ pdForce pos vel targetPos pd ∧ pdForce pos vel targetPos pd ≤ pd.maxForce := by
  unfold pdForce clampInt
  dsimp only
  split <;> try split
  all_goals omega

/-- Theorem 5: Arbitrary-point snapshot and restore produces bit-exact identical state
    to uninterrupted multi-tick execution for all target streams `a` and `b`. -/
theorem trace_snapshot_replay_exact (cfg : SimConfig) (st : SimState) (a b : List Int) :
    runTargets cfg st (a ++ b) = runTargets cfg (runTargets cfg st a) b := by
  unfold runTargets
  exact List.foldl_append

/-- Theorem 6: Concrete 5-tick multi-body boundary trace (simultaneous head-on pairwise elastic
    contact + right-wall reflection + PD actuation) locked by kernel `decide`. -/
theorem multibody_5tick_boundary_trace :
    let cfg : SimConfig := {
      worldLen := 100
      contactRadius := 4
      restitution := .elastic
      pd := { kpNum := 1, kdNum := 1, divScale := 4, maxForce := 10 }
    }
    let init : SimState := ⟨0, [⟨20, 4⟩, ⟨34, -8⟩, ⟨95, 25⟩]⟩
    runTargets cfg init [50, 50, 20, 80, 50] = ⟨5, [⟨50, 9⟩, ⟨63, 6⟩, ⟨14, -11⟩]⟩ := by
  decide

end DetContactSpec
