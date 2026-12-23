import DetContactSpec

/-!
# Batch Differential Oracle Executable (`lake build oracle`)

Reads one simulation case per stdin line and emits the exact final `(tick, [pos,vel ...])`
computed by `DetContactSpec.runTargets`, enabling zero-feedback multi-tick differential
testing against the Safe Rust runtime (`tests/differential_oracle.rs`).

Input format per line:
  `worldLen contactRadius elasticBit kp kd divScale maxForce | t0,t1,... | p0,v0;p1,v1;...`
Output format per line:
  `OK <tick> <p0,v0;p1,v1;...>`
-/

open DetContactSpec

private def parseIntPair (s : String) : Option Body := do
  let [ps, vs] := s.splitOn "," | none
  let p ← ps.toInt?
  let v ← vs.toInt?
  return ⟨p, v⟩

private def parseTargets (s : String) : Option (List Int) :=
  if s.isEmpty then some [] else (s.splitOn ",").mapM String.toInt?

private def parseBodies (s : String) : Option (List Body) :=
  if s.isEmpty then some [] else (s.splitOn ";").mapM parseIntPair

private def fmtBodies (bs : List Body) : String :=
  String.intercalate ";" (bs.map fun b => s!"{b.pos},{b.vel}")

private def evalLine (line : String) : Option String := do
  let [cfgPart, targetsPart, bodiesPart] := line.splitOn "|" | none
  let [wlS, crS, elS, kpS, kdS, dsS, mfS] := cfgPart.trimAscii.toString.splitOn " " | none
  let wl ← wlS.toInt?
  let cr ← crS.toInt?
  let rest ← match elS with
    | "1" => some Restitution.elastic
    | "0" => some Restitution.inelastic
    | _ => none
  let kp ← kpS.toInt?
  let kd ← kdS.toInt?
  let ds ← dsS.toInt?
  let mf ← mfS.toInt?
  let targets ← parseTargets targetsPart.trimAscii.toString
  let bodies ← parseBodies bodiesPart.trimAscii.toString
  let cfg : SimConfig := {
    worldLen := wl
    contactRadius := cr
    restitution := rest
    pd := { kpNum := kp, kdNum := kd, divScale := ds, maxForce := mf }
  }
  let fin := runTargets cfg ⟨0, bodies⟩ targets
  return s!"OK {fin.tick} {fmtBodies fin.bodies}"

def main (args : List String) : IO UInt32 := do
  if args == ["--batch"] then
    let stdin ← IO.getStdin
    let stdout ← IO.getStdout
    let mut rc : UInt32 := 0
    while true do
      let line ← stdin.getLine
      if line.isEmpty then break
      let trimmed := line.trimAscii.toString
      if trimmed.isEmpty then continue
      match evalLine trimmed with
      | some resp => stdout.putStrLn resp
      | none =>
        stdout.putStrLn s!"ERR parse:{trimmed}"
        rc := 1
    stdout.flush
    return rc
  else
    IO.println "usage: oracle --batch"
    return 2
