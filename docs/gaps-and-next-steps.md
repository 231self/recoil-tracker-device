# Gaps and next steps

**Updated: 2026-12-14.** Companion to `evidence/gap-report.md` (the detailed,
evidence-cited gap inventory). This file tracks *current* status and the
ordered plan. Judged by evidence, not checkboxes.

## Closed since the gap report

| Gap | Closure evidence |
|---|---|
| **P0-1** app↔firmware identity handshake | 7-field `IdentityRecord` + verbatim firmware-payload test; pushed to apps `main` |
| **P0-2** no physical Android E2E plan | `openspec/changes/add-hardware-acceptance/` — owner, phone matrix, evidence-based pass chain (validate green). **Execution still pending (operator + phone).** |
| **P0-3** capture drain throughput | 12-round fix saga closed: `rate≈8000/5 s` (1600 samples/s) at rest and held through a violent shake; `fifoOverflows` ~98 % reduced; `dropped=0`; root cause = wrong TWI instance (TWIM0) + earlier per-round causes; CI green; tasks2.1/2.4 corrected with bench numbers |
| **P0-4** hardware test matrix | `docs/hardware-test-matrix.md` + `docs/evidence/` (serial/e2e logs, gap report) committed; tasks 3.x reference it |
| **Vision (a)** time/splits | already covered by `session-insights` spec **and** implemented (`FiringStats`, `StringOfFireGrouping`, Split CV) — no gap |
| **Vision (b)** grip drift | `GripDrift` implemented + Delta A applied to `shot-movement-vectors` spec (never-pressure guard); tests green |
| **Vision (d)** stage route map | `add-stage-route-map` spec'd (validate green) + **phases 1–2 implemented**: route line, timestamp-anchored shot points, per-point arrow/drift panels, click-through, TalkBack, injected-fix demo |
| BLE E2E (three runs) | hashes `f4533f29…`, `a7a4d8f6…`, empty golden `4f53cda1…` — physical motion → SHA-256-verified over real BLE |

## Open — ordered next steps

### 1. Physical Android E2E run (operator, phone) — the product milestone
Execute `add-hardware-acceptance` phases 1–4: install on a real phone,
run the full pass chain (handshake → motion → transfer → hash match →
kill/resume exactly-once → reconnect → export round-trip), commit evidence
under `evidence/hardware-acceptance/<phone>/`. Two phones if available.
*Blocked on: operator scheduling + device.*

### 2. Range-walk test (operator, outdoors) — closes three items at once
Stage-route **phase 3** + gap **P1-7** (real GNSS) + movement-plot real-device
verification: walk a multi-position stage-like course with tracking on;
compare route/points to the known walk; record fix accuracy, join offsets,
battery. *Blocked on: operator + outdoor range.*

### 3. Delta B → ordered stage positions (worker)
Apply draft delta B (`tasks/additions/draft-deltas-for-existing-changes.md`)
to `shooter-movement-tracking` and implement the ordered P1→P2→P3 position
sequence in the movement plot. *Ready to dispatch.*

### 4. Signing-key rotation (worker, **in progress**)
New release keystore (old APK never distributed — operator confirmed),
wired via ignored properties, signed-build verification, SECURITY.md
rotation runbook. Companion: redact the leaked credentials from ~19 session
artifacts (paths identified; redaction pending parent action).

### 5. P1 backlog (workers, any order)
- **v0.1.0 release hygiene (P1-2):** git tag holds an old bench ELF; APK
  predates BLE; CHANGELOGs stale — annotate/rebuild/plan versionCode.
- **Phone backup/retention (P1-3):** `allowBackup=false` + retention-only
  spec — needs a backup/retention requirement.
- **Heading/bore-frame disclosure (P1-4):** user-visible data-limits text;
  gate "bore-frame" wording on task 2.5 calibration.
- **Real-data vectors spec scenario (P1-6):** add "verified on a real
  captured session" requirement (fixture already in tests).
- **Doc reconciliation sweep (P1-8):** both CHANGELOGs/READMEs,
  device SECURITY.md, stale comments.

### 6. Device backlog (workers)
- **Task 2.4 open rows:** USB export; full buffer-until-ack retention for
  multi-hour lossless sync (mid-chunk segment drops are counted today).
- **Yaw/lateral trigger confirmation** (host-tested only): next convenient
  shake session with `trigger=` telemetry.
- **Task 2.5 calibration** (bore-frame alignment) — prerequisite for honest
  bore-axis wording app-side.

### 7. P2 hygiene (when convenient)
CI hardcoded openspec validate lists · protocol compat UX (v2 tracker
invisible with generic error) · sanctioned debug-firmware lane (the `peak=`
build stayed out of main by discipline, not by tooling) · CI secret scanning
· apps tasks.md numbering / dangling cross-references · device README
release.yml wording.

## Operator decisions still needed
1. **When for the Android E2E run** (item 1) — plan is ready.
2. **When for the range walk** (item 2).
3. Nothing else: signing rotation direction is settled (rotate, no
   migration); all P0s are closed.
