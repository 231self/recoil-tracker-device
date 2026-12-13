# GAP REPORT — recoil-tracker (device + apps)

**Scope:** `/Volumes/ExternalSSD/external-ssd-projects/recoil-tracker-device` (public)
and `/Volumes/ExternalSSD/external-ssd-projects/recoil-tracker-apps` (private).
Read-only review; judged by EVIDENCE (code, workflows, specs, artifacts), not checkboxes.
Ground truth supplied by the orchestrator session (4 bench rounds PASS; firmware drain
~280/s vs 1600 needed; fifoOverflows 25–30/5s on shakes; physical Android↔board BLE never
tested; Phase H vectors simulated with real-vector work in progress; multi-axis triggers
in progress; v0.1.0 tags stale; signing credentials exposed in an earlier worker report;
rotation not coordinated; CAD provisional).

---

## 1. Inventory of planned work — status by evidence

### 1.1 Device repo — `openspec/changes/add-glock-magazine-baseplate-recoil-tracker`

Note: `openspec/specs/` is empty (`.gitkeep` only) in **both** repos — every spec below is
a *proposed* delta, not baseline; no change has been archived. Last OpenSpec status report
is 7/19 (ground truth) — the checklists below are the only living status and they are
partly ahead of (and behind) the code.

| Task | Box | Evidence-judged status |
|---|---|---|
| 1.1–1.5 Housing (measure, form, retention, CAD+STEP+Bambu, print/fit/drop) | all `[ ]` | **Pending — correctly unchecked.** `cad/README.md`: "Nothing here has been measured yet… every fit-critical dimension … is an ASSUMED `// TODO(measure)`". No STEP, no Bambu profile on disk (`cad/` = .scad/.stl/.3mf/.png only). |
| 2.1 1.6 kHz capture in bore-aligned frame, ring buffer | `[x]` | **OVERCLAIM (two ways).** (a) Frame: `firmware/README.md` Known-limitations: "No calibration yet (task 2.5): samples are board-frame, not bore-frame" — the task text itself says *bore-aligned*. (b) Rate: code/config sets 1600 Hz ODR, but ground truth measured drain **~280/s vs 1600/s needed** and real `fifoOverflows` 25–30 per 5 s during shakes (each event ≥120 samples lost, per `firmware/README.md` fifoOverflows semantics). Sustained 1.6 kHz capture is **not achieved on hardware**. |
| 2.2 Segmentation classes (tremor/rack/mag-change/holster/bump, multi-axis) | `[ ]` | **Pending, honestly noted.** `segmentation.cpp:79-80` labels only `Recoil`/`Unknown`; single-axis onset (`segmentation.cpp:87-89`, `fabsf(accel[axis])`). Multi-axis triggers **IN PROGRESS** in a parallel task (per ground truth). |
| 2.3 Segment provenance stamps | `[x]` | **Verified.** `segmentation.cpp:65-91` stamps label/samples/algorithmVersion; golden cross-check in CI (`ci.yml` contract_golden_test). |
| 2.4 Emitting side (ack envelope, resume, integrity, bulk) | `[ ]` | **Pending — correctly unchecked.** `firmware/README.md`: "One unacked chunk at a time: a segment completed while a chunk is in flight is dropped and counted… Full buffer-until-ack retention … is task 2.4"; drain deficiency above is the same root cause. |
| 2.5 Calibration routine (bore frame) | `[ ]` | **Pending.** No calibration code anywhere in `firmware/`. |
| 3.1–3.4 Verify attribution (scripted handling, live fire, round-count re-inspect, E2E sync) | all `[ ]` | **Pending on paper — but under-scoped in reality.** Ground truth: 4 bench rounds passed motion→capture→segment→chunk→BLE→SHA-256 on Mac (6396-byte chunk, `f4533f29…`). That result appears **nowhere in the repo** (grep for `f4533f29`/`6396`: no match) — so the only hardware E2E ever run is undocumented, and no checklist row covers "record bench evidence". Live fire (3.2) and the app-side E2E (3.4) remain open. |
| 4.1–4.2 Repo + protocol artifacts | `[x]` | **Verified.** `protocol/` (schema, label enum, golden, validate.sh), CI cross-check (`ci.yml` contract golden job). |
| 4.3 CAD + "Bambu print files" + clean build path | `[x]` | **OVERCLAIM vs spec.** Spec `magazine-baseplate-housing` requires "native CAD **plus STEP** and a 3MF/STL **with a Bambu Studio profile**". Neither exists (`cad/README.md` "Known gaps / deviations" admits both deferrals). The checkbox note admits it; the repo **README.md** does not: "Magazine base plate housing CAD and **Bambu Lab print files** (open hardware)". |
| 5.1 CI (compile + Renode + OpenSpec) | `[x]` | **Verified.** `.github/workflows/ci.yml` runs exactly that. |
| 5.2 Tag release publishing **firmware** artifacts | `[x]` | **OVERCLAIM.** `release.yml:44-52` compiles **`nano-serial-check` only** — never `firmware/recoil-tracker`. Ground truth: tag **v0.1.0 holds an old bench ELF, not tracker firmware**. Device README's "release.yml … compiles the firmware to ELF and HEX" is misleading for the same reason. Release notes come from a **stale CHANGELOG** (below). |

**Device CHANGELOG.md:** `Unreleased` contains only nano-serial-check, OpenSpec planning,
and project files — **no firmware, protocol, BLE, or CAD entries at all**, despite
`release.yml` deriving every release's notes from it. **Stale.**
**Device SECURITY.md:** "The main branch is the only supported version **until the first
tagged release**" — v0.1.0 exists. **Stale.**

### 1.2 Apps repo — `openspec/changes/add-range-session-tracking-and-insights`

All boxes `[x]`. Spot-checks by evidence:

| Area | Evidence-judged status |
|---|---|
| 1.x schema/derived/export | **Verified** (`data/Entities.kt`, `DerivedRowDao`, `SessionExporter` + tests). |
| 2.1 start/stop refusal | **Verified** (`TrackingViewModel.kt:279-287` refuses `NoTracker` with guidance; storage pre-flight at :294-301). |
| 2.2 sync contract "cross-repo interop **fixed** — IdentityRecord declares fifoOverflows" | **OVERCLAIM — see P0-1.** The app declares `fifoOverflows` only (`BleDefinitions.kt:86-95`). Current firmware identity also emits `discardedChunks` and `txStalls` (`ble_service.cpp:62-64`; normative `protocol/gatt-binding.md:36`). `contractJson` = `Json { encodeDefaults = true }` (`SyncContract.kt:26`) → `ignoreUnknownKeys=false`; the repo's own test says so: *"contractJson rejects unknown keys, so IdentityRecord must declare it"* (`BleDefinitionsTest.kt:69-70`). `parseIdentity` is called unguarded in `BleTrackerSource.kt:131-133`; a failure "closes the link and rethrows" (:122). **First physical connect of the app to current firmware will throw in the handshake.** All tests stay green because the fake re-encodes the app's own model (`FakeTrackerGattServer.kt:121-123`) and `BleDefinitionsTest.kt:44-51` pins the *stale* 5-field payload while claiming to pin the binding. |
| 2.3 crash-safe / resume | **Logic verified** (`TrackingViewModel` unfinished/resume/mismatch; `SessionRepository.kt:24-27` DB-derived recovery). **Hardware kill never verified** (ground truth). Task 6.3 defers "a literal live kill" to *"hardware acceptance in 3.x"* — **dangling reference**: the apps change has no section 3.x (its §3 is cleansing/insights). Unowned work. |
| 3.x cleansing/strings/labels/replay | **Verified at unit level** (insights/*Test). Against simulated/fake inputs only. |
| 4.x simulation + 4.2 exclusion | **Verified.** `TrendsModel.kt:47-49` filters `isSimulated` unless opted in; badges in `SessionBadges.kt:16-18`. |
| 5.x shooter movement | **Implemented; hardware-unverified.** Emulator evidence is injected fixes (`/tmp/g2b-shots/08a-tracking-with-geo-fixes-injected.png`). Real GNSS fix rate, steel-structure heading, battery cost — never tested (also an open question in the proposal). |
| 6.1 "scripted handling session end-to-end" | **Verified against the simulation fixture only** — the device's real scripted session (task 3.1) is still unchecked. "End-to-end" overclaims hardware. |
| 6.2 "sync a **real** session…" | **No app↔board sync has ever run** (ground truth: physical BLE never tested). Verified via fake link with real-shaped records at best. Overclaim of "real sync" as app-side E2E. |
| 6.3 process death | **Tests only; deferral is dangling** (above). |
| 8.x UI/diagnostics/export | **Verified** — unit tests + emulator screenshots (`/tmp/g2b-shots/*.png`, 34 shots incl. diagnostics, download, trends, vectors). |
| 9.x CI/CD | **Verified** (`ci.yml`, `emulator.yml`, `release.yml`). Caveats: `ci.yml:57-61` validates a **hardcoded** change list; `emulator.yml` runs only on PRs touching `android/**`. |
| 10.1–10.3 shot movement vectors | **Phase H: fixtures + simulation only** (`ShotMovementVectorsTest.kt:12-15`). Spec `shot-movement-vectors/spec.md` contains **no real-data requirement** (grep `real|hardware|simulat`: no match). Real-vector task **IN PROGRESS** in a parallel task (ground truth) — mark in-progress, not done. |

**Apps README.md is stale in both directions:** "Release signing is a documented
follow-up: **no keystore exists yet**, so the attached APK is currently unsigned" — yet
`.keystore/release.jks` exists (gitignored) and `release.yml:31-56` signs from GitHub
secrets; ground truth: a signed v0.1.0 APK exists (predating the BLE work).
**Apps CHANGELOG.md:** only CI/CD entries; the entire session/insights/vectors/BLE feature
set is absent while tasks claim it shipped.

### 1.3 Apps repo — `add-tabletop-motion-demo`
All `[x]` — corroborated by `/tmp/g2b-shots/01–05` screenshots. No issues.

---

## 2. Gaps no plan covers

Each: state → evidence → next action → repo → new OpenSpec change vs existing.

### G1. Physical Android↔board E2E test plan (owner + pass criteria) — **unowned**
- **State:** Never planned. The only artifacts are code comments: `AndroidGattLink.kt:60-65`
  ("hardware-verifiable only… On-device step: install a debug build, grant
  BLUETOOTH_SCAN/CONNECT…") and `AndroidBleLinkInstrumentedTest.kt:26-29` ("The success
  path … needs real hardware"). Device task 3.4 is the *device's* view of sync; the apps
  side has **no** task. Task 6.3's "hardware acceptance in 3.x" points at a section that
  does not exist.
- **Evidence it's untested:** ground truth — emulator has no BLE; physical Android-to-board
  BLE never tested. Emulator shots cover fake-source flows only.
- **Next action:** write a physical E2E plan: named phone + Android version(s), permission
  grant flow, MTU negotiation (150 request vs 23 fallback), scan/connect/subscribe,
  resume-after-disconnect, finalize count+SHA-256 match against `record-summary`,
  process-death kill/recovery, and explicit pass criteria per step; assign an owner.
- **Repo:** apps (primary), device task 3.4 as counterpart. **New OpenSpec change**
  (e.g. `add-hardware-acceptance`) — it spans both existing changes' §3/§6 and neither can
  absorb it cleanly.

### G2. Android identity handshake incompatible with current firmware — **P0 code gap**
- Covered as **P0-1** below (found while checking G1; it is *why* G1 must run first).

### G3. Stale v0.1.0 tag / release hygiene
- **State:** Device v0.1.0 = old bench ELF (`release.yml` builds `nano-serial-check` only);
  apps signed v0.1.0 predates BLE; `versionName "0.1"`, `versionCode 1`
  (`build.gradle.kts:46-47`); both CHANGELOGs stale; device SECURITY.md says no tagged
  release exists yet.
- **Next action:** mark/annotate both v0.1.0 releases as "bench-era, superseded"; refresh
  both CHANGELOGs to the real current state; fix SECURITY.md "supported versions"; decide
  versionCode/versionName bump for v0.2; make device `release.yml` build
  `firmware/recoil-tracker` (or rename the release to bench-check explicitly).
- **Repo:** both. **Existing** artifacts (CHANGELOG/SECURITY/release.yml) — no new change
  needed; add checklist rows to existing tasks 5.2 / 9.3.

### G4. Signing-key rotation follow-up (credentials exposed in an earlier worker report)
- **State:** Rotation **not coordinated** (ground truth). Grep of both working trees found
  **no literal credentials** in tracked files (hygiene itself is OK: passwords only via
  env/properties, `build.gradle.kts:31-35`; `.keystore/` gitignored). But rotation touches
  GitHub secrets (`RELEASE_KEYSTORE_B64/PASSWORD/ALIAS/KEY_PASSWORD`,
  `release.yml:33-36`), the local `.keystore/release.jks`, and any APK already signed with
  the exposed key. Neither SECURITY.md mentions rotation/revocation (grep `rotation|rotate|revok`: no security hits).
- **Next action:** rotate the keystore; update GitHub secrets + local file in one
  coordinated step; add a "Credential handling & rotation" section to SECURITY.md;
  re-sign the next release and confirm `apksigner --print-certs` shows the new cert.
- **Repo:** apps. **New** runbook section (SECURITY.md) — not OpenSpec-worthy, but track
  it as a task row under existing 9.3 or a small ops change.

### G5. Session backup/retention for phone-as-system-of-record
- **State:** Spec covers *on-device* retention only (`range-session-management/spec.md:78-83`
  "SHALL NOT auto-delete"), plus manual CSV/JSON export. `AndroidManifest.xml:46`:
  **`android:allowBackup="false"`** — Android Auto Backup explicitly off, no sync backend,
  no automated export. Proposal open question: "Where does the data live long term…".
  Phone loss = total loss of the system of record.
- **Next action:** decide policy (Auto Backup with exclusions, scheduled export to user
  storage/SAF, or cloud sync); add a retention/backup requirement + scenario to the
  `range-session-management` spec; implement.
- **Repo:** apps. **Existing change** (add requirement to `add-range-session-tracking-and-insights`).

### G6. Hardware test matrix (verified vs unverified motions)
- **State:** No artifact exists anywhere (grep `test matrix`: no matches). What is actually
  verified on hardware (ground truth): **4 bench rounds, motion→capture→segment→chunk→BLE→SHA-256
  on a Mac (6396-byte chunk, `f4533f29…`)** — and that evidence is **not in either repo**
  (grep `f4533f29|6396`: no match). Unverified: live fire, scripted handling
  (rack/mag-change/holster/dry-fire/tremor — device 3.1), multi-axis triggers
  (in progress), sustained-shake FIFO loss quantification (25–30 events/5 s currently),
  phone-side flows on real hardware (G1), real GNSS/heading movement capture (5.x),
  process-death kill on hardware (6.3), housing fit/drop (1.5).
- **Next action:** commit the bench log (heartbeat `rate=/fifoOverflows=`, chunk hash,
  firmware version, date) as `docs/hardware-test-matrix.md`; add a row per motion/flow with
  Verified/Unverified/Date/Firmware-version; make tasks 3.x reference the matrix.
- **Repo:** device (matrix home), apps rows appended. **Existing change** — add a §6
  "Hardware verification matrix" to the device tasks, plus new rows in apps 6.x.

### G7. Protocol versioning/compat story (runtime half missing)
- **State:** Paper story exists and is good: `protocol/README.md` "Versioning policy"
  (contractVersion integer, bump invalidates discovery via UUID time-mid;
  `labelEnumVersion` separate) and `gatt-binding.md:17-19`. Gaps: (a) identity carries no
  `contractVersion`, only a free-form `firmware` string; (b) the app scans a **fixed**
  UUID (`AndroidGattLink.kt:341`) — a future v2 tracker is invisible and the user gets the
  generic "no tracker advertising …" (`:300-303`) with no version explanation; (c) the
  apps' vendored snapshot **does not include `gatt-binding.md`** (PROVENANCE.md "What is
  vendored" list), so `ContractParityTest` cannot catch GATT-level drift — which is exactly
  how G2 survived; (d) no compat test (old app/new firmware, new app/old firmware).
- **Next action:** vendor `gatt-binding.md` in the snapshot + add a parse-parity test;
  add `contractVersion` to identity (non-breaking? it is a binding change → coordinate a
  v1 amendment or fold into v2); surface a typed "unsupported tracker version" error when
  scan finds nothing but a `RecoilTracker` local name with a different service UUID.
- **Repo:** both (device owns binding; apps vendors). **Existing change** — extend task
  7.2 (apps) + 4.2 (device).

### G8. Heading/orientation limitation disclosure
- **State:** Device magnetometer (BMM150, library installed per `firmware/README.md` build
  deps) is **unused** — no absolute heading anywhere in firmware (grep `magnetometer|heading`:
  no firmware hits). Calibration (2.5) pending → data is **board-frame**, yet the app
  presents it as bore-frame: `InsightsPipeline.kt:131-133` reads axis 0 as
  `boreAxisAccel`; `SessionDetailModel.kt:424` "Rearward (**bore-axis**) impulse";
  `WaveformChannel` "Bore-axis (+X)". The only honesty label is the vector
  "not point of impact" (`SessionDetailModel.kt:652-657`) — nothing discloses that
  impulse direction/shot vectors are board-frame-until-calibrated, or that the tracker has
  no absolute heading (phone-side heading only, `HeadingConfidence.kt`). DISCLAIMER.md
  covers legal/mechanical, not data-interpretation limits (grep: no hits).
- **Next action:** add a "Data interpretation limits" note (app diagnostics/about +
  DISCLAIMER): no device heading, board-frame until calibration v1, vectors are
  orientation-derived. Gate any bore-frame wording in UI on task 2.5 landing.
- **Repo:** both. **Existing** — add rows to device §2/§3 and an apps UI/diagnostics
  requirement.

### G9. Apps CI running new fixture tests — **checked: mostly OK**
- **State:** `ci.yml` runs `./gradlew assembleDebug test lint` with **no test filters** —
  all unit fixtures (incl. `ShotMovementVectorsTest`, `ContractParityTest`) run on every
  push/PR. **Not a gap for unit fixtures.** Residual gaps: `ci.yml:57-61` validates a
  **hardcoded** change list — a new change (G1's hardware-acceptance change, real-vector
  change) will silently be **unvalidated** until the workflow is edited; emulator
  instrumentation only triggers on PRs touching `android/**`.
- **Next action:** replace the hardcoded loop with discovery
  (`for d in openspec/changes/*/; do openspec validate …`), same in device `ci.yml`.
- **Repo:** both. **Existing** workflow fix.

### G10. Sanctioned debug-firmware lane ("peak=" build)
- **State:** No such lane exists. Only special build flag anywhere is the Renode define for
  the bench sketch (`ci.yml:82`, `nano-serial-check/README.md:14`). No workflow builds
  `firmware/recoil-tracker` to an artifact (release builds bench only); no documented
  debug/verbose/peak-instrumented firmware variant for bench rounds; the 5-second
  heartbeat (`recoil-tracker.ino:279-319`) is the only sanctioned observability.
- **Next action:** document a debug lane (e.g. `--build-property …-DPEAK_DEBUG` or a
  `debug/` sketch flavor), compile it in CI, and state which builds are sanctioned for
  bench use vs release.
- **Repo:** device. **Existing change** — new task under §5 (CI/CD).

### G11. Credentials hygiene grep across both repos — **clean, with one caveat**
- **State:** No secrets in tracked files of either repo (greps for storePassword/keyPassword/api keys/base64 key material: only env-var *names* and `${{ secrets.* }}` references).
  `.keystore/release.jks` exists on disk and is gitignored (`.gitignore:7`).
  Caveat = G4: exposure happened **outside** the repos (earlier worker report), so repo
  greening alone does not close it — rotation is the actual fix.
- **Next action:** rotation (G4); optionally add a secret-scan step (gitleaks) to CI.
- **Repo:** both. **Existing** CI + SECURITY.md.

### Also-found (smaller, still uncovered)
- **Bench evidence not persisted:** the only successful hardware E2E exists only in session
  context (G6). **P1.**
- **Stale internal docs:** `ble_service.h:7-8` documents identity as 5 fields (code emits
  7); device README release description; apps README signing paragraph; both CHANGELOGs;
  device SECURITY.md. **P1/P2 doc sweep.**
- **Worktrees:** `.worktrees/phase-ble-sync/` and `.worktrees/phase-fw-skeleton/` still
  exist although `skills.md` (both repos) says "A session never ends with leftover
  workspaces" — plausibly the in-progress parallel tasks (multi-axis triggers, real
  vectors); verify and clean when those land. **P2.**
- **Tasks numbering:** apps `tasks.md` has §7 after §8/§9, then §10 — confusing for
  cross-references (the dangling "3.x" in 6.3 is the same disease). **P2.**

---

## 3. Priorities

### P0 — blocks the product milestone (first trustworthy phone+board session)
| # | Gap | State / evidence | Next action | Repo | OpenSpec |
|---|---|---|---|---|---|
| **P0-1** | **App cannot handshake with current firmware.** `IdentityRecord` lacks `discardedChunks`/`txStalls`; `contractJson` rejects unknown keys; `parseIdentity` throws in `connectAndWait` → physical connect fails. | `ble_service.cpp:62-64` vs `BleDefinitions.kt:86-95`, `SyncContract.kt:26`, `BleTrackerSource.kt:131-143`; `BleDefinitionsTest.kt:69-70` admits the mechanism; fake re-encodes app model (`FakeTrackerGattServer.kt:121-123`) so CI is green; physical BLE never run (ground truth). | Add both fields with defaults to `IdentityRecord`; add a test pinning the **7-field firmware payload verbatim**; vendor `gatt-binding.md` + parity check (G7c); then run G1's physical E2E. | apps | **Existing** — reopen task 2.2 ("interop fixed" is false). |
| **P0-2** | **No physical Android E2E plan** (owner, pass criteria). | G1 evidence. | Write the plan (phone matrix, MTU, permissions, resume, finalize hash match, kill/recovery); assign owner. | apps (+device 3.4) | **New change** `add-hardware-acceptance`. |
| **P0-3** | **Capture path loses data on hardware** (drain ~280/s vs 1600/s; fifoOverflows 25–30/5 s on shakes) → segments silently incomplete; task 2.1's "[x] 1.6 kHz" overclaims. | Ground truth; `firmware/README.md` (rate expectation ~8000/heartbeat, FIFO-overrun root cause, "task-2.4 bulk path remains the clean answer"). | Finish task 2.4 drain/bulk; re-run bench rounds and record `rate=`/`fifoOverflows` evidence (G6). | device | **Existing** task 2.4 (+ correct 2.1's box/note). |
| **P0-4** | **No hardware test matrix; only bench evidence is undocumented.** | G6 evidence (grep misses; 3.x all unchecked). | Commit bench log + matrix; make 3.x reference it. | device | **Existing** — new §6 in device tasks. |

### P1 — before public release
| # | Gap | State / evidence | Next action | Repo | OpenSpec |
|---|---|---|---|---|---|
| P1-1 | **Signing-key rotation** after credential exposure. | G4; no rotation language in either SECURITY.md; secrets span GitHub + local `.keystore/release.jks`. | Coordinated rotation + runbook section; verify next release's cert. | apps | Existing (SECURITY.md / task 9.3 row). |
| P1-2 | **v0.1.0 release hygiene.** | G3: bench ELF tag, BLE-predating APK, stale CHANGELOGs, SECURITY.md "until first tagged release". | Annotate releases, refresh CHANGELOGs, fix SECURITY.md, build tracker firmware in `release.yml` (or rename), plan versionCode for v0.2. | both | Existing (5.2 / 9.3). |
| P1-3 | **No backup for phone-as-system-of-record.** | G5: `allowBackup="false"` (`AndroidManifest.xml:46`), retention-only spec, manual export. | Backup/retention requirement + implementation. | apps | Existing change (new spec requirement). |
| P1-4 | **Heading/orientation/bore-frame disclosure missing.** | G8: magnetometer unused; calibration pending; UI says "bore-axis" on board-frame data. | User-visible data-limits disclosure; gate bore-frame wording on task 2.5. | both | Existing (device §2.5 + apps diagnostics/UI). |
| P1-5 | **Process-death recovery never verified on hardware**; task 6.3's "3.x" reference dangles. | G2.3; ground truth. | Fold literal kill/recovery into G1's physical plan; fix the cross-reference. | apps | Existing task 6.3 (re-point to new change). |
| P1-6 | **Real-data shot vectors** (Phase H simulated; spec has no real-data requirement). | `shot-movement-vectors/spec.md` no real/hardware wording; fixture-only tests; real-vector task **in progress** (parallel). | Track in-progress task to done; add a "verified on a real captured session" scenario to the spec. | apps | Existing change (spec delta). |
| P1-7 | **Movement/heading (5.x) verified only with injected fixes.** | `/tmp/g2b-shots/08a`; no real GNSS/heading test anywhere. | Real-phone range walk test with pass criteria (fix rate, heading confidence, battery). | apps | Existing task 5.x addendum or G1 change. |
| P1-8 | **CHANGELOG/task/doc reconciliation sweep** (both CHANGELOGs, both READMEs, device SECURITY.md, `ble_service.h` identity comment). | §1 evidence. | Sweep + add "changelog row required" to DoD of existing changes. | both | Existing. |

### P2 — report-only / hygiene
- **P2-1** Hardcoded OpenSpec validate lists in both `ci.yml` (new changes silently
  unvalidated) → discover changes dynamically. Both repos, existing workflows.
- **P2-2** Protocol compat UX: v2 tracker invisible with generic error; identity lacks
  `contractVersion`; `gatt-binding.md` not vendored (G7). Both repos, existing changes.
- **P2-3** Sanctioned debug-firmware ("peak=") lane + CI artifact for tracker firmware
  (G10). Device, existing §5.
- **P2-4** Secret-scanning step in CI (belt-and-braces after G4).
- **P2-5** `skills.md` worktree cleanup (two leftover workspaces — verify they belong to
  the in-progress parallel tasks). Both repos.
- **P2-6** Apps `tasks.md` section numbering (7 after 9) + dangling "3.x" wording.
- **P2-7** Device README "release.yml compiles the firmware" wording vs bench-only reality.

---

## 4. What it would take to call v0.2 done

v0.2 is done when a shooter can pick up a phone, pair it with a flashed tracker, and get
a **complete, honest, reproducible record of a real range session** — which requires, in
order: (1) fixing the identity handshake (P0-1) so the app can connect to current firmware
at all, and proving it with the first physical Android↔board E2E run (P0-2) whose pass
criteria include scan/connect/MTU/notify, resume-after-drop, process-kill recovery, and a
finalize reconciliation where the app's recomputed SHA-256 equals the device's
`record-summary` on a real session; (2) closing task 2.4 so capture sustains 1600 samples/s
with `fifoOverflows ≈ 0` during violent shake (P0-3), with the bench evidence committed to
a hardware test matrix (P0-4) that also records the four already-passing bench rounds,
live-fire shot-count verification (3.2), and the scripted handling session (3.1) with
multi-axis triggers landed; (3) landing calibration (2.5) or shipping the explicit
board-frame/no-heading disclosure (P1-4) so every number the app shows means what it says;
(4) passing a real-phone session flow end-to-end including movement capture and a
hardware kill/recovery drill (P1-5/P1-7), with real-data vector verification (P1-6); and
(5) release hygiene: rotated signing keys (P1-1), both CHANGELOGs rewritten to reality,
v0.1.0 annotated as superseded, a tracker-firmware release artifact, and backup/retention
for the phone-as-system-of-record (P1-2/P1-3) — after which both OpenSpec changes archive
with green CI (including the dynamic-validate fix) and a v0.2.0 tag whose artifacts,
notes, and signed APK all describe the same, tested thing.

---

*Method note: all claims above were verified by reading files in both working trees
(paths/line numbers cited). No repository was modified; no commands were executed beyond
read/grep/find/ls and a watchdog diff (clean tree). Ground-truth items from the session
(bench results, drain rates, tag contents, credential exposure) are attributed as such and
flagged where the repos themselves lack the evidence.*
