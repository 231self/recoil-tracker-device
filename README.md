# Recoil tracker — device (public)

Open hardware and firmware side of the recoil tracking device: a Nano 33 BLE
Sense Rev2 (nRF52840, BMI270 IMU) carried in a 3D-printed Glock magazine
base plate housing.

## What lives here

- `nano-serial-check/` — Arduino bench sketch and Renode check for the
  Nano 33 BLE Sense Rev2.
- `firmware/recoil-tracker/` — tracker firmware: 1.6 kHz BMI270 capture,
  segmentation into contract records, SHA-256 contentHash framing, and the
  BLE GATT service that emits sync-contract chunks. The **normative GATT
  binding** (UUIDs, payloads, fragment framing) is
  [`protocol/gatt-binding.md`](protocol/gatt-binding.md); build
  instructions in [`firmware/README.md`](firmware/README.md).
- The **tracker sync contract** — the normative, versioned wire protocol
  shared with the apps (session identity, envelope, timestamps, label enum,
  provenance stamps). Owned here because firmware emits it; the private apps
  repo consumes it and must not fork it.
- Magazine base plate housing CAD and Bambu Lab print files (open hardware).
- `openspec/` — this repo's OpenSpec planning workspace: change proposals,
  specs, designs, and task checklists for the device side, including the
  tracker sync contract spec.

## Platform

- Glock 45 Gen5 MOS (Vortex Defender ST optic); the device rides the
  magazine base plate — the pistol itself is never modified.
- Housing printed on a Bambu Lab printer (X1C/P1S, hardened nozzle) in
  PAHT-CF/PA6-CF or PC blend, TPU shock features.

## Continuous integration

- [`ci.yml`](.github/workflows/ci.yml) — on pushes and pull requests:
  compiles `nano-serial-check` and `firmware/recoil-tracker` for the Nano 33
  BLE, runs the contract golden cross-check (firmware encoder vs
  `protocol/golden/`), runs the Renode bench
  check from [`nano-serial-check/README.md`](nano-serial-check/README.md)
  (emulated UART must log `LED on`, `LED off`, `LED on` with states
  `True`, `False`, `True`; the build and Renode log are uploaded when the
  job fails), and validates OpenSpec changes.
- [`release.yml`](.github/workflows/release.yml) — on `v*` tag pushes:
  compiles the firmware to ELF and HEX, extracts the `Unreleased` section
  of [`CHANGELOG.md`](CHANGELOG.md) as release notes, and publishes a
  GitHub release with both artifacts.

## Safety

This is a sensing accessory for data collection. It is not a fire-control
part: the device interacts with the magazine only. **Read
[DISCLAIMER.md](DISCLAIMER.md) before using anything from this
repository.** Verify local law and follow the acceptance criteria in the
project plan before any live-fire testing.

## Contributing and community

- [CONTRIBUTING.md](CONTRIBUTING.md) — workflow (jj, `.worktrees/`), ground
  rules, and what makes a good contribution.
- [CODE_OF_CONDUCT.md](CODE_OF_CONDUCT.md) — Contributor Covenant 2.1.
- [SECURITY.md](SECURITY.md) — private vulnerability and safety-defect
  reporting.
- [DISCLAIMER.md](DISCLAIMER.md) — liability, experimental-part, and
  trademark notice.
- [CHANGELOG.md](CHANGELOG.md) — notable changes, Keep a Changelog format.
- [skills.md](skills.md) — jj conventions for development.

## License

Firmware, docs, and software in this repository are under the
[MIT License](LICENSE). Hardware design files (CAD, 3MF/STL, print
profiles) are additionally under CC BY-SA 4.0 — see
[LICENSE-HARDWARE.md](LICENSE-HARDWARE.md).

## Related repos

- `recoil-tracker-apps` (private) — Android apps, simulation, analytics.
