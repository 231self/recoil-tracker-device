# Contributing to recoil-tracker-device

Thanks for helping build open recoil-tracking hardware and firmware. This
repo is the **public device side**: firmware for the Nano 33 BLE Sense Rev2,
the tracker sync contract, and the open-hardware magazine base plate
housing.

## Ground rules

- **Safety first.** This project is a sensing accessory for data
  collection, not a fire-control part. Contributions must not modify,
  retain, or interfere with any firearm fire-control mechanism. Follow all
  local laws; live-fire verification happens only per the acceptance
  criteria in `openspec/`. Read [DISCLAIMER.md](DISCLAIMER.md) — all
  contributors and users carry their own liability for firearm-adjacent
  work.
- **Be civil.** This project follows the [Code of Conduct](CODE_OF_CONDUCT.md).
- **The sync contract is normative.** Wire format, label enum, and
  timestamp epoch live here and are versioned. Changing the contract is a
  breaking change: open an issue first, bump its version, and coordinate
  with the private apps side.

## Development workflow

We use [jj (Jujutsu)](https://jj-vcs.github.io/jj/) colocated with git. See
[skills.md](skills.md) for the full convention. In short:

1. Create a jj workspace for your work item under `.worktrees/`:
   `jj workspace add .worktrees/<work-item>`.
2. Do the work; keep changes focused and buildable.
3. Verify: `arduino-cli core install arduino:mbed_nano` then
   `arduino-cli compile --fqbn arduino:mbed_nano:nano33ble nano-serial-check`
   (CI runs the same check).
4. `jj describe`/`jj commit` with a clear message, move the bookmark
   (`jj bookmark set main --to @-`) and push (`jj git push --branch main`).
5. Clean up your workspace — a contribution is not done until `.worktrees/`
   is empty.

Contributions via pull requests are welcome from forks (plain git is fine
for forks; the jj workflow applies to the main repo).

## What makes a good contribution

- Issues first for anything large: hardware changes, contract changes, or
  new detection behavior.
- Firmware changes include the verification they rely on (a scripted
  handling session, a fixture, or a Renode check).
- Hardware changes include measured numbers (tolerances, masses, drop-test
  parameters), not just geometry.
- New requirements land in `openspec/` alongside the code that fulfills
  them; mark tasks done as they land.

## Reporting bugs and requesting features

Use the issue templates. For bugs, include board revision, firmware
revision, and reproduction steps. For security issues, see
[SECURITY.md](SECURITY.md) — do not file public issues for vulnerabilities.
