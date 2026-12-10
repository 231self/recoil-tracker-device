# Security Policy

## Reporting a vulnerability

This repository is public, but firearm-adjacent safety bugs deserve private
handling first. Please report vulnerabilities via **GitHub private
vulnerability reporting** (Security tab → Report a vulnerability), or email
the maintainer at amit@231self.com with the subject `[SECURITY]
recoil-tracker-device`.

Please include:

- What is affected (firmware, sync contract, housing design),
- Impact — especially anything that could affect mechanical safety,
  fire-control isolation, or data integrity,
- Reproduction steps or a proof of concept.

You will get an acknowledgement within 72 hours and a status update within
a week. Please do not open a public issue until a fix is available.

## Supported versions

The `main` branch is the only supported version until the first tagged
release.

## Safety notes

- Mechanical parts from this repo are experimental. Inspect prints, follow
  the drop-test and acceptance criteria in `openspec/`, and never bypass the
  fire-control isolation boundary.
- If you discover a defect that could cause loss of retention, magazine
  disassembly, or interference with fire control, treat it as a
  vulnerability and report it privately.
