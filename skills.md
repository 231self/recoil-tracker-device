# Skills and workflow — recoil-tracker-device

## Version control: jj (Jujutsu)

This repo is managed with **jj** (colocated with git). Use jj for all
version-control work: `jj status`, `jj diff`, `jj describe`, `jj commit`,
`jj log`. Follow safe describe/push conventions (never rewrite published
history without coordination; descriptive change descriptions; review
before `jj git push`).

## Feature work happens in jj workspaces under `.worktrees/`

Never hack directly on the main working copy. Each work item gets its own
jj workspace inside this repo:

```sh
jj workspace add .worktrees/<work-item-name>
cd .worktrees/<work-item-name>
# ... do the work ...
jj describe -m "device: <what changed and why>"
jj commit -m "device: <what changed and why>"
```

After committing on `main`, move the bookmark and push explicitly — jj
does **not** move `main` on `jj commit`:

```sh
jj bookmark set main --to @-
jj git push --branch main
```

(If the remote bookmark is untracked: `jj bookmark track main@origin` first.)

- Name the workspace after the work item (e.g. `motion-capture-2-1`,
  matching an OpenSpec task).
- One active workspace per work item; no long-lived shared workspaces.
- `.worktrees/` is gitignored — never commit workspace directories.

## Always end the work and clean up `.worktrees/`

A session never ends with leftover workspaces. When a work item is done or
abandoned:

1. Finish the change: `jj describe` with a real message, `jj commit` if
   the change is complete, and push per the safe-push conventions.
2. Remove every workspace you created:
   `jj workspace forget <workspace-name>` and delete
   `.worktrees/<workspace-name>/`.
3. Confirm `.worktrees/` is empty before ending the session.

## Repo-specific rules

- **Public repo.** Firmware, the tracker sync contract (normative,
  versioned wire protocol emitted by firmware — never fork it), and
  open-hardware magazine base plate CAD/print files live here. Keep
  product strategy and analytics out.
- **Planning.** OpenSpec lives in `openspec/`; the current change is
  `add-glock-magazine-baseplate-recoil-tracker`. Work through its tasks and
  mark them done as they land.
- **Safety.** The housing is a sensing accessory on the magazine, not a
  fire-control part. Keep the fire-control isolation boundary intact and
  follow the acceptance criteria before any live-fire testing.
