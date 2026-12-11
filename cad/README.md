# Magazine base plate housing — CAD

Parametric, print-ready OpenSCAD model of the recoil tracker's **integrated
magazine base plate housing**: an OEM-style Glock base plate that carries a
Nano 33 BLE Sense Rev2 and a small LiPo inside a Glock 45 Gen5 magazine,
plus the TPU shock liner that holds the electronics. This directory is the
open-hardware deliverable (see [LICENSE-HARDWARE.md](../LICENSE-HARDWARE.md)).

> **Nothing here has been measured yet.** Openspec tasks 1.1–1.3 (physical
> measurements) are still open, so every fit-critical dimension in the
> `MEASUREMENTS` block of `mag_baseplate_housing.scad` is an **ASSUMED**
> public-knowledge default marked `// TODO(measure):` — never treat these as
> measured numbers. Work through the [caliper checklist](#caliper-checklist)
> before trusting a fit.

## Files

| File | What it is |
|---|---|
| `mag_baseplate_housing.scad` | The rigid housing: floor-plate slide interface, spring-insert retention, board/battery cavity, USB-C + LED openings, datum shoulders. Contains the `MEASUREMENTS` block — the single source of truth for all dimensions. |
| `tpu_liner.scad` | TPU 95A shock liner: board snubs, battery pocket, retention bumps. Includes the housing file, so it always inherits the same parameters. |
| `render.scad` | Assembly view: housing + liner + preview-only ghosts of the magazine body, spring insert, board, and battery. |
| `exports/*.stl`, `exports/*.3mf` | Print-ready meshes, exported in **print orientation** (−X face on the bed). |
| `exports/preview_*.png` | Preview renders of each part and the assembly. |

## The two form factors

Design (design.md) evaluates two ways to carry the device in the magazine:

1. **Integrated OEM-style base plate (primary, modeled here).** Our own base
   plate slides onto the magazine body's floor-plate channel exactly like the
   OEM plate, retains the magazine spring insert the same way the OEM plate
   does (insert seated in a pocket, button through the plate), and hangs the
   electronics below the grip. Magazine function — seating, catch engagement,
   drop-free, feeding — is preserved by construction: nothing above the
   magwell plane changes except the plate itself.
2. **Add-on shell that clamps onto the OEM base plate (documented
   alternative, not modeled).** A box that wraps/screws onto the OEM plate,
   keeping the OEM spring interface untouched. It is cheap to prototype and
   zero-risk to magazine function, but it adds bulk *outside* the magwell
   plane on all sides (the OEM plate's outline plus clamp walls), so the
   grip/magwell/holster envelope is harder to keep clear, and the electronics
   end up further from the magazine's datum. If measurements in task 1.1 show
   the integrated interface is too uncertain to print, the fallback is: reuse
   this cavity/stack (board datum shoulders, TPU liner, USB/LED openings) inside
   a shell that follows the OEM plate outline — the `MEASUREMENTS` block
   already isolates the interface geometry (`fp_*`, `insert_*`) from the
   cavity geometry, so only those parameters would be swapped out.

## Caliper checklist

Every row is **ASSUMED** until measured. Measure with calipers on the actual
Glock 45 Gen5 magazine (and the board/battery you will actually use), then
edit the `MEASUREMENTS` block in `mag_baseplate_housing.scad` — the liner and
render files inherit it automatically.

| Parameter(s) | What to measure | How to measure it | Status |
|---|---|---|---|
| `mag_body_w`, `mag_body_d` | Magazine body cross-section at the floor-plate end | Caliper across the broad faces (w) and front-to-back (d) on the body just above the base plate | ASSUMED 25.4 × 27.9 mm |
| `mag_body_wall_t`, `mag_body_corner_r` | Body wall thickness, corner radius | Measure the bottom edge's wall thickness; radius from a radius gauge or inner/outer corner difference | ASSUMED 2.0 / 3.0 mm |
| `catch_notch_h` | Mag-catch notch height | From the body's bottom face up to the lower edge of the catch notch on the rear face | ASSUMED 18 mm (assert-only) |
| `fp_slide_axis` | OEM floor-plate slide direction | Push the retainer button up through the plate hole and slide the OEM plate off; record which way it moves | ASSUMED `"y"` (fore/aft) |
| `fp_groove_h`, `fp_groove_d` | Floor-plate channel size | With the OEM plate off: caliper the channel in the body's side wall — height above the bottom face, depth inward from the inner face | ASSUMED 4.5 / 1.5 mm |
| `fp_groove_rear_wall` | Channel rear end (installation stop) | Distance from the body's rear edge to where the channel closes | ASSUMED 2.0 mm |
| `fp_lip_fit`, `fp_body_fit` | Sliding clearances, lip↔channel and plate↔body | Measure the OEM plate's lip against the channel; or start ASSUMED and tune at first fit | ASSUMED 0.25 / 0.15 mm |
| `fp_retainer_hole_d` | Retainer-button hole in the plate | Round gauge or caliper across the OEM plate's hole | ASSUMED 6.0 mm |
| `insert_t`, `insert_body_clear` | Spring insert thickness and outline | Caliper the OEM insert; its outline vs the body's inner cross-section | ASSUMED 2.0 mm / 0.2 mm |
| `insert_button_protr` | Button protrusion below the insert | Insert's bottom face to the tip of the button | ASSUMED 2.5 mm (assert: must stay inside `plate_t`) |
| `insert_fit`, `insert_lip_o`, `insert_lip_h` | Pocket fit and snap-rail engagement | Fit-tune values: print, press the insert in, check it cannot rise out and that the plate cannot slide with the insert seated | ASSUMED 0.4 / 0.3 / 0.5 mm |
| `magwell_clear` | Magwell opening vs body | Measure the grip's magwell opening at its narrowest (widest body dimension + clearance) | ASSUMED 0.8 mm |
| `grip_bottom_w`, `grip_bottom_d` | Grip footprint at the magwell plane | Caliper the grip's outer faces at its bottom edge | ASSUMED 30 × 31 mm |
| `grip_gap` | Body bottom face above the grip plane | With the mag seated: height from the grip's bottom face up to the magazine body's bottom face (visible through the gap beside the base plate) | ASSUMED 2.0 mm |
| `board_l`, `board_w`, `board_t` | Nano 33 BLE Sense Rev2 PCB | Caliper the bare board | ASSUMED 45 × 18.5 × 1.6 mm |
| `board_component_h` | Tallest component (shield can) | Caliper the board's thickest point above the PCB | ASSUMED 5.0 mm |
| `usb_conn_h`, `usb_conn_protr` | USB-C receptacle | Caliper the receptacle height and how far it sits past the PCB edge | ASSUMED 3.2 / 0.5 mm |
| `usb_window_w`, `usb_window_h` | USB-C opening | Receptacle cross-section + clearance for the plug shell | ASSUMED 9.6 × 3.6 mm |
| `led_window_d`, `led_x_off` | Status LED position | Locate the LED(s) on the board; place the window over the one you want visible | ASSUMED Ø4 at 7.5 mm off centre |
| `battery_l`, `battery_w`, `battery_t`, `foam_t` | The actual LiPo + foam | Caliper the cell you will ship and the foam sheet | ASSUMED 40 × 20 × 6 mm, foam 1 mm |
| `wire_slot_w/x/y` | Battery JST exit | Locate the battery connector on the board; route the wires to it | ASSUMED Ø4 at (6, −10) |
| `tpu_fit`, `board_slot_clear`, `board_end_clear` | Liner/cavity/board clearances | Fit-tune values: print, check liner insertion and board seating | ASSUMED 0.15 / 0.3 / 1.5 mm |
| `tpu_snub_r/embed`, `tpu_ret_protr`, `tpu_ret_dimple_r/depth` | TPU snub and retention snap | Fit-tune values: check the board is preloaded onto the datum shoulders and the liner clicks in/out with firm finger pressure | ASSUMED (0.8/0.2, 0.15, 2.25/0.4) |

Derived values (cavity, enclosure, stack heights, shoulder positions, `lip_h`,
…) are computed in the `DERIVED` section — never measure those; they follow
from the block above.

## Sensor frame

- Model frame: origin at the centre of the magazine body's bottom face;
  **+Z** along the magazine insertion axis (toward the chamber), **+Y**
  magazine front (muzzle direction), **+X** lateral.
- The board mounts **solder-face up against the plate bottom** (components
  facing down into the liner), so the PCB plane is parallel to the magazine's
  bottom face. The datum shoulders fix X/Y to ±0.15 mm nominal; the plate's
  bottom face is the Z datum (hard stop, preloaded by the TPU rim).
- Converting a vector from the model frame to the bore frame (X toward
  muzzle, Y lateral, Z up): rotate by `−insertion_axis_deg` about the lateral
  axis — `v_bore = Rx(−insertion_axis_deg) · v_model` after swapping the
  axis names (model +Y → bore X, model +X → bore Y). `insertion_axis_deg`
  is **ASSUMED 22°** until task 1.1 measures the real magwell rake.
- The board-mount rotation (which PCB edge/face corresponds to the IMU's
  axes) is **ASSUMED** from the board layout and must be confirmed against
  the Nano 33 BLE Sense Rev2 datasheet before firmware consumes the frame.

## Print settings (Bambu Lab X1C / P1S)

Both exported meshes are already in print orientation — drop them on the
plate as-is, no rotation needed.

### Rigid housing — `exports/mag_baseplate_housing.stl`

| Setting | Value / guidance |
|---|---|
| Printer | Bambu Lab X1C or P1S, **hardened steel nozzle required** (fiber-filled filaments erode brass) — 0.4 mm hardened is fine, 0.6 mm preferred for CF |
| Material | **PAHT-CF or PA6-CF**, or a polycarbonate blend (**PC-CF** / Bambu PC). TPU is only for the liner. |
| Orientation | **−X face on the bed** (as exported): the magazine insertion axis lies *horizontal* in the build plane, so layer lines run parallel to recoil/drop loads through the plate-to-enclosure joint instead of peeling across them. The floor-plate slide lips print on a vertical face (no support), and the cavity opens sideways (no bridging). |
| Walls | Geometry guarantees **≥ 3 mm** walls (`wall_t`, asserted at compile time). In the slicer: Arachne wall generator on, wall-loop count high enough to fill the 3 mm walls solid (≈ 5–7 loops at 0.4 mm nozzle) — never fewer than 3 loops. |
| Infill | 40 % gyroid or cubic (the floor-plate slab and ceiling flange print effectively solid at typical top/bottom layer counts) |
| Top/bottom | 5–6 layers |
| Supports | None required. Optional: support enforcers under the two datum-shoulder ledges (≈ 2 mm overhang) and the top arc of the Ø6 button hole if your slice shows droop. |
| Brim | 5 mm brim recommended for nylon/PC (warping), especially for the tall side-printed footprint |
| Speed/temps | Use the printer's material profile for the chosen filament as the baseline; this part needs no exotic overrides |

### Shock liner — `exports/tpu_liner.stl`

| Setting | Value / guidance |
|---|---|
| Material | **TPU, Shore 95A** (durometer is part of the design: snub preload and retention-bump flex are tuned for 95A) |
| Orientation | **−X face on the bed** (as exported): both pockets open sideways, so no pocket roof needs bridging, and no snap bump sits under the part |
| Walls | 3 wall loops (liner walls are 0.9–1.65 mm — they print solid) |
| Infill | 20 % gyroid |
| Supports / brim | None. 3–5 mm brim if adhesion is marginal on textured PEI |
| Speed | ≤ 60 mm/s; keep the first layer slow. Dry TPU before printing. |

### Drying (do not skip — fiber nylon and PC are hygroscopic)

- PAHT-CF / PA6-CF: 8–12 h at 70–80 °C before printing, and store with
  desiccant; re-dry after the spool sits out.
- PC blend: 8–12 h at 100–120 °C.
- TPU: 6–8 h at 60–70 °C.
- Values above follow the Bambu wiki / filament datasheets — when in doubt,
  dry longer. Wet filament shows as voids and weak layer bonds, which is
  exactly what this part cannot afford.

## Export commands (OpenSCAD CLI)

OpenSCAD was installed here with `brew install --cask openscad@snapshot`
(the stable `openscad` cask is disabled for Gatekeeper); CLI at
`/opt/homebrew/bin/openscad`, version 2026.10.11. From `cad/`:

```sh
# fast compile gate (no CGAL, seconds) — use this after any parameter edit
openscad -o /tmp/check.csg mag_baseplate_housing.scad
openscad -o /tmp/check.csg tpu_liner.scad
openscad -o /tmp/check.csg render.scad

# meshes (print orientation; --export-format=binstl gives binary STL)
mkdir -p exports
openscad --export-format=binstl -o exports/mag_baseplate_housing.stl mag_baseplate_housing.scad
openscad -o exports/mag_baseplate_housing.3mf mag_baseplate_housing.scad
openscad --export-format=binstl -o exports/tpu_liner.stl tpu_liner.scad
openscad -o exports/tpu_liner.3mf tpu_liner.scad

# preview renders
openscad -o exports/preview_housing.png  --imgsize=800,600 --autocenter --viewall mag_baseplate_housing.scad
openscad -o exports/preview_liner.png    --imgsize=800,600 --autocenter --viewall tpu_liner.scad
openscad -o exports/preview_assembly.png --imgsize=800,600 --autocenter --viewall render.scad
```

The committed `exports/` files were produced with exactly these commands.
Every render completes with `Status: NoError` (manifold geometry), the
`-o *.csg` compile gates exit 0, and a scripted bounding-box check confirms
the parts come out in print orientation with the expected extents.

## Assembly

1. **Slide the housing onto the magazine body** (front to rear, channel
   engaged, rear wall of the channel is the stop). With the spring insert
   seated, the plate cannot slide off: the insert fills the retention pocket
   and its outline bears against the magazine body's inner walls — this is
   the positive secondary lock.
2. **Spring insert**: it sits in the pocket under spring load; its button
   passes through the hole in the plate. To remove the housing, push the
   button **up** through the hole from below (a pin through the Ø6 hole
   reaches it), which lifts the insert clear of the snap rails, then slide
   the plate off forward — same procedure as the OEM plate.
3. **Board**: drop the PCB component-face-down into the liner's pocket and
   press it toward the datum shoulders — the TPU snubs preload it onto them
   (snubbed fit, no adhesive, board stays replaceable).
4. **Battery**: foam into the bottom of the battery pocket, cell on top,
   wires up through the Ø4 slot in the partition, plug into the board's JST.
   Leave a small service loop; the foam preloads the cell so wires are not
   the only thing holding it (strain relief).
5. **Close the housing**: push the liner up into the cavity until the two
   bumps click into the wall dimples and the **witness groove** at the seam
   is flush and continuous. The board's solder face is against the plate's
   bottom face (hard stop) — that contact is the Z datum.
6. **Service access**: with the magazine out of the pistol, USB-C is reachable
   through the rear window for programming/charging, and the status LED is
   visible through the adjacent window.

## Inspection (every print, before use)

- **Witness groove**: the groove across the liner/enclosure seam must be
  flush and continuous. A step means the liner has crept — re-seat it and
  find out why before shooting.
- **Spring-insert retention**: with the housing installed, push the insert
  and confirm the plate does not slide; on an empty magazine, confirm the
  insert cannot fall out with the plate removed only by lifting the button.
- **Cracks/creep**: inspect the floor-plate lips, the plate-to-enclosure
  joint, and the snap rails under light. Nylon/PC parts that have taken a
  hard drop get retired.
- **Fit re-check** after any `MEASUREMENTS` change: slide-on force, seat and
  drop-free with the catch, feeding identical to the OEM plate (spec
  scenarios; formal verification is tasks 1.5 / 3.x).

## Safety

This is a **magazine accessory for data collection, not a fire-control
part** — it interacts with the magazine only and never with the pistol's
mechanisms; with the magazine removed the pistol is factory configuration.
It is printed hardware that lives next to a firearm: **inspect every print**
before use (see above), follow the acceptance criteria in `openspec/` before
any live-fire step, verify local law, and read
[DISCLAIMER.md](../DISCLAIMER.md) — all users carry their own liability for
firearm-adjacent work. Do not use a housing that shows cracks, creep, or a
disengaged witness groove.

## Known gaps / deviations

- **Measurements**: all fit-critical numbers are ASSUMED pending tasks
  1.1–1.3. Prints made before then are geometry-validation prints only.
- **STEP**: OpenSCAD cannot export STEP. Native CAD (.scad) + STL + 3MF are
  shipped; a STEP can be derived from the mesh (FreeCAD or a mesh-to-CAD
  converter) if a downstream tool requires it.
- **Bambu Studio profile**: the spec asks for a 3MF with a Bambu profile.
  Shipping a profile before the measurements exist would bake in assumed
  fits; the print settings above are the profile content, to be packaged as
  a Bambu Studio project in task 1.5 alongside the fit iteration.
- **Add-on form factor**: documented above, not modeled (see "two form
  factors").
- **Retention force**: snap-bump/dimple and snub interference are ASSUMED
  and must be validated in the drop test (task 1.5); they are parameters, so
  tuning is a one-line change and a reprint.
