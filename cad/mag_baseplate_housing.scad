// ============================================================================
// mag_baseplate_housing.scad — integrated magazine base plate housing for the
// recoil tracker: an OEM-style Glock base plate that carries a Nano 33 BLE
// Sense Rev2 and a small LiPo. Open hardware, see cad/README.md.
//
// MODEL FRAME (also the assembly frame):
//   origin : centre of the magazine body's bottom face; z = 0 at that face
//   +Z     : magazine insertion axis, toward the chamber
//   +Y     : magazine front (muzzle direction)
//   +X     : lateral (normal of the magazine's broad faces)
// The firmware bore frame (design.md: X toward muzzle, Y lateral, Z up) is
// this frame rotated by insertion_axis_deg about X — see cad/README.md
// "Sensor frame" for the exact transform.
//
// EXPORT (from this directory):
//   openscad -o exports/mag_baseplate_housing.stl mag_baseplate_housing.scad
//   openscad -o exports/mag_baseplate_housing.3mf mag_baseplate_housing.scad
// Standalone renders use print orientation (-X face on the bed); render.scad
// draws the parts in assembled coordinates.
// ============================================================================

$fn = 64;

// ===========================================================================
// MEASUREMENTS — every dimension a caliper must verify.
// ---------------------------------------------------------------------------
// NO physical magazine has been measured yet (openspec tasks 1.1-1.3 are
// still open). Every default here is an ASSUMED public-knowledge value,
// marked [ASSUMED ...] with a // TODO(measure): note. Nothing in this block
// is a measured number. Values under DERIVED are computed and never need
// measuring. Verify each row against the caliper checklist in cad/README.md
// before trusting a fit-critical print.
// ===========================================================================

// --- magazine body cross-section (at the floor-plate end) -------------------
mag_body_w         = 25.4;  // TODO(measure): outer width, broad face to broad face [ASSUMED 25.4 mm (~1.00 in)]
mag_body_d         = 27.9;  // TODO(measure): outer depth, front to back [ASSUMED 27.9 mm (~1.10 in)]
mag_body_wall_t    = 2.0;   // TODO(measure): body wall thickness at the floor-plate end [ASSUMED 2.0 mm]
mag_body_corner_r  = 3.0;   // TODO(measure): outer corner radius of the body cross-section [ASSUMED 3.0 mm]
catch_notch_h      = 18.0;  // TODO(measure): mag-catch notch height above the body bottom face [ASSUMED 18 mm] — assert-only: housing must stay below it
insertion_axis_deg = 22;    // magazine insertion axis from vertical [ASSUMED 22 deg per design.md until task 1.1]

// --- OEM floor-plate slide channel -----------------------------------------
// Assumed channel: runs along +/-Y in the left/right body walls, continues
// around the front corners and across the front wall, closed at the rear
// (the rear wall is the installation stop). Slide the OEM plate off and
// photograph the channel before trusting this.
fp_slide_axis       = "y";  // TODO(measure): record the OEM plate's slide axis [ASSUMED "y" = fore/aft; only "y" is modelled]
fp_groove_h         = 4.5;  // TODO(measure): channel height above the body bottom face [ASSUMED 4.5 mm]
fp_groove_d         = 1.5;  // TODO(measure): channel depth inward from the body inner face [ASSUMED 1.5 mm]
fp_groove_rear_wall = 2.0;  // TODO(measure): channel rear end inset from the body rear edge [ASSUMED 2.0 mm]
fp_lip_fit          = 0.25; // TODO(measure): sliding clearance, lip to channel [ASSUMED 0.25 mm]
fp_body_fit         = 0.15; // TODO(measure): plate outline clearance to the body outline [ASSUMED 0.15 mm]
fp_retainer_hole_d  = 6.0;  // TODO(measure): OEM retainer-button hole diameter through the plate [ASSUMED 6.0 mm]
assert(fp_slide_axis == "y", "only the fore/aft (y) slide channel is modelled");

// --- magazine spring insert (OEM retainer plate) ---------------------------
insert_body_clear = 0.2;    // TODO(measure): insert outline clearance inside the magazine body [ASSUMED 0.2 mm]
insert_fit        = 0.4;    // TODO(measure): insert outline clearance in our retention pocket [ASSUMED 0.4 mm]
insert_t          = 2.0;    // TODO(measure): insert thickness [ASSUMED 2.0 mm]
insert_button_protr = 2.5;  // TODO(measure): retainer-button protrusion below the insert's bottom face [ASSUMED 2.5 mm] — must stay inside plate_t
insert_lip_o      = 0.3;    // snap-rail overhang into the pocket; 0.1 mm engages the insert edge [ASSUMED 0.3 mm] — first-fit tuning knob
insert_lip_h      = 0.5;    // snap-rail height below the plate top face [design 0.5 mm]
insert_lip_chamfer = 0.2;   // lead-in recess at the rail top [design 0.2 mm]

// --- magwell / grip envelope ----------------------------------------------
magwell_clear  = 0.8;  // TODO(measure): magwell opening beyond the body cross-section [ASSUMED 0.8 mm]
grip_bottom_w  = 30.0; // TODO(measure): grip outer footprint at the magwell plane [ASSUMED 30 mm]
grip_bottom_d  = 31.0; // TODO(measure): grip front-to-back footprint at the magwell plane [ASSUMED 31 mm]
grip_gap       = 2.0;  // TODO(measure): magazine body bottom face above the grip magwell plane when seated [ASSUMED 2.0 mm]

// --- electronics -----------------------------------------------------------
board_l            = 45.0; // TODO(measure): Nano 33 BLE Sense Rev2 PCB length [known ~45 mm, verify against your board]
board_w            = 18.5; // TODO(measure): PCB width [known ~18.5 mm, verify against your board]
board_t            = 1.6;  // TODO(measure): PCB thickness [ASSUMED 1.6 mm]
board_component_h  = 5.0;  // TODO(measure): tallest component (shield can) above the PCB [ASSUMED 5.0 mm]
usb_conn_h         = 3.2;  // TODO(measure): USB-C receptacle height [ASSUMED 3.2 mm]
usb_conn_protr     = 0.5;  // TODO(measure): receptacle protrusion past the PCB rear edge [ASSUMED 0.5 mm]
usb_window_w       = 9.6;  // TODO(measure): USB-C opening width [ASSUMED 9.6 mm = receptacle 8.94 + clearance]
usb_window_h       = 3.6;  // TODO(measure): USB-C opening height [ASSUMED 3.6 mm]
led_window_d       = 4.0;  // TODO(measure): status LED window diameter [ASSUMED 4.0 mm]
led_x_off          = 7.5;  // TODO(measure): LED offset from the board centreline, rear wall [ASSUMED 7.5 mm]
battery_l          = 40.0; // TODO(measure): small LiPo length [ASSUMED 40 mm]
battery_w          = 20.0; // TODO(measure): small LiPo width [ASSUMED 20 mm]
battery_t          = 6.0;  // TODO(measure): small LiPo thickness [ASSUMED 6.0 mm]
battery_pocket_clear = 0.3;// TODO(measure): LiPo clearance in its pocket [ASSUMED 0.3 mm]
foam_t             = 1.0;  // TODO(measure): battery foam thickness, top and bottom [ASSUMED 1.0 mm]
wire_slot_w        = 4.0;  // TODO(measure): battery-wire slot through the liner partition [ASSUMED 4 mm] (JST position unknown)
wire_slot_x        = 6.0;  // TODO(measure): wire slot centre, lateral [ASSUMED 6 mm]
wire_slot_y        = -10.0;// TODO(measure): wire slot slot centre, fore/aft [ASSUMED -10 mm]

// --- fits and structure ----------------------------------------------------
tpu_fit           = 0.15; // TODO(measure): liner-to-cavity clearance [ASSUMED 0.15 mm]
board_slot_clear  = 0.3;  // TODO(measure): board clearance in the liner opening [ASSUMED 0.3 mm]
board_end_clear   = 1.5;  // TODO(measure): board clearance per end of the cavity [ASSUMED 1.5 mm]
tpu_snub_r        = 0.8;  // board-snub sphere radius on the liner rim [ASSUMED 0.8 mm]
tpu_snub_embed    = 0.2;  // board-snub sphere centre behind the rim inner face -> 0.6 mm protrusion; keeps the sphere inside the 1.05 mm end wall [ASSUMED 0.2 mm]
tpu_ret_protr     = 0.15; // liner retention-bump protrusion past the liner outer face [ASSUMED 0.15 mm]
tpu_ret_dimple_r  = 2.25; // matching dimple sphere radius in the cavity wall [ASSUMED 2.25 mm]
tpu_ret_dimple_depth = 0.4; // dimple depth into the cavity wall [ASSUMED 0.4 mm]

// --- design constants (chosen, not measured) -------------------------------
comp_clear        = 0.4;  // components-to-cavity-floor clearance
tpu_wall          = 0.9;  // minimum TPU wall of the liner
wall_t            = 3.0;  // rigid housing wall thickness — spec floor (>= 3 mm)
plate_t           = 4.0;  // floor-plate slab thickness (carries the insert pocket)
flange_t          = 1.5;  // ceiling flange thickness outside the plate footprint
partition_t       = 1.5;  // liner partition thickness (between components and battery)
liner_floor_t     = 1.5;  // liner bottom floor thickness
pocket_depth      = 0.8;  // insert retention pocket depth; the insert stands proud into the body
shoulder_side_clear = 0.15; // nominal board side clearance at the datum shoulder
witness_ring_w    = 1.2;  // witness-mark groove width across the liner/enclosure seam
witness_depth     = 0.6;  // witness-mark groove depth
ret_bump_y        = 10.0; // retention-bump station along Y (two bumps on +X resist pull-out)
enclosure_r       = 3.0;  // enclosure corner radius (print-friendly)
cavity_r          = 2.0;  // cavity corner radius

// ===========================================================================
// DERIVED — computed from the block above; never measure these.
// ===========================================================================
body_inner_w = mag_body_w - 2 * mag_body_wall_t;
body_inner_d = mag_body_d - 2 * mag_body_wall_t;

magwell_open_w = mag_body_w + magwell_clear;
magwell_open_d = mag_body_d + magwell_clear;

plate_w = mag_body_w - fp_body_fit;
plate_d = mag_body_d - fp_body_fit;
plate_r = mag_body_corner_r;

// Slide lip: fills the side sections of the channel, wraps the front corners,
// cut off at the rear (installation stop = channel rear wall).
lip_h = fp_groove_h - fp_lip_fit;

// Insert retention pocket and snap rails.
insert_w = body_inner_w - insert_body_clear;
insert_d = body_inner_d - insert_body_clear;
pocket_w = insert_w + insert_fit;
pocket_d = insert_d + insert_fit;

// Board stack: solder face UP against the plate bottom = Z datum / hard stop.
solder_z     = -plate_t;              // plate bottom face
comp_face_z  = solder_z - board_t;    // component face, points down
conn_z       = comp_face_z - usb_conn_h / 2;
comp_floor_z = comp_face_z - board_component_h - comp_clear;

// Battery stack below the liner partition.
partition_top_z    = comp_floor_z;
battery_top_z      = partition_top_z - partition_t - foam_t;
battery_bottom_z   = battery_top_z - battery_t;
liner_floor_top_z  = battery_bottom_z - foam_t;
liner_bottom_z     = liner_floor_top_z - liner_floor_t;
enclosure_bottom_z = liner_bottom_z;

// Cavity / enclosure footprint: battery sets the width, board sets the length.
cavity_l         = board_l + 2 * board_end_clear;
battery_pocket_w = battery_w + 2 * battery_pocket_clear;
battery_pocket_l = battery_l + 2 * battery_pocket_clear;
liner_outer_w    = battery_pocket_w + 2 * tpu_wall;
liner_outer_l    = cavity_l - 2 * tpu_fit;
cavity_w         = liner_outer_w + 2 * tpu_fit;
enclosure_w      = cavity_w + 2 * wall_t;
enclosure_l      = cavity_l + 2 * wall_t;
liner_outer_r    = max(0.5, cavity_r - tpu_fit);

// The ceiling flange must stay below the grip magwell plane: the plate is
// the only part allowed up into the magwell opening.
ceiling_top_z = -plate_t + flange_t;

// Board datum shoulders hanging from the ceiling (bore-aligned X/Y).
shoulder_face_x   = board_w / 2 + shoulder_side_clear;
shoulder_face_y   = board_l / 2 + shoulder_side_clear;
shoulder_bottom_z = comp_face_z + 0.3; // 0.3 mm above the liner rim nominal top
board_cx          = shoulder_face_x - board_w / 2; // board centre after snubs preload it
rim_top_z         = comp_face_z;
board_open_w      = board_w + 2 * board_slot_clear;
board_open_l      = board_l + 2 * board_slot_clear;

// Retention-bump station on the cavity wall: mid-height of the liner's
// component-pocket zone, where the liner wall can flex inward when the bump
// rides the face and snaps into the dimple.
snub_z = (comp_floor_z + rim_top_z) / 2;

// Witness-mark ring sits on the seam between enclosure wall and liner wall.
witness_outer_w = liner_outer_w + witness_ring_w;
witness_outer_l = liner_outer_l + witness_ring_w;

// ---------------------------------------------------------------------------
// Sanity gates — fail loudly if a parameter edit breaks the spec.
// ---------------------------------------------------------------------------
assert(wall_t >= 3, "spec: rigid housing walls must be >= 3 mm");
assert(plate_t - flange_t >= grip_gap + 0.4,
       "plate must be thick enough that the ceiling flange stays below the grip magwell plane");
assert(plate_w <= magwell_open_w && plate_d <= magwell_open_d,
       "floor plate must pass through the magwell opening during insertion");
assert(lip_h < catch_notch_h, "floor-plate lips must stay below the mag catch notch");
assert(pocket_depth + insert_button_protr < plate_t,
       "retainer button must stay enclosed in the plate (would foul the board cavity)");
echo(str("PRINT: walls >= ", wall_t, " mm | orientation: -X face on the bed (insertion axis horizontal) | ",
         "PAHT-CF/PA6-CF or PC-CF, hardened nozzle, 40% infill | TPU liner 95A | see cad/README.md"));

// ===========================================================================
// Geometry
// ===========================================================================

// Rounded-rectangle profile, w x d, corner radius r, centred.
module rect2d(w, d, r) {
    offset(r = r) square([w - 2 * r, d - 2 * r], center = true);
}

// Magazine body outline at a given inward inset (0 = outer surface).
module body_outline(inset) {
    rect2d(mag_body_w - 2 * inset,
           mag_body_d - 2 * inset,
           max(0.5, mag_body_corner_r - inset));
}

// The OEM floor-plate channel profile: a ring between the body inner face and
// the channel floor, opened at the rear (rear wall = installation stop).
module channel_profile() {
    difference() {
        body_outline(mag_body_wall_t - fp_groove_d); // channel floor
        body_outline(mag_body_wall_t);               // body inner face
        translate([-mag_body_w, -mag_body_d])
            square([2 * mag_body_w, mag_body_d / 2 + fp_groove_rear_wall]);
    }
}

// ---------------------------------------------------------------------------
// Floor plate slab + slide lips
// ---------------------------------------------------------------------------
module plate_solid() {
    translate([0, 0, -plate_t])
        linear_extrude(height = plate_t)
            rect2d(plate_w, plate_d, plate_r);
}

// Slide lips: channel ring, kept from the rear stop to the plate front face,
// shrunk by the sliding fit, extruded up from the plate top face.
module floorplate_lips() {
    linear_extrude(height = lip_h)
        intersection() {
            offset(r = -fp_lip_fit) channel_profile();
            translate([-mag_body_w, -plate_d / 2])
                square([2 * mag_body_w, plate_d]);
        }
}

// ---------------------------------------------------------------------------
// Electronics enclosure: walls + full-coverage ceiling flange. The plate
// (mag-body footprint) covers the middle; the flange covers the cavity ends
// and must stay below the grip magwell plane (asserted above).
// ---------------------------------------------------------------------------
module enclosure_shell() {
    difference() {
        translate([0, 0, enclosure_bottom_z])
            linear_extrude(height = ceiling_top_z - enclosure_bottom_z)
                rect2d(enclosure_w, enclosure_l, enclosure_r);
        translate([0, 0, enclosure_bottom_z - 1])
            linear_extrude(height = -plate_t - (enclosure_bottom_z - 1))
                rect2d(cavity_w, cavity_l, cavity_r);
    }
}

// Datum shoulders: rigid ledges the board edges are pushed against by the
// TPU snubs. Top faces merge into the ceiling (Z datum = plate bottom).
module datum_shoulders() {
    // +X shoulder (lateral datum)
    translate([shoulder_face_x, -10, shoulder_bottom_z])
        cube([cavity_w / 2 - shoulder_face_x + 0.5, 20, -plate_t - shoulder_bottom_z + 0.2]);
    // +Y shoulder (fore/aft datum)
    translate([-8, shoulder_face_y, shoulder_bottom_z])
        cube([16, cavity_l / 2 - shoulder_face_y + 0.5, -plate_t - shoulder_bottom_z + 0.2]);
}

// ---------------------------------------------------------------------------
// Spring-insert retention: pocket + four snap rails + button hole
// ---------------------------------------------------------------------------
module insert_pocket_cut() {
    translate([0, 0, -pocket_depth - 0.1])
        linear_extrude(height = pocket_depth + 0.2)
            rect2d(pocket_w, pocket_d, 1.5);
}

module button_hole_cut() {
    translate([0, 0, -plate_t - 1])
        cylinder(d = fp_retainer_hole_d, h = plate_t + 2);
}

// One snap rail on the +X pocket wall, extruded along Y (length len).
// The rail hangs from the plate top face into the pocket mouth; a descending
// insert edge rides the sloped top face, snaps under the rail, and is then
// blocked from rising more than insert_lip_h - ... until the retainer button
// lifts it clear. Back face overlaps the plate wall for a solid union.
module snap_rail(len) {
    xw = pocket_w / 2;
    top_protr = insert_lip_o - insert_lip_chamfer;
    hull() {
        // lead-in slope: shallow at the top, full overhang at the bottom
        translate([xw - top_protr, -len / 2, -0.05])
            cube([top_protr + 0.3, len, 0.05]);
        translate([xw - insert_lip_o, -len / 2, -insert_lip_h])
            cube([insert_lip_o + 0.3, len, 0.45]);
    }
}

module insert_snap_rails() {
    rail_len = 8;
    for (s = [1, -1]) {
        scale([s, 1, 1]) snap_rail(rail_len);                  // +/-X pocket walls
        rotate([0, 0, 90]) scale([s, 1, 1]) snap_rail(rail_len); // +/-Y pocket walls
    }
}

// ---------------------------------------------------------------------------
// Openings
// ---------------------------------------------------------------------------
module usb_window_cut() {
    // Through the rear wall, centred on the board's USB-C receptacle.
    translate([board_cx - usb_window_w / 2, -enclosure_l / 2 - 1, conn_z - usb_window_h / 2])
        cube([usb_window_w, wall_t + 2, usb_window_h]);
}

module led_window_cut() {
    // Status LED window through the rear wall, beside the USB opening.
    translate([board_cx + led_x_off, -enclosure_l / 2 - 1, conn_z])
        rotate([-90, 0, 0])
            cylinder(d = led_window_d, h = wall_t + 2);
}

// ---------------------------------------------------------------------------
// Snub recesses + witness mark
// ---------------------------------------------------------------------------
// Retention dimples in the +X cavity wall only: in print orientation that
// wall faces up, so the dimple prints as an open dish (no trapped void, no
// bed-side bump). Centre sits in the cavity so the sphere cuts a cap of
// tpu_ret_dimple_depth into the face.
module ret_dimple_cuts() {
    cx = cavity_w / 2 - (tpu_ret_dimple_r - tpu_ret_dimple_depth);
    for (y = [ret_bump_y, -ret_bump_y])
        translate([cx, y, snub_z])
            sphere(r = tpu_ret_dimple_r);
}

module witness_ring_solid() {
    translate([0, 0, enclosure_bottom_z])
        linear_extrude(height = witness_depth)
            difference() {
                rect2d(witness_outer_w, witness_outer_l, liner_outer_r + witness_ring_w / 2);
                rect2d(liner_outer_w - witness_ring_w, liner_outer_l - witness_ring_w,
                       max(0.4, liner_outer_r - witness_ring_w / 2));
            }
}

// ---------------------------------------------------------------------------
// Complete housing (assembled coordinates)
// ---------------------------------------------------------------------------
module housing() {
    difference() {
        union() {
            plate_solid();
            enclosure_shell();
            floorplate_lips();
            datum_shoulders();
        }
        union() {
            insert_pocket_cut();
            button_hole_cut();
            usb_window_cut();
            led_window_cut();
            ret_dimple_cuts();
            witness_ring_solid();
        }
    }
    insert_snap_rails();
}

// Print orientation: -X face on the bed, insertion axis horizontal in the
// build plane (layer lines parallel to recoil/drop loads through the
// plate-to-enclosure joint). Then drop to z = 0.
module housing_print() {
    translate([0, 0, enclosure_w / 2])
        rotate([0, -90, 0])
            housing();
}

// Standalone render = print export. render.scad sets `part` and assembles.
if (is_undef(part))
    housing_print();
