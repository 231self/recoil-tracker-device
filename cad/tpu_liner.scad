// ============================================================================
// tpu_liner.scad — TPU 95A shock liner for the magazine base plate housing.
//
// The liner drops into the housing cavity from below and closes it. It:
//   * carries the battery in a pocket under a partition,
//   * carries the board in a component pocket, preloading the PCB edge-on
//     against the housing's rigid datum shoulders (snubbed fit),
//   * snaps into the housing via two bumps that engage dimples in the
//     cavity walls (ret_dimple_cuts() in mag_baseplate_housing.scad),
//   * continues the witness-mark ring on its bottom face so liner creep is
//     visible at the seam.
//
// Material: TPU, Shore 95A (shock-isolating per the housing spec). Rigid
// counterpart and all shared parameters come from mag_baseplate_housing.scad.
//
// EXPORT (from this directory):
//   openscad -o exports/tpu_liner.stl tpu_liner.scad
//   openscad -o exports/tpu_liner.3mf tpu_liner.scad
// Standalone renders use print orientation (-X face on the bed); render.scad
// draws the parts in assembled coordinates.
// ============================================================================

// Pull in the MEASUREMENTS block and shared modules. `part` makes the
// housing's standalone top-level call skip, so only the liner renders here.
part = "liner";
include <mag_baseplate_housing.scad>

// ---------------------------------------------------------------------------
// Board snubs: hemispherical TPU bumps on the rim inner faces that press the
// PCB laterally onto the rigid datum shoulders (this is the "snubbed fit").
// Two on the -X wall, two on the -Y wall (the shoulders are on +X and +Y).
// ---------------------------------------------------------------------------
module board_snub() {
    sphere(r = tpu_snub_r);
}

module board_snubs() {
    snub_x = -(board_open_w / 2 + tpu_snub_embed);
    snub_y = -(board_open_l / 2 + tpu_snub_embed);
    for (y = [14, -14])                 // -X wall
        translate([snub_x, y, rim_top_z]) board_snub();
    for (x = [6, -6])                   // -Y wall
        translate([x, snub_y, rim_top_z]) board_snub();
}

// ---------------------------------------------------------------------------
// Retention bumps: engage the dimples in the +X cavity wall. Protrusion past
// the liner's outer face is tpu_ret_protr (0.15 mm past the fit gap into the
// 0.4 mm dimple), so the bump rides up the wall face, compresses, and snaps
// into the dimple: the liner wall flexes inward into the component pocket.
// Both bumps live on the +X face; in print orientation that face is up, so
// nothing protrudes from the bed-side face.
// ---------------------------------------------------------------------------
module retention_bumps() {
    bump_x = liner_outer_w / 2 - (tpu_snub_r - tpu_ret_protr);
    for (y = [ret_bump_y, -ret_bump_y])
        translate([bump_x, y, snub_z])
            sphere(r = tpu_snub_r);
}

// ---------------------------------------------------------------------------
// Complete liner (assembled coordinates)
// ---------------------------------------------------------------------------
module tpu_liner() {
    difference() {
        union() {
            // outer shell
            translate([0, 0, liner_bottom_z])
                linear_extrude(height = rim_top_z - liner_bottom_z)
                    rect2d(liner_outer_w, liner_outer_l, liner_outer_r);
        }
        union() {
            // component pocket (board drops in from the rim side)
            translate([0, 0, comp_floor_z])
                linear_extrude(height = rim_top_z - comp_floor_z + 1)
                    rect2d(board_open_w, board_open_l, 1.5);
            // battery pocket under the partition
            translate([0, 0, liner_floor_top_z])
                linear_extrude(height = partition_top_z - partition_t - liner_floor_top_z)
                    rect2d(battery_pocket_w, battery_pocket_l, 1.5);
            // battery-wire slot through the partition
            translate([wire_slot_x, wire_slot_y, partition_top_z - partition_t - 1])
                cylinder(d = wire_slot_w, h = partition_t + 2);
            // witness-mark ring (shared solid, half of it lands on the liner)
            witness_ring_solid();
        }
    }
    board_snubs();
    retention_bumps();
}

// Print orientation: -X face on the bed (both pockets open sideways, so no
// pocket roof needs bridging). Then drop to z = 0.
module tpu_liner_print() {
    translate([0, 0, liner_outer_w / 2])
        rotate([0, -90, 0])
            tpu_liner();
}

// Standalone render = print export. render.scad sets `part` to "assembly".
if (part == "liner")
    tpu_liner_print();
