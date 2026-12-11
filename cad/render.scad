// ============================================================================
// render.scad — assembly view of the magazine base plate housing.
//
// Draws the printed parts in assembled coordinates (housing + TPU liner) plus
// % background ghosts of the non-printed parts they interface with: the
// magazine body bottom (floor-plate channel), the OEM spring insert, the
// Nano 33 board, and the LiPo. Ghosts are preview-only: they do not appear in
// STL/3MF exports of the other files.
//
// EXPORT (from this directory):
//   openscad -o exports/preview_assembly.png --imgsize=800,600 --autocenter --viewall render.scad
// ============================================================================

// Include the liner (which pulls in mag_baseplate_housing.scad with the
// MEASUREMENTS block and all modules). Setting `part` afterwards makes both
// files' standalone top-level calls skip, so only assembly() renders.
include <tpu_liner.scad>
part = "assembly";

// ---------------------------------------------------------------------------
// Preview-only ghosts
// ---------------------------------------------------------------------------

// OEM magazine body bottom: outer shell with the interior and the floor-plate
// channel cut away, so the slide lips can be seen engaging the channel.
module ghost_body() {
    difference() {
        translate([0, 0, -0.01])
            linear_extrude(height = 10)
                body_outline(0);
        translate([0, 0, -1])
            linear_extrude(height = 12)
                body_outline(mag_body_wall_t);
        translate([0, 0, -0.01])
            linear_extrude(height = fp_groove_h + 0.01)
                channel_profile();
    }
}

// OEM spring insert sitting in the retention pocket, button through the hole.
module ghost_insert() {
    translate([0, 0, -pocket_depth])
        linear_extrude(height = insert_t)
            rect2d(insert_w, insert_d, 1.5);
    translate([0, 0, -pocket_depth - insert_button_protr])
        cylinder(d = fp_retainer_hole_d - 1, h = insert_button_protr);
}

// Nano 33 BLE Sense Rev2: PCB, component block, USB-C receptacle.
module ghost_board() {
    bx0 = board_cx - board_w / 2;
    by0 = -board_l / 2 + (shoulder_face_y - board_l / 2);
    translate([bx0, by0, comp_face_z])
        cube([board_w, board_l, board_t]);
    translate([bx0 + 1.5, by0 + 2, comp_face_z - board_component_h])
        cube([board_w - 3, board_l - 4, board_component_h]);
    translate([board_cx - 4.47, by0 - usb_conn_protr, comp_face_z - usb_conn_h])
        cube([8.94, usb_conn_protr + 0.5, usb_conn_h]);
}

// Small LiPo in its pocket, foam implied by the clearances.
module ghost_battery() {
    translate([-battery_w / 2, -battery_l / 2, battery_bottom_z])
        cube([battery_w, battery_l, battery_t]);
}

// ---------------------------------------------------------------------------
// Assembly
// ---------------------------------------------------------------------------
module assembly() {
    housing();
    tpu_liner();
    color("steelblue", 0.55) %ghost_body();
    color("silver", 0.7)    %ghost_insert();
    color("forestgreen", 0.75) %ghost_board();
    color("orange", 0.8)    %ghost_battery();
}

assembly();
