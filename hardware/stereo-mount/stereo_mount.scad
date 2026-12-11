// JetBot Mini (Yahboom) one-piece stereo camera mount, v2
// Fixed ONLY by the two existing screws in the floor of the black U-channel
// (spacing 15 mm). Green brackets and knurled nuts are removed.
//
// Coordinates (mm): origin = midpoint between the two channel-floor screws,
// on the top surface of the channel floor. X = robot right, Y = forward, Z = up.
//
// Camera geometry (round numbers, by design):
//   left  camera hole-pattern centre = (-50, 15, 30)
//   right camera hole-pattern centre = (+50, 15, 30)
//   baseline 100.0 mm, boards vertical (perpendicular to the floor), looking
//   straight ahead (pitch 0, yaw 0). PCB front face at y = 15.
//   The lens sits at the hole-pattern centre in X; in Z it is offset by the
//   board's own lens position (same for both cameras). Exact values come from
//   the checkerboard calibration afterwards.
//
// Print: upright as exported (base on the bed), PETG, 0.2 mm, 4 walls,
// 40 % infill, supports ON (tree/auto) only under the camera wall's bottom edge.

/* [Export] */
part = "mount";            // [mount, camera_test]

/* [Camera placement] */
baseline   = 100.0;
cam_y      = 15.0;         // PCB front face (kept close to the body)
cam_z      = 30.0;         // hole-pattern centre above channel floor

/* [IMX219 board] */
cam_w      = 25.0;
hole_dx    = 21.0;
hole_dz    = 14.0;
pcb_t      = 1.0;
standoff_h = 1.5;
m2_d       = 1.8;          // M2 self-tapping into plastic
rail_clear = 0.3;
rail_w     = 2.0;

/* [Channel screws] */
screw_dx   = 15.0;
screw_d    = 3.4;          // M3 clearance
head_d     = 6.5;          // M3 pan/cross head (~5.5-6 mm) + clearance
under_head = 4.0;          // plastic under the screw head -> M3 screws 4 mm longer
block_w    = 23.0;         // must fit between the channel side walls
block_back = -8.0;
block_top  = 26.0;

/* [Structure] */
wall_t     = 3.5;          // thin plate; stiffness from top rib + bottom flange + gussets
wall_bot   = 12.0;
wall_top   = 48.0;
rib        = 6.0;
lighten    = true;
$fn = 48;
eps = 0.01;

wall_back = cam_y - pcb_t - standoff_h - wall_t;   // 12
wall_w    = baseline + cam_w + 2*(rail_clear + rail_w) + 4;

module camera_add(cx) {
    for (sx=[-1,1], sz=[-1,1])
        translate([cx+sx*hole_dx/2, wall_back+wall_t-eps, cam_z+sz*hole_dz/2])
            rotate([-90,0,0]) cylinder(d=4.5, h=standoff_h+eps);
    // side rails: stop the board from rotating, open top and bottom
    for (sx=[-1,1])
        translate([cx + sx*(cam_w/2+rail_clear) + (sx>0 ? 0 : -rail_w), wall_back+wall_t-eps, cam_z-15])
            cube([rail_w, standoff_h+pcb_t+0.8, 30]);
}
module camera_cut(cx) {
    for (sx=[-1,1], sz=[-1,1])
        translate([cx+sx*hole_dx/2, wall_back-1, cam_z+sz*hole_dz/2])
            rotate([-90,0,0]) cylinder(d=m2_d, h=wall_t+standoff_h+2);
}

module wall() {
    translate([-wall_w/2, wall_back, wall_bot]) cube([wall_w, wall_t, wall_top-wall_bot]);
    // 45 deg rib along the top back edge
    translate([-wall_w/2, wall_back, wall_top]) rotate([0,90,0])
        linear_extrude(wall_w) polygon([[0,0],[rib,0],[0,-rib]]);
    // flange along the bottom back edge
    translate([-wall_w/2, wall_back-rib, wall_bot]) cube([wall_w, rib+eps, 3]);
}

module block() {
    // part that sits on the channel floor, between the side walls
    translate([-block_w/2, block_back, 0]) cube([block_w, 6-block_back, block_top]);
    // forward arm to the camera wall (above the channel front)
    translate([-block_w/2, 6-eps, wall_bot]) cube([block_w, wall_back-6+wall_t/2, block_top-wall_bot]);
    // 45 deg chamfer under the arm
    translate([-block_w/2, 0, 0]) rotate([90,0,90]) linear_extrude(block_w)
        polygon([[6-eps,wall_bot-6],[6-eps,wall_bot+eps],[wall_back,wall_bot+eps]]);
    // gussets from the block to the wall back
    for (sx=[-1,1]) hull() {
        translate([sx*(block_w/2-2)-2, wall_back, wall_bot]) cube([4, 1, block_top+8-wall_bot]);
        translate([sx*(block_w/2+22)-2, wall_back, wall_bot]) cube([4, 1, 3]);
        translate([sx*(block_w/2-2)-2, wall_back-10, wall_bot]) cube([4, eps, block_top-wall_bot]);
    }
}

module mount() {
    difference() {
        union() {
            wall();
            block();
            for (s=[-1,1]) camera_add(s*baseline/2);
        }
        for (s=[-1,1]) camera_cut(s*baseline/2);
        // lightening windows between block and cameras; kept above the gussets
        // so the wall works as a frame: top rib + bottom flange + gussets
        if (lighten) for (s=[-1,1]) mirror([s<0 ? 1 : 0, 0, 0])
            translate([0, wall_back+wall_t+1, 0]) rotate([90,0,0])
                linear_extrude(wall_t+2)
                    polygon([[16, wall_top-8], [32, wall_top-8], [32, wall_bot+10], [16, wall_bot+24]]);
        for (sx=[-1,1]) translate([sx*screw_dx/2, 0, -1]) {
            cylinder(d=screw_d, h=under_head+2);
            translate([0,0,1+under_head]) cylinder(d=head_d, h=100);   // screwdriver access
        }
    }
}

module camera_test() {   // one camera pad, back face on the bed, ~15 min
    translate([0,0,-wall_back]) rotate([90,0,0]) intersection() {
        mount();
        translate([baseline/2-17, wall_back, cam_z-16]) cube([34, 12, 32]);
    }
}

if (part == "mount") mount(); else camera_test();
