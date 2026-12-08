// JetBot Mini (Yahboom) rigid stereo camera mount for two IMX219-77 boards.
// Replaces the two green pitch brackets with ONE printed part, so the two
// cameras can no longer move relative to each other.
//
// Fixing to the robot (4 points, none of them a lone pivot):
//   * the two side studs of the black U-channel (existing knurled nuts)
//   * the two screws in the bottom of the black U-channel (same holes,
//     screws ~4 mm longer because the printed base plate sits on top)
// Each camera: 4x M2 screws + a close-fitting frame around the PCB.
//
// Units mm. X = robot right(+)/left(-), Y = forward, Z = up.
// Origin: centre of the black channel, on its inner bottom face, at the
// front edge of its side flanges.
// Print as exported: base down, PETG/ASA (PLA softens in a warm car),
// 0.2 mm layers, 4 walls, 40 % infill, no supports.

/* [Export] */
part = "mount";          // [mount, saddle_test, camera_test]

/* [Stereo geometry] */
baseline     = 107.16;   // lens-to-lens (current calibration)
pitch_down   = 2.0;      // cameras look down by this much (deg)
lens_z       = 24.0;     // MEASURE (A): lens centre above channel inner bottom
cam_ahead    = 3.0;      // gap between flange front edge and the back of the camera wall

/* [Camera board: Yahboom/Waveshare IMX219-77, 25 x 24 mm] */
cam_w        = 25.0;
cam_h        = 24.0;
hole_dx      = 21.0;     // MEASURE (F): across
hole_dz      = 12.5;     // MEASURE (F): vertical
hole_u1      = 2.0;      // first hole row, from the board edge AWAY from the connector
lens_u       = 9.5;      // MEASURE (G): lens centre, from that same edge
cam_screw_d  = 1.8;      // M2 self-tapping into plastic
standoff_h   = 2.0;      // gap behind PCB for back-side parts
lip_h        = 2.0;
lip_w        = 1.6;
fit_clear    = 0.25;
connector_up = true;     // FPC connector on the top edge, as on the robot now

/* [Black U-channel on the chassis] */
ch_inner_w   = 27.0;     // MEASURE (B): between the inner faces of the two side flanges
flange_t     = 2.0;      // MEASURE: flange sheet thickness
ch_len       = 14.0;     // MEASURE (C): flange length front-to-back
stud_z       = 11.0;     // MEASURE (D): stud centre above inner bottom
stud_y       = -6.0;     // MEASURE (D): stud centre behind the flange front edge
stud_d       = 3.4;      // M3 stud clearance (4.4 if M4)
screw_dx     = 14.0;     // MEASURE (E): spacing of the two bottom screws (left-right)
screw_y      = -7.0;     // MEASURE (E): their distance behind the flange front edge
screw_d      = 3.4;
screw_head_d = 6.2;

/* [Structure] */
wall_t   = 4.0;
base_t   = 3.0;
cheek_t  = 4.0;
rib      = 6.0;
$fn = 48;
eps = 0.01;

sgn = connector_up ? 1 : -1;
// board bottom edge z, measured on the camera wall
board_lo  = connector_up ? lens_z - lens_u : lens_z - (cam_h - lens_u);
board_cz  = board_lo + cam_h/2;
function hole_z(i) = connector_up ? board_lo + hole_u1 + i*hole_dz
                                  : board_lo + cam_h - hole_u1 - i*hole_dz;
wall_w   = baseline + cam_w + 2*(lip_w + fit_clear) + 4;
wall_top = board_lo + cam_h + 1.0;
wall_bot = min(0, board_lo - lip_w - 2);
cheek_x  = ch_inner_w/2 + flange_t + 0.3;   // inner face of each cheek
y_wall   = cam_ahead;                        // back face of the camera wall

// ---------- camera wall (built upright, then tilted) ----------
module cam_add() {
    for (i=[0,1], sx=[-1,1]) translate([sx*hole_dx/2, wall_t, hole_z(i)])
        rotate([-90,0,0]) cylinder(d=4.0, h=standoff_h);
    iw = cam_w + 2*fit_clear; ih = cam_h + 2*fit_clear;
    translate([0, wall_t, board_cz]) difference() {
        translate([-iw/2-lip_w, 0, -ih/2-lip_w]) cube([iw+2*lip_w, standoff_h+lip_h, ih+2*lip_w]);
        translate([-iw/2, -eps, -ih/2]) cube([iw, standoff_h+lip_h+1, ih]);
        // open on the connector side so the FPC can leave
        translate([-(iw-4)/2, -eps, sgn > 0 ? ih/2-eps : -ih/2-lip_w-eps])
            cube([iw-4, standoff_h+lip_h+1, lip_w+3*eps]);
    }
}
module cam_cut() {
    for (i=[0,1], sx=[-1,1]) translate([sx*hole_dx/2, -1, hole_z(i)])
        rotate([-90,0,0]) cylinder(d=cam_screw_d, h=wall_t+standoff_h+2);
    // relief behind the sensor/connector area
    translate([0, wall_t/2+standoff_h, board_cz]) cube([hole_dx-5.5, wall_t+0.6, cam_h-8], center=true);
}
module wall() {
    difference() {
        union() {
            translate([-wall_w/2, 0, wall_bot]) cube([wall_w, wall_t, wall_top-wall_bot]);
            // 45 deg stiffening rib along the top back edge (prints without support)
            translate([-wall_w/2, 0, wall_top]) rotate([0,90,0])
                linear_extrude(wall_w) polygon([[0,0],[rib,0],[0,-rib]]);
            for (sx=[-1,1]) translate([sx*baseline/2,0,0]) cam_add();
        }
        for (sx=[-1,1]) translate([sx*baseline/2,0,0]) cam_cut();
    }
}

// ---------- saddle that grips the black channel ----------
module saddle() {
    difference() {
        union() {
            // base plate on the channel floor
            translate([-ch_inner_w/2+0.3, ch_len*-1-1, 0]) cube([ch_inner_w-0.6, ch_len+1+y_wall+wall_t/2, base_t]);
            // cheeks outside each flange
            for (sx=[-1,1]) translate([sx > 0 ? cheek_x : -cheek_x-cheek_t, -ch_len-2, 0.5])
                cube([cheek_t, ch_len+2+y_wall+wall_t/2, stud_z+7-0.5]);
            // bridge over the flange tops, joining cheeks, base and wall
            translate([-cheek_x-cheek_t, -4, stud_z+7-4]) cube([2*(cheek_x+cheek_t), 4+y_wall+wall_t/2, 4]);
            // inner blocks joining base plate to bridge
            for (sx=[-1,1]) translate([sx > 0 ? ch_inner_w/2-0.3-3 : -ch_inner_w/2+0.3, -4, 0])
                cube([3, 4+y_wall+wall_t/2, stud_z+7]);
        }
        // stud slots, open to the back so the part slides on
        for (sx=[-1,1]) translate([sx*(cheek_x+cheek_t/2), 0, stud_z]) {
            translate([0, stud_y, 0]) rotate([0,90,0]) cylinder(d=stud_d, h=cheek_t+2, center=true);
            translate([-(cheek_t+2)/2, -ch_len-10, -stud_d/2]) cube([cheek_t+2, ch_len+10+stud_y, stud_d]);
        }
        // the bridge must clear the flanges themselves
        translate([-ch_inner_w/2-flange_t-0.3, -ch_len-5, -1]) difference() {
            cube([ch_inner_w+2*flange_t+0.6, ch_len+5, stud_z+3+1]);
            translate([flange_t+0.3, -1, -1]) cube([ch_inner_w, ch_len+7, stud_z+6]);
        }
        // bottom screws: through holes + head counterbore from the top
        for (sx=[-1,1]) translate([sx*screw_dx/2, screw_y, -1]) {
            cylinder(d=screw_d, h=base_t+2);
            translate([0,0,1+base_t-1.2]) cylinder(d=screw_head_d, h=stud_z+10);
        }
    }
}

module mount() {
    difference() {
        union() {
            translate([0, y_wall, 0]) rotate([-pitch_down,0,0]) wall();
            saddle();
            // gussets wall <-> saddle
            for (sx=[-1,1]) translate([sx > 0 ? cheek_x+cheek_t : -cheek_x-cheek_t-3, 0, 0])
                hull() {
                    translate([0, y_wall, wall_bot]) cube([3, wall_t/2, stud_z+7-wall_bot]);
                    translate([0, -4, max(wall_bot,0.5)]) cube([3, eps, 1]);
                }
        }
        translate([-300,-300,-100]) cube([600,600,100 + wall_bot]); // flat bottom
    }
}

module camera_test() {          // one camera pocket only, ~15 min print, front face up
    cut_y = y_wall + 1.5;
    translate([0, 0, -cut_y]) rotate([90,0,0]) intersection() {
        mount();
        translate([baseline/2-18, cut_y, board_lo-4]) cube([36, 30, cam_h+10]);
    }
}

if (part == "mount") mount();
else if (part == "saddle_test") intersection() { mount(); translate([-40,-40,-1]) cube([80, 40+y_wall+wall_t+8, stud_z+9]); }
else camera_test();

