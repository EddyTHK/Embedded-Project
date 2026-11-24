/** @file car_config.h
 *
 * @brief System-wide RTOS priorities, periods and tunable parameters.
 *
 * uT-Kernel task priorities: a LOWER number is a HIGHER priority, so
 * priority 1 is the HIGHEST.  The order below implements the approved RTOS Task
 * Table (Motion Very High > Line/Obstacle Monitor/Mission High > IMU/Obstacle
 * Handling Medium-High > Wi-Fi Low).  The kernel's own CYW43439 radio service
 * (lib/libwifi, CYW43_TASK_PRIORITY) is placed below every control task, just
 * above the Buddy 1 application task.
 *
 * Every number marked PROVISIONAL must be confirmed by measurement; it lives
 * here so it can be changed in one place.
 */
#ifndef CAR_CONFIG_H
#define CAR_CONFIG_H

#include "car_types.h"

/* ---------------- Task priorities (VERIFIED order, values provisional) -- */
#define CAR_PRI_MOTION           (10) /* Buddy 2 - Very High              */
#define CAR_PRI_LINE_BARCODE     (11) /* Buddy 3 - High                   */
#define CAR_PRI_OBSTACLE_MONITOR (12) /* Buddy 5 - High                   */
#define CAR_PRI_MISSION          (13) /* Integration - High, below motion */
#define CAR_PRI_IMU_TERRAIN      (14) /* Buddy 4 - Medium-High            */
#define CAR_PRI_OBSTACLE_HANDLE  (15) /* Buddy 5 - Medium-High            */
#define CAR_PRI_RADIO_SERVICE    (18) /* kernel CYW43 poll task           */
#define CAR_PRI_WIFI_TELEMETRY   (20) /* Buddy 1 - Low                    */

/* ---------------- Periods in ms (PROVISIONAL unless noted) -------------- */
#define CAR_PERIOD_MOTION_MS    (10U)   /* PID loop 100 Hz                 */
#define CAR_PERIOD_LINE_MS      (5U)    /* line position 200 Hz            */
#define CAR_PERIOD_IMU_MS       (20U)   /* 50 Hz - from the design review  */
#define CAR_PERIOD_US_MS        (60U)   /* HC-SR04 datasheet: >= 60 ms     */
#define CAR_PERIOD_TELEMETRY_MS (100U)  /* FR16 (VERIFIED requirement)     */
#define CAR_PERIOD_HEARTBEAT_MS (1000U) /* FR20 (VERIFIED requirement)     */

/* FR19 back-off sequence (VERIFIED requirement): 1 s, 2 s, 4 s, cap 8 s. */
#define CAR_BACKOFF_MIN_MS (1000U)
#define CAR_BACKOFF_MAX_MS (8000U)

/* Local default for builds without MQTT, in left/right/straight/U-turn order.
 * MQTT builds receive their map at runtime (barcode_map.h). */
#define CAR_BARCODE_USB_MAP "FZWY"
/* Optional symbol that ends the run (MISSION_COMPLETE); 0 = disabled.     */
#define CAR_BARCODE_MAP_FINISH (0)

/* ======================================================================== */
/* Vehicle geometry (PROVISIONAL - measure and update)                       */
/* ======================================================================== */
#define CAR_WHEEL_DIAMETER_MM (65) /* measure with calipers        */
/* wheel centre to wheel centre - measured 2026-10-29 (was 120) */
#define CAR_TRACK_MM (114)
/* Distance along the car from the drive-wheel axle to the caster contact,
 * measured 2026-10-29.  Used for the short-hump height estimate
 * H = wheelbase * sin(peak pitch).                                       */
#define CAR_WHEELBASE_MM (90)
/* v20.11: on-the-spot turns.  The wheels skid while pivoting, so the car
 * turns LESS than the encoders say (2026-10-30 video: a "90 deg" bypass
 * turn came out at roughly 45-60 deg and the car drove diagonally into the
 * bottle).  Turn angle is scaled by this percentage.  PROVISIONAL 100 -
 * set it from the turn test (hold BOTH buttons at power-on):
 *     CAR_TURN_SCALE_PCT = current x 360 / (degrees the car really turned) */
/* v20.22: 2026-10-30 21:20 video - after a left side-step and the right
 * turn back, the car ended angled ~20-30 deg towards the bottle while the
 * encoders said "parallel": left and right turns slip by DIFFERENT
 * amounts.  Separate scales, set from the turn test (both buttons at
 * power-on; it now does 4 right turns, then 4 left turns).             */
/* turn test 2026-10-30: 4 x 90 left came out ~190 deg (170 short) -> 100 x 360
 * / 190 */
#define CAR_TURN_SCALE_L_PCT (189)
/* 2026-11-11 turn test: 4 x 90 right came out ~345 deg -> 170 x 360 / 345
 * (v20.63: 170) */
#define CAR_TURN_SCALE_R_PCT (177)
/* turn test 2026-10-30: 4 x 90 right came out ~325 deg (35 short) -> 100 x 360
 * / 325 */
#define CAR_TURN_SCALE_R_PCT_OLD (111)
/* Quadrature counts per WHEEL revolution, all 4 edges of A and B.
 * Measure with the encoder test mode (hold button GP21 at power-up, turn a
 * wheel 10 times by hand, divide the printed count by 10).                */
#define CAR_ENC_COUNTS_PER_REV (1400)

/* Wiring options: flip to 1 if a wheel runs or counts the wrong way, or if
 * M1/M2 drive the opposite sides (motor test mode shows which).           */
/* car 2026-10-28: GP8/9 (M1) drive the RIGHT wheel; straight test L=-43 R=1166
 */
#define CAR_SWAP_MOTORS (1)
/* 2026-10-29: forward line-following request drove physical left wheel
 * backwards (negative left counts); hand-forward encoder sign was verified.
 * Reverse motor drive only. Powered confirmation of this setting pending. */
#define CAR_MOTOR_L_INVERT (1)
#define CAR_MOTOR_R_INVERT (0)
/* measured 2026-10-28: left counted -1599 spun forward */
#define CAR_ENC_L_INVERT  (1)
#define CAR_ENC_R_INVERT  (0)
#define CAR_SWAP_ENCODERS (0) /* 1: GP0/1 is the LEFT encoder  */

/* ======================================================================== */
/* Motion control (PROVISIONAL - tune on the floor)                          */
/* ======================================================================== */
#define CAR_PWM_TOP     (12499U)    /* 125 MHz / 12500 = 10 kHz     */
#define CAR_CRUISE_MM_S CAR_MM(100) /* 10 cm/s straight line following */
/* Provisional line-follow targets: slow both wheels during steering and
 * wait for a short straight interval before returning to cruise. */
#define CAR_LINE_BEND_MM_S       CAR_MM(60) /* 6 cm/s cap while steering */
#define CAR_LINE_BEND_RELEASE_MS (300)
#define CAR_TURN_MM_S            (80)
#define CAR_SEARCH_MM_S          (60)
#define CAR_ACCEL_MM_S2          (600)
#define CAR_MIN_MOVE_MM_S        (30) /* creep speed near a target    */
/* Feed-forward: PWM counts per mm/s, Q8.  12499 / ~400 mm/s max * 256.    */
/* 2026-10-29 run log: cruise 90 mm/s but the car drove ~240-270 mm/s by
 * encoder (distance cross-checked against the track photo).  The motors
 * are ~3x stronger than the original feed-forward assumed, and the slow
 * integral took >10 s to pull the speed down.  PROVISIONAL re-tune:      */
#define CAR_FF_Q8            (2200) /* was 8000 */
#define CAR_FF_OFFSET        (800)  /* static friction, PWM counts (was 2500) */
#define CAR_KP_Q8            (3000) /* PWM counts per mm/s error    */
#define CAR_KI_Q8            (1500) /* PWM counts per mm error (was 600) */
#define CAR_KSTRAIGHT        (6)    /* mm/s per mm of L/R mismatch  */
#define CAR_STALL_DUTY_PCT   (55)
#define CAR_STALL_SPEED_MM_S (15)
#define CAR_STALL_MS         (600)
#define CAR_ENC_ERR_LIMIT    (20) /* invalid transitions / second */

/* ======================================================================== */
/* Line following and barcode (PROVISIONAL)                                  */
/* ======================================================================== */
/* 2026-10-29: user confirmed both line tips on white while old telemetry
 * reported 11 with LOW=black. Line DOUT is therefore LOW on white;
 * use HIGH=black. Barcode polarity is retained separately, unverified. */
#define CAR_LINE_BLACK_LEVEL    (1)
#define CAR_BARCODE_BLACK_LEVEL (0)
_Static_assert((CAR_LINE_BLACK_LEVEL == 0) || (CAR_LINE_BLACK_LEVEL == 1),
               "Line black level must be a digital 0 or 1");
_Static_assert((CAR_BARCODE_BLACK_LEVEL == 0) || (CAR_BARCODE_BLACK_LEVEL == 1),
               "Barcode black level must be a digital 0 or 1");
/* 0: both line sensors fit INSIDE the 18 mm tape (centred = both black).
 * 1: sensors are wider apart than the tape (centred = both white, tape
 *    between them).  MEASURED 2026-10-28: 30 mm between sensor centres on
 *    18 mm tape -> straddle.  "Lost" looks the same as "centred" in this
 *    layout, so it is only declared after CAR_LINE_LOST_STRADDLE_MS with
 *    no sensor touching the tape (the car normally corrects well before). */
#define CAR_LINE_SENSORS_STRADDLE (1)
#define CAR_LINE_LOST_STRADDLE_MS (4000)
#define CAR_LINE_LOST_MS          (120) /* both white this long = lost  */
/* Uncalibrated starting window: decay the last bend correction over the
 * existing short line-loss interval. Separate from the 4 s ambiguity guard. */
#define CAR_LINE_STEER_RELEASE_MS (CAR_LINE_LOST_MS)
/* resume same-side correction across a short gap */
#define CAR_LINE_STEER_MEMORY_MS (150)
/* gentle correction through a short both-white gap */
#define CAR_LINE_BEND_HOLD_MS (180)
/* extra steering on sustained one-sensor tape contact */
#define CAR_LINE_BEND_BOOST_PCT (20)
/* correction when one sensor sees the tape */
#define CAR_LINE_STEER_MM_S (25)
/* extra mm/s per 5 ms during scan and recovery */
#define CAR_LINE_STEER_GROWTH (2)
/* steering increase per 5 ms in normal line following */
#define CAR_LINE_FOLLOW_STEER_GROWTH (6)
/* Full-range correction can request a stopped inner wheel on a sustained
 * tight bend. Initial correction and growth are retained, not calibrated. */
#define CAR_LINE_STEER_MAX_MM_S (CAR_CRUISE_MM_S)
/* ---- Barcode (merged from twy-barcode-smaller-, 6bfb96d) ----------------
 * That branch counts 2500 encoder counts per wheel revolution (real mm);
 * this firmware keeps 1400 (v20.58 basis: all obstacle/turn tuning is in
 * these units, 1 unit ~ 0.56 real mm).  CAR_MM() converts the branch's
 * real-mm lengths and mm/s speeds into this firmware's units so the
 * barcode code behaves exactly as it did on that branch.                */
#define CAR_MM(real_mm)        ((((real_mm) * 2500) + 700) / 1400)
#define CAR_BARCODE_END_GAP_MM CAR_MM(40) /* branch: 40 mm */
#define CAR_BARCODE_END_GAP_MS (2000) /* stationary manual-scan inactivity */
/* little travel since last transition */
#define CAR_BARCODE_STOP_GAP_MM CAR_MM(2)
/* bound incomplete capture lifetime */
#define CAR_BARCODE_CAPTURE_MAX_MS (30000U)
#define CAR_BARCODE_DEBOUNCE_US    (300) /* legacy; runtime uses BC2 sampler */

/* ======================================================================== */
/* IMU / terrain (PROVISIONAL)                                               */
/* ======================================================================== */
#define CAR_HUMP_ENTER_DDEG      (40) /* pitch > 4.0 deg starts a hump */
#define CAR_HUMP_EXIT_DDEG       (20) /* |pitch| < 2.0 deg = level     */
#define CAR_HUMP_CONFIRM_SAMPLES (3)
#define CAR_HUMP_MIN_MM          (3)   /* smaller rises are noise       */
#define CAR_HUMP_MAX_LEN_MM      (800) /* longer = not a hump: retract  */
#define CAR_TILT_DDEG            (150) /* roll/pitch alarm 15 deg       */
/* Demonstration-end stop: the professor specifies lifting AND inversion,
 * at any speed. Normal hump tilt and upward acceleration are not stops.
 * cos(120 deg) = -0.5, relative to the calibrated upright gravity vector.
 * Confirm filtered orientation over 3 valid samples (nominally 60 ms),
 * rejecting free fall / large jolts. Physical course validation pending. */
#define CAR_LIFT_INVERT_COS_MILLI (-500)
#define CAR_LIFT_CONFIRM_SAMPLES  (3) /* 0 disables inversion stop */
#define CAR_LIFT_MIN_MG           (700)
#define CAR_LIFT_MAX_MG           (1300)
_Static_assert((CAR_LIFT_INVERT_COS_MILLI >= -1000) &&
                   (CAR_LIFT_INVERT_COS_MILLI < 0),
               "lift stop requires inversion");
_Static_assert((CAR_LIFT_MIN_MG > 0) && (CAR_LIFT_MAX_MG > CAR_LIFT_MIN_MG),
               "invalid lift acceleration window");
#define CAR_TURN_RATE_DPS (30) /* heading change = TURNING      */
/* Compass hard-iron calibration counts as done once both horizontal axes
 * have swept this many (low-passed) counts.  2026-10-29 car log: a full
 * hand-turned circle tracked smoothly but never reached the first guess of
 * 400 (indoor field / mounting), so lowered to 150 - still well above the
 * still-car noise (+/-5 deg heading jitter).  PROVISIONAL: the boot log now
 * prints the measured span; set this to about half of it.                 */
#define CAR_MAG_SPAN_OK (150)

/* ======================================================================== */
/* Obstacle (PROVISIONAL)                                                    */
/* ======================================================================== */
/* v20.67 team: stop 2 cm further from the box (v20.49-66: 20/18; 30 in v20.47
 * did not detect) */
#define CAR_OBSTACLE_STOP_CM (22)
#define CAR_OBSTACLE_CONFIRM (3)      /* consecutive close readings    */
#define CAR_ECHO_TIMEOUT_US  (30000U) /* > 5 m round trip              */
#define CAR_SERVO_MIN_US     (500)    /* pulse at 0 deg                */
#define CAR_SERVO_MAX_US     (2500)   /* pulse at 180 deg              */
#define CAR_SERVO_CENTRE_DEG (90)     /* straight ahead                */
/* v20.10: if at centre(90) the sensor points N deg to the LEFT set +N,
 * N deg to the RIGHT set -N.  PROVISIONAL 0 until checked by eye.       */
/* v21.04 team 18:17: after the scan, told 90 (straight) the sensor points
 * 20-30 deg LEFT -> +25.  That also explains "turns ~90 left, ~30 right":
 * every angle was 25 deg left of where it should be, so the per-side
 * travel stretch (v21.00/01) is undone.  Trim is now added AFTER the
 * travel scaling, i.e. straight onto the servo command.                */
/* 2026-11-20 19:38: back to 25 - the 38 assumed an angle error; the real cause
 * was the smooth box face (mirror echo). Was 38: 2026-11-20 19:13 log+video:
 * box really ~10 cm L / 5 cm R, scan said 7 L / 11 R - every angle ~13 deg too
 * far right -> trim +13 (25 -> 38). 19:06: back to 25 - horn not re-seated, at
 * 0 the hold pointed it ~25 deg left (18:56 tried 0). Was was 0 (12:43), 7 */
#define CAR_SERVO_TRIM_DEG (25)
/* v20.88 team 09:40: real travel as % of the commanded angle each side of
 * straight ahead.  Right: told 45 deg it turned ~20-30 deg -> ~56 %.     */
/* 2026-11-11 17:56 team: on the scan (told 40 deg each side) the sensor
 * turned ~90 deg LEFT but only ~30 deg RIGHT, by eye -> left 225 %, right
 * 75 %.  Right is then capped at ~67 deg real (servo end stop).          */
/* 18:01 video on v21.00: left ~40 deg (right), right still only ~25-30. */
/* v21.04: back to 100 - the trim fixes it (was 50, 75) */
#define CAR_SERVO_RIGHT_TRAVEL_PCT (100)
/* v21.05 18:21 video (trim 25): ends straight; left reaches ~28 deg, right ~43
 */
/* 2026-11-20 18:56: back to 100 with the horn re-seated (trim 0). Was 140:
 * 2026-11-20 16:27 team: at 120 the left still swings further -> 140 (left
 * asked 40 -> servo told ~29). 13:03: at 90 the left still swings further than
 * the right -> 120 (left asked 40 -> servo told ~33); was 90, 70 (100, 225) */
#define CAR_SERVO_LEFT_TRAVEL_PCT (100)
/* 2026-11-20 19:01 team video: the sensor wires pull the servo left whenever
 * its pulses are off (after each move, and on reset).  1 = keep the pulses
 * on all the time so it holds its angle; 0 = old behaviour (release after
 * each move - stops buzzing/twitching but lets the wires move it).       */
#define CAR_SERVO_HOLD_ALWAYS (1)
/* v20.74 team 16:50: box more to the LEFT, scan said 7 cm left / 14 cm
 * right - the scan is mirrored again (servo re-fitted / swapped since
 * 2026-10-30, when 1 was right).  Check: at power-on the self-test's FIRST
 * move ('LEFT (45)') must point the sensor to the CAR's left.          */
/* 2026-11-18: never below 667 us (the right look at 165 used 667 us and echoed,
 * 11 Nov) */
#define CAR_SERVO_PHYS_MIN_DEG (15)
/* 2026-11-18: never send more than 2167 us (servo misbehaves near 2400) */
#define CAR_SERVO_PHYS_MAX_DEG (150)
/* v20.75: team checked 16:53 - 1 is right (v20.74's 0 was mirrored) */
#define CAR_SERVO_LEFT_IS_HIGH (1)
/* v20.42 team (11:36): the sensor is not mounted straight - bypassing to
 * the RIGHT the car did not fully clear the box, to the LEFT it did.  A
 * sensor pointing a few degrees right of where the servo thinks makes the
 * box's RIGHT edge look closer to the centre than it is.  Until the mount
 * is fixed (or CAR_SERVO_TRIM_DEG set: negative = sensor points right of
 * centre, e.g. -5), each side gets its own extra clearance.           */
/* v20.57: the trapezium is straight legs + calibrated spins, so the side
 * offset is what the car really gets - 25 cm extra made it go 57 cm out
 * (19:40 log, 81 cm diagonal) and it looked as if it never turned back. */
/* 2026-11-18 21:03 team: right bypass still close on its left - +10 cm (REAL
 * mm, via CAR_MM); was 50, 0 */
/* v20.80 team 17:49: right = SAME mechanism as the left (v20.79 tried 170) */
#define CAR_BYPASS_EXTRA_RIGHT_MM (100)
/* v20.52 team: the body sticks out MORE on the LEFT of the car's centre
 * line than on the right.  Going round on the RIGHT puts that wider left
 * side next to the box, so the right bypass adds the difference.
 * PROVISIONAL split of the 17 cm - measure each side from the middle
 * between the wheels and set these two.                              */
/* v20.83 team 18:37: measured from the SENSOR (pivot) - the sensor sits
 * left of the car's middle: 4 cm from the sensor to the car's left side,
 * 5 cm to its right side, measured from the sensor module's edges; the
 * module (~6 cm) makes up the rest of the 15 cm.  Both FROM THE PIVOT: */
#define CAR_BODY_LEFT_MM  (70) /* 40 + 30 (half the module) */
#define CAR_BODY_RIGHT_MM (80) /* 50 + 30                   */
/* v20.44 team: on the right, after the box keep going and drift back to
 * the line gently (this shallow angle) until the sensors find it.     */
/* v20.52: steeper - at 60 the car drove past the line without reaching it */
#define CAR_RETURN_HDG_R_DEG (80)
#define CAR_RETURN_HDG_L_DEG (80)
/* 2026-11-18 22:22 team: left bypass = right bypass (+10 cm, REAL mm via
 * CAR_MM); was 50, 0 */
/* 2026-11-11 14:01 team: left bypass too wide (was 100); 50 is the least the
 * bypass simulator clears with spin errors */
#define CAR_BYPASS_EXTRA_LEFT_MM (100)
#define CAR_SERVO_SETTLE_MS      (150)
/* 2026-11-11 13:02 team: look less far out to the sides - the stiff sensor
 * wires pull hardest at the ends of the sweep.  50..130 (+-40 deg) in 20-deg
 * coarse steps (50 70 90 110 130); edges still bisected to 1 deg.  A box
 * edge more than ~40 deg out (e.g. a 24 cm box 5+ cm off centre at 21 cm)
 * is reported as "at the scan limit".  Was 45..135 in 15-deg steps.     */
#define CAR_SCAN_FIRST_DEG       (50)
#define CAR_SCAN_LAST_DEG        (130)
#define CAR_SCAN_COARSE_STEP_DEG (20)
#define CAR_SCAN_FINE_STEP_DEG   (5)
/* v20.29: across each edge, for the width estimate */
#define CAR_SCAN_EDGE_STEP_DEG (2)
/* v20.29: HC-SR04 effective beam half-angle used to correct the width
 * estimate, 0.1 deg.  PROVISIONAL 15.0 - calibrate with a box of known
 * width (send the "[obst] width calib" log line).                       */
/* Width-estimate edge correction, 0.1 deg.  v20.46 CALIBRATED on the
 * team's 23.5 cm box CENTRED and square at 20 cm (2026-11-04 14:44): the
 * echoes stopped at 63 and 117 deg, i.e. ~3 deg INSIDE the real edges
 * (+-30 deg), so the correction is -3.0 deg -> 23.6 cm.  (v20.45's +5.8
 * came from an off-centre, probably turned, placement at 14:31 and read
 * this centred box as 15.8 cm.)  Re-check with the box centred/square. */
/* 2026-11-11 12:50 bench, no servo corrections: 19.7 cm book at 24 cm read 28.8
 * with -30 -> +57 */
#define CAR_US_BEAM_HALF_DEG10 (57)
/* v20.47 team (16:54, "use v20.45 as reference"): v20.46 also changed how
 * the car judges its distance from the box while passing - wider edges and
 * a 15 deg side beam made it believe it was further away, so it drove
 * CLOSER (worst on the right).  The bypass now navigates exactly as v20.45
 * did; only the reported width uses the -3.0 deg calibration.          */
#define CAR_US_SIDE_BEAM_DEG  (5)  /* side-gap fix, as v20.45 (58/10) */
#define CAR_US_NAV_BEAM_DEG10 (58) /* navigation box edges, as v20.45 */
#define CAR_SCAN_RANGE_CM     (60) /* farther = free space          */
/* v20.77 team: left/right from the box alone; other echoes ignored */
#define CAR_SCAN_BOX_ONLY (1)
/* 2026-11-11 16:05 team: clear storage box - only a narrow middle echoed at 21
 * cm, its body at 41-44 cm was dropped as 'another object' and the car hit it
 * (was 8) */
#define CAR_SCAN_SAME_OBJ_CM (25)
/* 2026-11-11 team: no auto-correction after a scan (was 7: turn to face the
 * box, rescan) */
#define CAR_SCAN_SQUARE_DEG (0)
/* v20.87: turn this share of the estimated angle (09:31: -31 was really ~-15)
 */
#define CAR_SCAN_SQUARE_GAIN_PCT (55)
/* v20.84: navigation edges capped at what each echo's range allows */
/* v20.73: echoes within this of the nearest = the same box */
#define CAR_SCAN_FACE_CHECK (1)
/* v20.82 team 18:26: measured 15 cm, left edge to right edge (was 170) */
#define CAR_CAR_WIDTH_MM (150)
/* Safe clearance kept between the car's side and the obstacle during a
 * bypass (2026-10-30 run: the side sensor read 6-8 cm while passing - far
 * too close).  Used for the side-step, the live "too close" check while
 * passing, and the distance driven past the obstacle before turning.     */
/* measured by team 2026-10-30 (was a 220 placeholder) */
#define CAR_CAR_LENGTH_MM (150)
/* v20.18 team (2026-10-30): side-step only as far as needed to clear the
 * object - its edge + half the car + 3 cm - then turn back parallel at
 * once; turn towards the line as soon as the car can pivot clear of it.
 * (v20.14-v20.17 used a 1-car-length gap and a 2-car-length minimum.)   */
#define CAR_BYPASS_MARGIN_MM (60) /* v20.19: raised 3 -> 6 cm by team */
/* 2026-11-11: real gap past the padded box edge when the side-step is driven
 * (encoder units via CAR_MM) */
#define CAR_BYPASS_GAP_MM (30)
/* v20.26 team: scan more often - a full scan after every side-step and
 * this many stop-and-scan legs (10 cm each) at the start of the pass.   */
#define CAR_BYPASS_SCANS (2U)
/* v20.28: depth (along the line) assumed for the obstacle when the side
 * sensor cannot measure it - flat box sides bounce the 45-deg beam away.
 * Team 2026-10-30: test box is deeper than 15 cm.  PROVISIONAL 300 mm -
 * set to the real box depth.                                           */
#define CAR_OBSTACLE_MIN_DEPTH_MM (300)
/* v20.30 timing rubric (A < 3 s, B < 5 s, C < 7 s, D < 10 s, detection
 * to back on the line): a continuous S-curve bypass instead of
 * stop-turn-look moves, and a single fast scan.                       */
#define CAR_BYPASS_FAST (1U) /* 0 = the v20.29 step-by-step bypass */
/* v20.55 team: TRAPEZIUM bypass (with CAR_BYPASS_FAST): spin out, diagonal,
 * parallel past the box, spin, the same diagonal back to the line.     */
#define CAR_BYPASS_TRAPEZIUM (1)
/* v20.58 team (19:44): on the right the LEFT side hit the box when the car
 * straightened up after the diagonal out - at 45 deg the diagonal ends
 * BESIDE the box (as far along as it goes out), so the corner swings in.
 * Out at 60 deg the car is out to the side BEFORE it reaches the box front,
 * and a 60-deg way back reaches the line sooner (team: go back quicker). */
#define CAR_TRAP_OUT_DEG (60) /* diagonal out, angle to the line */
/* diagonal back, angle to the line (2026-11-18 21:13 team: shallower, more room
 * at the box's back corner; was 60) */
#define CAR_TRAP_BACK_DEG (45)
/* assumed longest box (not measured); v20.58 team: back sooner (was 300) */
#define CAR_TRAP_BOX_DEPTH_MM (250)
/* v20.65 15:13 video: car met the line right at the box's back wall and its
 * tail swung into the box on the final turn parallel - come back further behind
 * it (v20.64: 110) */
#define CAR_TRAP_PAST_L_MM (100)
/* v20.66 15:19 video: final turn onto the line came up short - turn this much
 * more */
#define CAR_REJOIN_EXTRA_DEG (12)
/* right bypass; 2026-11-11 14:28 team: same as the left (was 6) */
#define CAR_TRAP_ALONG_AWAY_DEG (2)
/* 2026-11-11 14:01 team: left bypass too wide - less drift outwards (was 6) */
#define CAR_TRAP_ALONG_AWAY_L_DEG (2)
/* clear of the box back before turning back; v20.58 (was 250) - simulated clear
 * with spins +-15 % off */
#define CAR_TRAP_PAST_MM     (150)
#define CAR_TRAP_MIN_PASS_MM (100)
/* 2026-11-11 15:50 team: while driving alongside the box, turn the sensor
 * towards it to find its back end (its depth) instead of assuming a box
 * depth: turn back once the side echo has gone (+ clearance), or keep
 * going while the box is still beside the car.                          */
#define CAR_TRAP_SIDE_LOOK (1)
/* 2026-11-18 team: in a RIGHT bypass (box on the car's LEFT) the sensor
 * faced the wrong way.  75 deg left needs a 2411 us pulse (trim +25, left
 * stretch 70) - past what this servo follows (scan's left end: 1855 us).
 * Look 60 deg left instead (2167 us); the right side keeps 75.          */
/* 21:31 team: back to 60 (85 heard nothing either - wires?). box on the LEFT
 * (right bypass).  20:51 team log: at 60 the smooth box side (a mirror) never
 * echoed -> "nothing beside the car", turned back too early, box at 16 cm in
 * the turn.  85 = square at the side face.  (The left bypass cannot: the servo
 * reaches only ~50 deg right.) */
#define CAR_TRAP_SIDE_AIM_L_DEG (60)
/* 2026-11-18 22:22: same as the left look (was 75) */
#define CAR_TRAP_SIDE_AIM_DEG (60)
/* 2026-11-18: 30 -> 40 - the car now passes 5 cm further out, keep seeing the
 * box side */
#define CAR_TRAP_SIDE_SEE_CM (40)
/* far readings in a row = past its back end */
#define CAR_TRAP_SIDE_LOST_N (3)
/* REAL mm of box side seen before 'gone' is trusted (glancing corner echo) */
#define CAR_TRAP_SIDE_MIN_SEEN_MM (60)
/* v21.08 team 18:47: no fixed extra runs - the pass length comes from the
 * side readings: the back end is placed from the last echo (its distance
 * and the beam angle), then the car drives until its REAR is past it by
 * CAR_BYPASS_GAP_MM.  CAR_TRAP_SIDE_MAX_RUN_MM is only a safety stop.    */
/* REAL mm past the box front: never drive further alongside */
#define CAR_TRAP_SIDE_MAX_RUN_MM (900)
/* closer than this = warn: car side nearly touching */
#define CAR_TRAP_SIDE_CLOSE_CM (9)
/* v20.98 (2026-11-11 16:39 run): a low, flat pack behind a wooden block was
 * never seen by the side look (the sound passes over it); the car turned
 * back level with its end and only then read 8-9 cm while spinning.     */
/* reading this close while spinning back = still beside the box (2026-11-18: 12
 * -> 18, the 21:12 run read 14-15 cm and scraped past) */
#define CAR_TRAP_SPIN_CLOSE_CM (18)
#define CAR_TRAP_SPIN_CHK_MAX  (2U) /* at most this many re-tries per bypass */
/* drive this much further than the diagonal looking for the line */
#define CAR_TRAP_SEARCH_MM (300)
/* 2026-11-20 19:38 team tests: a smooth box face echoes like a mirror -
 * the sensor only hears it when it is roughly square-on, so a sweep from
 * where the car stopped cannot see where the box ENDS (the scan said
 * "7 cm left / 11 cm right" wherever the box was).  Side PROBE instead:
 * while driving the diagonal out, the sensor looks straight down the
 * original line, i.e. square at the box face.  The face keeps echoing
 * while the sensor is still in front of it.  If it still echoes once the
 * sensor is CAR_PROBE_SWITCH_MM out to that side, the box sticks out
 * further this way: back up and go round the other side.               */
#define CAR_PROBE_ENABLE (1)
/* REAL mm sideways (sensor) - about half a 15 cm box */
#define CAR_PROBE_SWITCH_MM (80)
/* face echo nearer than this = still in front of the box */
#define CAR_PROBE_SEE_CM (40)
/* pings taken at the switch point; most must echo to switch */
#define CAR_PROBE_JUDGE_PINGS (3)
/* check drive (20:51: 100 -> 70, stops sooner after deciding; was 60) */
#define CAR_PROBE_SPEED_MM_S (70)
/* 20:21 team: "make the first start smaller".  The check uses a shallower
 * turn than the bypass diagonal (the full CAR_TRAP_OUT_DEG spin follows
 * once the side is decided), and backs up faster on a switch.         */
/* check-turn angle.  20:51 team log: at 30 the check drove ~9 cm towards the
 * box (face at 10 cm); 45 needs ~4 cm.  (20:21: 30, was the full 60) */
#define CAR_PROBE_DEG (45)
/* reverse speed after a "box goes on this way" */
#define CAR_PROBE_BACK_MM_S (100)
/* 20:30 team: "if it's clear cut, just go the right way".  Before setting
 * off, a quick PEEK: turn CAR_PEEK_DEG left, then right, on the spot, the
 * sensor counter-turned so it keeps looking straight up the line.  The
 * sensor sits ahead of the axle, so each turn moves it ~2.5 cm sideways.
 * Face heard on one side only = the box is on that side: go round the
 * other side straight away (no probe; the side look still watches the
 * box while passing).  Heard on both / neither = the probe as before.  */
/* 21:39 team: LOOK BOTH WAYS before choosing.  Creep out CAR_PROBE_DEG to
 * the left (sensor looking up the line, square at the box face) until the
 * face stops echoing - that is where the box ends on the left - or the
 * sensor is CAR_LBW_MAX_MM out; back up; creep out to the right, only as
 * far as the left end.  Face ends sooner on the right = right is shorter:
 * carry on round the right from there.  Otherwise back up, go left.  Left
 * heard nothing at all = the box is on the right: go left at once.
 * Replaces the peek and the one-sided check.                          */
/* 22:05 team: off - no measuring creep; go the scan's way, the check on the
 * diagonal corrects it */
#define CAR_LBW_ENABLE (0)
/* REAL mm, sensor sideways: furthest it creeps out */
#define CAR_LBW_MAX_MM (100)
/* no-echo pings in a row = the face has ended */
#define CAR_LBW_END_MISSES (3)
/* 21:51 team: if the box goes on at least this far (REAL mm, sensor) on the
 * LEFT, go round the RIGHT without looking right (saves a turn and creep;
 * a box long on BOTH sides then always goes right).  0 = always compare. */
/* 21:57 team: off - always compare both sides (was 80) */
#define CAR_LBW_SKIP_MM (0)
/* 21:55 team: look the RIGHT way first (-1; +1 = left first).  If the box
 * face ends within CAR_LBW_SHORT_MM on that side (or there is no face), go
 * round that side straight from there - no reverse, no look the other way.
 * Past CAR_LBW_SKIP_MM: back up, go round the other side.  In between:
 * look the other way too and compare.                                 */
/* 22:04 team: 0 = look first on the side the SCAN picked (no fixed side); +1
 * left, -1 right */
#define CAR_LBW_FIRST_DIR (0)
/* 22:04: face ends within this on the FIRST (scan's) side -> go that way at
 * once; else compare both */
#define CAR_LBW_SHORT_MM (70)
/* 20:44 team: reverted - back to the 30 deg left check only (21:12: off again)
 */
#define CAR_PEEK_ENABLE (0)
#define CAR_PEEK_DEG   (30) /* sensor moves 60 mm * sin(30) = ~30 mm sideways */
#define CAR_PEEK_PINGS (4)  /* pings per side; most must echo */
#define CAR_PEEK_SEE_CM (40)
/* give up waiting for pings on one side */
#define CAR_PEEK_TIMEOUT_MS (1500U)
/* Something stopped the car but the scan heard nothing (box off to one
 * side - no square-on echo): bypass with the probe instead of driving on
 * into it (19:37 test: "not in path - continue", then 6 cm from the box). */
#define CAR_BYPASS_WHEN_UNSEEN (1)
/* 2026-11-20 20:04 team: the probe ALWAYS checks this side first (the
 * scan's left/right pick is ignored - from a standstill it cannot tell). */
/* +1 = check the left first, -1 = the right */
#define CAR_BYPASS_FIRST_DIR (1)
/* 21:14 team: start on the side the SCAN picks; the probe on the way out
 * is the failsafe (switches if the box goes on that way).  0 = always
 * start on CAR_BYPASS_FIRST_DIR (20:04 behaviour).  CAR_BYPASS_FIRST_DIR
 * is still used when the scan heard nothing at all.                   */
#define CAR_BYPASS_USE_SCAN_SIDE (1)
#define CAR_BYPASS_UNSEEN_DIR    (CAR_BYPASS_FIRST_DIR)
/* 20:08 team: if the scan heard NOTHING on one side - the box's edge on
 * that side is at least this far onto the other side of the centre line
 * (mm, real) - check that side first instead.  Rarely happens with a
 * smooth box (it usually echoes both sides); the probe still checks.   */
#define CAR_BYPASS_HINT_MM (0)
/* REAL mm, same as a normal scan's side-step */
#define CAR_BYPASS_UNSEEN_SHIFT_MM (210)
/* team 2026-11-04: halved from 300 for first runs */
#define CAR_BYPASS_FAST_MM_S (150)
/* v20.33 team: turn back to the line sooner and tighter after the box -
 * slower on the return curve, and rejoin closer behind the box (the
 * return leg runs this % of the side offset along the line).           */
#define CAR_RETURN_SPEED_PCT (60)
/* v20.34: calibrated spin before the curve */
#define CAR_BYPASS_START_TURN_DEG   (45)
#define CAR_BYPASS_START_TURN_R_DEG (45) /* v20.51: same as left (was 55) */
#define CAR_RETURN_RUN_PCT          (40)
/* v20.36: return aims this far past the line */
#define CAR_RETURN_OVERSHOOT_MM (80)
/* PROVISIONAL - fastest wheel speed the motors reach */
#define CAR_WHEEL_MAX_MM_S (400)
/* v20.39: 150 (was a provisional 100).  2026-11-04 11:00 log, 3 runs: at
 * the rejoin the encoders put the car 11-12 cm PAST the line every time,
 * while it was really on the mat's curve tile ~15 cm short of it - a
 * consistent ~25 cm, which needs the car to turn ~2/3 of what the
 * encoders count on the bypass curves.  Same as the average of the
 * measured spin scales (L 189, R 111).  Still an estimate: re-tune from
 * where the rejoin really happens vs the "position:" log line.         */
/* v20.40: 125 - v20.39's 150 made the car turn back too hard and it hit
 * the box (team, 2026-11-04 11:18).  Simulated: with 125 the bypass finds
 * the line without touching the box for a real curve factor anywhere from
 * 0.55 to 0.85 of the wheel geometry (150 hit from 0.85 up).          */
#define CAR_ARC_TRACK_SCALE_PCT (125)
/* coarse 15-deg sweep + 3-deg edges, single pings, ~1.3 s */
#define CAR_SCAN_FAST (1U)
/* (v20.30 sweep; kept for the bench model) */
#define CAR_SCAN_SWEEP_STEP_DEG (3)
#define CAR_SCAN_SWEEP_STEP_MS  (60) /* HC-SR04 needs >= 60 ms between pings */
/* v20.36 team: slower, more accurate scan - edges found by bisection to
 * 1 deg with a median of 3 pings each, gentler servo, settle first.     */
/* v21.06 team 18:26 "a little slow": 2-deg steps (v21.03: 1) ... */
#define CAR_SCAN_SERVO_STEP_DEG (2)
/* 2026-11-18 21:05 team "a bit too fast": every 35 ms (~57 deg/s; was 25 ~80,
 * v21.03 ~40) */
#define CAR_SCAN_SERVO_STEP_MS (35)
/* wait after each move, before the ping (2026-11-18: 130; v21.06 110; v21.03
 * 150, before 80) */
#define CAR_SCAN_SETTLE_MS (130)
/* 2026-11-20 team video: servo slack - every probe angle and the final centre
 * are reached moving the same way (from 8 deg to the left); was 0 */
#define CAR_SCAN_APPROACH_DEG (8)
/* v20.76 team 17:03: 30% wrong side - one bad ping at a 15-deg probe moved a
 * whole edge; median of 3 (was 1) */
#define CAR_SCAN_COARSE_PINGS   (3U)
#define CAR_SCAN_EDGE_PINGS     (3U)
#define CAR_BYPASS_MIN_SHIFT_MM ((CAR_CAR_WIDTH_MM / 2) + CAR_BYPASS_MARGIN_MM)
/* Ultrasonic sensor ahead of the drive axle (PROVISIONAL - not measured;
 * assumed same as the line sensors).                                    */
#define CAR_SONAR_TO_AXLE_MM   (60)
#define CAR_MAX_BYPASS_RETRIES (2)

/* ======================================================================== */
/* Mission (PROVISIONAL)                                                     */
/* ======================================================================== */
/* Barcode -> junction behaviour (2026-10-29): the barcode is decoded while
 * driving past it, the car keeps following the line, STOPS at the junction
 * (both line sensors on the crossing tape), waits, then turns.            */
/* twy-barcode-smaller-: rough user measurement, 130 mm */
#define CAR_JUNCTION_TO_AXLE_MM CAR_MM(130)
/* obstacle rejoin creep (was CAR_JUNCTION_TO_AXLE_MM in v20.90) */
#define CAR_REJOIN_CREEP_MM   (60)
#define CAR_JUNCTION_DWELL_MS (500) /* visible stop at the junction  */
/* legacy setting; never turn by distance */
#define CAR_JUNCTION_SEARCH_MM CAR_MM(400)
/* junction passed just before decode */
#define CAR_JUNCTION_LATE_MM         CAR_MM(150)
#define CAR_JUNCTION_CONFIRM_SAMPLES (8)
#define CAR_JUNCTION_REARM_SAMPLES   (20)
#define CAR_JUNCTION_APPROACH_MS     (300)
#define CAR_LINE_RECOVERY_MS         (8000) /* give up -> FAULT              */
#define CAR_SEARCH_SWEEP_DEG         (40)   /* search turns grow by this     */
/* 0: a missing IMU / ultrasonic at boot is reported but the run may start
 * (bring-up).  1: any critical fault blocks START_RUN (final demo).        */
#define CAR_REQUIRE_ALL_SENSORS (0)

/* REF17 track pipeline (twy-barcode-smaller-): sampling and guarded junction
 * recognition.  Lengths/speeds are the branch's values through CAR_MM().  */
#define CAR_BARCODE_SCAN_MM_S  CAR_MM(22) /* branch: 22 mm/s */
#define CAR_BARCODE_REVERSE_MS (4000U)    /* back up before scanning forward */
/* ignore new starts after both front sensors see black */
#define CAR_BARCODE_JUNCTION_HOLDOFF_MS (5000U)
/* unwind faster on white/white */
#define CAR_BARCODE_STEER_RELEASE_MM_S CAR_MM(4)
/* upper cap for adaptive chatter repair, not minimum bar width */
#define CAR_BARCODE_MIN_ELEMENT_MM_X10 CAR_MM(10)
#define CAR_BARCODE_SAMPLE_US          (500U) /* requested 2 kHz alarm clock */
#define CAR_BARCODE_FILTER_US          (3000U)
#define CAR_BARCODE_SCHMITT_K                                                  \
    (1U + ((CAR_BARCODE_FILTER_US + CAR_BARCODE_SAMPLE_US - 1U) /              \
           CAR_BARCODE_SAMPLE_US))
#define CAR_BARCODE_GLITCH_US (2000U)

#endif /* CAR_CONFIG_H */

/*** end of file ***/
