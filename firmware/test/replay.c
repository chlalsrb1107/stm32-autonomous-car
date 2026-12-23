/* Replay a recorded corridor log (pc_tools/drive.py CSV) through control.c, open loop.
 * The car was driven by hand, so after the controller decides to turn we let the recorded (human) turn play out:
 * wait until the recorded yaw is within 30 deg of the controller's goal, then hand back to the controller (RUN).
 * Reports every turn decision with time, inner-side distance and the front reading.
 * Build: gcc -O2 -Iinc test/replay.c src/control.c -lm -o replay.exe
 * Usage: replay.exe log.csv [base_permille] [gyro_scale] */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "control.h"

static float wrap180(float a) { while (a > 180) a -= 360; while (a < -180) a += 360; return a; }

int main(int argc, char **argv) {
  if (argc < 2) { fprintf(stderr, "usage: replay log.csv [base] [gyro_scale]\n"); return 1; }
  FILE *f = fopen(argv[1], "r"); if (!f) { perror(argv[1]); return 1; }
  ctrl_param_t P; ctrl_defaults(&P); P.open_mm = 3000;      /* side TF-Lunas */
  if (argc > 2) P.base = (float)atof(argv[2]);
  float gs = argc > 3 ? (float)atof(argv[3]) : 1.0f;
  if (argc > 4) P.spd_k *= (float)atof(argv[4]);              /* travel estimate error, e.g. 0.75 / 1.25 */
  if (argc > 5) P.cross_mm = (float)atof(argv[5]);            /* e.g. 99999 = crossing check off (map only) */
  if (argc > 6) P.map_on = atoi(argv[6]);
  float gbias = argc > 7 ? (float)atof(argv[7]) : 0; unsigned t0b = 0;   /* dps drift to remove */
  if (argc > 8) { ctrl_set_course(&P, atoi(argv[8])); P.mirror = 0; }   /* 1 = CW table on a mirrored log (test/revlog.py) */
  P.align_deg = 180;   /* the human often turned within a second of the opening; the real car keeps straight, so do not
                          let the human's early steering hide a decision */
  ctrl_t C; memset(&C, 0, sizeof C); ctrl_in_t in; memset(&in, 0, sizeof in);
  char line[256]; int started = 0, waiting = 0, nturn = 0, nmiss = 0; float y0 = 0;
  if (!fgets(line, sizeof line, f)) return 1;                 /* header */
  while (fgets(line, sizeof line, f)) {
    double pc; unsigned t; int L, R, F, ml, mr; float yaw, vb = 0; char st[16];
    if (sscanf(line, "%lf,%u,%d,%d,%d,%f,%d,%d,%15[^,],%f", &pc, &t, &L, &R, &F, &yaw, &ml, &mr, st, &vb) < 9) continue;
    P.vbat = vb;
    if (!started) { if (strcmp(st, "DRIVE")) continue; y0 = yaw; }
    else if (ml == 0 && mr == 0) continue;                    /* car standing still: skip */
    in.left_mm = (float)L; in.right_mm = (float)R; in.front_cm = F > 0 && F < 8000 ? F / 10.0f : 0;
    if (gbias != 0) { if (t0b == 0) t0b = t; yaw -= gbias * (t - t0b) / 1000.0f; }   /* log with an uncalibrated gyro */
    in.yaw_deg = y0 + (yaw - y0) * gs; in.now_ms = t;
    if (!started) { ctrl_start(&C, &P, &in); started = 1; printf("start t=%.1fs yaw=%.1f\n", pc, in.yaw_deg); continue; }
    if (waiting) {                                            /* human turn in progress */
      if (wrap180(C.yaw_goal - in.yaw_deg) * C.dir < 8) {     /* human turn done (the car counts the next leg from its arc end) */
        C.heading_ref = C.yaw_goal; C.corners++; C.offset = 0; C.dist_mm = 0; C.open_run_mm = 0; C.cross_end_mm = 0;
        C.st = ST_RUN; C.t_state = t; C.t_prev = t; C.prev_yaw = in.yaw_deg; waiting = 0;
        printf("        resume t=%.1fs yaw=%.1f (goal %.1f)\n", pc, in.yaw_deg, C.yaw_goal);
      }
      continue;
    }
    int lp, rp; ctrl_step(&C, &P, &in, &lp, &rp);
    C.v_cmd = (ml + mr) * 0.5f; C.l_cmd = (float)ml; C.r_cmd = (float)mr;   /* the car really moved at the human command: integrate travel from that */
    if (C.st == ST_RUN && wrap180(in.yaw_deg - C.heading_ref) > 60) {   /* human turned and the controller did not */
      printf("MISSED  t=%.1fs  corner %d not detected (travel %.1f m)\n", pc, C.corners + 1, C.dist_mm / 1000);
      C.heading_ref += 90; C.corners++; C.dist_mm = 0; C.open_run_mm = 0; C.cross_end_mm = 0; nmiss++;
      continue;
    }
    if (C.st == ST_TURN || C.st == ST_ARC || C.st == ST_DIAG) {
      nturn++;
      printf("TURN %d  t=%.1fs dir=%s  L=%d R=%d F=%d  travel since last=%.1f m  heading_ref=%.1f yaw=%.1f\n", nturn, pc,
             C.dir > 0 ? "LEFT" : "RIGHT", L, R, F, C.dist_mm / 1000, C.heading_ref, in.yaw_deg);
      C.yaw_goal = C.heading_ref + 90.0f * C.dir; C.phase = 0;   /* corner cut or not: the human makes the whole turn */
      waiting = 1;
    }
  }
  printf("turn decisions: %d, missed corners: %d, corners completed: %d\n", nturn, nmiss, C.corners);
  return 0;
}
