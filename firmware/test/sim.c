/* PC simulation of control.c: differential-drive car in a rectangular corridor loop.
 * Build: gcc -O2 -Iinc test/sim.c src/control.c -lm -o sim.exe
 * Car: 200 x 100 mm board, side ToF at the front corners (ahead of the wheels), TF-Luna at the front.
 * Sensors: VL53L0X 33 ms update, 2 m max, +-2 % noise; TF-Luna 100 Hz, 0.2..8 m, +-2 cm; gyro bias drift.
 * Usage: sim.exe [corridor_width_m] [base_permille] [seed] [csv] */
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include "control.h"

typedef struct { double x1, y1, x2, y2; } seg_t;
static seg_t W[32]; static int nW;
static double OUT_W = 24, OUT_H = 14;

static double ray(double x, double y, double a, double maxd) {
  double dx = cos(a), dy = sin(a), best = maxd;
  for (int i = 0; i < nW; i++) {
    double ex = W[i].x2 - W[i].x1, ey = W[i].y2 - W[i].y1, den = dx * ey - dy * ex;
    if (fabs(den) < 1e-12) continue;
    double t = ((W[i].x1 - x) * ey - (W[i].y1 - y) * ex) / den, u = ((W[i].x1 - x) * dy - (W[i].y1 - y) * dx) / den;
    if (t > 0 && u >= 0 && u <= 1 && t < best) best = t;
  }
  return best;
}
static double segdist(double px, double py, const seg_t *s) {
  double ex = s->x2 - s->x1, ey = s->y2 - s->y1, t = ((px - s->x1) * ex + (py - s->y1) * ey) / (ex * ex + ey * ey);
  if (t < 0) t = 0;
  if (t > 1) t = 1;
  return hypot(px - (s->x1 + t * ex), py - (s->y1 + t * ey));
}
static double gauss(void) { double u = (rand() + 1.0) / (RAND_MAX + 2.0), v = (rand() + 1.0) / (RAND_MAX + 2.0); return sqrt(-2 * log(u)) * cos(2 * M_PI * v); }
static void addbox(double x1, double y1, double x2, double y2) {
  W[nW++] = (seg_t){x1, y1, x2, y1}; W[nW++] = (seg_t){x2, y1, x2, y2}; W[nW++] = (seg_t){x2, y2, x1, y2}; W[nW++] = (seg_t){x1, y2, x1, y1};
}

int main(int argc, char **argv) {
  double cw = argc > 1 ? atof(argv[1]) : 2.0;
  ctrl_param_t P; ctrl_defaults(&P);
  if (argc > 2) P.base = (float)atof(argv[2]);
  srand(argc > 3 ? atoi(argv[3]) : 1);
  FILE *csv = argc > 4 ? fopen(argv[4], "w") : NULL;
  /* env SIM_LOBBY=e (m): every outer corner is a lobby, the outer walls pushed out by e over cw + 2.5 m (2nd floor: outer side
     <= 3.6 m, front 2..8 m at corners). env SIM_CUT=0|1: corner cut off/on. The course map is for the real building: off here */
  double lob = getenv("SIM_LOBBY") ? atof(getenv("SIM_LOBBY")) : 0;
  nW = 0;
  if (lob > 0) {
    double a = cw + 2.5, e = lob, X = OUT_W, Y = OUT_H;
    double pt[20][2] = { {a,0},{X-a,0},{X-a,-e},{X+e,-e},{X+e,a},{X,a},{X,Y-a},{X+e,Y-a},{X+e,Y+e},{X-a,Y+e},{X-a,Y},{a,Y},{a,Y+e},{-e,Y+e},{-e,Y-a},{0,Y-a},{0,a},{-e,a},{-e,-e},{a,-e} };
    for (int i = 0; i < 20; i++) W[nW++] = (seg_t){pt[i][0], pt[i][1], pt[(i + 1) % 20][0], pt[(i + 1) % 20][1]};
  } else addbox(0, 0, OUT_W, OUT_H);
  addbox(cw, cw, OUT_W - cw, OUT_H - cw);
  /* car state: axle centre, heading; counter-clockwise lap -> inner wall on the left, left turns */
  int cwlap = argc > 5 && argv[5][0] == 'c' && argv[5][1] == 'w';
  int side_luna = argc > 6 && argv[6][0] == 'l';    /* "luna": TF-Luna on the side sockets (firmware sets open_mm 3000) */
  if (side_luna) { P.open_mm = 3000; P.wall_mm = 900; }
  P.open_side = side_luna ? (cwlap ? -1 : +1) : 0;   /* opening corners need long-range sides (firmware: both side Lunas) */
  P.map_on = 0; if (getenv("SIM_CUT")) P.cut_on = atoi(getenv("SIM_CUT"));
  if (getenv("SIM_TSPD")) P.turn_speed = (float)atof(getenv("SIM_TSPD"));
  if (getenv("SIM_TIN")) P.turn_inner = (float)atof(getenv("SIM_TIN"));
  P.corner_gap_mm = 5000;                            /* this loop's short sides are only ~10 m */
#ifndef SIM_VMAX
#define SIM_VMAX 0.70   /* simulated motors: 1000 permille = SIM_VMAX m/s, no dead band (real floor: 1000 -> ~0.79 m/s) */
#endif
  P.spd_k = SIM_VMAX; P.spd_dead = 0;
  double start_y = argc > 7 ? atof(argv[7]) : -1;   /* optional start distance from the right wall (m), e.g. 0.15 = inside the Luna dead zone */     /* "cw": clockwise lap -> inner wall on the right, right turns */
  double x = cwlap ? OUT_W - 4.0 : 4.0, y = cw * 0.5 + 0.25, th = cwlap ? M_PI + 0.03 : 0.03, vl = 0, vr = 0;
  if (start_y > 0) y = cwlap ? cw - start_y : start_y;   /* CCW: right wall is y = 0; CW: right wall is the inner wall y = cw */
  const double VMAX = SIM_VMAX, TRACK = 0.13, TAU = 0.06, DT = 0.001, SENS_FWD = 0.11, HALF_W = 0.05, R_CAR = 0.10;
  double gyro_bias = 0.6 * M_PI / 180, yaw_meas = 0;
  ctrl_t C = {0}; ctrl_in_t in = {0};
  float tofL = 8190, tofR = 8190, luna = 0; int tl = 0, tr = 0;
  double minclear = 9, t = 0, startx = x, dist = 0; int laps = 0, armed = 0; double lap_t = -1;
  in.yaw_deg = 0; in.now_ms = 0; ctrl_start(&C, &P, &in);
  int prevc = 0, wrongturn = 0;
  for (int k = 0; t < 400; k++, t += DT) {
    /* sensors */
    double c = cos(th), s = sin(th);
    double sxl = x + c * SENS_FWD - s * HALF_W, syl = y + s * SENS_FWD + c * HALF_W;
    double sxr = x + c * SENS_FWD + s * HALF_W, syr = y + s * SENS_FWD - c * HALF_W;
    if (!side_luna && k % 33 == 0) {                  /* VL53L0X: 2 m max, 33 ms */
      double dl = ray(sxl, syl, th + M_PI / 2, 2.0), dr = ray(sxr, syr, th - M_PI / 2, 2.0);
      tofL = dl >= 2.0 ? 8190 : (float)(dl * 1000 * (1 + 0.02 * gauss()));
      tofR = dr >= 2.0 ? 8190 : (float)(dr * 1000 * (1 + 0.02 * gauss()));
    }
    if (side_luna && k % 30 == 10) {                  /* TF-Luna x3 round robin: each side every 30 ms, 0.2..8 m, saturated below 0.2 m -> 150 */
      double dl = ray(sxl, syl, th + M_PI / 2, 8.0), dr = ray(sxr, syr, th - M_PI / 2, 8.0);
      tofL = dl >= 8.0 ? 8190 : dl < 0.2 ? 150 : (float)(dl * 1000 + 20 * gauss());
      tofR = dr >= 8.0 ? 8190 : dr < 0.2 ? 150 : (float)(dr * 1000 + 20 * gauss());
    }
    if (k % 10 == 0) { double df = ray(x + c * (SENS_FWD + 0.01), y + s * (SENS_FWD + 0.01), th, 8.0); luna = (df < 0.2 || df >= 8.0) ? 0 : (float)(df * 100 + 2 * gauss()); }
    yaw_meas += 0; /* gyro integrates true rate + bias below */
    /* controller at 100 Hz */
    if (k % 10 == 0) {
      int lp, rp;
      in.left_mm = tofL; in.right_mm = tofR; in.front_cm = luna; in.yaw_deg = (float)(yaw_meas * 180 / M_PI); in.now_ms = (uint32_t)(t * 1000);
      ctrl_step(&C, &P, &in, &lp, &rp);
      tl = lp; tr = rp;
      if (csv && k % 50 == 0) fprintf(csv, "%.2f,%.3f,%.3f,%.1f,%.0f,%.0f,%.0f,%s\n", t, x, y, th * 180 / M_PI, tofL, tofR, luna, ctrl_state_name(C.st));
    }
    /* motors: first-order lag */
    vl += (tl / 1000.0 * VMAX - vl) * DT / TAU; vr += (tr / 1000.0 * VMAX - vr) * DT / TAU;
    double v = (vl + vr) / 2, w = (vr - vl) / TRACK;
    x += v * cos(th) * DT; y += v * sin(th) * DT; th += w * DT;
    yaw_meas += (w + gyro_bias * 0.02) * DT;              /* residual bias after calibration */
    /* clearance */
    double mc = 9; for (int i = 0; i < nW; i++) { double d = segdist(x + cos(th) * 0.05, y + sin(th) * 0.05, &W[i]); if (d < mc) mc = d; }
    if (mc - R_CAR < minclear) minclear = mc - R_CAR;
    if (mc < R_CAR) { printf("CRASH t=%.2f x=%.2f y=%.2f state=%s corners=%d\n", t, x, y, ctrl_state_name(C.st), C.corners); if (csv) fclose(csv); return 1; }
    /* lap detection: travelled most of the perimeter, 4 corners, and back on the bottom corridor past the start */
    dist += fabs(v) * DT;
    if (C.corners != prevc) { if (C.dir != (cwlap ? -1 : 1)) wrongturn++; prevc = C.corners; }
    if (C.corners >= 4 && dist > 0.9 * 2 * ((OUT_W - cw) + (OUT_H - cw))) armed = 1;
    if (armed && y < cw && (cwlap ? x < startx : x > startx) && lap_t < 0) { lap_t = t; laps = 1; break; }
    if (C.corners > 8) { printf("TOO MANY TURNS t=%.1f corners=%d x=%.2f y=%.2f\n", t, C.corners, x, y); if (csv) fclose(csv); return 3; }
  }
  if (csv) fclose(csv);
  double perim = 2 * ((OUT_W - cw) + (OUT_H - cw));
  int ok = laps && !wrongturn && C.corners == 4;
  if (ok) printf("LAP OK  %s width=%.1fm base=%.0f lap=%.1fs (%.2f m/s avg over %.1f m) corners=%d min_clearance=%.0fmm\n", cwlap ? "CW " : "CCW", cw, P.base, lap_t, perim / lap_t, perim, C.corners, minclear * 1000);
  else printf("FAIL    %s width=%.1fm base=%.0f corners=%d wrong_turns=%d t=%.0fs min_clearance=%.0fmm state=%s\n", cwlap ? "CW " : "CCW", cw, P.base, C.corners, wrongturn, t, minclear * 1000, ctrl_state_name(C.st));
  return ok ? 0 : 2;
}
