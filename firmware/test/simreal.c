/* Autonomous lap in the REAL 2nd-floor corridor: walls rebuilt from the manual lap log (test/mkworld.py), car model with the
 * measured floor speed (1.15 * (cmd - 310) mm/s, wheels stop below 310), TF-Luna x3 round robin, gyro with scale error.
 * The controller is the firmware's control.c with the firmware defaults (course map on), plus the field commands below.
 *
 * Build: gcc -O2 -Iinc test/simreal.c src/control.c -lm -o test/simreal.exe
 * Usage: simreal.exe world.txt base [options]
 *   spd=F     real speed / estimated speed (battery, floor): 0.8 = car 20 % slower than the firmware thinks
 *   imb=F     wheel imbalance left vs right after trim, e.g. 0.03 = left 3 % faster (car drifts right)
 *   gs=F      gyro scale error, 1.01 = gyro reads 1 % too much
 *   y0=M      start offset to the left (m), h0=DEG start heading error, seed=N, mfin=M (default 33), csv=FILE
 *   cut=0|1, clen=MM, copen=MM, tspd=N, wide=MM, map=0|1
 * Result line: "OK ..." or "FAIL reason ..." and the corner positions compared with the human corners. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "control.h"

typedef struct { double x1, y1, x2, y2; } seg_t;
static seg_t *S; static int nS; static char *OB;   /* OB[i]: short piece (possible obstacle), not a wall */
static int *cand; static int nC;
static double hx[16], hy[16]; static int nH;

static double ray(double x, double y, double a, double maxd) {
  double dx = cos(a), dy = sin(a), best = maxd;
  for (int k = 0; k < nC; k++) {
    const seg_t *w = &S[cand[k]];
    double ex = w->x2 - w->x1, ey = w->y2 - w->y1, den = dx * ey - dy * ex;
    if (fabs(den) < 1e-12) continue;
    double t = ((w->x1 - x) * ey - (w->y1 - y) * ex) / den, u = ((w->x1 - x) * dy - (w->y1 - y) * dx) / den;
    if (t > 0 && u >= -0.02 && u <= 1.02 && t < best) best = t;
  }
  return best;
}
static double segdist(double px, double py, const seg_t *s) {
  double ex = s->x2 - s->x1, ey = s->y2 - s->y1, L2 = ex * ex + ey * ey, t = L2 > 0 ? ((px - s->x1) * ex + (py - s->y1) * ey) / L2 : 0;
  if (t < 0) t = 0;
  if (t > 1) t = 1;
  return hypot(px - (s->x1 + t * ex), py - (s->y1 + t * ey));
}
static void refresh(double x, double y) {   /* walls within 9 m */
  nC = 0;
  for (int i = 0; i < nS; i++) {
    double mx = fmin(S[i].x1, S[i].x2) - 9, Mx = fmax(S[i].x1, S[i].x2) + 9, my = fmin(S[i].y1, S[i].y2) - 9, My = fmax(S[i].y1, S[i].y2) + 9;
    if (x > mx && x < Mx && y > my && y < My) cand[nC++] = i;
  }
}
static double gauss(void) { double u = (rand() + 1.0) / (RAND_MAX + 2.0), v = (rand() + 1.0) / (RAND_MAX + 2.0); return sqrt(-2 * log(u)) * cos(2 * M_PI * v); }
static double opt(int argc, char **argv, const char *k, double def) {
  size_t n = strlen(k);
  for (int i = 3; i < argc; i++) if (!strncmp(argv[i], k, n) && argv[i][n] == '=') return atof(argv[i] + n + 1);
  return def;
}
static const char *opts(int argc, char **argv, const char *k) {
  size_t n = strlen(k);
  for (int i = 3; i < argc; i++) if (!strncmp(argv[i], k, n) && argv[i][n] == '=') return argv[i] + n + 1;
  return NULL;
}
static double wheel(double cmd) {   /* measured floor speed, m/s */
  double a = fabs(cmd), v = a > 310 ? 1.15 * (a - 310) / 1000 : 0;
  return cmd < 0 ? -v : v;
}

int main(int argc, char **argv) {
  if (argc < 3) { puts("simreal.exe world.txt base [spd= imb= gs= y0= h0= seed= mfin= csv= cut= clen= copen= tspd= wide= map=]"); return 9; }
  FILE *f = fopen(argv[1], "r"); if (!f) { puts("no world"); return 9; }
  S = malloc(sizeof(seg_t) * 20000); OB = malloc(20000); cand = malloc(sizeof(int) * 20000);
  char line[200]; double sx = 0, sy = 0, sth = 0;
  while (fgets(line, sizeof line, f)) {
    seg_t s;
    if (sscanf(line, "seg %lf %lf %lf %lf", &s.x1, &s.y1, &s.x2, &s.y2) == 4 && nS < 20000) { OB[nS] = 0; S[nS++] = s; }
    else if (sscanf(line, "obs %lf %lf %lf %lf", &s.x1, &s.y1, &s.x2, &s.y2) == 4 && nS < 20000) { OB[nS] = 1; S[nS++] = s; }
    else if (sscanf(line, "turn %lf %lf", &hx[nH], &hy[nH]) == 2 && nH < 16) nH++;
    else sscanf(line, "start %lf %lf %lf", &sx, &sy, &sth);
  }
  fclose(f);
  ctrl_param_t P; ctrl_defaults(&P);
  P.base = (float)atof(argv[2]);
  P.open_mm = 3000; P.wall_mm = 900; P.open_side = +1;   /* firmware with 3 Lunas (main.c sensors_init) */
  P.wall_mm = (float)opt(argc, argv, "wall", P.wall_mm);
  P.steer_cut = (float)opt(argc, argv, "scut", P.steer_cut);
  int cw = (int)opt(argc, argv, "cw", 0);
  if (cw) ctrl_set_course(&P, 1);                         /* CW lap. cw=1: CCW-built world, same start facing the other way; cw=2: world built from a CW lap */
  if (opt(argc, argv, "mir", 0)) P.mirror = 1;              /* test: CCW table, mirrored controller (mirrored world) */
  P.lane_mm = (float)opt(argc, argv, "lane", P.lane_mm);
  P.kw = (float)opt(argc, argv, "kw", P.kw);
  P.spd_k = (float)opt(argc, argv, "spdk", P.spd_k);
  P.map_fin_mm = (float)(opt(argc, argv, "mfin", P.map_fin_mm / 1000) * 1000);
  P.cut_on = (int)opt(argc, argv, "cut", P.cut_on);
  P.corner_len_mm = (float)opt(argc, argv, "clen", P.corner_len_mm);
  P.corner_open_mm = (float)opt(argc, argv, "copen", P.corner_open_mm);
  P.turn_speed = (float)opt(argc, argv, "tspd", P.turn_speed);
  P.wide_mm = (float)opt(argc, argv, "wide", P.wide_mm);
  P.map_on = (int)opt(argc, argv, "map", P.map_on);
  double spd = opt(argc, argv, "spd", 1.0), imb = opt(argc, argv, "imb", 0), gsc = opt(argc, argv, "gs", 1.0);
  srand((unsigned)opt(argc, argv, "seed", 1));
  double drop = opt(argc, argv, "drop", 0); int nofront = (int)opt(argc, argv, "nofront", 0);
  const char *csvn = opts(argc, argv, "csv"); FILE *csv = csvn ? fopen(csvn, "w") : NULL;
  if (csv) fprintf(csv, "t,x,y,th,L,R,F,state,yaw,ref,off,lp,rp\n");

  /* TRACK: effective track of the skid-steered 4WD car, fitted to the 2026-12-15 lap (0.1 deg/s yaw per motor-command unit
     of left/right difference; the wheel spacing 0.13 m turned the sim car 5x faster than the real one) */
  const double TRACK = opt(argc, argv, "track", 0.66), TAU = opt(argc, argv, "tau", 0.08), TRACKP = opt(argc, argv, "trackp", 0.66), DT = 0.001, SENS_FWD = 0.11, HALF_W = 0.05, R_CAR = 0.10;
  if (cw == 1) { sth += 180; for (int i = 0; i < nH / 2; i++) { double a = hx[i], b = hy[i]; hx[i] = hx[nH - 1 - i]; hy[i] = hy[nH - 1 - i]; hx[nH - 1 - i] = a; hy[nH - 1 - i] = b; } }
  double th0 = sth * M_PI / 180 + opt(argc, argv, "h0", 0) * M_PI / 180, y0 = opt(argc, argv, "y0", 0);
  double fwd = opt(argc, argv, "fwd", 0);   /* start this far ahead of the usual start spot (m) */
  double x = sx - sin(th0) * y0 + cos(th0) * fwd, y = sy + cos(th0) * y0 + sin(th0) * fwd, th = th0, vl = 0, vr = 0, yaw = 0;
  double bias = opt(argc, argv, "bias", 0.05 * gauss()) * M_PI / 180;   /* residual gyro bias after cal, dps */
  ctrl_t C = {0}; ctrl_in_t in = {0};
  float tofL = 8190, tofR = 8190, front = 0; int tl = 0, tr = 0;
  in.left_mm = 8190; in.right_mm = 8190; in.yaw_deg = 0; in.now_ms = 0; ctrl_start(&C, &P, &in);
  double t = 0, dist = 0, minclear = 9, minobs = 9; int nwarn = 0, inobs = 0;
  double kx0 = opt(argc, argv, "kx0", 0), kx1 = opt(argc, argv, "kx1", 0), ky0 = opt(argc, argv, "ky0", 0), ky1 = opt(argc, argv, "ky1", 0);
  double qx0 = opt(argc, argv, "qx0", 0), qx1 = opt(argc, argv, "qx1", 0), qy0 = opt(argc, argv, "qy0", 0), qy1 = opt(argc, argv, "qy1", 0);   /* 2nd keep-out (CW corner 4 chair) */
  double margin = opt(argc, argv, "margin", 0), arcclr[8] = {9, 9, 9, 9, 9, 9, 9, 9};   /* margin: closer than this to a wall counts as a crash (near miss) */
  double cx[16], cy[16]; int nc = 0, prevc = 0, wrong = 0, slot = 0;
  refresh(x, y);
  for (int k = 0; t < 600; k++, t += DT) {
    if (k % 200 == 0) refresh(x, y);
    double c = cos(th), s = sin(th);
    if (k % 10 == 0) {                               /* one Luna per 10 ms, round robin front / left / right */
      if (slot == 0) { double d = ray(x + c * (SENS_FWD + 0.01), y + s * (SENS_FWD + 0.01), th, 8.0); front = (d < 0.2 || d >= 8.0) ? 0 : (float)(d * 100 + 2 * gauss()); }
      if (slot == 1) { double d = ray(x + c * SENS_FWD - s * HALF_W, y + s * SENS_FWD + c * HALF_W, th + M_PI / 2, 8.0); tofL = d >= 8.0 ? 8190 : d < 0.2 ? 150 : (float)(d * 1000 + 20 * gauss()); }
      if (slot == 2) { double d = ray(x + c * SENS_FWD + s * HALF_W, y + s * SENS_FWD - c * HALF_W, th - M_PI / 2, 8.0); tofR = d >= 8.0 ? 8190 : d < 0.2 ? 150 : (float)(d * 1000 + 20 * gauss()); }
      /* real TF-Luna glitches (2026-12-13 logs): a reading now and then is lost (side 8190 / front 0); nofront=1: front sensor dead */
      if (drop > 0 && rand() < drop * RAND_MAX) { if (slot == 0) front = 0; else if (slot == 1) tofL = 8190; else tofR = 8190; }
      if (nofront) front = 0;
      slot = (slot + 1) % 3;
      int lp, rp;
      in.left_mm = tofL; in.right_mm = tofR; in.front_cm = front; in.yaw_deg = (float)(yaw * 180 / M_PI); in.now_ms = (uint32_t)(t * 1000);
      ctrl_step(&C, &P, &in, &lp, &rp);
      tl = lp; tr = rp;
      if (csv && k % 50 == 0) fprintf(csv, "%.2f,%.3f,%.3f,%.1f,%.0f,%.0f,%.0f,%s,%.1f,%.1f,%.1f,%d,%d\n", t, x, y, th * 180 / M_PI, tofL, tofR, front, ctrl_state_name(C.st), in.yaw_deg, C.heading_ref, C.offset, lp, rp);
      if (C.st == ST_STOP) break;
    }
    vl += (wheel(tl) * spd * (1 + imb) - vl) * DT / TAU; vr += (wheel(tr) * spd * (1 - imb) - vr) * DT / TAU;
    /* 2026-12-16 lap: with one side stopped (1000 / 0) the real car turns ~200 deg/s, twice what TRACK gives: the stopped side
       acts as a pivot. trackp = effective track with one side stopped, blended into TRACK as the slow side speeds up */
    double vmx = fabs(vl) > fabs(vr) ? fabs(vl) : fabs(vr), vmn = fabs(vl) > fabs(vr) ? fabs(vr) : fabs(vl);
    double rr = vmx > 0.01 ? vmn / vmx : 1, Teff = TRACKP + (TRACK - TRACKP) * (rr / 0.3 < 1 ? rr / 0.3 : 1);
    double v = (vl + vr) / 2, w = (vr - vl) / Teff;
    x += v * c * DT; y += v * s * DT; th += w * DT; dist += fabs(v) * DT;
    yaw += (w * gsc + bias) * DT;
    if (k % 5 == 0) {
      double mc = 9, mo = 9; for (int i = 0; i < nC; i++) { double d = segdist(x + c * 0.05, y + s * 0.05, &S[cand[i]]); if (OB[cand[i]]) { if (d < mo) mo = d; } else if (d < mc) mc = d; }
      if (mo - R_CAR < minobs) minobs = mo - R_CAR;
      if (mo < R_CAR) { if (!inobs) { nwarn++; printf("  warn: touches a short piece (door frame / object?) at (%.1f, %.1f) t=%.1f\n", x, y, t); } inobs = 1; } else inobs = 0;
      if (mc - R_CAR < minclear) minclear = mc - R_CAR;
      if ((C.st == ST_ARC || C.st == ST_TURN || C.st == ST_SETTLE) && C.corners < 8 && mc - R_CAR < arcclr[C.corners]) arcclr[C.corners] = mc - R_CAR;
      /* keep-out box the sensors cannot see (CW corner 1: a chair seat above the Lunas, 2026-12-15: the car ran under it
         and hit its edge when it turned late). kx0..kx1, ky0..ky1 in world metres, the car body must stay out */
      if (qx1 > qx0 && x + R_CAR > qx0 && x - R_CAR < qx1 && y + R_CAR > qy0 && y - R_CAR < qy1) { printf("FAIL crash t=%.1f at (%.1f, %.1f) state=%s corners=%d travel=%.0f m keepout2\n", t, x, y, ctrl_state_name(C.st), C.corners, dist); if (csv) fclose(csv); return 1; }
      if (kx1 > kx0 && x + R_CAR > kx0 && x - R_CAR < kx1 && y + R_CAR > ky0 && y - R_CAR < ky1) { printf("FAIL crash t=%.1f at (%.1f, %.1f) state=%s corners=%d travel=%.0f m keepout\n", t, x, y, ctrl_state_name(C.st), C.corners, dist); if (csv) fclose(csv); return 1; }
      if (mc < R_CAR + (dist > 3 ? margin : 0)) { printf("FAIL crash t=%.1f at (%.1f, %.1f) state=%s corners=%d travel=%.0f m\n", t, x, y, ctrl_state_name(C.st), C.corners, dist); if (csv) fclose(csv); return 1; }
    }
    if ((C.st == ST_TURN || C.st == ST_ARC) && C.phase != 2 && C.corners == prevc && nc == prevc && nc < 16) { cx[nc] = x; cy[nc] = y; nc++; if (C.dir != 1) wrong++; }
    if (C.corners != prevc) prevc = C.corners;
    if (C.corners > 6) { printf("FAIL too-many-turns t=%.1f at (%.1f, %.1f)\n", t, x, y); if (csv) fclose(csv); return 3; }
  }
  if (csv) fclose(csv);
  double home = hypot(x - sx, y - sy);
  int ok = C.st == ST_STOP && C.corners == 4 && !wrong && home < 5;
  printf("%s base=%.0f spd=%.2f imb=%+.2f gs=%.3f lap=%.1fs travel=%.0fm corners=%d stop %.1fm from start, min_clear=%.0fmm obj_warn=%d |", ok ? "OK  " : "FAIL",
         P.base, spd, imb, gsc, t, dist, C.corners, home, minclear * 1000, nwarn);
  for (int i = 0; i < nc && i < nH; i++) printf(" c%d %+.1fm", i + 1, hypot(cx[i] - hx[i], cy[i] - hy[i]) * ((cx[i] - hx[i]) * cos(i * M_PI / 2) + (cy[i] - hy[i]) * sin(i * M_PI / 2) < 0 ? -1 : 1));
  printf(" clr");
  for (int i = 0; i < 4; i++) printf(" %.0f", arcclr[i] * 1000);
  if (!ok) printf("  state=%s", ctrl_state_name(C.st));
  printf("\n");
  return ok ? 0 : 2;
}
