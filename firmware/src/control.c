#include "control.h"
#include "course_2f.h"      /* CCW lap: 4 left corners (taught) */
#include "course_2f_cw.h"   /* CW lap: 4 right corners (the CCW lap driven backwards, mirrored: test/revlog.py) */

/* course tables. The CW lap runs the same controller in a mirrored frame (left <-> right, yaw negated, motors swapped),
   so both tables are "left corner" tables */
typedef struct {
  const float *const *tab; const short *const *l, *const *r; const int *len;
  const float *open, *ref, *lo, *hi; float fin; int count; const float *clen;
} course_t;
/* per-corner decision length (mm of inner opening, 0 = corner_len_mm). CW corner 1 (2026-12-15 lap): the person cuts the
   lobby diagonally from the opening on, deciding 2 m later put the car's diagonal into the objects in the lobby (sim) */
static const float CLEN_CCW[5] = { 0, 0, 0, 0, 0 };
#ifndef HOLD_PULL
#define HOLD_PULL 0
#endif
#ifndef LANE_MM
#define LANE_MM 0
#endif
#ifndef FRONT_SLOW
#define FRONT_SLOW 140
#endif
#ifndef REALIGN_K
#define REALIGN_K 0.3f
#endif
#ifndef CW_ODO_CLEN0
#define CW_ODO_CLEN0 1100.0f
#endif
#ifndef CW_CLEN4
#define CW_CLEN4 1100
#endif
#ifndef CW_C1_K
#define CW_C1_K 1.0f
#endif
#ifndef CW_CLEN0
#define CW_CLEN0 800
#endif
/* CW lap, yaw method (2026-12-16, after the CW lap where the taught path turned 80 deg, swung back to 50 and hit a wall):
   like the person's manual lap, each corner is two yaw turns. Turn to CW_A* deg (wheels CW_TO / CW_TI), hold that heading,
   and when the wall ahead is within CW_F2 cm (or after CW_D* mm) turn the rest to 90 deg, then follow the corridor again */
#ifndef CW_YAW
#define CW_YAW 1
#endif
#ifndef CW_TO
#define CW_TO 1000.0f
#endif
#ifndef CW_TI
#define CW_TI 0.0f
#endif
#ifndef CW_TI2
#define CW_TI2 0.0f
#endif
#ifndef CW_F2
#define CW_F2 135.0f
#endif
#ifndef CW_A1
#define CW_A1 45
#endif
#ifndef CW_A2
#define CW_A2 42
#endif
#ifndef CW_A3
#define CW_A3 20
#endif
#ifndef CW_A4
#define CW_A4 26
#endif
#ifndef CW_D1
#define CW_D1 12000
#endif
#ifndef CW_D2
#define CW_D2 2500
#endif
#ifndef CW_D3
#define CW_D3 4000
#endif
#ifndef CW_D4
#define CW_D4 9000
#endif
#ifndef CW_F2_1
#define CW_F2_1 110.0f
#endif
#ifndef CW_F2_4
#define CW_F2_4 100.0f
#endif
#ifndef CW_B1_DEG
#define CW_B1_DEG 80
#endif
#ifndef CW_B1_MM
#define CW_B1_MM 3000
#endif
#ifndef CW_FIN_ADD
#define CW_FIN_ADD 0
#endif
#ifndef CW_DMIN
#define CW_DMIN 300
#endif
/* CCW lap, the same yaw method (2026-12-16): angles and lengths from the taught CCW paths (inc/course_2f.h) */
#ifndef LY_ON
#define LY_ON 1
#endif
#ifndef L_A1
#define L_A1 56
#endif
#ifndef L_A2
#define L_A2 60
#endif
#ifndef L_A3
#define L_A3 55
#endif
#ifndef L_A4
#define L_A4 35
#endif
#ifndef L_D1
#define L_D1 7000
#endif
#ifndef L_D2
#define L_D2 4500
#endif
#ifndef L_D3
#define L_D3 3000
#endif
#ifndef L_D4
#define L_D4 9000
#endif
#ifndef L_F1
#define L_F1 120
#endif
#ifndef L_F2
#define L_F2 120
#endif
#ifndef L_F3
#define L_F3 120
#endif
#ifndef L_F4
#define L_F4 120
#endif
#ifndef YDIST_L
#define YDIST_L 1
#endif
#ifndef YDIST_R
#define YDIST_R 0
#endif
#ifndef L_P1_DEG
#define L_P1_DEG 0
#endif
#ifndef L_P1_MM
#define L_P1_MM 2500
#endif
#ifndef L_P1_F
#define L_P1_F 100
#endif
#ifndef L_MASK
#define L_MASK 14
#endif
static const int YMASK[2] = { L_MASK, 15 };   /* which corners use the yaw method (bit k = corner k + 1) */
static const int YDIST[2] = { YDIST_L, YDIST_R };   /* count the next leg from where the taught path would have ended (the windows were made that way) */
static const float YA[2][4] = { { L_A1, L_A2, L_A3, L_A4 }, { CW_A1, CW_A2, CW_A3, CW_A4 } };
static const float YD[2][4] = { { L_D1, L_D2, L_D3, L_D4 }, { CW_D1, CW_D2, CW_D3, CW_D4 } };
#ifndef CW_F2_3
#define CW_F2_3 CW_F2
#endif
#ifndef YOUT_MASK
#define YOUT_MASK 8   /* CCW corner 4 only: on corner 3 the early second turn hit the next corridor */
#endif
static const float YF[2][4] = { { L_F1, L_F2, L_F3, L_F4 }, { CW_F2_1, CW_F2, CW_F2_3, CW_F2_4 } };
#ifndef CW_CLEN3
#define CW_CLEN3 1300
#endif
static const float CLEN_CW[5] = { CW_CLEN0, 0, 0, CW_CLEN3, CW_CLEN4 };   /* [3] = corner 4 (2026-12-16 lap: decided 3.5 m after the wall ended, 1.2 m before a chair) */
#ifndef ARC0_SMOOTH
#define ARC0_SMOOTH 3
#endif
/* CCW corner 1, the taught heading path smoothed over 5 steps (2026-12-16 lap: the car swung 79 -> 58 -> 38 -> 82 -> 108 deg in it) */
static const float arc0s[] = { 51.5, 60.8, 59.4, 59.8, 60.6, 58.8, 56.7, 57.2, 58.1, 57.4, 56.8, 57.2, 60.2, 64.9, 69.0, 73.2, 76.3, 77.4, 76.3, 78.1, 79.7, 81.5, 83.3, 84.8, 85.6, 86.0, 90.0 };
#ifndef A3_RMIN
#define A3_RMIN 13
#endif
#ifndef A3_ROUT
#define A3_ROUT 900
#endif
#ifndef A3_1
#define A3_1 64.0f
#endif
#ifndef A3_2
#define A3_2 87.0f
#endif
#ifndef A3_3
#define A3_3 87.0f
#endif
#ifndef A3_N1
#define A3_N1 20
#endif
#ifndef A3_N2
#define A3_N2 18
#endif
/* ARC0_SMOOTH 3 (2026-12-16, the person: "turn a few times and go straight"): corner 1 as three straight legs,
   built at start from A3_1 / A3_2 / A3_3 (deg) switching at entries A3_N1 / A3_N2, then 87 and 90 */
static float arc0q[27];
static void arc0q_init(void) { for (int i = 0; i < 27; i++) arc0q[i] = i < A3_N1 ? A3_1 : i < A3_N2 ? A3_2 : i < 24 ? A3_3 : i < 26 ? 87.0f : 90.0f; }
static const float arc0m[] = { 51.5, 60.8, 60.8, 60.8, 60.8, 60.8, 60.8, 60.8, 60.8, 60.8, 60.8, 60.8, 60.8, 64.9, 69.0, 73.2, 76.3, 77.4, 77.4, 78.1, 79.7, 81.5, 83.3, 84.8, 85.6, 86.0, 90.0 };   /* same, never turning back */
static const course_t COURSE[2] = {
  { ARC_TAB, ARC_L, ARC_R, ARC_LEN, MAP_OPEN, ARC_REF, MAP_LO, MAP_HI, MAP_FIN_MM, ARC_COUNT, CLEN_CCW },
  { CW_ARC_TAB, CW_ARC_L, CW_ARC_R, CW_ARC_LEN, CW_MAP_OPEN, CW_ARC_REF, CW_MAP_LO, CW_MAP_HI, CW_MAP_FIN_MM, CW_ARC_COUNT, CLEN_CW },
};
#include <math.h>

#ifndef KW
#define KW 0.04f
#endif
#ifndef MAXOFF
#define MAXOFF 12
#endif
#ifndef KH
#define KH 20.0f
#endif
#ifndef KR
#define KR 2.0f
#endif
#ifndef SW_MAX
#define SW_MAX 1200.0f
#endif
#ifndef OUT_MM
#define OUT_MM 650.0f
#endif
#ifndef OUT_K
#define OUT_K 0.05f
#endif
#ifndef FR_CM
#define FR_CM 100.0f
#endif
#ifndef ARC_EDEG
#define ARC_EDEG 5.0f
#endif
#ifndef ARC_EK
#define ARC_EK 30.0f
#endif
#ifndef ARC_SLOW_CM
#define ARC_SLOW_CM 140.0f
#endif
#ifndef ARC_AK
#define ARC_AK 0.3f
#endif
#ifndef ARC_AMAX
#define ARC_AMAX 8.0f
#endif
#ifndef YPUSH_R
#define YPUSH_R 700.0f
#endif
#ifndef YPUSH_L
#define YPUSH_L 900.0f
#endif
#ifndef BLOCK_HERR
#define BLOCK_HERR 3.0f
#endif
#ifndef YOUT1_MM
#define YOUT1_MM 0
#endif
#ifndef YOUT1_DMIN
#define YOUT1_DMIN 5000
#endif
#ifndef YOUT_MM
#define YOUT_MM 700
#endif
#ifndef CW_START_HOLD
#define CW_START_HOLD 2000
#endif
#ifndef START_HOLD
#define START_HOLD 0
#endif
#ifndef INNER_ANY
#define INNER_ANY 900
#endif
static float clampf(float v, float lo, float hi) { return v < lo ? lo : v > hi ? hi : v; }
static float wrap180(float a) { while (a > 180) a -= 360; while (a < -180) a += 360; return a; }

void ctrl_defaults(ctrl_param_t *p) {
  p->base = 1000; p->kw = KW; p->max_off_deg = MAXOFF; p->kh = KH; p->kr = KR; p->ki = 2.0f;
  p->wall_mm = 450; p->open_mm = 1500; p->steer_max = 400; p->steer_cut = 0.5f; p->wide_mm = 3100; p->wide_keep_mm = 900; p->hold_mm = 8000; p->start_hold_mm = START_HOLD; p->realign_k = REALIGN_K;
  p->front_slow_cm = FRONT_SLOW; p->front_turn_cm = 75; p->align_deg = 25;
  p->turn_speed = 600; p->turn_inner = -0.2f; p->turn_lead_deg = 8;
  p->settle_ms = 600; p->turn_dir = 0;
  p->open_side = +1; p->corner_open_mm = 1500; p->corner_len_mm = 2000; p->corner_gap_mm = 15000; p->cross_mm = 5000; p->cross_skip_mm = 5000;
  p->spd_k = 1.175f;   /* 1.15 at trim 50; trim 5 gives the left wheel +4.5 % -> about +2 % speed */ p->spd_dead = 310; p->spd_vref = 6.09f; p->vbat = 0;   /* 2026-12-10 floor: 650 -> 0.39 m/s, 850 -> 0.655 m/s */
  /* course map from the 2026-12-10 lap log (850, CCW, 4 left corners): 24.2 / 45.3 / 53.3 / 40.5 m between corners */
  /* window 0 = start -> corner 1, window i = corner i -> next corner (window 4 = corner 4 -> corner 1 of the next lap:
     ~26 m to the crossing + ~24 m) */
  /* windows, legs and corner paths: inc/course_2f.h (test/genarcs.py from the manual lap) */
  /* 2026-12-11, fitted to the person's lap in the rebuilt 2nd floor (>= 0.5 m from every wall) */
  static const float deg[5] = { 0, 0, 0, 0, 0 }, dg[5] = { 0, 0, 0, 0, 0 };
  p->map_on = 1; p->map_arc = 1;   /* one lap, stop at the start ("mfin 0" = keep going) */
  p->cut_on = 0; p->cut_deg = 45;   /* off: in 2nd-floor lobbies the diagonal ends past the new corridor (sim: 0 of 16 laps, plain turn 16/16) */
  p->cut_deg = 45; p->cut_front_cm = 120; p->cut_min_mm = 300; p->cut_max_mm = 4000;
  for (int i = 0; i < MAP_MAX; i++) { p->map_deg[i] = i < 5 ? deg[i] : 0; p->map_diag[i] = i < 5 ? dg[i] : 0; }
  p->yaw_on[0] = LY_ON; p->yaw_on[1] = CW_YAW;
  p->lane_mm = LANE_MM; p->lane_min_mm = 500;
  ctrl_set_course(p, 0);
}
/* 0 = CCW lap (left corners), 1 = CW lap (right corners, mirrored) */
void ctrl_set_course(ctrl_param_t *p, int k) {
  k = k ? 1 : 0;
  const course_t *K = &COURSE[k];
  p->start_hold_mm = k ? CW_START_HOLD : START_HOLD;   /* CW start (sim stress, 2026-12-16): a post 0.6 m to the left at the start swung the car 13 deg toward a gate */
  p->course = k; p->mirror = k; p->map_n = K->count - 1; p->map_fin_mm = K->fin;
  for (int i = 0; i < MAP_MAX; i++) { p->map_lo[i] = i < K->count ? K->lo[i] : 0; p->map_hi[i] = i < K->count ? K->hi[i] : 1e9f; p->map_ref[i] = i < K->count ? K->ref[i] : 0; p->map_open[i] = i < K->count ? K->open[i] : 0; p->map_clen[i] = i < K->count ? K->clen[i] : 0; }
}
int ctrl_map_index(const ctrl_t *c, const ctrl_param_t *p) {
  int n = p->map_n < 1 ? 1 : p->map_n >= MAP_MAX ? MAP_MAX - 1 : p->map_n;
  return c->corners == 0 ? 0 : ((c->corners - 1) % n) + 1;
}
/* is a corner allowed here? */
static bool corner_window(const ctrl_t *c, const ctrl_param_t *p) {
  if (c->dist_mm < p->corner_gap_mm) return false;
  if (!p->map_on || p->map_n <= 0) return true;
  int k = ctrl_map_index(c, p);
  float sc = k == 0 ? 1.0f : c->odo;    /* after the first corner the speed model is checked: windows can be tight */
  return c->dist_mm >= p->map_lo[k] * sc && c->dist_mm <= p->map_hi[k] * sc;
}
void ctrl_start(ctrl_t *c, const ctrl_param_t *p, const ctrl_in_t *in) {
  arc0q_init();
  float yaw = p->mirror ? -in->yaw_deg : in->yaw_deg;
  c->st = ST_RUN; c->heading_ref = yaw; c->prev_yaw = yaw; c->rate = 0; c->offset = 0;
  c->t_state = in->now_ms; c->t_prev = in->now_ms; c->corners = 0; c->steer = 0; c->dir = 0; c->seen_l = c->seen_r = 0;
  c->v_cmd = 0; c->l_cmd = c->r_cmd = 0; c->dist_mm = 0; c->open_run_mm = 0; c->cross_end_mm = 0; c->phase = 0; c->diag_mm = 0; c->diag_goal_mm = 0; c->odo = 1; c->sbias = 0; c->out_l = c->out_r = 0; c->ok_l = c->ok_r = 0; c->al_gap = 0; c->cw = 0; c->cw_n = 0; c->cw_k = 0; c->gap_l = c->gap_r = 0; c->exit_l = 0; c->exit_r = 0; c->sw_l = c->sw_r = 0; c->cw_yaw = 0; c->ypost = 0; c->hold_left_mm = p->start_hold_mm;   /* start lobby (both courses): hold the start heading, set by the person, until a corridor */ c->al_n = -1; c->al_cnt = 0; c->t_block = 0;
}
static void begin_turn(ctrl_t *c, int dir, float deg, int phase, uint32_t now) {
  c->dir = dir; c->yaw_goal = c->heading_ref + deg * dir; c->phase = phase;
  c->st = ST_TURN; c->t_state = now; c->open_run_mm = 0;
}
static void corner_turn(ctrl_t *c, const ctrl_param_t *p, uint32_t now) {   /* opening corner confirmed */
  int k = ctrl_map_index(c, p);
  if (p->map_on && p->map_ref[k] > 0) {        /* odometry check against the recorded lap (battery, floor) */
    float cl = p->map_clen[k];
    if (p->course == 1 && k == 0 && cl > 0) cl = CW_ODO_CLEN0;   /* the odometry check keeps the length the CW map was tuned with */
    float early = cl > 0 && cl < p->corner_len_mm ? p->corner_len_mm - cl : 0;   /* ref was taken with the default decision length */
    float r = (c->dist_mm + early) / p->map_ref[k];
    r = r < 0.7f ? 0.7f : r > 1.4f ? 1.4f : r;
    if (!(p->yaw_on[p->course] && k > 0))   /* CW yaw method: the corners end elsewhere than the taught arcs, only the start leg is a fair check */
      c->odo = k == 0 ? r : 0.5f * (c->odo + r);
  }
  if (p->yaw_on[p->course] && k < 4 && ((YMASK[p->course] >> k) & 1)) {   /* two yaw turns, like the person */
    c->diag_goal_mm = YD[p->course][k] * c->odo; c->cw_yaw = 1; c->arc_k = k; c->offset = 0; c->yaw_d0 = c->dist_mm; c->ypost = 0;
    begin_turn(c, p->open_side, p->course == 1 && k == 0 && CW_B1_DEG > 0 ? CW_B1_DEG : YA[p->course][k], 1, now); return;
  }
  if (p->map_on && p->map_arc && p->map_deg[k] <= 1 && k < COURSE[p->course].count && COURSE[p->course].len[k] > 1) {   /* the person's line */
    c->arc_k = k; c->dir = p->open_side; c->diag_mm = 0; c->open_run_mm = 0; c->offset = 0; c->ypost = 0;
    c->st = ST_ARC; c->t_state = now; return;
  }
  if (p->map_on && p->map_deg[k] > 1 && p->map_deg[k] < 89) {
    c->diag_goal_mm = p->map_diag[k] * c->odo; begin_turn(c, p->open_side, p->map_deg[k], 1, now);
  }
  else if (p->cut_on && p->cut_deg > 5 && p->cut_deg < 85) { c->diag_goal_mm = p->cut_max_mm; begin_turn(c, p->open_side, p->cut_deg, 1, now); }
  else begin_turn(c, p->open_side, 90, 0, now);
}
void ctrl_stop(ctrl_t *c) { c->st = ST_STOP; }
const char *ctrl_state_name(ctrl_state_t s) {
  switch (s) { case ST_IDLE: return "IDLE"; case ST_RUN: return "RUN"; case ST_TURN: return "TURN"; case ST_SETTLE: return "SETTLE"; case ST_DIAG: return "DIAG"; case ST_ARC: return "ARC"; default: return "STOP"; }
}

/* wall error -> heading offset (deg, + = aim left). Left wall farther than wanted / we are right of centre -> aim left */
static float wall_offset(ctrl_t *c, const ctrl_param_t *p, const ctrl_in_t *in) {
  bool lv = in->left_mm < p->open_mm, rv = in->right_mm < p->open_mm;
  float err;
  if (lv && rv) c->sw_l = c->sw_r = 0;
  if (lv && rv && in->left_mm + in->right_mm > p->wide_mm) {    /* lobby: centring would drift out and clip the wall where it ends */
    if (in->left_mm < in->right_mm) err = in->left_mm - p->wide_keep_mm; else err = p->wide_keep_mm - in->right_mm;
  }
  else if (lv && rv) {                                          /* keep the centre, lane_mm toward the inner side (shorter lap) */
    float lane = p->lane_mm, room = (in->left_mm + in->right_mm) * 0.5f - p->lane_min_mm;
    if (lane > room) lane = room;
    if (lane < 0) lane = 0;
    err = (in->left_mm - in->right_mm) * 0.5f + lane * (float)p->open_side;
  }
  /* one wall only (start lobby, a door, a lobby side): keep the distance it was first seen at (wall_mm .. SW_MAX), not pull
     in to wall_mm. 2026-12-15: pulling to 45 cm swung the car +-10 deg at the start and 30 cm past the lobby pillar (sim) */
  else if (lv) { if (!c->sw_l) c->sw_l = clampf(in->left_mm, p->wall_mm, SW_MAX); c->sw_r = 0; err = in->left_mm - c->sw_l; }
  else if (rv) { if (!c->sw_r) c->sw_r = clampf(in->right_mm, p->wall_mm, SW_MAX); c->sw_l = 0; err = c->sw_r - in->right_mm; }
  else { c->sw_l = c->sw_r = 0; return 0; }                     /* no wall: hold the corridor heading */
  return clampf(p->kw * err, -p->max_off_deg, p->max_off_deg);
}
static float heading_steer(ctrl_t *c, const ctrl_param_t *p, float target_deg, float yaw) {
  float e = wrap180(target_deg - yaw);
  /* auto trim (2026-12-13: the wheel balance changed with every fix, trim 5..80): a steady heading error = one side
     stronger. Learn it while the car follows its heading (small error, not turning hard) and add it everywhere */
  if (p->ki > 0 && e < 8.0f && e > -8.0f && c->rate < 40.0f && c->rate > -40.0f)
    c->sbias = clampf(c->sbias + p->ki * e * c->dt, -250.0f, 250.0f);
  return clampf(p->kh * e - p->kr * c->rate + c->sbias, -p->steer_max, p->steer_max);
}

void ctrl_step(ctrl_t *c, const ctrl_param_t *p, const ctrl_in_t *in_real, int *lpm_real, int *rpm_real) {
  /* CW lap: run the left-corner controller on the mirror image (left <-> right sensors, yaw negated, motors swapped) */
  ctrl_in_t mi = *in_real; const ctrl_in_t *in = in_real; int *lpm = lpm_real, *rpm = rpm_real;
  if (p->mirror) { mi.left_mm = in_real->right_mm; mi.right_mm = in_real->left_mm; mi.yaw_deg = -in_real->yaw_deg; in = &mi; lpm = rpm_real; rpm = lpm_real; }
  /* glitch filter: a lost echo next to a wall reads out of range and would look like an opening. The sensors are read
     every 30 ms and held in between, so out of range counts only after it lasted 70 ms (costs ~2 readings at a real opening) */
  ctrl_in_t g = *in;
  if (in->left_mm >= 8000) { if (!c->out_l) c->out_l = in->now_ms | 1; if (in->now_ms - c->out_l < 70 && c->ok_l > 0) g.left_mm = c->ok_l; }
  else { c->out_l = 0; c->ok_l = in->left_mm; }
  if (in->right_mm >= 8000) { if (!c->out_r) c->out_r = in->now_ms | 1; if (in->now_ms - c->out_r < 70 && c->ok_r > 0) g.right_mm = c->ok_r; }
  else { c->out_r = 0; c->ok_r = in->right_mm; }
  in = &g;
  float v = 0, s = 0, dt = (in->now_ms - c->t_prev) * 0.001f;
  if (dt > 0.0005f) { float r = wrap180(in->yaw_deg - c->prev_yaw) / dt; c->rate += (r - c->rate) * 0.5f; }
  c->prev_yaw = in->yaw_deg;
  c->dt = dt > 0 && dt < 0.2f ? dt : 0;
  if (in->left_mm < 2000) c->seen_l = in->now_ms;
  if (in->right_mm < 2000) c->seen_r = in->now_ms;
  float wl = fabsf(c->l_cmd) - p->spd_dead, wr = fabsf(c->r_cmd) - p->spd_dead;
  float vsc = p->spd_vref > 0 && p->vbat > 3.0f ? clampf(p->vbat / p->spd_vref, 0.7f, 1.5f) : 1.0f;   /* speed goes with the battery */
  float spd = p->spd_k * vsc * 0.5f * ((wl > 0 ? wl : 0) + (wr > 0 ? wr : 0)), step = spd * (dt < 0.2f ? dt : 0.2f);
  c->dist_mm += step;
  bool fv = in->front_cm > 0;
  switch (c->st) {
    case ST_RUN: {
      if (p->map_on && p->map_fin_mm > 0 && c->corners >= p->map_n && c->dist_mm >= (p->map_fin_mm + (p->yaw_on[p->course] && p->course == 1 ? CW_FIN_ADD : 0)) * c->odo) { c->st = ST_STOP; break; }   /* lap done (odometry-scaled like the corner windows: at 1.3x speed it stopped 5 m late) */
      v = p->base;
      if (fv && in->front_cm < p->front_slow_cm) {
        float k = (in->front_cm - p->front_turn_cm) / (p->front_slow_cm - p->front_turn_cm);
        v = p->base * clampf(0.45f + 0.55f * k, 0.45f, 1.0f);
        float vmin = p->spd_dead + 120;                         /* below the motor dead band the car just stops */
        if (v < vmin) v = p->base < vmin ? p->base : vmin;
      }
      /* side recess (2026-12-14 lap: an alcove on the left ~19 m after corner 2 read 1.6..2.5 m; the car followed the
         right wall at wall_mm and swung 20 deg). Between corner windows, a side suddenly farther than the remembered
         corridor width is a recess / door: steer as if that wall were still there (width - other side), up to 6 m */
      ctrl_in_t w = *in;
      if (c->cw_k != c->corners) { c->cw = 0; c->cw_n = 0; c->gap_l = c->gap_r = 0; c->cw_k = c->corners; }
      bool both = in->left_mm < p->open_mm && in->right_mm < p->open_mm && in->left_mm + in->right_mm < p->wide_mm;
      bool use = p->map_on && c->cw_n >= 20 && c->hold_left_mm <= 0 && !corner_window(c, p);
      float exl = c->cw - in->right_mm, exr = c->cw - in->left_mm;
      if (!use || (c->gap_l > 0 && in->right_mm >= p->open_mm) || (c->gap_l > 0 && (in->left_mm < exl + 250 || exl < 300))) c->gap_l = 0;
      if (!use || (c->gap_r > 0 && in->left_mm >= p->open_mm) || (c->gap_r > 0 && in->right_mm < exr + 250)) c->gap_r = 0;
      /* exl > 300: the other wall is a real corridor wall (CW start, sim: the width learnt between the feet at the start, 0.78 m,
         minus a lobby wall 2.9 m away put a phantom wall 20 cm to the left -> full turn into the lobby wall) */
      if (use && !c->gap_l && !c->gap_r && in->right_mm < p->open_mm && exl > 300 && in->left_mm > exl + 400) c->gap_l = step > 0 ? step : 1;
      /* only the inner side: an outer opening (corner-3 lobby) keeps the old inner-wall following, which sets up the corner (sim) */
      if (c->gap_l > 0) { c->gap_l += step; if (c->gap_l > 6000) { c->gap_l = 0; c->cw = 0; c->cw_n = 0; } else w.left_mm = exl > 200 ? exl : 200; }
      if (c->gap_r > 0) { c->gap_r += step; if (c->gap_r > 6000) { c->gap_r = 0; c->cw = 0; c->cw_n = 0; } else w.right_mm = exr > 200 ? exr : 200; }
      if (!c->gap_l && !c->gap_r && both) { float sum = in->left_mm + in->right_mm; c->cw = c->cw_n ? c->cw + 0.05f * (sum - c->cw) : sum; c->cw_n++; }
      float off = wall_offset(c, p, &w);
      if (c->hold_left_mm > 0) {                                /* just out of a lobby corner: walls here are lobby walls */
        bool corridor = in->left_mm < p->open_mm && in->right_mm < p->open_mm && in->left_mm + in->right_mm < p->wide_mm;
        c->hold_left_mm = corridor ? 0 : c->hold_left_mm - step;
        if (c->hold_left_mm > 0) {   /* but not into the inner wall: the person left the corner this far from it (CW 2nd corner, 2026-12-15 sim:
                                        the arc came out 0.9 m inside and ran into the end of the narrower corridor's wall) */
          float want = c->exit_l > 600 ? c->exit_l - 400 : 600;
          off = in->left_mm < want ? clampf(p->kw * (in->left_mm - want), -p->max_off_deg, 0) : in->right_mm < 600 ? clampf(p->kw * (600 - in->right_mm), 0, p->max_off_deg) : 0;
          /* and not far from it either when the person came out close to that wall (CW 1st corner, 2026-12-15 sim: the car came out
             0.5..0.9 m farther from it than the person and met the end of the narrower corridor's wall head on) */
          bool okl = c->exit_l > 0 && in->left_mm < 2500, okr = c->exit_r > 0 && in->right_mm < 2500;   /* a wall that is there now */
          bool nl = okl && (!okr || c->exit_l <= c->exit_r);   /* of those, the one the person was nearer to */
          float ex = nl ? c->exit_l : c->exit_r, rd = nl ? in->left_mm : in->right_mm;
          if (HOLD_PULL > 0 && off == 0 && (okl || okr) && ex > 0 && ex < 1500 && rd > ex + HOLD_PULL)
            off = (nl ? 1.0f : -1.0f) * clampf(p->kw * (rd - ex - HOLD_PULL), 0, p->max_off_deg);
        }
        /* a wall end ahead right after the corner (CW 2nd corner, sim: the arc came out 0.9 m inside, the corridor wall starts
           0.5 m further out than the lobby wall): steer to the open side before the front stop, not wait for a person */
        if (c->hold_left_mm > 0 && fv && in->front_cm < 90) off = (in->left_mm > in->right_mm ? 1.0f : -1.0f) * clampf(0.6f * (90 - in->front_cm), 0, 30.0f);
      }
      /* course map, inside a corner window and the inner side is opening: the corner is next. Following the other wall
         here only swings the car (the lobby edge reads 1.5..3 m), so hold the corridor heading into the corner */
      float copen = p->corner_open_mm;
      if (p->map_on && p->map_open[ctrl_map_index(c, p)] > 0) copen = p->map_open[ctrl_map_index(c, p)];   /* per corner, from the manual lap */
      if (p->map_on && p->open_side && corner_window(c, p) && (p->open_side > 0 ? in->left_mm : in->right_mm) > copen) off = 0;
      c->offset += (off - c->offset) * 0.3f;
      /* realign: in a plain corridor, sideways drift over a metre tells the corridor direction */
      bool corr2 = in->left_mm < p->open_mm && in->right_mm < p->open_mm && in->left_mm + in->right_mm < p->wide_mm && c->hold_left_mm <= 0;
      /* a door or a lost reading pauses the measurement, only 0.4 m without a plain corridor restarts it (2026-12-13 sim:
         restarting on every bad sample never finished a metre in corridor 2, the heading stayed 7 deg off -> crash) */
      if (corr2) c->al_gap = 0; else c->al_gap += step;
      if (p->realign_k > 0 && corr2 && c->st == ST_RUN) {
        float lat = (in->left_mm - in->right_mm) * 0.5f;      /* grows when the car moves right */
        if (c->al_n < 0) { c->al_s0 = c->dist_mm; c->al_lat0 = lat; c->al_yaw = 0; c->al_n = 0; }
        else {
          c->al_yaw += wrap180(in->yaw_deg - c->heading_ref) * step; c->al_n += step;
          float ds = c->dist_mm - c->al_s0;
          if (ds >= 1000 && c->al_n > 0) {
            float corr = c->heading_ref + c->al_yaw / c->al_n + atan2f(lat - c->al_lat0, ds) * 57.29578f;
            /* first metres of a new corridor: the gyro error of the whole corner is in there -> correct hard */
            bool first = c->al_cnt < 3;
            float d = clampf(wrap180(corr - c->heading_ref), first ? -10.0f : -3.0f, first ? 10.0f : 3.0f);
            c->heading_ref += (first ? 0.7f : p->realign_k) * d; c->al_cnt++;
            c->al_s0 = c->dist_mm; c->al_lat0 = lat; c->al_yaw = 0; c->al_n = 0;
          }
        }
      } else if (c->al_gap > 400 || c->st != ST_RUN) c->al_n = -1;
      s = heading_steer(c, p, c->heading_ref + c->offset, in->yaw_deg);
      bool aligned = wrap180(in->yaw_deg - c->heading_ref) < p->align_deg && wrap180(in->yaw_deg - c->heading_ref) > -p->align_deg;
      /* wide-lobby corner: the inner side stays open for corner_len_mm (a door is shorter), not right after the last corner */
      float inner = p->open_side > 0 ? in->left_mm : in->right_mm, outer = p->open_side > 0 ? in->right_mm : in->left_mm;
      /* crossing: both sides open together -> straight on. If the inner side has already been open for half the corner
         length, the outer side opening later is the far side of a corner lobby (lap log corner 3), not a crossing */
      /* with the course map the crossing is outside every corner window anyway, and a lobby whose far side is open
         (2nd floor corner 3 seen from the corridor centre) would look like a crossing: check only without the map */
      if (!p->map_on && inner > p->corner_open_mm && outer >= p->cross_mm && c->open_run_mm < 0.5f * p->corner_len_mm) c->cross_end_mm = c->dist_mm + p->cross_skip_mm;
      if (p->open_side && corner_window(c, p) && c->dist_mm >= c->cross_end_mm && inner > copen) { c->open_run_mm += step; c->dip_mm = 0; }
      else if (c->open_run_mm > 0 && corner_window(c, p) && (c->dip_mm += step) < 300) c->open_run_mm += step;   /* one short dip: still the lobby */
      else c->open_run_mm = 0;
      if (p->open_side && c->open_run_mm >= (p->map_on && p->map_clen[ctrl_map_index(c, p)] > 0 ? p->map_clen[ctrl_map_index(c, p)] : p->corner_len_mm) * (ctrl_map_index(c, p) ? c->odo : 1.0f) && aligned) { corner_turn(c, p, in->now_ms); break; }
      /* opening seen late (corner 3: a recess first, the real opening only ~1.1 m before the wall): wall ahead + inner side open -> the corner, now */
      if (p->open_side && corner_window(c, p) && c->open_run_mm > 0 && inner > copen && fv && in->front_cm < p->front_slow_cm && aligned) { corner_turn(c, p, in->now_ms); break; }
      /* distance estimate off (window missed, sim: lost readings at corner 1 -> odometry check wrong): a wall ahead with
         the inner side open, well past half of the expected leg, is the corner all the same */
      if (p->open_side && p->map_on && fv && in->front_cm < p->front_slow_cm && inner > copen && aligned && c->corners < p->map_n) {
        int k = ctrl_map_index(c, p); float sc = k == 0 ? 1.0f : c->odo;
        if (c->dist_mm > 0.5f * p->map_lo[k] * sc && !corner_window(c, p)) { corner_turn(c, p, in->now_ms); break; }
      }
      /* fallback: a wall right ahead */
      if (fv && in->front_cm <= p->front_turn_cm && p->map_on && p->open_side) {
        /* course map: a wall ahead inside a corner window is that corner (missed opening) -> plain 90 deg turn;
           anywhere else it is a person / object in the corridor -> stand still until it is gone */
        if (corner_window(c, p) && aligned) { begin_turn(c, p->open_side, 90, 0, in->now_ms); break; }
        if (!c->t_block) c->t_block = in->now_ms ? in->now_ms : 1;
        if (in->now_ms - c->t_block < 2000) { v = 0; s = 0; break; }      /* a person: wait */
        /* still there: an object. Creep past it, heading 25 deg toward the more open side */
        float side = in->left_mm > in->right_mm ? 1.0f : -1.0f;
        float herr = c->heading_ref - in->yaw_deg;   /* drifted off the heading into it (CW start box, sim 2026-12-16): go back the other way */
        if (BLOCK_HERR > 0 && (herr > BLOCK_HERR || herr < -BLOCK_HERR)) side = herr > 0 ? 1.0f : -1.0f;
        v = p->spd_dead + 120 < p->base ? p->spd_dead + 120 : p->base;
        s = heading_steer(c, p, c->heading_ref + 25.0f * side, in->yaw_deg);
        break;
      }
      c->t_block = 0;
      if (fv && in->front_cm <= p->front_turn_cm && aligned) {
        int d;
        if (p->turn_dir) d = p->turn_dir;
        else {
          float diff = in->left_mm - in->right_mm;    /* out-of-range reads 8190, so an opening always wins */
          if (diff > 300) d = +1;                     /* left side clearly more open */
          else if (diff < -300) d = -1;               /* right side clearly more open */
          else if (c->seen_l != c->seen_r) d = c->seen_r > c->seen_l ? -1 : +1;   /* both out of range: turn toward the wall that ended last (inner wall of a loop) */
          else d = c->dir ? c->dir : +1;              /* undecided: same as the last corner, first time left */
        }
        begin_turn(c, d, 90, 0, in->now_ms);
      }
      break;
    }
    case ST_TURN: {
      float rem = wrap180(c->yaw_goal - in->yaw_deg) * c->dir;     /* degrees still to go */
      float outer = p->turn_speed, inner = p->turn_speed * p->turn_inner;
      if (c->cw_yaw) { outer = CW_TO; inner = c->phase == 1 ? CW_TI : CW_TI2; }   /* CW yaw method: a running turn */
      v = (outer + inner) * 0.5f; s = (outer - inner) * 0.5f * c->dir;
      if (c->phase == 1 && (rem <= p->turn_lead_deg || in->now_ms - c->t_state > 4000)) {   /* corner cut: onto the diagonal */
        c->st = ST_DIAG; c->t_state = in->now_ms; c->diag_mm = 0;
        break;
      }
      if (rem <= p->turn_lead_deg || in->now_ms - c->t_state > 4000) {
        c->hold_left_mm = c->phase == 2 ? p->hold_mm * c->odo : 0; c->al_n = -1; c->al_cnt = 0;
        if (c->cw_yaw && c->phase == 2) {   /* CW yaw method: the person's side distances at the end of this corner (hold mode keeps them) */
          const course_t *K = &COURSE[p->course]; int n = K->len[c->arc_k];
          c->exit_l = K->l[c->arc_k][n - 1]; c->exit_r = K->r[c->arc_k][n - 1];
        }
        float d_end = 0;
        if (c->cw_yaw && c->phase == 2 && YDIST[p->course]) d_end = (c->dist_mm - c->yaw_d0) - COURSE[p->course].len[c->arc_k] * ARC_STEP_MM * c->odo;
        c->phase = 0; c->cw_yaw = 0;
        c->heading_ref = c->yaw_goal; c->corners++; c->offset = 0; c->dist_mm = d_end; c->open_run_mm = 0; c->cross_end_mm = 0;
        c->st = ST_SETTLE; c->t_state = in->now_ms;
      }
      break;
    }
    case ST_DIAG:   /* corner cut: hold the diagonal heading at full speed, no wall following */
      v = p->base;
      if (c->cw_yaw) {   /* CW yaw method: hold the first heading; walls closer than 50 cm push the car away */
        float a = 0, il = in->left_mm, ir = in->right_mm;
        float pm = p->course == 0 ? YPUSH_L : YPUSH_R;   /* CCW: corner 3 entered 40 cm wide ran into the outer wall (sim stress 2026-12-16) */
        if (il < pm) a -= 0.06f * (pm - il);
        if (ir < pm) a += 0.06f * (pm - ir);
        a = clampf(a, -20.0f, 20.0f); c->offset += (a - c->offset) * 0.3f;
        /* CW corner 1 (chair outside the turn): first CW_B1_DEG for CW_B1_MM, then back out to CW_A1 like the person's taught path */
        if (p->course == 1 && c->arc_k == 0 && CW_B1_DEG > 0) c->yaw_goal = c->heading_ref + (c->diag_mm < CW_B1_MM * c->odo ? CW_B1_DEG : CW_A1) * c->dir;
        s = heading_steer(c, p, c->yaw_goal + c->offset, in->yaw_deg);
        c->diag_mm += step;
        if (c->ypost) {   /* CCW corner 1, last part: the person kept ~78 deg along the new corridor's left side for 2.5 m */
          if (c->diag_mm >= c->diag_goal_mm || (fv && in->front_cm <= L_P1_F)) { c->offset = 0; begin_turn(c, c->dir, 90, 2, in->now_ms); }
          break;
        }
        float outer_mm = c->dir > 0 ? ir : il;   /* the wall outside the turn: the car is running into the far corner (CCW corner 3 sim crash, 2026-12-16) */
        if ((c->diag_mm >= CW_DMIN && fv && in->front_cm <= YF[p->course][c->arc_k & 3]) || c->diag_mm >= c->diag_goal_mm || (YOUT_MM > 0 && p->course == 0 && ((YOUT_MASK >> (c->arc_k & 3)) & 1) && c->diag_mm >= CW_DMIN && outer_mm < YOUT_MM)
            || (YOUT1_MM > 0 && p->course == 0 && c->arc_k == 0 && c->diag_mm >= YOUT1_DMIN * c->odo && outer_mm < YOUT1_MM)) {   /* CCW corner 1 (yaw): the corridor's right wall comes close = in line with the corridor */
          c->offset = 0;
          if (p->course == 0 && c->arc_k == 0 && L_P1_DEG > 0) { c->ypost = 1; c->diag_goal_mm = L_P1_MM * c->odo; begin_turn(c, c->dir, L_P1_DEG, 1, in->now_ms); }
          else begin_turn(c, c->dir, 90, 2, in->now_ms);
        }
        break;
      }
      s = heading_steer(c, p, c->yaw_goal, in->yaw_deg);
      c->diag_mm += step;
      if ((c->diag_mm >= p->cut_min_mm && fv && in->front_cm <= p->cut_front_cm) || c->diag_mm >= c->diag_goal_mm)
        begin_turn(c, c->dir, 90, 2, in->now_ms);
      break;
    case ST_ARC: {   /* taught corner path: heading by travel (odometry-scaled) */
      c->diag_mm += step;
      float u = c->diag_mm / (c->odo * ARC_STEP_MM);
      const course_t *K = &COURSE[p->course];
      int n = K->len[c->arc_k], i = (int)u;
      const float *t = K->tab[c->arc_k];
      if (p->course == 0 && c->arc_k == 0 && ARC0_SMOOTH) t = ARC0_SMOOTH == 3 ? arc0q : ARC0_SMOOTH == 2 ? arc0m : arc0s;
      if (i >= n - 1) {                                         /* path done: new corridor */
        c->heading_ref += 90.0f * c->dir; c->corners++; c->offset = 0; c->dist_mm = 0; c->open_run_mm = 0; c->cross_end_mm = 0;
        c->hold_left_mm = p->hold_mm * c->odo; c->al_n = -1; c->al_cnt = 0; c->phase = 0; c->exit_l = K->l[c->arc_k][n - 1]; c->exit_r = K->r[c->arc_k][n - 1];
        c->st = ST_SETTLE; c->t_state = in->now_ms;
        v = p->base; s = heading_steer(c, p, c->heading_ref, in->yaw_deg);
        break;
      }
      float h = t[i] + (t[i + 1] - t[i]) * (u - i);
      if (t == arc0q) {   /* straight legs, sharp heading steps */
        float outer0 = c->dir > 0 ? in->right_mm : in->left_mm;
        if (A3_ROUT > 0 && i >= A3_RMIN && outer0 < A3_ROUT) c->ypost = 1;   /* the corridor's right wall already close: turn in now */
        h = c->ypost && i < A3_N1 ? A3_2 : t[i];
      }
      /* teach and repeat: the manual lap also left the side distances along each corner path (ARC_L / ARC_R). Where the
         person saw a wall closer than 2 m, steer so the car sees it at the same distance: the open-loop heading path
         alone drifts with the decision point and the gyro (corner 1's exit corridor is only 1.3 m wide) */
      float assist = 0, esum = 0; int ne = 0, ir = (int)(u + 0.5f);
      if (ir > n - 1) ir = n - 1;
      int xl = K->l[c->arc_k][ir], xr = K->r[c->arc_k][ir];
      /* far walls too (2026-12-13: at full speed the lobby diagonal of corner 1 ran 1.2 m right of the taught line, no wall
         within 2 m there): the tolerance grows with the distance, a reading past it is something else (person, door) */
      if (xl > 0 && in->left_mm < 4800) { float e = in->left_mm - xl, tol = 500 + 0.3f * xl; if (e < tol && (e > -tol || in->left_mm < INNER_ANY)) { esum += e; ne++; } }   /* inner wall much closer than taught: cutting the corner (CW 2nd / 3rd corner, 2026-12-15 sim) -> always correct */
      if (xr > 0 && in->right_mm < 4800) { float e = xr - in->right_mm, tol = 500 + 0.3f * xr; if (e < tol && e > -tol) { esum += e; ne++; } }
      if (ne) assist = clampf(ARC_AK * p->kw * esum / ne, -ARC_AMAX, ARC_AMAX);
      /* outer wall too close (taught assist ignores errors > 0.7 m): push away, 0.08 deg per mm inside 500 mm */
      { float outer = c->dir > 0 ? in->right_mm : in->left_mm;
        if (outer > 0 && outer < OUT_MM) assist += OUT_K * (OUT_MM - outer); }
      /* wall straight ahead inside the corner (sim, 1.25x speed: decided 1 m late, ran along the far wall reading 15 cm
         ahead): turn harder into the corner, 0.5 deg per cm closer than 70 cm */
      if (fv && in->front_cm < FR_CM) assist += 0.5f * (FR_CM - in->front_cm);
      assist = clampf(assist, -15.0f, 35.0f);
      c->offset += (assist - c->offset) * 0.3f;
      v = p->base;
      /* wall close ahead or outer wall close inside the corner (2026-12-15 lap, 3rd corner: front 0.79 m, outer wall 0.34 m):
         slow down. At full speed the outer wheel is already at 1000, so steering only slows the inner one: half the turn
         rate. Slower = the full steering difference = a tighter turn */
      { float k = 1.0f;
        if (fv && in->front_cm < ARC_SLOW_CM) k = clampf(0.5f + 0.5f * (in->front_cm - 50.0f) / (ARC_SLOW_CM - 50.0f), 0.5f, 1.0f);
        float outer2 = p->open_side > 0 ? in->right_mm : in->left_mm;
        if (outer2 < 550) { float k2 = clampf(0.5f + 0.5f * (outer2 - 250.0f) / 300.0f, 0.5f, 1.0f); if (k2 < k) k = k2; }
        /* behind the taught heading (the real car turns 5x slower per command than its wheel spacing says, 2026-12-15 fit):
           slow down until it catches up, or it runs wide into the outer wall */
        float he = wrap180(c->heading_ref + h * c->dir + c->offset - in->yaw_deg); if (he < 0) he = -he;
        if (he > ARC_EDEG) { float k3 = clampf(1.0f - (he - ARC_EDEG) / ARC_EK, 0.5f, 1.0f); if (k3 < k) k = k3; }
        /* CW corner 1: a chair seat sits above the sensors on the outside of the turn (2026-12-15, the car ran under it and hit
           its edge). Slower = tighter: follow the person's line */
        if (p->course == 1 && c->arc_k == 0 && k > CW_C1_K) k = CW_C1_K;
        v = p->base * k; float vmin = p->spd_dead + 150; if (v < vmin) v = p->base < vmin ? p->base : vmin; }
      s = heading_steer(c, p, c->heading_ref + h * c->dir + c->offset, in->yaw_deg);
      break;
    }
    case ST_SETTLE:
      v = p->base * 0.8f;
      s = heading_steer(c, p, c->heading_ref, in->yaw_deg);
      if (in->now_ms - c->t_state > p->settle_ms) { c->st = ST_RUN; c->t_state = in->now_ms; }
      break;
    default: v = 0; s = 0; break;
  }
  /* at full speed (base 1000) v + s would clip and only one wheel could steer: keep the steering, give up speed */
  /* past full PWM the steering needs speed: on straights take steer_cut of the excess from the speed (rest clipped = less
     steering, faster), in corners all of it (sim: scut 0.5 in corners came out wide at corner 2 with a 20 % speed error) */
  { float as = s < 0 ? -s : s, av = v < 0 ? -v : v; if (av + as > 1000) { float cut = c->st == ST_RUN ? p->steer_cut : 1.0f;   /* corners: steering first */ float nv = av - cut * (av + as - 1000); if (nv < 0) nv = 0; v = v < 0 ? -nv : nv; } }
  c->t_prev = in->now_ms; c->steer = s; c->v_cmd = v;
  *lpm = (int)clampf(v - s, -1000, 1000);
  *rpm = (int)clampf(v + s, -1000, 1000);
  c->l_cmd = (float)*lpm; c->r_cmd = (float)*rpm;
}
