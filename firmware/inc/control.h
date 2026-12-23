/* Corridor driving logic (hardware independent: also compiled into the PC simulator test/sim.c)
 * Cascade: wall distance error -> heading offset (limited) -> gyro heading loop -> wheel speed difference.
 * Corner: the inner side (open_side) stays open for corner_len_mm of travel, at least corner_gap_mm after the last corner
 *         -> 90 deg gyro turn toward it (cut_on: 45 deg, full-speed diagonal until the front wall is near, 45 deg). Fallback: TF-Luna front distance below front_turn_cm while roughly aligned. */
#ifndef CONTROL_H
#define CONTROL_H
#include <stdint.h>
#include <stdbool.h>

typedef struct {
  float base;          /* straight speed, motor permille (0..1000) */
  float kw;            /* heading offset per mm of wall error (deg/mm) */
  float max_off_deg;   /* limit of that heading offset */
  float kh;            /* steering per degree of heading error (permille/deg) */
  float kr;            /* damping per deg/s of yaw rate (permille per deg/s) */
  float wall_mm;       /* distance kept to a single visible wall */
  float open_mm;       /* side reading above this = no wall on that side */
  float steer_max;     /* steering limit, permille */
  float wide_mm;       /* both walls seen but farther apart than this (lobby): follow the nearer wall at wide_keep_mm, do not centre */
  float wide_keep_mm;
  float start_hold_mm; /* from the start: hold the start heading this far, or until a corridor (start lobby swings, 2026-12-15) */
  float hold_mm;       /* after a lobby (diagonal) corner: hold the gyro heading this far, or until both walls are close (a corridor) */
  float realign_k;     /* corridor heading from the walls: every metre with both walls close, heading_ref moves this fraction
                          toward (mean yaw + atan(sideways drift / travel)). Cancels gyro drift before a lobby corner. 0 = off */
  float front_slow_cm; /* start slowing down */
  float front_turn_cm; /* start the corner turn */
  float align_deg;     /* only start a turn when |heading error| is below this */
  float turn_speed;    /* outer wheel speed in the turn, permille */
  float turn_inner;    /* inner wheel = turn_speed * turn_inner (-1 pivot .. 1 straight) */
  float turn_lead_deg; /* end the turn this many degrees early (motor coast) */
  uint32_t settle_ms;  /* after a turn: drive straight on gyro, ignore the front sensor */
  int   turn_dir;      /* +1 always left, -1 always right, 0 = toward the more open side */
  /* wide-lobby corners (2026-12-10 lap log: the front wall is still 2..8+ m away when the corridor turns,
     but the inner-side wall disappears for metres; elsewhere it disappears for < 1 m at doors) */
  int   open_side;     /* +1 = corners are on the left (CCW lap), -1 = right, 0 = off (front trigger only) */
  float corner_open_mm;/* inner-side reading above this = opening */
  float corner_len_mm; /* opening must last this far (estimated travel) before turning */
  float corner_gap_mm; /* ignore openings this soon after the start or the last corner */
  float cross_mm;      /* outer side also beyond this = crossing, go straight (lap log: corners <= 3.6 m, crossing >= 5.9 m) */
  float cross_skip_mm; /* after a crossing, ignore openings for this far (the inner side stays open just past it) */
  float spd_k, spd_dead; /* travel estimate: mm/s = spd_k * (permille - spd_dead) * vbat / spd_vref */
  float steer_cut;       /* 0..1: share of the steering taken from the speed at full PWM (1 = steering first) */
  float spd_vref;        /* battery volts (under load) the speed model was fitted at, 0 = no voltage correction */
  float vbat;            /* latest battery volts, set by main (0 = unknown) */
  /* course map: a corner is only accepted when the travel since the start / previous corner is inside window k
     [map_lo[k], map_hi[k]] mm; k = 0 before the first corner, k = i after corner i (k = map_n: last corner -> first corner).
     Windows are wide on purpose: the travel is estimated from the motor command */
#define MAP_MAX 9
  int   map_on, map_n;   /* map_n corners per lap -> windows 0..map_n */
  float map_lo[MAP_MAX], map_hi[MAP_MAX];
  /* per-corner path through the lobby (from the person's lap, test/fitdiag): at the decision turn map_deg[k], drive
     map_diag[k] mm straight, turn the rest of the 90 deg. map_deg 0 or >= 89 = plain 90 deg turn */
  float map_deg[MAP_MAX], map_diag[MAP_MAX];
  float map_clen[MAP_MAX];   /* decision length per corner (mm, 0 = corner_len_mm) */
  float map_open[MAP_MAX];   /* inner side farther than this = corner k is opening (mm, 0 = corner_open_mm) */
  float map_ref[MAP_MAX];    /* recorded travel from the previous corner (start) to corner k's decision: odometry check, 0 = none */
  int   map_arc;             /* 1 = drive the taught corner paths (inc/course_2f.h) where map_deg is 0 */
  float map_fin_mm;    /* after the last mapped corner, stop after this far (0 = keep driving) */
  /* corner cut (opening corners only): turn cut_deg, drive the diagonal at full speed, turn the rest of the 90 deg
     when the front wall is within cut_front_cm (after at least cut_min_mm), or after cut_max_mm at the latest */
  int   cut_on;
  float cut_deg, cut_front_cm, cut_min_mm, cut_max_mm;
  int   yaw_on[2];         /* corner method per course (0 = CCW, 1 = CW): 1 = two yaw turns, 0 = taught paths (command "yaw L R") */
  int   course, mirror;    /* course table 0 = CCW, 1 = CW; mirror 1 = run the controller left <-> right (CW lap) */
  float lane_mm;           /* corridor: drive this far toward the inner side of the loop (shorter lap), 0 = centre */
  float lane_min_mm;       /* never closer than this to the inner wall */
  float ki;                /* heading integral (permille per deg*s): learns a left/right wheel imbalance, 0 = off */
} ctrl_param_t;

typedef enum { ST_IDLE, ST_RUN, ST_TURN, ST_SETTLE, ST_STOP, ST_DIAG, ST_ARC } ctrl_state_t;

typedef struct {
  ctrl_state_t st;
  float heading_ref;   /* deg, heading of the current corridor segment */
  float yaw_goal, prev_yaw, rate, offset;
  uint32_t t_state, t_prev;
  int dir, corners;
  uint32_t seen_l, seen_r;   /* last time a wall was in range on each side (ms) */
  float steer;         /* last steering command (telemetry) */
  float v_cmd;         /* last forward command (permille) */
  float l_cmd, r_cmd;  /* last wheel commands: travel estimate per wheel (a wheel below the dead band stands still) */
  float dist_mm;       /* estimated travel since the start / the last corner */
  float open_run_mm;   /* estimated travel with the inner side open */
  float dip_mm;        /* travel since the inner side last read open (short dips inside a lobby are ignored) */
  float sbias, dt;     /* learned steering bias (wheel imbalance, permille), last step time (s) */
  float ok_l, ok_r;    /* last in-range side readings (glitch filter) */
  uint32_t out_l, out_r;   /* time a side went out of range (0 = in range) */
  float al_gap;        /* realign: travel since the last plain-corridor sample */
  float cw; int cw_n, cw_k; float gap_l, gap_r;   /* corridor width memory (mm, samples, leg) and travel since a side recess began (0 = none) */
  float cross_end_mm;  /* openings ignored until dist_mm passes this (set at a crossing) */
  int   phase;         /* corner cut: 0 = plain 90 deg turn, 1 = first part, 2 = second part */
  float diag_mm;       /* travel on the diagonal */
  float diag_goal_mm;  /* this corner's diagonal length (estimated units) */
  int   arc_k;         /* taught path in use */
  float sw_l, sw_r;    /* one-wall / lobby following: distance kept to that wall (mm, 0 = not following it) */
  float dv_l, dv_r;    /* travel since the followed wall moved more than FEAT_MM (pillar / recess) */
  float exit_l;        /* taught inner-wall distance where the last corner path ended (mm, 0 = none) */
  float exit_r; int cw_yaw, ypost; float yaw_d0;   /* same for the right side */
  float odo;           /* travel estimate / recorded travel, learned at each corner (1 = estimate right) */
  float hold_left_mm;  /* heading hold still to go */
  float al_s0, al_lat0, al_yaw, al_n;
  int al_cnt;          /* realign windows done since the last corner (the first ones correct harder) */
  uint32_t t_block;    /* when something first stood in front outside a corner window (0 = nothing) */  /* realign window: start travel, start lateral position, yaw sum (weighted), weight */
} ctrl_t;

typedef struct {
  float left_mm, right_mm;   /* side ToF, >= open_mm or 8190 when nothing seen */
  float front_cm;            /* TF-Luna, 0 = invalid */
  float yaw_deg;             /* gyro heading, + = CCW (left) */
  uint32_t now_ms;
} ctrl_in_t;

void ctrl_defaults(ctrl_param_t *p);
void ctrl_start(ctrl_t *c, const ctrl_param_t *p, const ctrl_in_t *in);
void ctrl_set_course(ctrl_param_t *p, int k);   /* 0 = CCW (left corners), 1 = CW (right corners) */
void ctrl_stop(ctrl_t *c);
void ctrl_step(ctrl_t *c, const ctrl_param_t *p, const ctrl_in_t *in, int *left_pm, int *right_pm);
const char *ctrl_state_name(ctrl_state_t s);
int ctrl_map_index(const ctrl_t *c, const ctrl_param_t *p);   /* which course-map window applies now */
#endif
