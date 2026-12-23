/* Corner paths taught by the CW manual lap run_20261215_054333 (test/genarcs.py --gscale 1.053, mirrored by revlog.py --mirror), then
 * corner 1: first 6 steps 80 deg (2026-12-15: a chair seat above the sensors outside corner 1; with 3 x 56 deg the slow-turning car ran
 * 1 m wide of the person's line, under the chair. Sim with an invisible keep-out box: 19/200 -> 385/400), corner 3 +1 straight step.
 * arcK[i] = heading (deg, toward the corner) to hold after i * ARC_STEP_MM of travel from the corner decision. */
#ifndef COURSE_2F_CW_H
#define COURSE_2F_CW_H
static const float cw_arc0[] = { 80.0, 80.0, 80.0, 80.0, 80.0, 80.0, 56.2, 57.4, 57.7, 56.6, 55.2, 55.3, 53.8, 53.4, 78.5, 79.6, 80.4, 80.6, 83.7, 85.0, 90.0 };
static const float cw_arc1[] = { 43.2, 41.7, 42.4, 40.9, 39.8, 63.9, 80.1, 90.0 };
static const float cw_arc2[] = { 0.0, 20.0, 19.4, 19.9, 20.2, 22.8, 61.1, 67.2, 78.1, 79.0, 90.0 };
static const float cw_arc3[] = { 18.6, 21.0, 21.6, 23.9, 26.1, 27.6, 28.0, 29.5, 30.6, 31.2, 32.1, 31.6, 32.7, 41.2, 86.0, 86.0, 90.0 };
static const short cw_arc0_l[] = { 0, 0, 0, 0, 0, 0, 2540, 2820, 3050, 4190, 0, 0, 4380, 3860, 0, 0, 0, 3240, 590, 620, 750 };
static const short cw_arc0_r[] = { 0, 0, 0, 0, 0, 0, 3780, 3400, 3130, 2960, 2660, 2360, 2090, 1820, 1170, 1110, 1030, 920, 840, 630, 790 };
static const short cw_arc1_l[] = { 2210, 2350, 2000, 1770, 2660, 2010, 1880, 1860 };
static const short cw_arc1_r[] = { 1590, 1670, 1830, 2110, 2620, 0, 1950, 1920 };
static const short cw_arc2_l[] = { 0, 0, 2190, 2040, 1900, 1740, 2590, 2570, 2640, 710, 720 };
static const short cw_arc2_r[] = { 0, 1890, 0, 0, 0, 4280, 1670, 930, 930, 820, 750 };
static const short cw_arc3_l[] = { 0, 0, 4380, 3500, 3240, 3080, 2870, 2660, 2470, 2220, 1990, 1670, 1760, 1860, 0, 1530, 1530 };
static const short cw_arc3_r[] = { 1380, 1510, 1440, 1370, 2240, 2520, 2620, 3040, 3490, 3740, 4070, 4180, 4060, 3050, 1520, 1480, 1450 };
static const float *const CW_ARC_TAB[5] = { cw_arc0, cw_arc1, cw_arc2, cw_arc3, cw_arc0 };
static const short *const CW_ARC_L[5] = { cw_arc0_l, cw_arc1_l, cw_arc2_l, cw_arc3_l, cw_arc0_l };   /* taught left / right distance (mm) at each step, 0 = unused */
static const short *const CW_ARC_R[5] = { cw_arc0_r, cw_arc1_r, cw_arc2_r, cw_arc3_r, cw_arc0_r };
static const float CW_MAP_OPEN[5] = { 1525, 1400, 2200, 2200, 1525 };   /* mm: per-corner opening threshold */
static const int CW_ARC_LEN[5] = { 21, 8, 11, 17, 21 };
static const float CW_ARC_REF[5] = { 26252, 35052, 47192, 35097, 0 };   /* mm: previous arc end (or start) -> corner decision, odometry check */
static const float CW_MAP_LO[5] = { 17064, 29794, 40113, 29833, 38938 };   /* corner windows (mm since start / last arc end) */
static const float CW_MAP_HI[5] = { 40690, 42062, 56630, 42117, 54971 };
#define CW_MAP_FIN_MM 19558   /* last arc end -> start line (stop here with "mfin") */
#define CW_ARC_COUNT 5
#endif
