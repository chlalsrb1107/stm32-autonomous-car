/* Autonomous corridor car - car carrier board Rev C + Mango M32 (STM32F103RBT6)
 * Buttons: SW4 (USERKEY, PA1) = start/stop, SW3 (WKUP, PA0) = stop.
 * Bluetooth (optional, J12 / USART3 9600): type "help". Without a module the car runs the same; messages just go nowhere.
 * LEDs (Mango, active low): LED1 PB9 heartbeat, LED2 PB8 running, LED3 PB5 error.
 *
 * Distance sensor sockets J3 (front) / J4 (left) / J5 (right) share one pinout, so each can hold a VL53L0X or a TF-Luna.
 * Detected at boot:
 *   front : TF-Luna at 0x10 (JP2 shorted)            else VL53L0X (JP2 open) -> re-addressed to 0x32
 *   left  : TF-Luna at 0x11 (pin 6 = CONFIG held LOW) else VL53L0X via XSHUT_L -> 0x30
 *   right : TF-Luna at 0x12                           else VL53L0X via XSHUT_R -> 0x31
 * A new TF-Luna answers at 0x10: give a side Luna its address once with "luna L" / "luna R" (only that Luna on the bus at 0x10).
 * Two or more Lunas -> trigger mode, measured one at a time (no cross-talk). */
#include "hal.h"
#include "sensors.h"
#include "control.h"
#include <stddef.h>

/* ---- motor polarity: flip after the first wheel test (the two sides are mounted mirrored) */
#ifndef MOTOR_LEFT_INVERT
#define MOTOR_LEFT_INVERT  0
#endif
#ifndef MOTOR_RIGHT_INVERT
#define MOTOR_RIGHT_INVERT 0
#endif
#define VBAT_LOW_V      6.6f     /* 2S protected cells: stop below 3.3 V per cell */
#define SENSOR_STALE_MS 250u

typedef enum { SENS_NONE = 0, SENS_VL53, SENS_LUNA } sens_type_t;
typedef struct { const char *name; sens_type_t type; vl53_t v; luna_t l; uint16_t mm; uint32_t t_ms; } dist_t;
static dist_t sF = { .name = "front" }, sL = { .name = "left " }, sR = { .name = "right" };
static luna_t *lunas[3]; static int n_luna, luna_cur;
static imu_t imu;
static ctrl_param_t P;
static ctrl_t C;
static bool running, telemetry = true;
static int ml, mr;
static bool driving; static uint32_t drive_until;   /* Bluetooth remote drive: "d L R", stops by itself 300 ms after the last command */
#define DRIVE_HOLD_MS 300u

static void led(int n, bool on) {
  GPIO_TypeDef *p = n == 1 ? LED1_PORT : n == 2 ? LED2_PORT : LED3_PORT; int pin = n == 1 ? LED1_PIN : n == 2 ? LED2_PIN : LED3_PIN;
  gpio_write(p, pin, !on);
}

/* ---------------- motors (TB6612FNG): permille -1000..1000, + = forward */
static void motor_side(int pwm_ch, GPIO_TypeDef *p1, int n1, GPIO_TypeDef *p2, int n2, int v, int inv) {
  if (inv) v = -v;
  if (v > 0) { gpio_write(p1, n1, 1); gpio_write(p2, n2, 0); }
  else if (v < 0) { gpio_write(p1, n1, 0); gpio_write(p2, n2, 1); v = -v; }
  else { gpio_write(p1, n1, 1); gpio_write(p2, n2, 1); }          /* short brake */
  pwm_set(pwm_ch, (uint16_t)(v > 1000 ? 1000 : v));
}
/* straight-line trim (per mille): + = car pulls right -> left side slowed by trim/1000, - = right side slowed.
   2026-12-10 corridor log: 650/650 turned right 3.3 deg/s -> about 4 %; with 40 still -0.97 deg/s -> 57; 57 gave +1.05 deg/s (left) -> 48 (0.13 deg/s); set 50 */
#ifndef MOTOR_TRIM
#define MOTOR_TRIM 5    /* 2026-12-13: front-left wheel drag fixed; lap log corridors still asked right -46 with trim 50 -> 5 */
#endif
static int trim = MOTOR_TRIM;
static void motors(int l, int r) {
  ml = l; mr = r;                                               /* log what was asked for */
  if (trim > 0) l = l * (1000 - trim) / 1000; else if (trim < 0) r = r * (1000 + trim) / 1000;
  gpio_write(STBY_PORT, STBY_PIN, l != 0 || r != 0);
  motor_side(0, AIN1_PORT, AIN1_PIN, AIN2_PORT, AIN2_PIN, l, MOTOR_LEFT_INVERT);
  motor_side(1, BIN1_PORT, BIN1_PIN, BIN2_PORT, BIN2_PIN, r, MOTOR_RIGHT_INVERT);
}

static void pins_init(void) {
  gpio_mode(LED1_PORT, LED1_PIN, GM_OUT_PP); gpio_mode(LED2_PORT, LED2_PIN, GM_OUT_PP); gpio_mode(LED3_PORT, LED3_PIN, GM_OUT_PP);
  led(1, 0); led(2, 0); led(3, 0);
  gpio_mode(BTN_WKUP_PORT, BTN_WKUP_PIN, GM_IN_FLOAT); gpio_mode(BTN_USER_PORT, BTN_USER_PIN, GM_IN_FLOAT);
  /* XSHUT_L/R: VL53L0X shutdown (LOW = off) and, for a TF-Luna in that socket, its CONFIG pin (LOW = I2C mode). Start LOW. */
  gpio_mode(XSHUT_L_PORT, XSHUT_L_PIN, GM_OUT_PP); gpio_mode(XSHUT_R_PORT, XSHUT_R_PIN, GM_OUT_PP);
  gpio_write(XSHUT_L_PORT, XSHUT_L_PIN, 0); gpio_write(XSHUT_R_PORT, XSHUT_R_PIN, 0);
  gpio_pull(TOFL_INT_PORT, TOFL_INT_PIN, true); gpio_pull(TOFR_INT_PORT, TOFR_INT_PIN, true);
  gpio_mode(LIDAR_DRDY_PORT, LIDAR_DRDY_PIN, GM_IN_FLOAT); gpio_mode(IMU_INT_PORT, IMU_INT_PIN, GM_IN_FLOAT);
  gpio_mode(AIN1_PORT, AIN1_PIN, GM_OUT_PP); gpio_mode(AIN2_PORT, AIN2_PIN, GM_OUT_PP);
  gpio_mode(BIN1_PORT, BIN1_PIN, GM_OUT_PP); gpio_mode(BIN2_PORT, BIN2_PIN, GM_OUT_PP);
  gpio_mode(STBY_PORT, STBY_PIN, GM_OUT_PP); gpio_write(STBY_PORT, STBY_PIN, 0);
}

/* ---------------- sensor detection */
static void report(const dist_t *d, uint8_t addr) {
  uart_printf("%s: %s", d->name, d->type == SENS_LUNA ? "TF-Luna" : d->type == SENS_VL53 ? "VL53L0X" : "NOT FOUND");
  if (d->type != SENS_NONE) uart_printf(" @0x%x", addr);
  uart_puts("\r\n");
}
static void side_detect(dist_t *d, uint8_t luna_addr, uint8_t vl53_addr, GPIO_TypeDef *xp, int xpin) {
  d->type = SENS_NONE; d->mm = VL53_OUT_OF_RANGE; d->t_ms = millis();
  gpio_write(xp, xpin, 0);
  if (luna_probe(luna_addr)) { d->type = SENS_LUNA; d->l.addr = luna_addr; lunas[n_luna++] = &d->l; report(d, luna_addr); return; }   /* keep CONFIG LOW */
  gpio_write(xp, xpin, 1); delay_ms(5);                                            /* wake a VL53L0X */
  if (vl53_init(&d->v, ADDR_VL53_DEF) && vl53_set_address(&d->v, vl53_addr)) { d->type = SENS_VL53; vl53_start_continuous(&d->v); report(d, vl53_addr); return; }
  gpio_write(xp, xpin, 0);                                                          /* nothing there: back to LOW */
  report(d, 0);
}
static void sensors_init(void) {
  n_luna = 0; luna_cur = 0;
  gpio_write(XSHUT_L_PORT, XSHUT_L_PIN, 0); gpio_write(XSHUT_R_PORT, XSHUT_R_PIN, 0);
  delay_ms(20);
  /* front first, while every side VL53L0X is still held off */
  sF.type = SENS_NONE; sF.mm = VL53_OUT_OF_RANGE;
  if (luna_probe(ADDR_LUNA_F)) { sF.type = SENS_LUNA; sF.l.addr = ADDR_LUNA_F; lunas[n_luna++] = &sF.l; report(&sF, ADDR_LUNA_F); }
  else if (vl53_init(&sF.v, ADDR_VL53_DEF) && vl53_set_address(&sF.v, 0x32)) { sF.type = SENS_VL53; vl53_start_continuous(&sF.v); report(&sF, 0x32); }
  else { report(&sF, 0); uart_puts("  (TF-Luna in front needs JP2 shorted)\r\n"); }
  side_detect(&sL, ADDR_LUNA_L, ADDR_VL53_L, XSHUT_L_PORT, XSHUT_L_PIN);
  side_detect(&sR, ADDR_LUNA_R, ADDR_VL53_R, XSHUT_R_PORT, XSHUT_R_PIN);
  bool trig = n_luna > 1;                                                           /* several Lunas: one at a time */
  for (int i = 0; i < n_luna; i++) luna_init(lunas[i], lunas[i]->addr, trig, 100);
  if (trig) { luna_cur = 0; luna_trigger(lunas[0]); }
  uart_printf("TF-Luna count %d, %s\r\n", n_luna, trig ? "trigger mode (round robin)" : "continuous 100 Hz");
  /* wall-following thresholds depend on what the sides can see: VL53L0X ~1.2-2 m, TF-Luna 8 m */
  P.open_mm = (sL.type == SENS_LUNA && sR.type == SENS_LUNA) ? 3000 : 1500;
  P.wall_mm = (sL.type == SENS_LUNA && sR.type == SENS_LUNA) ? 900 : 450;   /* one wall seen (2nd floor: atrium on the right) -> stay
                                                                                about where a person drives, clear of pillars and doors */
  /* wide-lobby corner detection needs long-range sides; with VL53L0X only the front-wall trigger is used */
  if (sL.type != SENS_LUNA || sR.type != SENS_LUNA) P.open_side = 0;
  else if (!P.open_side) P.open_side = +1;
}
static void imu_start(void) {
  if (imu_init(&imu)) { led(2, 1); uart_puts("imu  : MPU6500 ok, calibrating - keep still\r\n"); imu_calibrate(&imu, 500); for (int k = 0; k < 4 && (imu.bias_dps > 4.0f || imu.bias_dps < -4.0f); k++) { delay_ms(500); imu_calibrate(&imu, 500); } led(2, 0); uart_printf("imu  : bias %f dps\r\n", imu.bias_dps); }
  else uart_puts("imu  : NOT FOUND\r\n");
}

/* one step of distance acquisition, called every 10 ms */
static void lunas_step(uint32_t now) {
  if (!n_luna) return;
  if (n_luna == 1) luna_fetch(lunas[0]);                                            /* continuous mode */
  else {                                                                            /* read the one triggered 10 ms ago, then fire the next */
    luna_fetch(lunas[luna_cur]);
    luna_cur = (luna_cur + 1) % n_luna; luna_trigger(lunas[luna_cur]);
  }
  for (dist_t *d = &sL; d; d = d == &sL ? &sR : NULL)
    if (d->type == SENS_LUNA && d->l.t_ms != d->t_ms) { d->mm = luna_side_mm(&d->l); d->t_ms = d->l.t_ms; }
  if (sF.type == SENS_LUNA && sF.l.t_ms != sF.t_ms) {
    sF.mm = sF.l.st == LUNA_OK ? (uint16_t)(sF.l.cm * 10) : sF.l.st == LUNA_SATURATED ? 150 : 0;   /* front: 0 = invalid, saturated = very close */
    sF.t_ms = sF.l.t_ms;
  }
  (void)now;
}
static void vl53_step(void) {
  if (sL.type == SENS_VL53 && vl53_poll(&sL.v)) { sL.mm = sL.v.mm; sL.t_ms = sL.v.t_ms; }
  if (sR.type == SENS_VL53 && vl53_poll(&sR.v)) { sR.mm = sR.v.mm; sR.t_ms = sR.v.t_ms; }
  if (sF.type == SENS_VL53 && vl53_poll(&sF.v)) { sF.mm = sF.v.mm >= VL53_OUT_OF_RANGE ? 0 : sF.v.mm; sF.t_ms = sF.v.t_ms; }
}
static float front_cm(void) { return sF.mm / 10.0f; }

static void status(void) {
  uart_printf("vbat %f V, L %u mm, R %u mm, F %u mm, yaw %f, i2c_err %u, state %s, corners %d\r\n",
              battery_volts(), sL.mm, sR.mm, sF.mm, imu.yaw_deg, i2c_errors, ctrl_state_name(C.st), C.corners);
}
static void start_run(void) {
  /* 2026-12-13 10:46: after a crash the front TF-Luna was gone (loose cable). Without it the corners come late (sim:
     corner 3 into the far wall): do not start, blink the error LED. Fix the cable and press RESET. */
  if (sF.type == SENS_NONE || sL.type == SENS_NONE || sR.type == SENS_NONE || !imu.ok) {
    uart_puts("NOT STARTING: a sensor is missing (see the start-up list). Check the cables, then RESET.\r\n");
    for (int i = 0; i < 6; i++) { led(3, 1); delay_ms(150); led(3, 0); delay_ms(150); }
    led(3, 1); return;
  }
  /* the car stands still at GO: measure the gyro bias again. The power-up calibration can be off when the car was
     picked up during boot (2026-12-11 manual lap: 1.0..1.5 dps drift standing still -> 24 deg error per lap) */
  /* 2026-12-13 10:46: the GO measurement came out -0.39 against the usual 1.2 (car touched while measuring) -> yaw ran
     +1.5 deg/s, corner 1 started 30 deg off and crashed. A measurement far from the last good one is retried, then dropped */
  if (imu.ok) {
    float good = imu.bias_dps; led(2, 1);
    for (int k = 0; k < 3; k++) { imu_calibrate(&imu, 400); float d = imu.bias_dps - good; if (d < 0.5f && d > -0.5f) break; if (k == 2) imu.bias_dps = good; }
    led(2, 0); uart_printf("gyro bias %f dps (power-up %f)\r\n", imu.bias_dps, good);
  }
  /* the distance sensors were not read during the calibration: refresh them, or the stale check stops the run at once */
  for (uint32_t t0 = millis(); (uint32_t)(millis() - t0) < 500u; delay_ms(10)) {
    uint32_t n = millis(); vl53_step(); lunas_step(n);
    if ((uint32_t)(n - t0) >= 60u && (uint32_t)(n - sL.t_ms) < 60u && (uint32_t)(n - sR.t_ms) < 60u) break;
  }
  ctrl_in_t in = { (float)sL.mm, (float)sR.mm, front_cm(), imu.yaw_deg, millis() };
  driving = false; ctrl_start(&C, &P, &in); running = true; led(2, 1); uart_puts("GO\r\n");
}
static void stop_run(const char *why) { running = false; driving = false; ctrl_stop(&C); motors(0, 0); led(2, 0); uart_printf("STOP (%s)\r\n", why); }

/* ---------------- Bluetooth commands */
static float atof_s(const char *s) {
  float v = 0, sc = 1; int neg = 0; while (*s == ' ') s++; if (*s == '-') { neg = 1; s++; }
  while (*s >= '0' && *s <= '9') v = v * 10 + (*s++ - '0');
  if (*s == '.') { s++; while (*s >= '0' && *s <= '9') { sc /= 10; v += (*s++ - '0') * sc; } }
  return neg ? -v : v;
}
static const char *skipnum(const char *a) { while (*a == ' ') a++; if (*a == '-') a++; while ((*a >= '0' && *a <= '9') || *a == '.' || *a == 'x' || (*a >= 'a' && *a <= 'f')) a++; return a; }
static unsigned hexnum(const char *a) { unsigned v = 0; while (*a == ' ') a++; if (a[0] == '0' && a[1] == 'x') a += 2;
  for (;; a++) { int d = *a >= '0' && *a <= '9' ? *a - '0' : *a >= 'a' && *a <= 'f' ? *a - 'a' + 10 : -1; if (d < 0) break; v = v * 16 + (unsigned)d; } return v; }
static bool is(const char *a, const char *b, const char **arg) { while (*b) if (*a++ != *b++) return false; if (*a && *a != ' ') return false; *arg = a; return true; }
static void command(const char *s) {
  const char *a;
  if (is(s, "go", &a)) start_run();
  else if (is(s, "stop", &a)) stop_run("command");
  else if (is(s, "status", &a)) status();
  else if (is(s, "sensors", &a)) { if (!running) sensors_init(); }
  else if (is(s, "tel", &a)) telemetry = atof_s(a) > 0;
  else if (is(s, "imu", &a)) { uart_printf("imu ok %d, reads ok %u fail %u, raw %f dps, bias %f, rate %f, yaw %f, i2c_err %u, read6 %d\r\n",
                                         imu.ok, imu_rd_ok, imu_rd_fail, imu_raw_dps, imu.bias_dps, imu.rate_dps, imu.yaw_deg, i2c_errors, imu_read6); imu_rd_ok = imu_rd_fail = 0; }
  else if (is(s, "gxyz", &a)) {   /* which way is up? accel in g (about 1.0 on the vertical axis), gyro in dps */
    float ac[3], gy[3];
    if (imu_raw6(0x3B, ac) && imu_raw6(0x43, gy))
      uart_printf("acc g X %f Y %f Z %f | gyro dps X %f Y %f Z %f | yaw axis %c sign %d\r\n", ac[0] / 8192.0f, ac[1] / 8192.0f, ac[2] / 8192.0f,
                  gy[0] / 65.5f, gy[1] / 65.5f, gy[2] / 65.5f, 'X' + imu_axis, imu_sign);
    else uart_puts("gxyz: read failed\r\n");
  }
  else if (is(s, "gaxis", &a)) {   /* "gaxis 2 1" = Z, +  (then type cal) */
    int ax = (int)atof_s(a); a = skipnum(a); int sg = (int)atof_s(a);
    if (ax >= 0 && ax <= 2 && (sg == 1 || sg == -1)) { imu_axis = ax; imu_sign = sg; }
    uart_printf("yaw axis %c sign %d (type cal)\r\n", 'X' + imu_axis, imu_sign);
  }
  else if (is(s, "g6", &a)) { imu_read6 = (int)atof_s(a) ? 1 : 0; uart_printf("gyro read %s\r\n", imu_read6 ? "6 bytes" : "2 bytes"); }
  else if (is(s, "i2c", &a)) { int k = (int)atof_s(a); if (k >= 10 && k <= 400) { i2c_init((uint32_t)k * 1000u); uart_printf("i2c %d kHz\r\n", k); } }
  else if (is(s, "i2cdiag", &a)) {
    for (int i = 0; i < 6 && i2c_fail_line[i]; i++) uart_printf("fail at hal.c:%d x%u\r\n", i2c_fail_line[i], i2c_fail_cnt[i]);
    uart_printf("last SR1 0x%x SR2 0x%x, CR1 0x%x\r\n", i2c_last_sr1, i2c_last_sr2, (unsigned)I2C1->CR1);
    for (int i = 0; i < 6; i++) { i2c_fail_line[i] = 0; i2c_fail_cnt[i] = 0; }
  }
  else if (is(s, "lraw", &a)) {
    uint8_t blk[10] = {0}, one[10] = {0}; uint8_t ad = sF.type == SENS_LUNA ? sF.l.addr : 0x10;
    bool okb = i2c_read(ad, 0x00, blk, 10);
    for (int i = 0; i < 10; i++) i2c_read(ad, (uint8_t)i, &one[i], 1);
    uart_printf("luna @0x%x block(%d): ", ad, okb); for (int i = 0; i < 10; i++) uart_printf("%x ", blk[i]); uart_puts("\r\n");
    uart_printf("luna one-by-one : "); for (int i = 0; i < 10; i++) uart_printf("%x ", one[i]); uart_puts("\r\n");
    uart_printf("dist %u cm, amp %u, temp %d, err %u | fetched cm %u amp %u st %d, bytewise %d\r\n",
                one[0] | (one[1] << 8), one[2] | (one[3] << 8), (int)(int16_t)(one[4] | (one[5] << 8)) / 100, one[8] | (one[9] << 8),
                sF.l.cm, sF.l.amp, (int)sF.l.st, luna_bytewise);
  }
  else if (is(s, "lbyte", &a)) { luna_bytewise = (int)atof_s(a) ? 1 : 0; uart_printf("luna read %s\r\n", luna_bytewise ? "byte by byte" : "block"); }
  else if (is(s, "cal", &a)) { if (!running) { imu_calibrate(&imu, 500); uart_puts("gyro calibrated\r\n"); } }
  else if (is(s, "luna", &a)) {   /* "luna L" / "luna R": the only Luna at 0x10 gets the side address (unplug the front Luna first) */
    while (*a == ' ') a++;
    uint8_t na = (*a == 'L' || *a == 'l') ? ADDR_LUNA_L : (*a == 'R' || *a == 'r') ? ADDR_LUNA_R : 0;
    if (!na || running) uart_puts("usage: luna L | luna R  (connect only that Luna, default address 0x10)\r\n");
    else if (!luna_probe(ADDR_LUNA_F)) uart_puts("no TF-Luna at 0x10\r\n");
    else uart_printf("TF-Luna 0x10 -> 0x%x %s, power-cycle then type sensors\r\n", na, luna_change_address(ADDR_LUNA_F, na) ? "saved" : "FAILED");
  }
  else if (is(s, "lunaaddr", &a)) { unsigned o = hexnum(a); a = skipnum(a); unsigned n = hexnum(a);   /* "lunaaddr 0x11 0x10" */
    if (!running && o && n && n < 0x78) uart_printf("lunaaddr 0x%x -> 0x%x %s\r\n", o, n, luna_change_address((uint8_t)o, (uint8_t)n) ? "saved" : "FAILED"); }
  else if (is(s, "base", &a)) P.base = atof_s(a);
  else if (is(s, "kw", &a)) P.kw = atof_s(a);
  else if (is(s, "kh", &a)) P.kh = atof_s(a);
  else if (is(s, "kr", &a)) P.kr = atof_s(a);
  else if (is(s, "wall", &a)) P.wall_mm = atof_s(a);
  else if (is(s, "open", &a)) P.open_mm = atof_s(a);
  else if (is(s, "turn", &a)) P.front_turn_cm = atof_s(a);
  else if (is(s, "slow", &a)) P.front_slow_cm = atof_s(a);
  else if (is(s, "tspd", &a)) P.turn_speed = atof_s(a);
  else if (is(s, "lead", &a)) P.turn_lead_deg = atof_s(a);
  else if (is(s, "ki", &a)) { if (*a) P.ki = atof_s(a); uart_printf("ki %f (auto trim, 0 = off), learned steering bias %f\r\n", P.ki, C.sbias); }
  else if (is(s, "trim", &a)) { if (*a) { int t = (int)atof_s(a); if (t >= -300 && t <= 300) trim = t; } uart_printf("trim %d (+ = slow left, car pulls right)\r\n", trim); }
  else if (is(s, "dir", &a)) { while (*a == ' ') a++; P.turn_dir = *a == 'L' || *a == 'l' ? 1 : *a == 'R' || *a == 'r' ? -1 : 0; }
  /* wide-lobby corners: "side L|R|0", "copen mm", "clen mm", "cgap mm", "cross mm", "cskip mm", "spdk k", "spd0 permille" */
  else if (is(s, "side", &a)) { while (*a == ' ') a++; P.open_side = *a == 'L' || *a == 'l' ? 1 : *a == 'R' || *a == 'r' ? -1 : 0; }
  else if (is(s, "copen", &a)) P.corner_open_mm = atof_s(a);
  else if (is(s, "clen", &a)) P.corner_len_mm = atof_s(a);
  else if (is(s, "cgap", &a)) P.corner_gap_mm = atof_s(a);
  else if (is(s, "cross", &a)) P.cross_mm = atof_s(a);
  else if (is(s, "cskip", &a)) P.cross_skip_mm = atof_s(a);
  else if (is(s, "spdk", &a)) P.spd_k = atof_s(a);
  else if (is(s, "spd0", &a)) P.spd_dead = atof_s(a);
  /* course map: "map 0|1", "mn N" (corners per lap), "mwin K LO HI" (metres since start / previous corner), "mfin M" (stop M metres after the last corner, 0 = off) */
  else if (is(s, "map", &a)) P.map_on = atof_s(a) > 0;
  else if (is(s, "mn", &a)) { int n = (int)atof_s(a); if (n >= 1 && n < MAP_MAX) P.map_n = n; }
  else if (is(s, "mwin", &a)) { int k = (int)atof_s(a); a = skipnum(a); float lo = atof_s(a); a = skipnum(a); float hi = atof_s(a);
    if (k >= 0 && k < MAP_MAX && hi > lo) { P.map_lo[k] = lo * 1000; P.map_hi[k] = hi * 1000; }
    if (k >= 0 && k < MAP_MAX) uart_printf("corner %d window %d..%d m\r\n", k, (int)(P.map_lo[k] / 1000), (int)(P.map_hi[k] / 1000)); }
  else if (is(s, "mfin", &a)) P.map_fin_mm = atof_s(a) * 1000;
  else if (is(s, "mdiag", &a)) { int k = (int)atof_s(a); a = skipnum(a); float d = atof_s(a); a = skipnum(a); float m = atof_s(a);
    /* "mdiag K DEG M": corner K+1 = turn DEG, drive M metres, turn the rest (DEG 0 = plain 90) */
    if (k >= 0 && k < MAP_MAX && d >= 0 && d < 90 && m >= 0 && m < 20) { P.map_deg[k] = d; P.map_diag[k] = m * 1000; }
    if (k >= 0 && k < MAP_MAX) uart_printf("corner %d: %d deg, %d cm, then the rest\r\n", k, (int)P.map_deg[k], (int)(P.map_diag[k] / 10)); }
  /* corner cut: "cut 0|1", "cdeg D" (first turn), "cfront cm" (second turn when the front wall is this near), "cmax mm" (diagonal limit) */
  else if (is(s, "cut", &a)) P.cut_on = atof_s(a) > 0;
  else if (is(s, "cdeg", &a)) P.cut_deg = atof_s(a);
  else if (is(s, "cfront", &a)) P.cut_front_cm = atof_s(a);
  else if (is(s, "cmax", &a)) P.cut_max_mm = atof_s(a);
  else if (is(s, "wide", &a)) P.wide_mm = atof_s(a);      /* lobby: both walls farther apart than this -> follow the nearer one */
  else if (is(s, "keep", &a)) P.wide_keep_mm = atof_s(a);
  else if (is(s, "yaw", &a)) { P.yaw_on[0] = atof_s(a) > 0; const char *b = a; while (*b == ' ') b++; while (*b && *b != ' ') b++; while (*b == ' ') b++; if (*b) P.yaw_on[1] = atof_s(b) > 0; uart_printf("yaw L %d R %d\r\n", P.yaw_on[0], P.yaw_on[1]); }   /* corner method: 1 = two yaw turns, 0 = taught paths */
  else if (is(s, "arc", &a)) P.map_arc = atof_s(a) > 0;          /* taught corner paths on/off (off = plain 90 deg turns) */
  else if (is(s, "hold", &a)) P.hold_mm = atof_s(a);             /* after a corner: keep straight this far before trusting walls */
  else if (is(s, "realign", &a)) P.realign_k = atof_s(a);        /* heading correction from the walls (0 = off) */
  else if (is(s, "course", &a)) { while (*a == ' ') a++; float lane = P.lane_mm; ctrl_set_course(&P, *a == 'R' || *a == 'r'); P.lane_mm = lane; uart_printf("course %s\r\n", P.course ? "R (CW)" : "L (CCW)"); }   /* course L|R */
  else if (is(s, "lane", &a)) { float v = atof_s(a); if (v >= 0 && v <= 600) P.lane_mm = v; }   /* mm toward the inner wall */
  else if (is(s, "scut", &a)) { float k = atof_s(a); if (k >= 0 && k <= 1) P.steer_cut = k; }   /* steering vs speed at full PWM */
  else if (is(s, "gscale", &a)) { if (*a) { float g = atof_s(a); if (g > 0.8f && g < 1.2f) imu_scale = g; } uart_printf("gyro scale %f\r\n", imu_scale); }
  else if (is(s, "d", &a)) {      /* remote drive: "d L R" (permille), repeat every ~100 ms; no command for 300 ms -> stop */
    int l = (int)atof_s(a); a = skipnum(a); int r = (int)atof_s(a);
    if (!running) { if (l > 1000) l = 1000; if (l < -1000) l = -1000; if (r > 1000) r = 1000; if (r < -1000) r = -1000;
      motors(l, r); driving = l != 0 || r != 0; drive_until = millis() + DRIVE_HOLD_MS; }
  }
  else if (is(s, "m", &a)) {      /* manual motor test: "m 300 300" runs 0.5 s */
    int l = (int)atof_s(a); a = skipnum(a); int r = (int)atof_s(a);
    if (!running) { motors(l, r); delay_ms(500); motors(0, 0); }
  }
  else if (is(s, "params", &a)) {
    uart_printf("base %d kw %f kh %f kr %f wall %d open %d turn %d slow %d tspd %d lead %d dir %d trim %d\r\n", (int)P.base, P.kw, P.kh, P.kr, (int)P.wall_mm,
                (int)P.open_mm, (int)P.front_turn_cm, (int)P.front_slow_cm, (int)P.turn_speed, (int)P.turn_lead_deg, P.turn_dir, trim);
    uart_printf("course %s lane %d scut %f\r\n", P.course ? "R" : "L", (int)P.lane_mm, P.steer_cut);
    uart_printf("side %d copen %d clen %d cgap %d cross %d cskip %d spdk %f spd0 %d gscale %f\r\n", P.open_side, (int)P.corner_open_mm, (int)P.corner_len_mm,
                (int)P.corner_gap_mm, (int)P.cross_mm, (int)P.cross_skip_mm, P.spd_k, (int)P.spd_dead, imu_scale);
    uart_printf("cut %d cdeg %d cfront %d cmin %d cmax %d wide %d keep %d arc %d hold %d realign %f\r\n", P.cut_on, (int)P.cut_deg, (int)P.cut_front_cm, (int)P.cut_min_mm, (int)P.cut_max_mm, (int)P.wide_mm, (int)P.wide_keep_mm, P.map_arc, (int)P.hold_mm, P.realign_k);
    uart_printf("map %d n %d fin %d m:", P.map_on, P.map_n, (int)(P.map_fin_mm / 1000));
    for (int k = 0; k <= P.map_n; k++) uart_printf(" [%d] %d-%d %ddeg %dcm", k, (int)(P.map_lo[k] / 1000), (int)(P.map_hi[k] / 1000), (int)P.map_deg[k], (int)(P.map_diag[k] / 10));
    uart_printf(" | corners %d, window %d, %d m since last, odo %d%%\r\n", C.corners, ctrl_map_index(&C, &P), (int)(C.dist_mm / 1000), (int)(C.odo * 100));
  }
  else uart_puts("cmds: go stop course L|R lane MM status params sensors tel 0|1 cal | d L R (remote drive) | base kw kh kr wall open turn slow tspd lead trim N | dir L|R|A | side L|R|0 copen clen cgap cross cskip spdk spd0 N | gscale G | map 0|1 mn N mwin K LO HI mdiag K DEG M mfin M | cut 0|1 cdeg cfront cmax wide keep | arc 0|1 hold MM realign K | m L R | luna L|R | lunaaddr OLD NEW | gxyz | gaxis A S\r\n");
}

int main(void) {
  clock_init();
  pins_init();
  uart_init(BT_BAUD);
  i2c_init(I2C_HZ);
  pwm_init();
  adc_init();
  motors(0, 0);
  uart_puts("\r\n== car board Rev C ==\r\n");
  for (int i = 0; i < 3; i++) { led(1, 1); delay_ms(100); led(1, 0); delay_ms(100); }   /* LED Blink: MCU + clock alive */
  ctrl_defaults(&P);
  sensors_init();
  imu_start();
  C.st = ST_IDLE;
  float vb = battery_volts(); uart_printf("vbat %f V\r\n", vb);
  if (sL.type == SENS_NONE || sR.type == SENS_NONE || sF.type == SENS_NONE || !imu.ok) led(3, 1);   /* error LED: something missing */

  uint32_t t_ctrl = 0, t_tel = 0, t_bat = 0, t_led = 0; bool usr_prev = false, wk_prev = false; char line[64];
  /* competition: no Bluetooth. After RESET the car waits (LED 2 slow blink). USER (SW4) = CCW lap (left corners),
     WKUP (SW3) = CW lap (right corners): release the button, 1 s later it drives. While driving either button stops it. */
  uart_puts("ready: USER = left-corner lap (CCW), WKUP = right-corner lap (CW)\r\n");
  for (;;) {
    uint32_t now = millis();
    vl53_step();                                                       /* non-blocking */
    bool usr = gpio_read(BTN_USER_PORT, BTN_USER_PIN), wk = gpio_read(BTN_WKUP_PORT, BTN_WKUP_PIN);
    if ((usr && !usr_prev) || (wk && !wk_prev)) {
      if (running || driving) stop_run(usr ? "USER" : "WKUP");
      else {                                                           /* USER = CCW (left corners), WKUP = CW (right) */
        int cw = wk ? 1 : 0;
        while (gpio_read(BTN_USER_PORT, BTN_USER_PIN) || gpio_read(BTN_WKUP_PORT, BTN_WKUP_PIN)) {}
        float lane = P.lane_mm; ctrl_set_course(&P, cw); P.lane_mm = lane;
        uart_printf("course %s\r\n", cw ? "R (CW)" : "L (CCW)");
        for (int i = 0; i < 10; i++) { led(2, i & 1); delay_ms(100); }  /* 1 s to take your hand away */
        start_run();
      }
    }
    usr_prev = usr; wk_prev = wk;
    if (driving && (int32_t)(now - drive_until) > 0) { driving = false; motors(0, 0); }   /* remote-drive watchdog */
    if (uart_getline(line, sizeof line)) command(line);
    if ((uint32_t)(now - t_ctrl) >= 10u) {                             /* control at 100 Hz */
      t_ctrl = now;
      lunas_step(now);
      imu_update(&imu);
      if (running) {
        if ((uint32_t)(now - sL.t_ms) > SENSOR_STALE_MS || (uint32_t)(now - sR.t_ms) > SENSOR_STALE_MS) stop_run("side sensor stale");
        else {
          ctrl_in_t in = { (float)sL.mm, (float)sR.mm, front_cm(), imu.yaw_deg, now };
          int l, r; ctrl_step(&C, &P, &in, &l, &r); motors(l, r);
          if (C.st == ST_STOP) stop_run("lap done");
        }
      }
    }
    if (telemetry && (uint32_t)(now - t_tel) >= 100u) {                /* t,L,R,Fmm,yaw,ml,mr,state,vbat */
      t_tel = now;
      uart_printf("%u,%u,%u,%u,%f,%d,%d,%s,%f\r\n", now, sL.mm, sR.mm, sF.mm, imu.yaw_deg, ml, mr, driving ? "DRIVE" : ctrl_state_name(C.st), vb);
    }
    if ((uint32_t)(now - t_bat) >= 1000u) {                            /* battery 1 Hz */
      t_bat = now; vb = battery_volts(); P.vbat = vb;   /* travel estimate follows the battery */
      static int low_n;   /* motors pull the pack down for a moment (lap log: 5.6 V under load) -> stop only after 3 s low in a row */
      if (vb < VBAT_LOW_V && vb > 3.0f) { if (++low_n >= 3) { if (running) stop_run("battery low"); led(3, 1); } } else low_n = 0;
    }
    if ((uint32_t)(now - t_led) >= (running ? 100u : 500u)) { t_led = now; static bool h; h = !h; led(1, h); }
#ifdef HOST_TEST
    break;
#endif
  }
  return 0;
}
