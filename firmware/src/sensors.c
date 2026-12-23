#include "sensors.h"
#include "hal.h"

/* ============================== VL53L0X ============================== */
#define SYSRANGE_START 0x00
#define SYSTEM_SEQUENCE_CONFIG 0x01
#define SYSTEM_INTERRUPT_CONFIG_GPIO 0x0A
#define SYSTEM_INTERRUPT_CLEAR 0x0B
#define RESULT_INTERRUPT_STATUS 0x13
#define RESULT_RANGE_STATUS 0x14
#define MSRC_CONFIG_CONTROL 0x60
#define FINAL_RANGE_MIN_COUNT_RATE_RTN_LIMIT 0x44
#define GLOBAL_CONFIG_SPAD_ENABLES_REF_0 0xB0
#define GLOBAL_CONFIG_REF_EN_START_SELECT 0xB6
#define DYNAMIC_SPAD_NUM_REQUESTED_REF_SPAD 0x4E
#define DYNAMIC_SPAD_REF_EN_START_OFFSET 0x4F
#define GPIO_HV_MUX_ACTIVE_HIGH 0x84
#define VHV_CONFIG_PAD_SCL_SDA_EXTSUP_HV 0x89
#define I2C_SLAVE_DEVICE_ADDRESS 0x8A
#define IDENTIFICATION_MODEL_ID 0xC0

static bool W(vl53_t *s, uint8_t r, uint8_t v) { return i2c_w8(s->addr, r, v); }
static uint8_t R(vl53_t *s, uint8_t r) { return i2c_r8(s->addr, r); }

static bool wait_flag(vl53_t *s, uint8_t reg, uint8_t mask, bool want_set, uint32_t to) {
  uint32_t t0 = millis();
  while (((R(s, reg) & mask) != 0) != want_set) { if ((uint32_t)(millis() - t0) > to) return false; }
  return true;
}
static bool spad_info(vl53_t *s, uint8_t *count, bool *aperture) {
  W(s, 0x80, 0x01); W(s, 0xFF, 0x01); W(s, 0x00, 0x00);
  W(s, 0xFF, 0x06); W(s, 0x83, R(s, 0x83) | 0x04);
  W(s, 0xFF, 0x07); W(s, 0x81, 0x01);
  W(s, 0x80, 0x01);
  W(s, 0x94, 0x6b); W(s, 0x83, 0x00);
  uint32_t t0 = millis();
  while (R(s, 0x83) == 0x00) { if ((uint32_t)(millis() - t0) > 50) return false; }
  W(s, 0x83, 0x01);
  uint8_t t = R(s, 0x92);
  *count = t & 0x7f; *aperture = (t >> 7) & 1;
  W(s, 0x81, 0x00); W(s, 0xFF, 0x06);
  W(s, 0x83, R(s, 0x83) & ~0x04);
  W(s, 0xFF, 0x01); W(s, 0x00, 0x01);
  W(s, 0xFF, 0x00); W(s, 0x80, 0x00);
  return true;
}
static bool ref_cal(vl53_t *s, uint8_t vhv) {
  W(s, SYSRANGE_START, 0x01 | vhv);
  if (!wait_flag(s, RESULT_INTERRUPT_STATUS, 0x07, true, 100)) return false;
  W(s, SYSTEM_INTERRUPT_CLEAR, 0x01); W(s, SYSRANGE_START, 0x00);
  return true;
}
/* DefaultTuningSettings from ST's API (as used by the Pololu library) */
static const uint8_t tuning[][2] = {
  {0xFF,0x01},{0x00,0x00},{0xFF,0x00},{0x09,0x00},{0x10,0x00},{0x11,0x00},{0x24,0x01},{0x25,0xFF},{0x75,0x00},
  {0xFF,0x01},{0x4E,0x2C},{0x48,0x00},{0x30,0x20},{0xFF,0x00},{0x30,0x09},{0x54,0x00},{0x31,0x04},{0x32,0x03},
  {0x40,0x83},{0x46,0x25},{0x60,0x00},{0x27,0x00},{0x50,0x06},{0x51,0x00},{0x52,0x96},{0x56,0x08},{0x57,0x30},
  {0x61,0x00},{0x62,0x00},{0x64,0x00},{0x65,0x00},{0x66,0xA0},{0xFF,0x01},{0x22,0x32},{0x47,0x14},{0x49,0xFF},
  {0x4A,0x00},{0xFF,0x00},{0x7A,0x0A},{0x7B,0x00},{0x78,0x21},{0xFF,0x01},{0x23,0x34},{0x42,0x00},{0x44,0xFF},
  {0x45,0x26},{0x46,0x05},{0x40,0x40},{0x0E,0x06},{0x20,0x1A},{0x43,0x40},{0xFF,0x00},{0x34,0x03},{0x35,0x44},
  {0xFF,0x01},{0x31,0x04},{0x4B,0x09},{0x4C,0x05},{0x4D,0x04},{0xFF,0x00},{0x44,0x00},{0x45,0x20},{0x47,0x08},
  {0x48,0x28},{0x67,0x00},{0x70,0x04},{0x71,0x01},{0x72,0xFE},{0x76,0x00},{0x77,0x00},{0xFF,0x01},{0x0D,0x01},
  {0xFF,0x00},{0x80,0x01},{0x01,0xF8},{0xFF,0x01},{0x8E,0x01},{0x00,0x01},{0xFF,0x00},{0x80,0x00},
};
bool vl53_init(vl53_t *s, uint8_t addr) {
  s->addr = addr; s->ok = false; s->mm = VL53_OUT_OF_RANGE;
  if (R(s, IDENTIFICATION_MODEL_ID) != 0xEE) return false;
  W(s, VHV_CONFIG_PAD_SCL_SDA_EXTSUP_HV, R(s, VHV_CONFIG_PAD_SCL_SDA_EXTSUP_HV) | 0x01);   /* 2.8 V I/O (GY-530) */
  W(s, 0x88, 0x00);
  W(s, 0x80, 0x01); W(s, 0xFF, 0x01); W(s, 0x00, 0x00);
  s->stop_var = R(s, 0x91);
  W(s, 0x00, 0x01); W(s, 0xFF, 0x00); W(s, 0x80, 0x00);
  W(s, MSRC_CONFIG_CONTROL, R(s, MSRC_CONFIG_CONTROL) | 0x12);
  i2c_w16(s->addr, FINAL_RANGE_MIN_COUNT_RATE_RTN_LIMIT, (uint16_t)(0.25f * (1 << 7)));   /* 0.25 MCPS */
  W(s, SYSTEM_SEQUENCE_CONFIG, 0xFF);
  uint8_t cnt; bool ap;
  if (!spad_info(s, &cnt, &ap)) return false;
  uint8_t map[6];
  if (!i2c_read(s->addr, GLOBAL_CONFIG_SPAD_ENABLES_REF_0, map, 6)) return false;
  W(s, 0xFF, 0x01); W(s, DYNAMIC_SPAD_REF_EN_START_OFFSET, 0x00); W(s, DYNAMIC_SPAD_NUM_REQUESTED_REF_SPAD, 0x2C);
  W(s, 0xFF, 0x00); W(s, GLOBAL_CONFIG_REF_EN_START_SELECT, 0xB4);
  uint8_t first = ap ? 12 : 0, en = 0;
  for (uint8_t i = 0; i < 48; i++) {
    if (i < first || en == cnt) map[i / 8] &= (uint8_t)~(1u << (i % 8));
    else if ((map[i / 8] >> (i % 8)) & 1u) en++;
  }
  i2c_write(s->addr, GLOBAL_CONFIG_SPAD_ENABLES_REF_0, map, 6);
  for (unsigned i = 0; i < sizeof tuning / sizeof tuning[0]; i++) W(s, tuning[i][0], tuning[i][1]);
  W(s, SYSTEM_INTERRUPT_CONFIG_GPIO, 0x04);                       /* new sample ready */
  W(s, GPIO_HV_MUX_ACTIVE_HIGH, R(s, GPIO_HV_MUX_ACTIVE_HIGH) & ~0x10);   /* INT active low */
  W(s, SYSTEM_INTERRUPT_CLEAR, 0x01);
  /* the Pololu library recomputes the timing budget here; the sensor default (~33 ms) is kept */
  W(s, SYSTEM_SEQUENCE_CONFIG, 0x01); if (!ref_cal(s, 0x40)) return false;
  W(s, SYSTEM_SEQUENCE_CONFIG, 0x02); if (!ref_cal(s, 0x00)) return false;
  W(s, SYSTEM_SEQUENCE_CONFIG, 0xE8);
  s->ok = true;
  return true;
}
bool vl53_set_address(vl53_t *s, uint8_t a) {
  if (!W(s, I2C_SLAVE_DEVICE_ADDRESS, a & 0x7F)) return false;
  s->addr = a; return true;
}
void vl53_start_continuous(vl53_t *s) {
  W(s, 0x80, 0x01); W(s, 0xFF, 0x01); W(s, 0x00, 0x00);
  W(s, 0x91, s->stop_var);
  W(s, 0x00, 0x01); W(s, 0xFF, 0x00); W(s, 0x80, 0x00);
  W(s, SYSRANGE_START, 0x02);                                     /* back-to-back */
}
bool vl53_poll(vl53_t *s) {
  if (!s->ok) return false;
  if ((R(s, RESULT_INTERRUPT_STATUS) & 0x07) == 0) return false;
  uint16_t mm = i2c_r16(s->addr, RESULT_RANGE_STATUS + 10);
  W(s, SYSTEM_INTERRUPT_CLEAR, 0x01);
  s->mm = (mm == 0 || mm >= 8190) ? VL53_OUT_OF_RANGE : mm;
  s->t_ms = millis();
  return true;
}

/* ============================== TF-Luna (I2C) ============================== */
bool luna_probe(uint8_t addr) {
  uint8_t v[3] = { 0, 0, 0 };
  if (!i2c_probe(addr) || !i2c_read(addr, LUNA_REG_VER, v, 3)) return false;
  return (v[0] | v[1] | v[2]) != 0 && v[2] < 20;                   /* firmware revision, minor, major (major is small) */
}
bool luna_init(luna_t *s, uint8_t addr, bool trig, uint16_t fps) {
  s->addr = addr; s->trigger_mode = trig; s->cm = 0; s->ok = false; s->st = LUNA_NOREAD;
  if (!luna_probe(addr)) return false;
  i2c_w8(addr, LUNA_REG_MODE, trig ? 1 : 0);
  if (!trig) { i2c_w8(addr, LUNA_REG_FPS_L, (uint8_t)fps); i2c_w8(addr, LUNA_REG_FPS_L + 1, (uint8_t)(fps >> 8)); }
  s->ok = true;
  return true;
}
int luna_bytewise = 0;   /* Bluetooth "lbyte 0|1" */
bool luna_fetch(luna_t *s) {
  if (!s->ok) return false;
  uint8_t b[4]; bool rd = true;
  if (luna_bytewise) { for (int i = 0; i < 4 && rd; i++) rd = i2c_read(s->addr, (uint8_t)(LUNA_REG_DIST_L + i), &b[i], 1); }
  else rd = i2c_read(s->addr, LUNA_REG_DIST_L, b, 4);
  if (!rd) { s->st = LUNA_NOREAD; return false; }
  uint16_t cm = (uint16_t)(b[0] | (b[1] << 8));
  s->amp = (uint16_t)(b[2] | (b[3] << 8));
  if (s->amp == 0xFFFF) s->st = LUNA_SATURATED;                    /* over-exposed: target very close (dead zone) */
  else if (s->amp < 100 || cm == 0) s->st = LUNA_WEAK;             /* no usable return */
  else s->st = LUNA_OK;
  s->cm = s->st == LUNA_OK ? cm : 0;
  s->t_ms = millis();
  return true;
}
bool luna_trigger(luna_t *s) { return s->ok && i2c_w8(s->addr, LUNA_REG_TRIG, 1); }
bool luna_read(luna_t *s) {
  bool r = luna_fetch(s);
  if (s->trigger_mode) luna_trigger(s);
  return r;
}
uint16_t luna_side_mm(const luna_t *s) {
  if (s->st == LUNA_OK) return s->cm < 20 ? 150 : (uint16_t)(s->cm * 10);
  if (s->st == LUNA_SATURATED) return 150;                         /* closer than ~20 cm: report "very close", never "open" */
  return VL53_OUT_OF_RANGE;
}
bool luna_change_address(uint8_t old_a, uint8_t new_a) {
  if (!i2c_w8(old_a, LUNA_REG_ADDR, new_a)) return false;
  delay_ms(5);
  if (!i2c_w8(new_a, LUNA_REG_SAVE, 0x01)) return false;
  delay_ms(50);
  return i2c_w8(new_a, LUNA_REG_REBOOT, 0x02);
}

/* ============================== MPU-6500 ============================== */
#define MPU_SMPLRT_DIV 0x19
#define MPU_CONFIG 0x1A
#define MPU_GYRO_CONFIG 0x1B
#define MPU_ACCEL_CONFIG 0x1C
#define MPU_GYRO_ZOUT_H 0x47
#define MPU_PWR_MGMT_1 0x6B
#define MPU_WHO_AM_I 0x75
#define GYRO_LSB_PER_DPS 65.5f    /* +-500 dps */
bool imu_init(imu_t *s) {
  s->ok = false; s->yaw_deg = 0; s->bias_dps = 0;
  uint8_t who = i2c_r8(ADDR_MPU6500, MPU_WHO_AM_I);
  if (who != 0x70 && who != 0x71 && who != 0x68) return false;     /* 6500 / 9250 / 6050 clones */
  i2c_w8(ADDR_MPU6500, MPU_PWR_MGMT_1, 0x80); delay_ms(100);       /* reset */
  i2c_w8(ADDR_MPU6500, MPU_PWR_MGMT_1, 0x01); delay_ms(10);        /* PLL clock */
  i2c_w8(ADDR_MPU6500, MPU_CONFIG, 0x03);                           /* DLPF ~41 Hz */
  i2c_w8(ADDR_MPU6500, MPU_SMPLRT_DIV, 0x00);
  i2c_w8(ADDR_MPU6500, MPU_GYRO_CONFIG, 0x08);                      /* +-500 dps */
  i2c_w8(ADDR_MPU6500, MPU_ACCEL_CONFIG, 0x08);                     /* +-4 g */
  s->t_ms = millis(); s->ok = true;
  return true;
}
/* gyro read diagnostics (Bluetooth "imu", "g6 0|1") */
uint32_t imu_rd_ok, imu_rd_fail; float imu_raw_dps; int imu_read6 = 1;
float imu_scale = 0.965f;   /* 2026-12-10 lap log: one 360 deg loop read 373 deg -> gyro reads ~3.5 % high ("gscale") */
int imu_axis = 2, imu_sign = 1;   /* yaw axis 0=X 1=Y 2=Z and sign ("gaxis A S"), in case the module is not flat */
bool imu_raw6(uint8_t reg, float out[3]) {   /* 3 signed 16-bit values from reg (0x3B accel, 0x43 gyro) */
  uint8_t b[6]; if (!i2c_read(ADDR_MPU6500, reg, b, 6)) return false;
  for (int i = 0; i < 3; i++) out[i] = (int16_t)((b[2 * i] << 8) | b[2 * i + 1]);
  return true;
}
static bool gyro_z(float *dps) {
  uint8_t b[6]; bool ok;
  if (imu_read6) { ok = i2c_read(ADDR_MPU6500, 0x43, b, 6); b[0] = b[2 * imu_axis]; b[1] = b[2 * imu_axis + 1]; }   /* GYRO_X..Z, take the yaw axis */
  else ok = i2c_read(ADDR_MPU6500, (uint8_t)(0x43 + 2 * imu_axis), b, 2);
  if (!ok) { imu_rd_fail++; return false; }
  imu_rd_ok++;
  *dps = imu_raw_dps = imu_sign * (int16_t)((b[0] << 8) | b[1]) / GYRO_LSB_PER_DPS;
  return true;
}
void imu_calibrate(imu_t *s, int n) {
  float sum = 0, v; int k = 0;
  for (int i = 0; i < n; i++) { if (gyro_z(&v)) { sum += v; k++; } delay_ms(2); }
  s->bias_dps = k ? sum / k : 0; s->yaw_deg = 0; s->t_ms = millis();
}
bool imu_update(imu_t *s) {
  float v;
  if (!s->ok || !gyro_z(&v)) return false;
  uint32_t now = millis(); float dt = (now - s->t_ms) * 0.001f; s->t_ms = now;
  s->rate_dps = (v - s->bias_dps) * imu_scale;
  if (s->rate_dps > -0.3f && s->rate_dps < 0.3f) s->rate_dps = 0;  /* dead band against drift */
  s->yaw_deg += s->rate_dps * dt;
  return true;
}

/* ============================== battery ============================== */
float battery_volts(void) {
  uint32_t a = 0; for (int i = 0; i < 8; i++) a += adc_read(VBAT_ADC_CH);
  return (a / 8.0f) * 3.3f / 4095.0f * VBAT_DIVIDER;
}
