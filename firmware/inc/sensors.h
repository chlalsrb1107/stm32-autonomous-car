/* Sensor drivers on the shared I2C1 bus */
#ifndef SENSORS_H
#define SENSORS_H
#include <stdint.h>
#include <stdbool.h>

/* ---- VL53L0X (GY-530), register sequence after the widely used Pololu VL53L0X library (MIT) */
typedef struct { uint8_t addr; uint8_t stop_var; bool ok; uint16_t mm; uint32_t t_ms; } vl53_t;
bool vl53_init(vl53_t *s, uint8_t addr);          /* sensor must be the only one at 0x29 on the bus */
bool vl53_set_address(vl53_t *s, uint8_t new_addr);
void vl53_start_continuous(vl53_t *s);           /* back-to-back ranging (~33 ms budget) */
bool vl53_poll(vl53_t *s);                       /* non-blocking: true when a new value was read into s->mm */
#define VL53_OUT_OF_RANGE 8190

/* ---- TF-Luna in I2C mode (CONFIG pin 5 tied to GND: JP2 shorted for the front socket) */
#define LUNA_REG_DIST_L   0x00   /* cm */
#define LUNA_REG_AMP_L    0x02
#define LUNA_REG_TEMP_L   0x04
#define LUNA_REG_VER      0x0A
#define LUNA_REG_SAVE     0x20   /* write 0x01 */
#define LUNA_REG_REBOOT   0x21   /* write 0x02 */
#define LUNA_REG_ADDR     0x22
#define LUNA_REG_MODE     0x23   /* 0 continuous, 1 trigger */
#define LUNA_REG_TRIG     0x24   /* write 0x01 = one shot */
#define LUNA_REG_FPS_L    0x26
typedef enum { LUNA_OK = 0, LUNA_WEAK, LUNA_SATURATED, LUNA_NOREAD } luna_status_t;
typedef struct { uint8_t addr; bool ok; bool trigger_mode; uint16_t cm; uint16_t amp; luna_status_t st; uint32_t t_ms; } luna_t;
bool luna_probe(uint8_t addr);                   /* something answering the Luna version register at addr */
bool luna_init(luna_t *s, uint8_t addr, bool trigger_mode, uint16_t fps);
extern int luna_bytewise;
bool luna_fetch(luna_t *s);                      /* read distance + amplitude only (cm = 0 unless LUNA_OK) */
bool luna_trigger(luna_t *s);                    /* trigger mode: start one measurement */
bool luna_read(luna_t *s);                       /* fetch, and in trigger mode fire the next shot of the same sensor */
uint16_t luna_side_mm(const luna_t *s);          /* for wall following: saturated (< ~20 cm) -> 150 mm, weak/no target -> 8190 */
bool luna_change_address(uint8_t old_addr, uint8_t new_addr);   /* one Luna on the bus at that address; saved in its flash */
#define ADDR_LUNA_L 0x11
#define ADDR_LUNA_R 0x12

/* ---- MPU-6500 (GY-6500) gyro Z for heading */
typedef struct { bool ok; float bias_dps; float yaw_deg; float rate_dps; uint32_t t_ms; } imu_t;
bool imu_init(imu_t *s);
void imu_calibrate(imu_t *s, int samples);       /* keep the car still */
bool imu_update(imu_t *s);
extern uint32_t imu_rd_ok, imu_rd_fail; extern float imu_raw_dps; extern int imu_read6; extern int imu_axis, imu_sign; extern float imu_scale; bool imu_raw6(uint8_t reg, float out[3]);                       /* integrates yaw (deg, + = left / CCW seen from above) */

/* ---- battery */
float battery_volts(void);
#endif
