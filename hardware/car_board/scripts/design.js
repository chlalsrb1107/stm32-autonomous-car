// Car carrier board — single source of truth for the schematic.
// Generates build.tcl (Capture) and expected_nets.json (for verification).
// Units: inches on a 22 x 17 in page. Pin numbers follow the footprint pad numbers.
const fs = require('fs');
// Library pin numbers (filled from probe of Discrete.olb) — footprint pads must match: SOT23 AO3401A 1=G 2=S 3=D
const MOS_PART = 'MOSFET P';
const MOS = { G: 1, D: 2, S: 3 };  // Discrete.olb 'MOSFET P': 1=GATE 2=DRAIN 3=SOURCE -> footprint SOT23_AO3401 pads renumbered to match
const LED = { A: 2, K: 1 };  // Discrete.olb 'LED': 1=CATHODE 2=ANODE

// [ref, lib, part, value, footprint, x, y, {pin: net}]
const parts = [];
const add = (ref, lib, part, value, fp, x, y, pins) => parts.push({ ref, lib, part, value, fp, x, y, pins });
const R = (ref, val, x, y, n1, n2) => add(ref, 'D', 'R', val, 'SMR0805', x, y, { 1: n1, 2: n2 });
const Cnp = (ref, val, x, y, n1, n2) => add(ref, 'D', 'CAP NP', val, 'SMC0805', x, y, { 1: n1, 2: n2 });

// ---------------- POWER (top-left)
// BT1: 2x18650 holder, pads 1=CELL1-, 2=CELL1+, 3=CELL2-, 4=CELL2+ (series link on PCB: CELL1+ = CELL2- = BAT_MID)
add('BT1', 'C', 'HEADER 4', '18650X2', 'BH_18650X2', 1.0, 1.5, { 1: 'GND', 2: 'BAT_MID', 3: 'BAT_MID', 4: 'BAT_P' });
// U5: 2S USB-C charger module SZH-MIN008, pads 1=B+, 2=B-  (VERIFY pinout / BM pad)
// Rev B: wired to a 2-pin pad pair (module mounted with tape) -> footprint is a plain 2-pin header
add('U5', 'C', 'HEADER 2', 'SZH-MIN008', 'CHG_2P_P254', 1.0, 3.5, { 1: 'BAT_PROT', 2: 'GND' });
// F1: PPTC FSMD300-15 (2920), 3A hold
add('F1', 'D', 'FUSE', 'FSMD300-15', 'PPTC_2920', 3.6, 1.8, { 1: 'BAT_P', 2: 'BAT_F' });
// SW1: slide switch SPDT, pin2 = common (VERIFY part)
add('SW1', 'D', 'SW SLIDE-SPDT', 'SLIDE_SW', 'SW_SLIDE_SPDT_3P', 5.6, 1.2, { 1: 'BAT_PROT', 2: 'VBAT_SW', 3: 'NC' });
// U1: LM2596S module (VLT-VC021), pads 1=IN+, 2=IN-, 3=OUT+, 4=OUT-
add('U1', 'C', 'HEADER 4', 'LM2596S', 'MOD_LM2596S_VC021', 7.2, 1.5, { 1: 'VBAT_SW', 2: 'GND', 3: '+5V', 4: 'GND' });
// U2: AMS1117-3.3 module, pads 1=VIN, 2=GND, 3=VOUT, 4=GND  (VERIFY pin names)
add('U2', 'C', 'HEADER 4', 'AMS1117-3V3', 'MOD_AMS1117_33', 7.2, 3.5, { 1: '+5V', 2: 'GND', 3: '+3V3', 4: 'GND' });
// JP1: 3.3V feed to Mango board (open when Mango USB powers its own 3.3V — REVIEW)
add('JP1', 'C', 'HEADER 2', 'JMP_3V3', 'JMP_2P_P254', 7.6, 5.3, { 1: '+3V3', 2: 'MCU_3V3' });
Cnp('C1', '220uF', 3.2, 3.6, 'VBAT_SW', 'GND');   // bulk at motor supply (polarized footprint, pad1 = +)
parts[parts.length - 1].part = 'CAPACITOR POL'; parts[parts.length - 1].fp = 'CAPPOL_D6R3';
Cnp('C2', '100nF', 4.2, 3.6, 'VBAT_SW', 'GND');
Cnp('C3', '10uF', 5.0, 3.6, '+5V', 'GND');
Cnp('C4', '100nF', 5.8, 3.6, '+5V', 'GND');
Cnp('C5', '10uF', 3.2, 5.4, '+3V3', 'GND');
Cnp('C6', '100nF', 4.2, 5.4, '+3V3', 'GND');
// Battery voltage sense: VBAT_SW -> 100k -> VBAT_ADC -> 33k -> GND  (8.4V -> 2.08V)
R('R6', '100k', 5.0, 5.4, 'VBAT_SW', 'VBAT_ADC');
R('R7', '33k', 5.8, 5.4, 'VBAT_ADC', 'GND');
Cnp('C11', '100nF', 6.6, 5.4, 'VBAT_ADC', 'GND');

// ---------------- MANGO BOARD SOCKETS (center)  J1 mates Mango J2, J2 mates Mango J3 (1x20 female)
const J1 = { 1: 'MCU_3V3', 8: 'I2C_SDA', 9: 'I2C_SCL', 13: 'TOFR_INT', 14: 'TOFL_INT', 15: 'XSHUT_R', 16: 'XSHUT_L', 20: 'GND' };
const J2 = { 1: 'GND', 3: 'VBAT_ADC', 4: 'EXP_PA5', 5: 'TB_PWMA', 6: 'TB_PWMB', 9: 'IMU_INT', 10: 'LIDAR_DRDY', 11: 'BT_TX', 12: 'BT_RX',
  13: 'TB_AIN1', 14: 'TB_AIN2', 15: 'TB_BIN1', 16: 'TB_BIN2', 19: 'TB_STBY', 20: 'MCU_3V3' };
for (let i = 1; i <= 20; i++) { J1[i] = J1[i] || 'NC'; J2[i] = J2[i] || 'NC'; }
add('J1', 'C', 'HEADER 20', 'MANGO_J2', 'SKT1X20_P254_D1143', 10.5, 1.5, J1);
add('J2', 'C', 'HEADER 20', 'MANGO_J3', 'SKT1X20_P254_D1143', 13.0, 1.5, J2);

// ---------------- MOTOR DRIVER (right)
// U3: TB6612FNG module, pads 1..8 = PWMA AIN2 AIN1 STBY BIN1 BIN2 PWMB GND ; 9..16 = VM VCC GND AO1 AO2 BO2 BO1 GND
add('U3', 'C', 'HEADER 16', 'TB6612FNG', 'MOD_TB6612FNG', 16.5, 1.5, {
  1: 'TB_PWMA', 2: 'TB_AIN2', 3: 'TB_AIN1', 4: 'TB_STBY', 5: 'TB_BIN1', 6: 'TB_BIN2', 7: 'TB_PWMB', 8: 'GND',
  9: 'VBAT_SW', 10: '+3V3', 11: 'GND', 12: 'MA1', 13: 'MA2', 14: 'MB2', 15: 'MB1', 16: 'GND' });
R('R5', '10k', 15.5, 4.6, 'TB_STBY', 'GND');           // keep driver in standby during MCU reset
Cnp('C12', '100nF', 16.3, 4.6, 'VBAT_SW', 'GND');      // at VM pin
// Motors (Molex 5267-02): left pair on channel A, right pair on channel B
add('J6', 'C', 'HEADER 2', 'MOTOR_FL', 'MOLEX_5267_02', 19.0, 1.5, { 1: 'MA1', 2: 'MA2' });
add('J7', 'C', 'HEADER 2', 'MOTOR_RL', 'MOLEX_5267_02', 19.0, 2.5, { 1: 'MA1', 2: 'MA2' });
add('J8', 'C', 'HEADER 2', 'MOTOR_FR', 'MOLEX_5267_02', 19.0, 3.5, { 1: 'MB1', 2: 'MB2' });
add('J9', 'C', 'HEADER 2', 'MOTOR_RR', 'MOLEX_5267_02', 19.0, 4.5, { 1: 'MB1', 2: 'MB2' });

// ---------------- SENSORS (bottom)
// Rev C (2026-11-15 class note): front TF-Luna on the shared I2C bus (trigger mode for several Lunas), USART3 freed for Bluetooth.
// J3 front, same pinout as J4/J5: 1 +5V, 2 GND, 3 SCL (Luna pin3), 4 SDA (Luna pin2), 5 Luna pin6 data-ready / VL53 INT, 6 Luna pin5 CONFIG / VL53 XSHUT
add('J3', 'C', 'HEADER 6', 'LIDAR_F', 'MOLEX_5267_06', 1.0, 8.5, { 1: '+5V', 2: 'GND', 3: 'I2C_SCL', 4: 'I2C_SDA', 5: 'LIDAR_DRDY', 6: 'LIDAR_MODE' });
add('JP2', 'C', 'HEADER 2', 'JMP_LUNA', 'JMP_2P_P254', 1.0, 10.3, { 1: 'LIDAR_MODE', 2: 'GND' });
Cnp('C7', '100nF', 3.6, 8.6, '+5V', 'GND');
// J4/J5 side sockets, VL53L0X or TF-Luna(I2C): 1 +5V, 2 GND, 3 SCL, 4 SDA, 5 INT/DRDY, 6 XSHUT/MODE (1k pull-down)
add('J4', 'C', 'HEADER 6', 'TOF_L', 'MOLEX_5267_06', 5.5, 8.5, { 1: '+5V', 2: 'GND', 3: 'I2C_SCL', 4: 'I2C_SDA', 5: 'TOFL_INT', 6: 'XSHUT_L' });
Cnp('C8', '100nF', 8.0, 8.6, '+5V', 'GND');
R('R3', '1k', 8.8, 8.6, 'XSHUT_L', 'GND');
add('J5', 'C', 'HEADER 6', 'TOF_R', 'MOLEX_5267_06', 10.5, 8.5, { 1: '+5V', 2: 'GND', 3: 'I2C_SCL', 4: 'I2C_SDA', 5: 'TOFR_INT', 6: 'XSHUT_R' });
Cnp('C9', '100nF', 13.0, 8.6, '+5V', 'GND');
R('R4', '1k', 13.8, 8.6, 'XSHUT_R', 'GND');
// U4 IMU GY-6500 (MPU6500), pads 1..10 = VCC GND SCL SDA EDA ECL AD0 INT NCS FSYNC  (VERIFY module pinout)
add('U4', 'C', 'HEADER 10', 'GY-6500', 'MOD_GY6500', 15.5, 8.5, {
  1: '+3V3', 2: 'GND', 3: 'I2C_SCL', 4: 'I2C_SDA', 5: 'NC', 6: 'NC', 7: 'GND', 8: 'IMU_INT', 9: '+3V3', 10: 'GND' });
Cnp('C10', '100nF', 18.3, 8.6, '+3V3', 'GND');
// I2C pull-ups (bus shared by IMU + side sensors)
R('R1', '4.7k', 19.1, 8.6, '+3V3', 'I2C_SCL');
R('R2', '4.7k', 19.9, 8.6, '+3V3', 'I2C_SDA');

// ---------------- REV B ADDITIONS (bottom band)
// Q1 reverse-battery protection, P-MOSFET high side: D = battery side (after fuse), S = load side, G -> 10k -> GND.
// Correct battery: body diode lifts S, Vgs = -Vbat -> channel on (both directions, so charging still works).
// Reversed battery: body diode blocks, Vgs ~ 0 -> off.  AO3401A: -30V, -4A, Vgs +-12V (2S max 8.4V OK)
add('Q1', 'D', MOS_PART, 'AO3401A', 'SOT23_AO3401', 1.0, 13.0, { [MOS.G]: 'Q1_G', [MOS.S]: 'BAT_PROT', [MOS.D]: 'BAT_F' });
R('R8', '10k', 2.6, 13.0, 'Q1_G', 'GND');
// Power LEDs: 5V (1k -> ~3mA), 3.3V (470R -> ~3mA)
R('R9', '1k', 4.4, 13.0, '+5V', 'LED5_A');
add('D1', 'D', 'LED', 'LED_5V', 'LED0805', 5.9, 13.0, { [LED.A]: 'LED5_A', [LED.K]: 'GND' });
R('R10', '470', 7.0, 13.0, '+3V3', 'LED33_A');
add('D2', 'D', 'LED', 'LED_3V3', 'LED0805', 8.5, 13.0, { [LED.A]: 'LED33_A', [LED.K]: 'GND' });
// Motor noise caps, one per driver channel (place next to the motor connectors; DNP if PWM ringing)
Cnp('C13', '100nF', 9.6, 13.0, 'MA1', 'MA2');
Cnp('C14', '100nF', 10.4, 13.0, 'MB1', 'MB2');
// J10 test header, J11 expansion (I2C + spare PA5 = Mango J3.4)
add('J10', 'C', 'HEADER 4', 'TEST', 'HDR1X4_P254', 11.5, 13.0, { 1: 'VBAT_SW', 2: '+5V', 3: '+3V3', 4: 'GND' });
add('J11', 'C', 'HEADER 6', 'EXPANSION', 'HDR1X6_P254', 14.0, 13.0, { 1: '+5V', 2: '+3V3', 3: 'GND', 4: 'I2C_SCL', 5: 'I2C_SDA', 6: 'EXP_PA5' });
// J12 Bluetooth socket (1x6 female, HC-05/HC-06 ZS-040 order): 1 STATE, 2 RXD <- MCU TX (PB10), 3 TXD -> MCU RX (PB11), 4 GND, 5 VCC 5V, 6 EN
add('J12', 'C', 'HEADER 6', 'BT_HC05', 'HDR1X6_P254', 16.5, 13.0, { 1: 'NC', 2: 'BT_TX', 3: 'BT_RX', 4: 'GND', 5: '+5V', 6: 'NC' });

const notes = [
  [1.0, 12.3, 'REV C: front Luna on I2C (trigger mode), USART3 -> Bluetooth J12. REV B: Q1 rev-prot / LEDs / motor caps / TEST + EXPANSION'],
  [1.0, 0.5, 'POWER: 2S 18650 -> PPTC F1 -> Q1 REV-PROT -> (CHARGER U5, SWITCH SW1) -> LM2596S(5V) -> AMS1117(3.3V)'],
  [10.5, 0.5, 'MANGO BOARD SOCKETS (J1=Mango J2, J2=Mango J3)'],
  [16.5, 0.5, 'MOTOR DRIVER TB6612FNG + 4 TT MOTORS'],
  [1.0, 7.6, 'DISTANCE SENSORS (Molex 5267-06) / IMU'],
  [1.0, 16.2, 'CAR CARRIER BOARD - KNU ICT-ABB - MinGyu Choi'],
  [1.0, 11.2, 'JMP_LUNA: SHORT for TF-Luna (I2C mode), OPEN for VL53L0X in front socket. JMP_3V3: car 3.3V -> Mango 3.3V (REMOVE when Mango USB is plugged)'],
  [1.0, 11.6, 'C1 220uF/16V electrolytic. Motor pairs: A=FL+RL, B=FR+RR'],
];

// ---------- emit Tcl
const q = s => '{' + s + '}';
let tcl = 'source C:/ebs/09_CarBoard/tools/lib.tcl\nL "=== build [clock format [clock seconds]]"\n';
for (const p of parts) tcl += `P ${p.lib} ${q(p.part)} ${p.x} ${p.y} ${p.ref} ${q(p.value)} ${q(p.fp)}\n`;
// Longer stubs where a net name would otherwise sit on top of a neighbour (units 0.01 in)
const stubOverride = { 'SW1.1': 80, 'F1.1': 80, 'Q1.1': 70, 'D1.2': 100, 'D2.2': 100 };
for (const p of parts) for (const [pin, net] of Object.entries(p.pins)) tcl += `N ${p.ref} ${pin} ${q(net)} ${stubOverride[p.ref + '.' + pin] || 30}\n`;
for (const [x, y, t] of notes) tcl += `T ${x} ${y} ${q(t)}\n`;
tcl += 'catch {ZoomAll}\nL "=== build done"\nset ok built\n';
fs.writeFileSync(__dirname + '/build.tcl', tcl);

// ---------- expected nets
const nets = {};
for (const p of parts) for (const [pin, net] of Object.entries(p.pins)) if (net !== 'NC') (nets[net] = nets[net] || []).push(`${p.ref}.${pin}`);
fs.writeFileSync(__dirname + '/expected_nets.json', JSON.stringify({ parts: parts.map(({ pins, ...r }) => r), nets }, null, 1));
const single = Object.entries(nets).filter(([n, v]) => v.length < 2);
console.log(`parts=${parts.length} nets=${Object.keys(nets).length} singlePinNets=${JSON.stringify(single)}`);
