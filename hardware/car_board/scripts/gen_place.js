// Placement draft for the car board. Board 200 x 100 mm, origin bottom-left.
// FRONT = x 0 edge (sensors), REAR = x 200 edge (battery). Car's LEFT side = low y, RIGHT side = high y.
process.env.ONLY = '__none__';
const { PS, padstackSkill } = require('./gen_fp.js');
const fs = require('fs');
const BRD = 'C:/ebs/09_CarBoard/pcb/board/car_board_net.brd';
const LIB = 'C:/ebs/09_CarBoard/pcb/lib';

// [refdes, x, y, rotation]
const P = [
  // front: distance sensors + their local parts
  ['J3', 6, 50, 90], ['JP2', 14, 50, 90], ['C7', 12, 40, 90],
  ['J4', 6, 18, 90], ['C8', 12, 26, 90], ['R3', 12, 10, 90],      // TOF_L (left = low y)
  ['J5', 6, 82, 90], ['C9', 12, 74, 90], ['R4', 12, 90, 90],      // TOF_R
  // IMU near the middle of the front half, pins toward the Mango board
  ['U4', 42, 50, 270], ['R1', 30, 32, 0], ['R2', 30, 28, 0], ['C10', 38, 32, 0],
  // Mango board: long axis across the car, USB toward the right side (high y). Sockets 25.4 mm apart
  ['J1', 65.3, 50, 270], ['J2', 90.7, 50, 270], ['JP1', 65.3, 86, 0],
  ['R6', 78, 64, 90], ['R7', 78, 60, 90], ['C11', 78, 56, 90],        // battery sense, under the Mango board (SMD only)
  // power modules
  ['U1', 115, 85.5, 0], ['C3', 124, 70, 0], ['C4', 129, 70, 0],
  ['U2', 112, 60, 0], ['C5', 128, 58, 90], ['C6', 128, 54, 90],
  // motor driver
  ['U3', 112, 30, 0], ['R5', 97, 32, 90], ['C12', 127, 40, 90], ['C1', 130, 30, 0], ['C2', 127, 20, 90],
  // battery path (rear)
  ['BT1', 178, 50, 90], ['F1', 151, 62, 90], ['Q1', 151, 52, 0], ['R8', 151, 47, 0], ['U5', 151, 36, 90], ['SW1', 137, 5, 0],
  // motor connectors near the wheels
  ['J6', 35, 5, 0], ['J7', 150, 5, 0], ['J8', 35, 95, 180], ['J9', 150, 95, 180], ['C13', 150, 12, 0], ['C14', 150, 88, 0],
  // headers + LEDs
  ['J12', 112, 47, 0], ['J10', 78, 5, 0], ['J11', 78, 95, 0], ['D1', 140, 92, 90], ['R9', 140, 86, 90], ['D2', 90, 5, 0], ['R10', 95, 5, 0],
];
// TT motor mount screws (estimated from last year's photo, VERIFY): pairs 7.9 mm apart along x
const H = [];
for (const cx of [53, 141]) for (const y of [28, 72]) H.push([cx - 3.95, y], [cx + 3.95, y]);
// sensor bracket M3 holes (v5): front TF-Luna, left ToF, right ToF
H.push([21, 42], [21, 58], [22, 14], [30, 14], [19, 93], [27, 93]);

let s = `f=outfile("C:/ebs/09_CarBoard/pcb/scripts/place.txt")\nchangeWorkingDir("C:/ebs/09_CarBoard/pcb/board")\n`;
s += `r=errset(axlOpenDesign(?design "${BRD}" ?mode "w") t) fprintf(f "open=%L\\n" r)\n`;
s += `axlSetVariable("psmpath" ". ${LIB}") axlSetVariable("padpath" ". ${LIB}")\n`;
s += `foreach(sy axlDBGetDesign()->symbols axlDeleteObject(sy))
`;
for (const n of Object.keys(PS)) s += `r=errset(${padstackSkill(n)} t) fprintf(f "ps ${n}=%L\\n" r)\n`;
for (const [r, x, y, rot] of P) s += `r=errset(axlDBCreateSymbol("${r}" ${x}:${y} nil ${rot}) t) fprintf(f "${r}=%L\\n" r)\n`;
for (const [x, y] of H) s += `r=errset(axlDBCreateSymbol(list("MTG_M3" "package") ${x}:${y} nil 0) t) fprintf(f "H ${x},${y}=%L\\n" r)\n`;
s += `o=make_axlTextOrientation(?textBlock "6" ?rotation 90 ?mirrored nil ?justify "center")\n`;
if (!process.env.NOFRONT) s += `axlDBCreateText("FRONT" 22:50 o "BOARD GEOMETRY/SILKSCREEN_TOP")\n`;
s += `unplaced=nil foreach(c axlDBGetDesign()->components unless(c->symbol unplaced=cons(c->name unplaced)))\n`;
s += `fprintf(f "unplaced=%L\\n" unplaced)\n`;
s += `r=errset(axlSaveDesign(?design "car_board_net" ?noConfirm t) t) fprintf(f "save=%L\\nALL DONE\\n" r)\nclose(f)\n`;
fs.writeFileSync(__dirname + '/place.il', s);
console.log('placements', P.length, 'holes', H.length);
