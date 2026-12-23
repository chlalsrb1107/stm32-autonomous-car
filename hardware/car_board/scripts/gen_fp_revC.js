// Generates fp_all.il: one SKILL program that builds every car-board footprint (.dra + .psm) in C:/ebs/09_CarBoard/pcb/lib
// Units: mm. Coordinates are the TOP view, origin = footprint centre (pin 1 for headers is noted per part).
const fs = require('fs');
const LIB = 'C:/ebs/09_CarBoard/pcb/lib';

// ---------- padstacks
// th(name, drill, pad, square)  smd(name, w, h)
const PS = {};
const th = (name, drill, pad, sq = false) => (PS[name] = { th: true, drill, pad, sq });
const smd = (name, w, h) => (PS[name] = { th: false, w, h });
const npth = (name, drill) => (PS[name] = { npth: true, drill });
th('P100C180', 1.0, 1.8); th('P100S180', 1.0, 1.8, true);          // 2.54 headers, Molex 5267, sockets
th('P120C220', 1.2, 2.2); th('P120S220', 1.2, 2.2, true);          // module pins (LM2596S), wire pads
th('P080C160', 0.8, 1.6); th('P080S160', 0.8, 1.6, true);          // electrolytic, slide switch
th('P150C450', 1.5, 4.5); th('P150S450', 1.5, 4.5, true);          // 18650 holder tabs (solder tab or wire)
smd('S120X140', 1.2, 1.4);                                          // 0805 R/C/LED
smd('S090X120', 0.9, 1.2);                                          // SOT-23
smd('S200X560', 2.0, 5.6);                                          // PPTC 2920
npth('H320', 3.2);
th('P110C190', 1.1, 1.9);                                            // slide switch common pin
PS.SL110X326 = { slot: true, sx: 3.26, sy: 1.1, px: 4.06, py: 1.9 }; // plated oval slot: accepts switch pitch 2.54..4.7 mm                                                  // M3 holder mounting hole

function padstackSkill(n) {
  const p = PS[n];
  const pad = (layer, fig, w, h) => `make_axlPadStackPad(?layer "${layer}" ?type 'REGULAR ?figure '${fig} ?figureSize ${w}:${h})`;
  if (p.slot)
    return `axlDBCreatePadStack("${n}" make_axlPadStackDrill(?holeType 'OVAL_SLOT ?slotSize ${p.sx}:${p.sy} ?plating 'PLATED) list(${pad('TOP', 'OBLONG_X', p.px, p.py)} ${pad('BOTTOM', 'OBLONG_X', p.px, p.py)} ${pad('DEFAULT_INTERNAL', 'OBLONG_X', p.px, p.py)} ${pad('SOLDERMASK_TOP', 'OBLONG_X', p.px + 0.1, p.py + 0.1)} ${pad('SOLDERMASK_BOTTOM', 'OBLONG_X', p.px + 0.1, p.py + 0.1)}) t)`;
  if (p.npth)
    return `axlDBCreatePadStack("${n}" make_axlPadStackDrill(?holeType 'CIRCLE_DRILL ?drillDiameter ${p.drill} ?plating 'NON_PLATED ?figure 'CIRCLE ?figureSize 1.5:1.5 ?drillChar "N") list(${pad('TOP', 'CIRCLE', p.drill, p.drill)} ${pad('BOTTOM', 'CIRCLE', p.drill, p.drill)} ${pad('SOLDERMASK_TOP', 'CIRCLE', p.drill + 0.2, p.drill + 0.2)} ${pad('SOLDERMASK_BOTTOM', 'CIRCLE', p.drill + 0.2, p.drill + 0.2)}) t)`;
  if (p.th) {
    const f = p.sq ? 'SQUARE' : 'CIRCLE', m = p.pad + 0.1;
    return `axlDBCreatePadStack("${n}" make_axlPadStackDrill(?holeType 'CIRCLE_DRILL ?drillDiameter ${p.drill} ?plating 'PLATED ?figure 'CIRCLE ?figureSize 1.5:1.5 ?drillChar "${p.drill}") list(${pad('TOP', f, p.pad, p.pad)} ${pad('BOTTOM', f, p.pad, p.pad)} ${pad('DEFAULT_INTERNAL', 'CIRCLE', p.pad, p.pad)} ${pad('SOLDERMASK_TOP', f, m, m)} ${pad('SOLDERMASK_BOTTOM', f, m, m)}) t)`;
  }
  return `axlDBCreatePadStack("${n}" nil list(${pad('TOP', 'RECTANGLE', p.w, p.h)} ${pad('SOLDERMASK_TOP', 'RECTANGLE', p.w + 0.1, p.h + 0.1)} ${pad('PASTEMASK_TOP', 'RECTANGLE', p.w, p.h)}) t)`;
}

// ---------- footprints
// fp = { pins:[[num,padstack,x,y]], body:[x1,y1,x2,y2], silk:[[[x,y]...]], ref:[x,y], marks:[[x,y,'text']] }
const FP = {};
const rect = (x1, y1, x2, y2) => [[x1, y1], [x2, y1], [x2, y2], [x1, y2], [x1, y1]];
// single-row header along X, pin 1 at left, pitch p
function row(n, p, rnd, sq, extraW = 1.27, ref = 'top') {
  const pins = [], x0 = -(n - 1) * p / 2;
  for (let i = 0; i < n; i++) pins.push([String(i + 1), i === 0 ? sq : rnd, +(x0 + i * p).toFixed(3), 0]);
  const hw = (n - 1) * p / 2 + extraW, hh = 1.27;
  return { pins, body: [-hw, -hh, hw, hh], silk: [rect(-hw, -hh, hw, hh)], ref: [0, hh + 1.2] };
}
FP.SKT1X20_P254_D1143 = row(20, 2.54, 'P100C180', 'P100S180');
FP.JMP_2P_P254 = row(2, 2.54, 'P100C180', 'P100S180');
FP.HDR1X4_P254 = row(4, 2.54, 'P100C180', 'P100S180');
FP.HDR1X6_P254 = row(6, 2.54, 'P100C180', 'P100S180');
FP.CHG_2P_P254 = row(2, 2.54, 'P120C220', 'P120S220');           // B+ / B- wire pads
FP.CHG_2P_P254.marks = [[-1.27, -2.6, '+'], [1.27, -2.6, '-']];
// Universal 3-pin slide switch: common pin round, outer pins in plated slots spanning pitch 2.54..4.7 mm
FP.SW_SLIDE_SPDT_3P = { pins: [['1', 'SL110X326', -3.62, 0], ['2', 'P110C190', 0, 0], ['3', 'SL110X326', 3.62, 0]],
  body: [-6.5, -3.4, 6.5, 3.4], silk: [rect(-6.5, -3.4, 6.5, 3.4)], ref: [0, 4.6], marks: [[-3.62, -2.4, '1']] };
// Molex 5267 (2.5 mm), housing approx (n-1)*2.5+4.9 wide, 4.6 deep, pin row 1.5 mm from back wall
for (const n of [2, 6]) {
  const f = row(n, 2.5, 'P100C180', 'P100S180');
  const hw = (n - 1) * 2.5 / 2 + 2.45;
  f.body = [-hw, -3.1, hw, 1.5]; f.silk = [rect(-hw, -3.1, hw, 1.5), [[-hw, -2.3], [hw, -2.3]]]; f.ref = [0, 2.7];
  FP['MOLEX_5267_0' + n] = f;
}
// GY-6500: 1x10 header on the long edge, board 25.5 x 15.5 extends to -Y (VERIFY)
FP.MOD_GY6500 = row(10, 2.54, 'P100C180', 'P100S180');
FP.MOD_GY6500.body = [-12.75, -14.0, 12.75, 1.5]; FP.MOD_GY6500.silk = [rect(-12.75, -14.0, 12.75, 1.5)];
// TB6612FNG red module: 2x8, rows 15.24 apart, pads 1-8 left column top->bottom, 9-16 right column top->bottom
(() => {
  const pins = [];
  for (let i = 0; i < 8; i++) pins.push([String(i + 1), i === 0 ? 'P100S180' : 'P100C180', -7.62, +(8.89 - i * 2.54).toFixed(3)]);
  for (let i = 0; i < 8; i++) pins.push([String(i + 9), 'P100C180', 7.62, +(8.89 - i * 2.54).toFixed(3)]);
  FP.MOD_TB6612FNG = { pins, body: [-10.11, -10.26, 10.11, 10.26], silk: [rect(-10.11, -10.26, 10.11, 10.26)], ref: [0, 11.4] };
})();
// LM2596S module (VLT-VC021): IN+ top-left(1), IN- bottom-left(2), OUT+ top-right(3), OUT- bottom-right(4). 39.81 x 17.73 pin grid
FP.MOD_LM2596S_VC021 = {
  pins: [['1', 'P120S220', -19.905, 8.865], ['2', 'P120C220', -19.905, -8.865], ['3', 'P120C220', 19.905, 8.865], ['4', 'P120C220', 19.905, -8.865]],
  body: [-22.625, -9.495, 20.295, 11.655], silk: [rect(-22.625, -10.2, 21.3, 11.655)] /* kept clear of pads */, ref: [0, 0],
  marks: [[-16.5, 8.865, 'IN+'], [-16.5, -8.865, 'IN-'], [16.5, 8.865, 'OUT+'], [16.5, -8.865, 'OUT-']],
};
// AMS1117-3.3 module (PP-A148): VIN+ top-left(1), GND bottom-left(2), VOUT+ top-right(3), GND bottom-right(4). 22.12 x 2.51 grid
FP.MOD_AMS1117_33 = {
  pins: [['1', 'P100S180', -11.06, 1.255], ['2', 'P100C180', -11.06, -1.255], ['3', 'P100C180', 11.06, 1.255], ['4', 'P100C180', 11.06, -1.255]],
  body: [-12.77, -6.11, 12.77, 5.06], silk: [rect(-12.77, -6.11, 12.77, 5.06)], ref: [0, 0],
  marks: [[-8.5, 1.255, 'IN'], [8.5, 1.255, 'OUT']],
};
// 2x18650 holder 76.75 x 39.77. Tabs at x=+-40.6, y=+-9.5. Cells sit ANTI-PARALLEL (photo of last year's car: slot A - at one end,
// slot B - at the other), so the minus contacts are diagonal and the series link is a short hop at the right end:
// 1 CELL1- (-40.6,+9.5)  2 CELL1+ (+40.6,+9.5)  3 CELL2- (+40.6,-9.5)  4 CELL2+ (-40.6,-9.5). M3 holes at x=+-27.65
FP.BH_18650X2 = {
  pins: [['1', 'P150S450', -40.6, 9.5], ['2', 'P150C450', 40.6, 9.5], ['3', 'P150C450', 40.6, -9.5], ['4', 'P150C450', -40.6, -9.5],
    ['', 'H320', -27.65, 0], ['', 'H320', 27.65, 0]],
  body: [-43.5, -19.9, 43.5, 19.9], silk: [rect(-36.0, -19.9, 36.0, 19.9)] /* kept clear of tab pads */, ref: [0, 0],
  marks: [[-33.0, 9.5, '-'], [33.0, 9.5, '+'], [33.0, -9.5, '-'], [-33.0, -9.5, '+']],
};
// 0805 R/C, LED (pad 1 = cathode, bar on silk), SOT-23, PPTC 2920, radial electrolytic 6.3 mm / 2.5 mm
const two = (ps, dx) => [['1', ps, -dx, 0], ['2', ps, dx, 0]];
FP.SMR0805 = { pins: two('S120X140', 1.0), body: [-1.9, -1.0, 1.9, 1.0], silk: [], ref: [0, 1.7] };
FP.SMC0805 = { pins: two('S120X140', 1.0), body: [-1.9, -1.0, 1.9, 1.0], silk: [], ref: [0, 1.7] };
FP.LED0805 = { pins: two('S120X140', 1.0), body: [-1.9, -1.0, 1.9, 1.0], silk: [[[-2.2, -1.0], [-2.2, 1.0]]], ref: [0, 1.7] };
// AO3401A physical pins: 1 G (-0.95,-1.0), 2 S (+0.95,-1.0), 3 D (0,+1.0). Capture symbol: 1=G 2=D 3=S -> renumber pads
FP.SOT23_AO3401 = { pins: [['1', 'S090X120', -0.95, -1.05], ['3', 'S090X120', 0.95, -1.05], ['2', 'S090X120', 0, 1.05]],
  body: [-1.7, -1.9, 1.7, 1.9], silk: [[[-1.5, -0.3], [-1.5, 0.3]], [[1.5, -0.3], [1.5, 0.3]]], ref: [0, 2.4] };
FP.PPTC_2920 = { pins: two('S200X560', 3.1), body: [-4.4, -3.1, 4.4, 3.1], silk: [[[-1.8, -3.0], [1.8, -3.0]], [[-1.8, 3.0], [1.8, 3.0]]], ref: [0, 4.0] };
FP.CAPPOL_D6R3 = { pins: [['1', 'P080S160', -1.25, 0], ['2', 'P080C160', 1.25, 0]], body: [-3.4, -3.4, 3.4, 3.4],
  silk: [Array.from({ length: 37 }, (_, i) => [+(3.3 * Math.cos(i * Math.PI / 18)).toFixed(3), +(3.3 * Math.sin(i * Math.PI / 18)).toFixed(3)])],
  ref: [0, 4.2], marks: [[-2.3, 1.8, '+']] };

FP.MTG_M3 = { pins: [["", "H320", 0, 0]], body: [-3.5, -3.5, 3.5, 3.5], silk: [Array.from({ length: 37 }, (_, i) => [+(3.4 * Math.cos(i * Math.PI / 18)).toFixed(3), +(3.4 * Math.sin(i * Math.PI / 18)).toFixed(3)])], ref: [0, 4.5] };
// ---------- emit SKILL
const pt = ([x, y]) => `${x}:${y}`;
let s = `f=outfile("${LIB}/../scripts/fp_all.txt")\nchangeWorkingDir("${LIB}")\n`;
s += `oR=make_axlTextOrientation(?textBlock "3" ?rotation 0 ?mirrored nil ?justify "center")\n`;
s += `oM=make_axlTextOrientation(?textBlock "2" ?rotation 0 ?mirrored nil ?justify "center")\n`;
for (const [name, f] of Object.entries(FP)) {
  if (process.env.ONLY && !process.env.ONLY.split(",").includes(name)) continue;
  const nm = name.toLowerCase();
  s += `\n; ---- ${name}\nok=errset(axlOpenDesign(?design "${LIB}/${nm}.dra" ?mode "wf") t)\n`;
  s += `fprintf(f "${name} open=%L type=%L\\n" ok axlDesignType(nil))\n`;
  s += `r=errset(axlDBChangeDesignExtents(list(-120:-120 120:120)) t) fprintf(f " ext=%L\\n" r)\n`;
  for (const ps of [...new Set(f.pins.map(p => p[1]))]) s += `r=errset(${padstackSkill(ps)} t) fprintf(f " ps ${ps}=%L\\n" r)\n`;
  for (const [num, ps, x, y] of f.pins)
    s += num ? `r=errset(axlDBCreatePin("${ps}" ${x}:${y} make_axlPinText(?number "${num}" ?offset 0:0 ?text "1")) t) fprintf(f " pin ${num}=%L\\n" r)\n`
             : `r=errset(axlDBCreatePin("${ps}" ${x}:${y} nil) t) fprintf(f " mech=%L\\n" r)\n`;
  const [x1, y1, x2, y2] = f.body;
  s += `axlDBCreateRectangle(list(${x1}:${y1} ${x2}:${y2}) t "PACKAGE GEOMETRY/PLACE_BOUND_TOP")\n`;
  s += `axlDBCreateLine(list(${rect(x1, y1, x2, y2).map(pt).join(' ')}) 0.1 "PACKAGE GEOMETRY/ASSEMBLY_TOP")\n`;
  for (const l of f.silk) s += `axlDBCreateLine(list(${l.map(pt).join(' ')}) 0.15 "PACKAGE GEOMETRY/SILKSCREEN_TOP")\n`;
  for (const [x, y, t] of f.marks || []) s += `axlDBCreateText("${t}" ${x}:${y} oM "PACKAGE GEOMETRY/SILKSCREEN_TOP")\n`;
  s += `axlDBCreateText("REF*" ${pt(f.ref)} oR "REF DES/SILKSCREEN_TOP")\naxlDBCreateText("REF*" ${pt([(x1 + x2) / 2, (y1 + y2) / 2])} oM "REF DES/ASSEMBLY_TOP")\n`;
  s += `r=errset(axlSaveDesign(?design "${nm}" ?noConfirm t) t) fprintf(f " save=%L\\n" r)\n`;
  s += `r=errset(axlShell("create symbol ; fillin \\"${nm}.psm\\"") t) fprintf(f " psm=%L\\n" r)\n`;
  // (padstacks stay embedded in each .psm; exported from the board later)
}
s += `fprintf(f "ALL DONE\\n")\nclose(f)\n`;
fs.writeFileSync(__dirname + '/fp_all.il', s);
console.log('footprints', Object.keys(FP).length, Object.keys(FP).join(' '));
module.exports = { PS, padstackSkill, FP };
