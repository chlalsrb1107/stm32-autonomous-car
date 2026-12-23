// Sensor brackets for the car carrier board (board coordinates: x=0 front edge, y=0 left edge, z=0 board top). Units mm.
// Front: TF-Luna (35 x 21.25 x 13.5, ears 2x dia2.2 @30.5, 9 mm below top, back flange) -> L bracket on board holes (21,42)(21,58)
// Sides: GY-530 / VL53LXX-V2 (approx 25 x 10.7, M3 ear holes 19.3 apart, 6 pins on one long edge) standing vertical,
//        cantilevered ahead of the front wheels, on board holes (22,14)(30,14) left / (19,93)(27,93) right.
const { box, cyl, prism, U } = require('./csg.js');
const fs = require('fs');
const M3 = 1.7, M3TAP = 1.45, M2TAP = 0.9;   // radii: M3 clearance 3.4, M3 self-tap 2.9, M2 self-tap 1.8

function luna() {
  const zb = 18;                         // Luna bottom height: J3 + plugged 5264 housing (~11 mm) + room to bend the wires
  const plateX0 = 15.5, plateX1 = 18.0;  // Luna back flange sits on the front face x = 15.5, lens toward x = 2
  let b = U(
    box(plateX0, 30, 0, 25, 70, 3),                       // base
    box(plateX0, 30, 0, plateX1, 70, zb + 22),            // upright
    prism('y', [[plateX1, 3], [25, 3], [plateX1, 16]], 30, 32.5),   // gussets (outside the screw heads)
    prism('y', [[plateX1, 3], [25, 3], [plateX1, 16]], 67.5, 70),
    box(11.5, 36, zb - 2, plateX0 + 0.01, 44, zb),         // ledges under the Luna body (alignment)
    box(11.5, 56, zb - 2, plateX0 + 0.01, 64, zb));
  const zEar = zb + 21.25 - 9;
  b = b.subtract(U(
    cyl('z', 21, 42, 0, M3, -1, 5), cyl('z', 21, 58, 0, M3, -1, 5),                    // to board
    cyl('x', 0, 50 - 15.25, zEar, M2TAP, plateX0 - 1, plateX1 + 1), cyl('x', 0, 50 + 15.25, zEar, M2TAP, plateX0 - 1, plateX1 + 1),
    box(plateX0 - 1, 44, 3, plateX1 + 1, 56, zb + 8)));   // full-height slot: cable leaves the Luna connector backwards, drops and returns forward under the Luna to J3                          // window for the Luna 1.25 mm connector + cable
  return b;
}

// side bracket; s = -1 left (sensor faces -y), +1 right (faces +y)
function side(s) {
  const P = s < 0 ? { yo: 2, holes: [[22, 14], [30, 14]], pad: [17.5, 9.3, 33.5, 18], link: [17.5, 6.9, 22, 9.4], beamX1: 22 }   // pad starts at y=9.3 so it can reach past the x=30 hole without touching J6 (y<=9.0)
                  : { yo: 98, holes: [[19, 93], [27, 93]], pad: [15, 88.5, 31, 97.5], link: null, beamX1: 19 };
  const yIn = P.yo - s * 4;                 // plate is 4 mm thick, outer face at yo
  const [ya, yb] = [Math.min(P.yo, yIn), Math.max(P.yo, yIn)];
  const xc = -4.75, zc = 13.5;              // module centre (module long axis vertical)
  const beamY = s < 0 ? [2, 7] : [93, 98];
  const wide = s < 0 ? [2, 8.5] : [91.5, 98];          // stay clear of J4 (y>=9.2) / J5 (y<=90.8)
  const gus = s < 0 ? [[6, 4], [8.5, 4], [6, 14]] : [[94, 4], [91.5, 4], [94, 14]];
  let b = U(
    box(-10.5, ya, 0, 3, yb, 27),                                   // sensor plate
    box(-10.5, beamY[0], 0, P.beamX1, beamY[1], 4),                 // arm
    box(-10.5, wide[0], 0, 3, wide[1], 4),                          // arm root under the plate
    box(P.pad[0], P.pad[1], 0, P.pad[2], P.pad[3], 3.5),            // base pad on the board holes
    prism('x', gus, -10.5, 3),                                      // gusset plate <-> arm
    ...(P.link ? [box(...P.link.slice(0, 2), 0, ...P.link.slice(2), 3.5)] : []));
  b = b.subtract(U(
    ...P.holes.map(([x, y]) => cyl('z', x, y, 0, M3, -1, 5)),
    cyl('y', xc, 0, zc - 9.65, M3TAP, ya - 1, yb + 1), cyl('y', xc, 0, zc + 9.65, M3TAP, ya - 1, yb + 1),   // module ear holes 19.3 apart
    box(-2.4, ya - 1, zc - 8.6, 0.6, yb + 1, zc + 8.6)));          // slot for the 6-pin header (pins on the rear long edge)
  return b;
}

const parts = { bracket_luna_front: luna(), bracket_tof_left: side(-1), bracket_tof_right: side(1) };
const out = {};
for (const [n, p] of Object.entries(parts)) {
  const [a, b] = p.bbox();
  out[n] = { tris: p.stl(`${__dirname}/${n}_assembly_pos.stl`, n), vol_cm3: +(p.volume() / 1000).toFixed(2), bbox: [a.map(v => +v.toFixed(2)), b.map(v => +v.toFixed(2))] };
  // print copy: moved so the part sits on z=0 near the origin
  p.translate(-a[0], -a[1], -a[2]).stl(`${__dirname}/${n}.stl`, n);
}
fs.writeFileSync(__dirname + '/parts.json', JSON.stringify(out, null, 1));
console.log(JSON.stringify(out, null, 1));
module.exports = { parts };
