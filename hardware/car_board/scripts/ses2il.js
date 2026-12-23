// Convert a PCB Router session (.ses) into SKILL that recreates the routed clines and vias in the open board.
// usage: node ses2il.js r1.ses out.il  (board must be open in the Allegro GUI)
const fs = require('fs');
const [ses, out] = process.argv.slice(2);
const t = fs.readFileSync(ses, 'utf8');
const RES = 10000; // (resolution MM 10000)
const mm = v => (v / RES).toFixed(4);
const body = t.slice(t.indexOf('(network_out'));
const nets = body.split(/\n\s*\(net /i).slice(1);
let s = `f=outfile("C:/ebs/09_CarBoard/pcb/scripts/ses_import.txt")\nnw=0 nv=0 bad=0\n`;
s += `errset(axlDBCreatePadStack("VIA08D04" make_axlPadStackDrill(?holeType 'CIRCLE_DRILL ?drillDiameter 0.4 ?plating 'PLATED ?figure 'CIRCLE ?figureSize 1.0:1.0 ?drillChar "V") list(make_axlPadStackPad(?layer "TOP" ?type 'REGULAR ?figure 'CIRCLE ?figureSize 0.8:0.8) make_axlPadStackPad(?layer "BOTTOM" ?type 'REGULAR ?figure 'CIRCLE ?figureSize 0.8:0.8) make_axlPadStackPad(?layer "DEFAULT_INTERNAL" ?type 'REGULAR ?figure 'CIRCLE ?figureSize 0.8:0.8)) t) t)\n`;
// wipe existing etch first so the import can be re-run
s += `foreach(n axlDBGetDesign()->nets foreach(b n->branches foreach(c b->children when(member(c->objType list("path" "via" "shape")) axlDeleteObject(c)))))\n`;
let wires = 0, vias = 0;
for (const blk of nets) {
  const name = blk.trim().split(/\s/)[0];
  for (const m of blk.matchAll(/\(path (\w+) (\d+)\s+([-\d\s]+)\)/g)) {
    const [, layer, w, coords] = m;
    const n = coords.trim().split(/\s+/).map(Number);
    const pts = []; for (let i = 0; i < n.length; i += 2) pts.push(`${mm(n[i])}:${mm(n[i + 1])}`);
    s += `r=axlDBCreatePath(axlPathStart(list(${pts.join(' ')}) ${mm(+w)}) "ETCH/${layer}" "${name}") if(car(r) then nw=nw+1 else bad=bad+1 fprintf(f "FAIL wire ${name}\\n"))\n`;
    wires++;
  }
  for (const m of blk.matchAll(/\(via (\S+) (-?\d+) (-?\d+)\)/g)) {
    s += `r=axlDBCreateVia("VIA08D04" ${mm(+m[2])}:${mm(+m[3])} "${name}") if(car(r) then nv=nv+1 else bad=bad+1 fprintf(f "FAIL via ${name}\\n"))\n`;
    vias++;
  }
}
s += `fprintf(f "wires=%d vias=%d bad=%d\\nALL DONE\\n" nw nv bad)\nclose(f)\n`;
fs.writeFileSync(out, s);
console.log(`nets=${nets.length} wires=${wires} vias=${vias}`);
