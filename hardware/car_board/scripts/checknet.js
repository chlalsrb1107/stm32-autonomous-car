// Compare allegro/pstxnet.dat + pstxprt.dat with expected_nets.json
const fs=require('fs');const D=process.argv[2]||'C:/ebs/09_CarBoard/allegro';
const exp=require('./expected_nets.json');
const net=fs.readFileSync(D+'/pstxnet.dat','utf8').split(/\r?\n/);
const got={};let cur=null;
for(let i=0;i<net.length;i++){const l=net[i].trim();
 if(l==='NET_NAME'){cur=net[i+1].trim().replace(/^'|'$/g,'');got[cur]=[];}
 const m=l.match(/^NODE_NAME\s+(\S+)\s+(\S+)/);if(m&&cur)got[cur].push(m[1]+'.'+m[2]);}
const prt=fs.readFileSync(D+'/pstxprt.dat','utf8');const refs=[...prt.matchAll(/PART_NAME\s*\r?\n\s*(\S+)\s+'([^']+)'/g)].map(m=>[m[1],m[2]]);
const want=exp.nets;const norm=a=>[...a].sort().join(',');
let bad=0;for(const [n,ps] of Object.entries(want)){const g=got[n];if(!g||norm(g)!==norm(ps)){bad++;console.log('NET',n,'want',norm(ps),'got',g&&norm(g));}}
for(const n of Object.keys(got))if(!want[n]&&n!=='NC'){bad++;console.log('EXTRA NET',n,got[n].join(','));}
const wantRefs=exp.parts.map(p=>p.ref).sort();const gotRefs=refs.map(r=>r[0]).sort();
console.log('parts want',wantRefs.length,'got',gotRefs.length,'missing',wantRefs.filter(r=>!gotRefs.includes(r)),'extra',gotRefs.filter(r=>!wantRefs.includes(r)));
console.log('nets want',Object.keys(want).length,'got',Object.keys(got).length,'mismatches',bad);
