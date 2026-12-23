const fs=require('fs'),zlib=require('zlib');const [inp,out,sc]=[process.argv[2],process.argv[3],+(process.argv[4]||4)];
const b=fs.readFileSync(inp);let o=0,f=[];while(f.length<4){let s='';while(/\s/.test(String.fromCharCode(b[o])))o++;while(!/\s/.test(String.fromCharCode(b[o])))s+=String.fromCharCode(b[o++]);f.push(s)}o++;
const W=+f[1],H=+f[2],w=Math.floor(W/sc),h=Math.floor(H/sc);const raw=Buffer.alloc((w*3+1)*h);
for(let y=0;y<h;y++){raw[y*(w*3+1)]=0;for(let x=0;x<w;x++)for(let c=0;c<3;c++){let s=0;for(let j=0;j<sc;j++)for(let i=0;i<sc;i++)s+=b[o+(((y*sc+j)*W)+x*sc+i)*3+c];raw[y*(w*3+1)+1+x*3+c]=s/(sc*sc)}}
const crc=(()=>{const t=[];for(let n=0;n<256;n++){let c=n;for(let k=0;k<8;k++)c=c&1?0xedb88320^(c>>>1):c>>>1;t[n]=c>>>0}return d=>{let c=~0;for(const x of d)c=t[(c^x)&255]^(c>>>8);return(~c)>>>0}})();
const ch=(ty,d)=>{const l=Buffer.alloc(4);l.writeUInt32BE(d.length);const td=Buffer.concat([Buffer.from(ty),d]);const c=Buffer.alloc(4);c.writeUInt32BE(crc(td));return Buffer.concat([l,td,c])};
const ih=Buffer.alloc(13);ih.writeUInt32BE(w,0);ih.writeUInt32BE(h,4);ih[8]=8;ih[9]=2;
fs.writeFileSync(out,Buffer.concat([Buffer.from([137,80,78,71,13,10,26,10]),ch('IHDR',ih),ch('IDAT',zlib.deflateSync(raw)),ch('IEND',Buffer.alloc(0))]));console.log(w,h);
