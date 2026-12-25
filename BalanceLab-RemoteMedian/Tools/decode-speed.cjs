const fs=require("fs"),b=fs.readFileSync(process.argv[2]);
const lite=b.length===4800;
if(!lite && b.length!==4000)throw Error("expected 200 frames");
const csv=["ms,fresh,angle_deg,rate_dps,target_deg,integral_deg,left_rps,right_rps,left_pwm,right_pwm"+(lite?",yaw_dps,sync_left_delta,yaw_left_delta":"")];
let prev,elapsed=0,updates=0,gaps=0,turns=0,sync=0,last=0,peak=[0,0,0],at=-1;
for(let i=0;i<200;i++){
 const off=(lite?24:20)*i,ms=b.readUInt16LE(off),f=b.readUInt16LE(off+2);
 const v=[1000,10,1000,1000,1000,1000,1,1].map((s,k)=>b.readInt16LE(off+4+2*k)/s);
 if(i){const dt=(ms-prev+65536)%65536;elapsed+=dt;if(dt<8||dt>12)gaps++}
 if(f>1 || (f && at>=0 && i-at!==5))throw Error("bad speed tick");
 if(f){at=i;updates++}
 const sign=Math.sign(v[6]+v[7]);
 if(last*sign<0){turns++;sync+=f}
 if(sign)last=sign;
 peak=peak.map((p,k)=>Math.max(p,Math.abs(v[[0,2,3][k]])));
 if(lite)v.push(b.readInt16LE(off+20)/100,b.readInt8(off+22),b.readInt8(off+23));
 csv.push([elapsed,f,...v].join(","));prev=ms;
}
if(updates!==40)throw Error("incomplete");
fs.writeFileSync(process.argv[2]+".csv",csv.join("\n"));
console.log({elapsed,updates,gaps,turns,sync,peakAngleTargetIntegral:peak},csv[1],csv[6]);
