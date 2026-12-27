const fs = require('node:fs');
const assert = require('node:assert/strict');

function decode(b) {
    assert.equal(b.length,1032);
    if (b.every(x=>x===0)) return [];
    assert.equal(b.readUInt32LE(0),0x42415433,'固件或地址不匹配');
    assert.equal(b.readUInt32LE(8),0,'动作中，结束后再读');
    const total=b.readUInt32LE(4), rows=[];
    for(let n=Math.max(0,total-10);n<total;n++){
        const i=12+(n%10)*32;
        const row={endTick:b.readUInt32LE(i+24),accel:b.readInt16LE(i+28)/10,rate:b.readInt16LE(i+30)/10,seq:n+1,key:String.fromCharCode(b[i+10]),ms:b.readUInt16LE(i+4),
            turns:b.readFloatLE(i),start:b.readInt16LE(i+6)/10,peak:b.readInt16LE(i+8)/10,
            reason:b.toString('ascii',i+11,i+24).split('\0')[0]};
        assert(/^[WS]$/.test(row.key) && row.ms<=3000 && Number.isFinite(row.turns)
            && row.peak>=Math.abs(row.start) && /^[A-Z_]+$/.test(row.reason));
        const base=352+(n%10)*68;
        const count=b.readUInt32LE(base);
        assert(count<=301,'原始帧数异常');
        row.raw=[];
        for(let j=Math.max(0,count-8);j<count;j++){
            const off=base+4+(j%8)*8;
            const [ax,ay,az,gz]=[0,2,4,6].map(k=>b.readInt16LE(off+k));
            const norm=Math.hypot(ax,ay,az)/16384;
            const clip=[ax,ay,az,gz].some(v=>v===32767||v===-32768);
            row.raw.push({frame:j+1,ax,ay,az,gz,norm,clip});
        }
        rows.push(row);
    }
    const phase=b[336];
    assert(phase<=2);
    if(phase){
        const tick=b.readUInt32LE(332);
        const reason=b.toString('ascii',337,350).split('\0')[0];
        assert(/^[A-Z_]+$/.test(reason));
        const last=rows.at(-1);
        rows.fault={phase,tick,reason,gap:last?(tick-last.endTick)>>>0:null};
        if(phase===1){
            assert(last && last.endTick===tick);
            last.accel=last.rate=null;
        }
    }
    return rows;
}
function stats(rows){
    const ms=rows.map(r=>r.ms).sort((a,b)=>a-b), n=ms.length;
    if(!n) return null;
    const reasons={};
    for(const r of rows) reasons[r.reason]=(reasons[r.reason]||0)+1;
    const avg=a=>a.reduce((x,y)=>x+y,0)/n;
    const done=rows.filter(r=>r.reason==='DONE' && r.ms===3000).length;
    return {n,mean:avg(ms),median:(ms[Math.floor(n/2)]+ms[Math.floor((n-1)/2)])/2,
        min:ms[0],max:ms[n-1],turns:avg(rows.map(r=>r.turns)),peak:Math.max(...rows.map(r=>r.peak)),
        done,reasons};
}
function report(rows,circ){
    const lines=['# 前后行进实测记录','','|序号|方向|时长 ms|净转数|起始角 °|最大绝对倾角 °|结束原因|',
        '|---:|---|---:|---:|---:|---:|---|'];
    for(const r of rows) lines.push(['',r.seq,r.key,r.ms,r.turns.toFixed(4),r.start,r.peak,r.reason,''].join('|'));
    lines.push('','## 退出时刻与读数','','|序号|上电后 ms|加速度估算角 °|角速度 °/s|','|---:|---:|---:|---:|');
    for(const r of rows)lines.push(['',r.seq,r.endTick,r.accel??'无效',r.rate??'无效',''].join('|'));
    if(rows.fault){
        const f=rows.fault;
        lines.push('',f.reason+' 在上电计时 '+f.tick+' ms 锁定。'+(f.phase===1?'发生在最后一次行进期间，时长截至最后有效采样。':f.gap===null?'尚无行进记录。':'距最后一次行进结束 '+f.gap+' ms，故障发生时没有行进指令。'),
        '故障时刻不能直接视为碰撞时刻。');
    }
    for(const k of ['W','S']){
        const all=rows.filter(r=>r.key===k);
        if(!all.length)continue;
        lines.push('','## '+k,'',Object.entries(stats(all).reasons).map(([a,b])=>a+' '+b+' 次').join('，'));
        for(const [name,rs] of [['全部',all],['剔除手动中止',all.filter(r=>!['STOP','ZERO'].includes(r.reason))]]){
            const t=stats(rs);
            if(!t){ lines.push('','没有非手动中止的样本。'); continue; }
            lines.push('',name+'共 '+t.n+' 次，完整执行 '+t.done+'/'+t.n+'（'+(100*t.done/t.n).toFixed(1)+'%）。',
                '平均 '+t.mean.toFixed(1)+' ms，中位数 '+t.median+' ms，范围 '+t.min+'–'+t.max+' ms。',
                '平均净转数 '+t.turns.toFixed(4)+' 圈，最大绝对倾角 '+t.peak+'°。');
            if(circ)lines.push('按轮周长 '+circ+' mm 估算平均净位移 '+(circ*t.turns).toFixed(1)+' mm。');
            if(!all.some(r=>['STOP','ZERO'].includes(r.reason)))break;
        }
    }
    lines.push('','仅统计本次上电最近 10 次已结束的 W/S。STOP 和 ZERO 为手动中止。完整执行指 DONE 且达到 3000 ms。',
        '转数按左右平均轮速积分，前进为正，包含反向调整。受采样窗口和打滑影响，不能代替地面实测距离。');
    lines.push('','## 各次行进末尾的原始采样','',
        '每帧约 10 ms。GZ 是未扣零偏的原始计数。合加速度偏离 1 g 可能与运动或振动有关，单凭它无法判定碰撞。读取失败时记录止于最后一次成功读取。','',
        '|序号|帧号|AX|AY|AZ|GZ|合加速度 g|触及量程端点|',
        '|---:|---:|---:|---:|---:|---:|---:|---|');
    for(const r of rows)for(const f of r.raw)
        lines.push(['',r.seq,f.frame,f.ax,f.ay,f.az,f.gz,f.norm.toFixed(3),f.clip?'是':'',''].join('|'));
    return lines.join('\n');
}
function parseDump(text,address){
    const bytes=Buffer.alloc(1032);
    let offset=0;
    for(const line of text.split(/\r?\n/)){
        const m=line.match(/^\s*0x([\da-f]+)\s*:\s*(.+)$/i);
        if(!m)continue;
        assert.equal(parseInt(m[1],16),address+offset);
        for(const w of m[2].trim().split(/\s+/)){
            assert(/^[\da-f]{8}$/i.test(w));
            bytes.writeUInt32LE(parseInt(w,16),offset); offset+=4;
        }
    }
    assert.equal(offset,1032,'读取不完整');
    return bytes;
}
if(process.argv[2]==='test'){
    const b=fs.readFileSync('build/host/batch_fixture.bin');
    let dump='';
    for(let i=0;i<b.length;i+=4)dump+='0x'+(0x20000000+i).toString(16)+' : '+b.readUInt32LE(i).toString(16).padStart(8,'0')+'\n';
    const rows=decode(parseDump(dump,0x20000000));
    assert.deepEqual(rows.map(r=>r.seq),[3,4,5,6,7,8,9,10,11,12]);
    for(const r of rows){
        assert.equal(r.raw.length,r.seq===12?2:8);
        assert.equal(r.raw[0].az,r.seq===12?0:3);
        for(const f of r.raw){
            assert.equal(f.frame,f.az+1);
            assert.equal(f.ay,-100*r.seq);
            assert.equal(f.gz,-32768);
            assert(f.clip && f.norm>=1);
        }
    }
    assert.match(report(rows,0),/12\|2\|16384\|-1200\|1\|-32768/);
    const bad=Buffer.from(b);bad.writeUInt32LE(999,352);
    assert.throws(()=>decode(bad));
    assert.equal(rows.fault.gap,340);
    assert.equal(rows.at(-1).accel,-15.5);
    assert.equal(rows.at(-1).rate,22);
    assert.match(report(rows,0),/340 ms/);
    const wrap=Buffer.from(b);
    wrap.writeUInt32LE(0xfffffff0,12+32+24);
    wrap.writeUInt32LE(16,332);
    assert.equal(decode(wrap).fault.gap,32);
    assert.equal(stats(rows).median,750);
    assert.equal(stats(rows).mean,930);
    assert.equal(stats(rows).peak,5.5);
    assert.equal(stats(rows).turns,0.175);
    assert.equal(stats(rows).reasons.IMU_DATA,1);
    assert.equal(stats(rows).done,1);
    assert.equal(rows[5].turns,-0.5);
    assert.match(report(rows,200),/1\/7/);
    assert.match(report(rows,200),/-100.0 mm/);
    assert.deepEqual(decode(Buffer.alloc(1032)),[]);
    assert.throws(()=>parseDump('',0));
    b[8]=1;assert.throws(()=>decode(b));
    console.log('PASS ring order, time, turns, distance, manual stops, fault, active and incomplete reads');
}else{
    const [addr,path,c]=process.argv.slice(2);
    const circ=Number(c||0);
    assert(Number.isFinite(circ)&&circ>=0);
    const dumps=fs.readFileSync(0,'utf8').split('===NEXT===');
    assert.equal(dumps.length,2);
    const [a,b]=dumps.map(d=>parseDump(d,Number(addr)));
    assert(a.equals(b),'两次快照不同，稍后再读');
    const rows=decode(a);
    assert(rows.length||rows.fault,'本次上电尚无行进记录');
    fs.writeFileSync(path+'.json',JSON.stringify({rows,fault:rows.fault||null},null,2),{flag:'wx'});
    const md=report(rows,circ);
    fs.writeFileSync(path+'.md',md,{flag:'wx'});
    console.log(md);
}

