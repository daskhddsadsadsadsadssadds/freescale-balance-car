// 离线计算，不连接主板。运行 node Tests/median_replay.cjs
const fs=require('node:fs'), path=require('node:path'), assert=require('node:assert/strict');
const dir=path.join(__dirname,'Data');
const config=fs.readFileSync(path.join(__dirname,'../User/Config/car_config.h'),'utf8');
function value(name){
    const match=config.match(new RegExp('^#define\\s+'+name+'\\s+([\\d.]+)','m'));
    assert(match,name); return Number(match[1]);
}
const dt=value('CONTROL_MS'),trim=value('PITCH_TRIM_DEG');
const hard=value('DRIVE_ACCEL_HARD'), joint=value('DRIVE_ACCEL_CUTOFF');
const stop=value('STOP_ACCEL_DEG'), rate=value('DRIVE_RATE_CUTOFF');
const pitch=value('START_ANGLE_DEG');
const file='BatchRaw-20261222-123849-010';
const {rows}=JSON.parse(fs.readFileSync(path.join(dir,file+'.json')));
function median(a){
    // 只看当前帧和前两帧，不用未来值。历史截断处前两帧不参与对比。
    return a.map((v,i)=>i<2?v:[a[i-2],a[i-1],v].sort((x,y)=>x-y)[1]);
}
const first=(a,h)=>a.findIndex(x=>Math.abs(x)>=h);
const count=(a,h)=>a.filter(x=>Math.abs(x)>=h).length;
const fmt=x=>x.toFixed(2);
const md=['# RemoteRaw 三帧中值离线回放','', '数据来自 '+file+'，每帧 '+dt+' ms。用当前与之前两帧的有符号加速度估算角取中值，逐次独立计算。','',
'|序号|指令|退出 ms|原因|原始末帧 °|中值 °|末帧角速度 °/s|','|---:|:---:|---:|---|---:|---:|---:|'];
let raw=[],filtered=[],frames=0;
for(const r of rows){
    const a=r.raw.map(f=>-Math.atan2(f.ay,f.ax)*180/Math.PI-trim);
    assert(a.length>=3);assert(Math.abs(a.at(-1)-r.accel)<0.101);
    const m=median(a);
    frames+=a.length;raw.push(...a.slice(2));filtered.push(...m.slice(2));
    md.push('|'+[r.seq,r.key,r.ms,r.reason,fmt(a.at(-1)),fmt(m.at(-1)),r.rate].join('|')+'|');
}
md.push('', '共 '+frames+' 帧，其中 '+raw.length+' 帧有完整三帧窗口。绝对值达到 '+hard+'° 的帧数由 '+count(raw,hard)+' 降至 '+count(filtered,hard)+'，达到 '+joint+'° 的由 '+count(raw,joint)+' 降至 '+count(filtered,joint)+'（含更高读数）。',
'','这里只比较加速度通道。联合退出还取决于融合角、角速度和历史状态。退出后没有继续行进的数据，无法估算完成率，也不能判定这些尖峰都是误报。','',
'## 早期倒伏记录','', '沿用旧记录的标定角和融合角，单独观察加速度通道。表中时间是记录本身的毫秒数。','',
'|记录|原实验停机 ms|原始达到 '+hard+'°|中值达到 '+hard+'°|角速度达到 '+rate+'°/s 或融合角超过 '+pitch+'°|','|---|---:|---:|---:|---:|');
for(const name of ['ground-gap-forward-20261218-170222','ground-kd1-repeat-20261218-172055']){
    const [header,...lines]=fs.readFileSync(path.join(dir,name,'imu.csv'),'utf8').trim().split(/\r?\n/);
    const csv=lines.map(l=>{const fields=l.split(',');return Object.fromEntries(header.split(',').map((h,i)=>[h,+fields[i]]));});
    assert(csv.every((v,i)=>!i||v.ms-csv[i-1].ms===dt));
    const a=csv.map(r=>r.accel_deg);
    const time=i=>csv[i]?.ms??'未达到';
    const end=csv.find(r=>r.result!==1);assert(end);
    md.push('|'+[name,end.ms,time(first(a,hard)),time(first(median(a),hard)),time(csv.findIndex(r=>Math.abs(r.rate_dps)>=rate||Math.abs(r.pitch_deg)>pitch))].join('|')+'|');
}
md.push('','历史窗口包括停机后的采样。旧实验的保护条件与当前固件不同，表内各列独立计算，不能用于判断当前整车停机时刻。','',
'## 合成输入边界检查','');
for(const h of [hard,stop]){
    let n=0;
    for(const sign of [-1,1]){
        for(const slope of [0.1,0.25,0.5,1,2]){
            const a=Array.from({length:Math.ceil(h/slope)+5},(_,i)=>sign*i*slope);
            assert.equal(first(median(a),h)-first(a,h),1);n++;
        }
        const pulse=[0,0,sign*(h+1),0,0];
        assert.equal(first(pulse,h),2);assert.equal(first(median(pulse),h),-1);
        const step=[0,0,sign*h,sign*h,sign*h];
        assert.equal(first(median(step),h),3);
    }
    md.push('- '+h+'° 通道，'+n+' 组正反斜坡与正反持续阶跃均晚 '+dt+' ms 越线。正反单帧脉冲均被完全滤除。');
}
md.push('','合成输入只测试单通道，不模拟车辆动力学。保留原始保护路径。建议在电机断开的静置条件下采集相同长度的基线，再与原地平衡及行进数据比较。');
const report=md.join('\n')+'\n';
fs.writeFileSync(path.join(dir,file+'-Median.md'),report);
console.log(report);
