// 在项目根目录运行 node Tests/replay_ground.js。只读历史记录，不连接主板。
'use strict';
const fs = require('node:fs');
const path = require('node:path');
const assert = require('node:assert/strict');
const dir = path.join(__dirname,'Data','ground-gap-forward-20261218-170222');
function read(name) {
    const [head,...lines] = fs.readFileSync(path.join(dir,name+'.csv'),'utf8').trim().split(/\r?\n/);
    const fields = head.split(',');
    return lines.map(line => {
        const values = line.split(',').map(Number);
        assert(values.length === fields.length && values.every(Number.isFinite));
        return Object.fromEntries(fields.map((key,i) => [key,values[i]]));
    });
}
// 与 ground_compensate 保持一致。单位为千分比，peak 表示达到 70‰ 对应的输入。
function compensate(raw, peak) {
    const x = Math.abs(raw);
    if (x <= 6) return raw;
    const y = x < peak ? 6 + (x-6)*64/(peak-6) : 70 + (x-peak)*10/(80-peak);
    return Math.sign(raw)*Math.min(80,Math.round(y));
}
const imu = read('imu'), hw = read('hw'), pd = read('pd');
const stop = imu.find(r => r.result !== 1);
assert(stop && stop.result === 9 && stop.ms === 1560);
assert(imu.filter(r => r.ms >= stop.ms).every(r => !r.left_pwm && !r.right_pwm));
const run = imu.filter(r => r.ms >= 1000 && r.ms < stop.ms);
assert.equal(run.length,56);
const lookup = new Map(imu.map(r => [r.ms,r]));
for (const [i,r] of run.entries()) {
    assert.equal(r.ms,1000+10*i);
    const raw = Math.trunc(25*r.pitch_deg + 1.5*r.rate_dps);
    assert.equal(compensate(raw,18),r.left_pwm);
    assert.equal(r.left_pwm,r.right_pwm);
}
// 硬件寄存器在周期开始取样，反映上一帧指令；同周期的 PD 记录是新指令。
assert.equal(pd.length,11);
for (const r of pd) {
    const f = lookup.get(r.ms), prev = lookup.get(r.ms-10);
    const h = hw.find(x => x.ms === r.ms);
    assert.equal(r.raw,Math.trunc(25*f.pitch_deg + 1.5*f.rate_dps));
    assert.equal(r.left_pwm,f.left_pwm);
    assert.equal(r.right_pwm,f.right_pwm);
    assert.equal(h.ccr1,Math.floor(Math.abs(prev.left_pwm)*7.2));
    assert.equal(h.ccr4,Math.floor(Math.abs(prev.right_pwm)*7.2));
}
// 单因素回放。固定姿态序列，不模拟机械运动。
const cases = [[1.5,18],[1,18],[2,18],[1.5,24],[1.5,30]];
const result = cases.map(([kd,peak]) => {
    const series = run.map(r => compensate(Math.trunc(25*r.pitch_deg + kd*r.rate_dps),peak));
    const first = series.findIndex(x => Math.abs(x) === 80);
    return {kd,peak,reverse_ms:10*series.filter(x => x<0).length,
        min_pwm:Math.min(...series),max_step:Math.max(...series.slice(1).map((x,i)=>Math.abs(x-series[i]))),
        first_cap_ms:first<0?null:first*10,cap_ms:10*series.filter(x => Math.abs(x)===80).length};
});
console.table(result);
console.log('PASS 56 control frames, 11 paired hardware samples');

