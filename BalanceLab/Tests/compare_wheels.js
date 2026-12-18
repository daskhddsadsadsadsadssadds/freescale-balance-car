// 执行 node Tests/compare_wheels.js 复核两轮记录，只读 CSV，不连接小车。
'use strict';
const fs = require('node:fs');
const path = require('node:path');
const assert = require('node:assert/strict');

function read(file) {
    const csv = fs.readFileSync(path.join(__dirname,'Data',file),'utf8');
    const [header,...rows] = csv.trim().split(/\r?\n/);
    const keys = header.split(',');
    return rows.map(line => {
        const cells = line.split(',');
        assert.equal(cells.length, keys.length);
        return Object.fromEntries(cells.map((s,i) => {
            if (keys[i] === 'group') return [keys[i],s];
            assert(s.trim() && Number.isFinite(Number(s)));
            return [keys[i],Number(s)];
        }));
    });
}

const air = read('pair-20261217.csv');
assert.equal(air.length,16);
for (const group of ['uniform','split']) {
    const rows = air.filter(r => r.group === group);
    assert.equal(rows.length,8);
    for (const sign of [1,-1]) {
        const trials = rows.filter(r => Math.sign(r.raw_permille) === sign);
        assert.equal(trials.length,4);
        const starts = side => trials.filter(r => r[side+'_started'] === 1).length;
        console.log(group, sign, 'left', starts('left'), 'right', starts('right'), 'of 4');
    }
}

// 倒退为负。计数定时器是 16 位，左轮安装方向与右轮相反。
const delta = (a,b) => ((a-b)<<16)>>16;
assert.equal(delta(65534,0),-2);
assert.equal(delta(0,65535),1);
const runs = [
    'ground-trace-20261218-165317','ground-forward-20261218-165546',
    'ground-gap-20261218-170044','ground-gap-forward-20261218-170222',
    'ground-kd1-20261218-170908','ground-kd1-repeat-20261218-172055'
];
const table = runs.map(folder => {
    const hw = read(folder+'/hw.csv'), pd = read(folder+'/pd.csv');
    const imu = read(folder+'/imu.csv');
    const stop = imu.find(r => r.result !== 1);
    assert(stop && !stop.after_stop && !stop.left_pwm && !stop.right_pwm);
    // 取接管时或之前最后一个编码器快照为基点，避免把上电后的手动移动算进去。
    const base = hw.filter(r => r.ms <= 1000).at(-1);
    const active = hw.filter(r => r.ms > 1000 && r.ms <= stop.ms);
    assert(base && active.length >= 5 && active.every(r => r.ccr1 === r.ccr4));
    const interval = [base,...active];
    for (let i=1; i<interval.length; i++) {
        const a = interval[i-1], b = interval[i];
        const sample = pd.find(r => r.ms === b.ms);
        assert(sample && sample.left_pwm === sample.right_pwm);
        assert(Math.abs(b.ms-a.ms-50)<=2);
        const mrps = d => Math.trunc(d*1000/78) || 0;
        assert.equal(mrps(-delta(b.tim2,a.tim2)),sample.left_mrps);
        assert.equal(mrps(delta(b.tim3,a.tim3)),sample.right_mrps);
    }
    const counts = r => [-delta(r.tim2,base.tim2),delta(r.tim3,base.tim3)].join('/');
    return {folder,first_ms:active[0].ms-1000, fifth_ms:active[4].ms-1000,
        fifth_LR:counts(active[4]), last_ms:active.at(-1).ms-1000,
        last_LR:counts(active.at(-1)),stop_ms:stop.ms-1000,reason:stop.result};
});
console.table(table);

// 两次 Kd=1.0 试验。以接管时刻为 0，逐窗复算保护计数。
// CCR 记录在本次控制更新之前，必须与前一个 10 ms 周期的指令比较。
function checkKd1(folder) {
    const hw = read(folder+'/hw.csv');
    const imu = read(folder+'/imu.csv');
    const samples = new Map(read(folder+'/pd.csv').map(r => [r.ms,r]));
    const stop = imu.find(r => r.result !== 1);
    const frames = new Map(imu.map(r => [r.ms,r]));
    let left = 0, right = 0, direction = 0;
    const report = [];
    for (const h of hw.filter(h => h.ms >= 1000)) {
        const p = samples.get(h.ms), prior = frames.get(h.ms-10);
        assert(prior && p);
        const u = prior.left_pwm;
        assert.equal(u,prior.right_pwm);
        const ticks = Math.floor(Math.abs(u)*7200/1000);
        assert.equal(h.ccr1,ticks);
        assert.equal(h.ccr4,ticks);
        const dir = u < 0 ? -1 : 1;
        if (dir !== direction) left = right = 0;
        direction = dir;
        const strong = Math.abs(u) >= 70;
        left = strong && p.left_mrps*dir < 30 ? left+1 : 0;
        right = strong && p.right_mrps*dir < 30 ? right+1 : 0;
        report.push({ms:h.ms-1000,prev_pwm:u,left_mrps:p.left_mrps,
                     right_mrps:p.right_mrps,left_lag:left,right_lag:right});
    }
    assert.equal(report.length,samples.size);
    if (stop.result === 14) {
        assert(right === 6 && left < 6 && report.at(-1).ms === stop.ms-1000);
    } else {
        assert(stop.result === 10 && Math.abs(stop.rate_dps) >= 30);
        assert(Math.abs(stop.pitch_deg)<5 && Math.abs(stop.accel_deg)<9);
        assert(Math.max(left,right)<6);
    }
    console.log(folder, 'stop_ms',stop.ms-1000,'reason',stop.result);
    console.table(report);
}
runs.filter(name => name.startsWith('ground-kd1-')).forEach(checkKd1);
