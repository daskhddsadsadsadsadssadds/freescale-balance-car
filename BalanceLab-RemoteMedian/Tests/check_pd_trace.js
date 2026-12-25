// 在电脑执行 node Tests/check_pd_trace.js，读取同一次采集的两张表。
'use strict';
const fs = require('node:fs');
const path = require('node:path');
const assert = require('node:assert/strict');
function read(name, count) {
    const file = path.join(__dirname, 'Data', name + '-20261217.csv');
    const lines = fs.readFileSync(file, 'utf8').trim().split(/\r?\n/).slice(1);
    assert.equal(lines.length, count);
    return lines.map(line => {
        const r = line.split(',').map(v => v.trim() ? Number(v) : NaN);
        assert.equal(r.length, 8);
        assert(r.every(Number.isInteger));
        return r;
    });
}
const hw = read('pd-hardware', 191);
const pd = read('pd-motion', 180);
const byTime = new Map(pd.map(r => [r[0], r]));
let matched = 0;
const run = [0, 0], peak = [0, 0];
let lastDir = 0;
for (const [i, row] of hw.entries()) {
    const t = row[0], motion = byTime.get(t);
    if (i) assert.equal(t - hw[i - 1][0], 50);
    assert.equal(row[7], 15);
    // 方向字高字节是上一控制周期的有符号指令，低字节是实测方向脚。
    const pwm = [row[5] << 16 >> 24, row[6] << 16 >> 24];
    const dir = Math.sign(pwm[0]);
    for (const k of [0, 1]) {
        const p = pwm[k];
        assert(Math.abs(p) <= 80);
        assert.equal(row[3+k], Math.floor(Math.abs(p)*7200/1000));
        assert.equal(row[5+k] & 255, p < 0 ? 2 : p > 0 ? 1 : 0);
        if (!motion) continue;
        const delta = (row[1+k] - hw[i-1][1+k]) << 16 >> 16;
        const speed = (k ? delta : -delta) * 1000 / 78;
        assert.equal(motion[6+k], Math.trunc(speed) || 0);
        if (dir !== lastDir) run[k] = 0;
        run[k] = dir && pwm.every(x => x*dir >= 70) && speed*dir < 30 ? run[k]+1 : 0;
        peak[k] = Math.max(peak[k], run[k]);
    }
    lastDir = dir;
    if (motion) ++matched;
}
assert.equal(matched, pd.length);
console.log({hardware: hw.length, matched, maxLagFrames:peak});
for (const dir of [1,-1]) {
    const onset = [6,7].map(k => pd.find((r,i) => i+2 < pd.length &&
        pd.slice(i,i+3).every(x => dir*x[k]>=50))?.[0]);
    console.log({dir, onset});
}
