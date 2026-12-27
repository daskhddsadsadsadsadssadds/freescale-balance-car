// 验证冲击过滤不会误拦真实倒伏。
// 运行：node Tests/verify_shock_real_tilt.js （只读 CSV，不连接主板）
'use strict';
const fs = require('node:fs');
const path = require('node:path');

const ACCEL_LSB_PER_G = 16384.0;
function accel_g(r) { return Math.hypot(r.ax / ACCEL_LSB_PER_G, r.ay / ACCEL_LSB_PER_G); }
function is_shock(r) {
    return Math.abs(r.pitch_deg) < 4.0 && Math.abs(r.rate_dps) < 10.0;
}

function read(dir, name) {
    const [head, ...lines] = fs.readFileSync(path.join(__dirname, 'Data', dir, name + '.csv'), 'utf8').trim().split(/\r?\n/);
    const f = head.split(',');
    return lines.map(l => { const v = l.split(',').map(Number); return Object.fromEntries(f.map((k, i) => [k, v[i]])); });
}

// 真实倒伏的两组数据，验证过滤不会把它们误拦
const cases = [
    ['ground-gap-forward-20261218-170222', 9],   // 真实倒伏触发保护9
    ['ground-kd1-repeat-20261218-172055', 10],   // 真实倒伏触发保护10（角速度）
];
for (const [dir, expectResult] of cases) {
    const imu = read(dir, 'imu');
    const stop = imu.find(r => r.result !== 1);
    console.log('=== ' + dir + ' ===');
    console.log('真实触发: ms=' + stop.ms + ' result=' + stop.result +
        ' accel_deg=' + stop.accel_deg.toFixed(2) +
        ' pitch=' + stop.pitch_deg.toFixed(2) +
        ' rate=' + stop.rate_dps.toFixed(2) +
        ' accel_g=' + accel_g(stop).toFixed(3));
    console.log('is_shock(触发帧) = ' + is_shock(stop) +
        (is_shock(stop) ? '  ⚠ 过滤会误拦真实倒伏！' : '  ✓ 过滤不会误拦，保护正常'));
    console.log('');
}
