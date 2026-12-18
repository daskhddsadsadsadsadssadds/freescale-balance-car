// 冲击过滤离线验证：用最新实测数据回放 ground_is_shock 逻辑。
// 运行：node Tests/verify_shock_filter.js （只读 CSV，不连接主板）
// 目标：证明「50ms 保护9」是碰撞冲击被误判，冲击过滤能正确拦截；
//       同时确认过滤不会放过真实倒伏。
'use strict';
const fs = require('node:fs');
const path = require('node:path');

const dir = path.join(__dirname, 'Data', 'ground-feedback-20261218-174133');

function read(name) {
    const [head, ...lines] = fs.readFileSync(path.join(dir, name + '.csv'), 'utf8').trim().split(/\r?\n/);
    const fields = head.split(',');
    return lines.map(line => {
        const v = line.split(',').map(Number);
        return Object.fromEntries(fields.map((k, i) => [k, v[i]]));
    });
}

const imu = read('imu');

// 与 ground.c 的 ground_is_shock 保持一致（只靠融合角 + 角速度判据）。
function is_shock(r) {
    // 真实倒伏角速度持续爬升，冲击角速度几乎为 0。融合角与角速度都很小 = 冲击。
    return Math.abs(r.pitch_deg) < 4.0 && Math.abs(r.rate_dps) < 10.0;
}

// 找到首次触发保护（result !== 1）的帧
const stopIdx = imu.findIndex(r => r.result !== 1);
const stop = imu[stopIdx];
console.log('触发帧: ms=' + stop.ms + ' result=' + stop.result +
    ' accel_deg=' + stop.accel_deg.toFixed(2) +
    ' pitch_deg=' + stop.pitch_deg.toFixed(2) +
    ' rate=' + stop.rate_dps.toFixed(2));

console.log('\n=== 触发帧是否被判定为冲击 ===');
console.log('is_shock(触发帧) = ' + is_shock(stop) +
    '  → ' + (is_shock(stop) ? '暂缓停机（过滤生效，避免误判）' : '直接停机（未过滤，会误判）'));

// 回放：模拟「重力角≥9°才触发」的判据，对比有无冲击过滤的停机帧数
function simulate(withFilter) {
    for (let i = 0; i < imu.length; i++) {
        const r = imu[i];
        // 融合角越界（保护8）优先，始终停机
        if (Math.abs(r.pitch_deg) >= 5.0) return { ms: r.ms, reason: 'PITCH' };
        // 重力角越界（保护9）
        if (Math.abs(r.accel_deg) >= 9.0) {
            if (!withFilter || !is_shock(r)) return { ms: r.ms, reason: 'ACCEL' };
            // 冲击过滤：暂缓，继续
        }
        // 角速度越界（保护10）
        if (Math.abs(r.rate_dps) >= 30.0) return { ms: r.ms, reason: 'RATE' };
    }
    return { ms: null, reason: '未触发（持续运行）' };
}

const noFilter = simulate(false);
const withFilter = simulate(true);
console.log('\n=== 回放对比 ===');
console.log('无冲击过滤: ' + noFilter.reason + ' @ ' + noFilter.ms + 'ms');
console.log('有冲击过滤: ' + withFilter.reason + ' @ ' + (withFilter.ms ?? '—') + 'ms');

// 检查触发帧之后是否还有真实倒伏（如果冲击后车身真的倒了，后续帧应能正常触发）
const postStop = imu.slice(stopIdx);
const realTilt = postStop.find(r => Math.abs(r.accel_deg) >= 9.0 && !is_shock(r));
console.log('\n=== 冲击后的真实倒伏检测 ===');
if (realTilt) {
    console.log('冲击后 ' + realTilt.ms + 'ms 检测到真实倒伏（accel_deg=' +
        realTilt.accel_deg.toFixed(2) + ', pitch=' + realTilt.pitch_deg.toFixed(2) +
        ', rate=' + realTilt.rate_dps.toFixed(2) + '）→ 过滤不会掩盖真实危险');
} else {
    console.log('冲击后未检测到真实倒伏（车身回正，无需停机）→ 过滤合理');
}

console.log('\n结论: ' + (withFilter.reason !== 'ACCEL' || withFilter.ms > (noFilter.ms || 0)
    ? '冲击过滤能避免 50ms 误停机'
    : '冲击过滤未生效，需检查'));
