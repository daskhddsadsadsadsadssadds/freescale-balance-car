// 从工程根目录运行 node Tests/check_wheel_trace.js。仅分析本次 50 ms 采样。
'use strict';
const fs = require('node:fs');
const path = require('node:path');
const assert = require('node:assert/strict');
function read(name, count) {
    const file = path.join(__dirname, 'Data', name + '-20261217.csv');
    const rows = fs.readFileSync(file, 'utf8').trim().split(/\r?\n/).slice(1);
    assert.equal(rows.length, count);
    return rows.map(line => {
        const row = line.split(',').map(v => v.trim() ? Number(v) : NaN);
        assert.equal(row.length, 8);
        assert(row.every(Number.isInteger));
        return row;
    });
}
const trace = read('wheel-trace', 153);
const motion = read('wheel-motion', 96);
let index = 0;
for (const [i, row] of trace.entries()) {
    assert.equal(row[7], 15, '输出使能异常，帧 ' + i);
    if (!row[0]) {
        assert.deepEqual(row.slice(3, 7), [0, 0, 0, 0]);
        continue;
    }
    const cmd = motion[index++];
    assert.equal(cmd[1], row[0]);
    assert.equal(cmd[3], ((index - 1) % 12 + 1) * 50);
    for (const k of [0, 1]) {
        const duty = cmd[4 + k];
        assert.equal(Math.sign(duty), row[0] % 2 ? 1 : -1);
        assert(Math.abs(duty) <= 80);
        assert.equal(row[3 + k], Math.floor(Math.abs(duty) * 7200 / 1000));
        assert.equal(row[5 + k], duty > 0 ? 1 : 2);
        // 保留差值低 16 位，再符号扩展。左轮镜像安装，计数方向取反。
        const delta = (row[1 + k] - trace[i - 1][1 + k]) << 16 >> 16;
        const speed = (k ? delta : -delta) * 1000 / (1560 * 0.05);
        assert.equal(cmd[6 + k], Math.trunc(speed) || 0, '测速不匹配，帧 ' + i);
    }
}
assert.equal(index, motion.length);
console.log('PASS', index, 'active frames,', trace.length - index, 'rest frames');
