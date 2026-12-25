// 在电脑上读取架空直立环 CSV，不连接主板。运行 node Tests/check_response.js
'use strict';
const fs = require('node:fs');
const path = require('node:path');
const files = process.argv.slice(2);
if (!files.length) {
    for (const name of ['response', 'front', 'pd-check']) {
        files.push(path.join(__dirname, 'Data', name + '-20261217.csv'));
    }
}

// 只用于筛查，不能据此确定电机故障。速度单位为千分之一转/秒。
function classify([, , , , left, right, vl, vr]) {
    const dir = Math.sign(left);
    if (left * dir < 70 || right * dir < 70) return '';
    if (vl * dir >= 50 && Math.abs(vr) < 30) return 'right ' + dir;
    if (vr * dir >= 50 && Math.abs(vl) < 30) return 'left ' + dir;
    return '';
}

for (const file of files) {
    const lines = fs.readFileSync(file, 'utf8').trim().split(/\r?\n/);
    if (lines.shift() !== 'elapsed_ms,pitch_cdeg,rate_cdeg_s,raw_permille,left_permille,right_permille,left_mrps,right_mrps' || !lines.length) {
        throw new Error('Unexpected input ' + file);
    }
    let previous = '', last = -1, count = 0, maxRun = 0;
    const events = [];
    for (const line of lines) {
        const row = line.split(',').map(value => value.trim() ? Number(value) : NaN);
        if (row.length !== 8 || !row.every(Number.isInteger) || row[0] <= last) {
            throw new Error('Bad sample ' + line);
        }
        const state = classify(row);
        // 换向、慢轮变更或采样缺失都要重新计数。
        if (state !== previous || row[0] - last !== 50) count = 0;
        count = state ? count + 1 : 0;
        if (count === 6) events.push({state, first_ms: row[0] - 250, flag_ms: row[0]});
        maxRun = Math.max(maxRun, count);
        previous = state;
        last = row[0];
    }
    console.log(path.basename(file), {samples: lines.length, maxRun, events});
}
