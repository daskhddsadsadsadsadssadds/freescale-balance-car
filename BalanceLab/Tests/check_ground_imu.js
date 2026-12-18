// node Tests/check_ground_imu.js
// 仅分析历史数据，不读写控制板。时间相对落地模式接管时刻。
'use strict';
const fs = require('node:fs');
const path = require('node:path');
const assert = require('node:assert/strict');
const root = path.join(__dirname, 'Data');
function read(folder, name) {
    const lines = fs.readFileSync(path.join(root, folder, name+'.csv'),'utf8').trim().split(/\r?\n/);
    const keys = lines.shift().split(',');
    return lines.map(line => {
        const fields = line.split(',');
        assert.equal(fields.length, keys.length);
        return Object.fromEntries(fields.map((v,i) => {
            assert(v.trim() && Number.isFinite(Number(v)));
            return [keys[i], Number(v)];
        }));
    });
}
const peak = a => a.length ? Math.max(...a.map(Math.abs)) : null;
const fmt = x => x === null ? '-' : x.toFixed(3);
const table = [];
for (const folder of fs.readdirSync(root).sort()) {
    if (!folder.startsWith('ground-') || !fs.existsSync(path.join(root,folder,'imu.csv'))) continue;
    const rows = read(folder,'imu');
    const stop = rows.find(r=>r.result !== 1);
    assert(stop && !stop.after_stop && stop.left_pwm === 0 && stop.right_pwm === 0);
    const start = rows.find(r=>r.ms === 1000);
    if (!start) { console.log('No startup frames:', folder); continue; }
    const data = rows.slice(1).map((r,i) => {
        const prev = rows[i];
        const dt = r.ms - prev.ms;
        assert(dt >= 8 && dt <= 12);
        // 角速度乘周期，仅近似这段时间内的转角。加速度计同时受平移和重力影响。
        const dGyro = r.rate_dps * 0.01;
        const dAccel = r.accel_deg - prev.accel_deg;
        const estimate = prev.pitch_deg + dGyro;
        const norm = Math.hypot(r.ax,r.ay,r.az)/16384;
        assert(Math.abs(-Math.atan2(r.ay,r.ax)*180/Math.PI-6-r.accel_deg)<0.001);
        assert(Math.abs(estimate*0.98+r.accel_deg*0.02-r.pitch_deg)<0.001);
        return {...r,t:r.ms-1000,dGyro,dAccel,norm,dy:(r.ay-prev.ay)/16384};
    });
    const before = data.filter(r=>r.t>=-100 && r.t<0);
    const during = data.filter(r=>r.t>0 && r.t<=100 && r.ms<=stop.ms);
    const after = data.filter(r=>r.ms>stop.ms);
    assert(after.every(r=>r.left_pwm===0 && r.right_pwm===0));
    const jumps = a=>fmt(peak(a.map(r=>r.dAccel)));
    table.push({folder,stop_ms:stop.ms-1000,reason:stop.result,pre_jump:jumps(before),
        early_jump:jumps(during),early_rate:fmt(peak(during.map(r=>r.rate_dps))),
        post_jump:jumps(after),post_rate:fmt(peak(after.map(r=>r.rate_dps)))});
    if (folder === 'ground-feedback-20261218-174133') {
        const h = read(folder,'hw').at(-1);
        assert.equal(h.ms,stop.ms);
        assert(h.left_dir===2 && h.right_dir===2 && h.enable_mask===15);
        assert(h.ccr1===511 && h.ccr4===511 && h.left_cmd===-71 && h.right_cmd===-71);
        console.table(data.filter(r=>r.t>=30 && r.t<=120).map(r=>({
            ms:r.t,accel:r.accel_deg,pitch:r.pitch_deg,rate:r.rate_dps,
            dGyro:r.dGyro.toFixed(4),dAccel:fmt(r.dAccel),dAy_g:fmt(r.dy),norm_g:fmt(r.norm),pwm:r.left_pwm
        })));
    }
}
console.table(table);
