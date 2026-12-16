#pragma once
#include <Arduino.h>

const char WEB_UI_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="vi">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no">
<title>Line Car PID Tuner</title>
<style>
  * { box-sizing: border-box; font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, sans-serif; }
  body { margin: 0; padding: 12px; background: #0f172a; color: #f8fafc; }
  .card { background: #1e293b; border: 1px solid #334155; border-radius: 14px; padding: 14px; margin-bottom: 12px; }
  h1 { font-size: 18px; margin: 0 0 8px; display: flex; justify-content: space-between; align-items: center; }
  .badge { font-size: 11px; padding: 3px 9px; border-radius: 99px; background: #334155; color: #94a3b8; }
  .badge.ok { background: #065f46; color: #6ee7b7; }
  .badge.warn { background: #7f1d1d; color: #fca5a5; }
  .sensors { display: grid; grid-template-columns: repeat(8, 1fr); gap: 5px; margin: 10px 0; }
  .s-dot { height: 34px; border-radius: 6px; background: #334155; display: flex; flex-direction: column; align-items: center; justify-content: center; font-size: 10px; font-weight: 700; color: #94a3b8; transition: 0.08s; }
  .s-dot.on { background: #f59e0b; color: #0f172a; box-shadow: 0 0 10px rgba(245,158,11,0.7); }
  .stats { display: grid; grid-template-columns: repeat(4, 1fr); gap: 6px; text-align: center; }
  .stat { background: #0f172a; border-radius: 10px; padding: 7px 3px; }
  .stat small { display: block; font-size: 10px; color: #94a3b8; }
  .stat b { font-size: 14px; font-family: monospace; color: #38bdf8; }
  .row-btn { display: grid; grid-template-columns: 1fr 1fr; gap: 10px; margin-bottom: 10px; }
  button { border: none; border-radius: 12px; padding: 13px 8px; font-size: 14px; font-weight: 700; cursor: pointer; color: #fff; }
  .btn-start { background: #10b981; }
  .btn-stop  { background: #ef4444; }
  .btn-cal   { background: #f59e0b; color: #0f172a; }
  .btn-save  { background: #3b82f6; }
  .btn-sub   { background: #334155; font-size: 13px; padding: 10px; }
  .slider-box { margin-bottom: 12px; }
  .sl-head { display: flex; justify-content: space-between; align-items: center; margin-bottom: 4px; font-size: 14px; }
  .sl-ctrl { display: flex; align-items: center; gap: 8px; }
  .sl-ctrl button { width: 34px; height: 34px; padding: 0; border-radius: 8px; background: #334155; font-size: 18px; }
  input[type=range] { flex: 1; height: 8px; accent-color: #38bdf8; }
  .toggles { display: grid; grid-template-columns: 1fr 1fr; gap: 8px; }
  .tog { background: #0f172a; border: 1px solid #334155; border-radius: 10px; padding: 10px; font-size: 13px; display: flex; justify-content: space-between; align-items: center; cursor: pointer; }
  .toast { position: fixed; bottom: 16px; left: 50%; transform: translateX(-50%); background: #10b981; color: #0f172a; padding: 8px 16px; border-radius: 99px; font-weight: 700; font-size: 13px; display: none; }
</style>
</head>
<body>
  <div class="card">
    <h1>Line Car PID <span id="st-badge" class="badge">ĐANG DỪNG</span></h1>
    <div class="sensors" id="s-bar">
      <div class="s-dot">S0</div><div class="s-dot">S1</div><div class="s-dot">S2</div><div class="s-dot">S3</div>
      <div class="s-dot">S4</div><div class="s-dot">S5</div><div class="s-dot">S6</div><div class="s-dot">S7</div>
    </div>
    <div class="stats">
      <div class="stat"><small>Sai số (Err)</small><b id="v-err">0</b></div>
      <div class="stat"><small>PWM (L/R)</small><b id="v-pwm">0/0</b></div>
      <div class="stat"><small>Độ mượt</small><b id="v-avg" style="color:#4ade80;">0</b></div>
      <div class="stat"><small>Số vạch</small><b id="v-vach" style="color:#f59e0b;">0</b></div>
    </div>
  </div>

  <div class="card">
    <div class="row-btn">
      <button id="btn-run" class="btn-start" onclick="toggleRun()">▶ CHẠY XE</button>
      <button class="btn-cal" onclick="doAction('cal')">🎯 QUÉT 4s</button>
    </div>
    <div class="row-btn" style="margin-bottom:0;">
      <button class="btn-save" onclick="doAction('save')">💾 LƯU FLASH</button>
      <button class="btn-sub" onclick="doAction('reset_err')">🔄 Reset Điểm & Vạch</button>
    </div>
  </div>

  <div class="card">
    <div class="slider-box">
      <div class="sl-head"><span><b>Kp</b> (chia 1000)</span><b id="val-kp" style="color:#38bdf8;">180</b></div>
      <div class="sl-ctrl">
        <button onclick="step('kp',-5)">−</button>
        <input id="sl-kp" type="range" min="0" max="400" value="180" oninput="setP('kp',this.value)">
        <button onclick="step('kp',5)">+</button>
      </div>
    </div>

    <div class="slider-box">
      <div class="sl-head"><span><b>Kd</b> (chia 1000 — Chống lắc)</span><b id="val-kd" style="color:#38bdf8;">0</b></div>
      <div class="sl-ctrl">
        <button onclick="step('kd',-10)">−</button>
        <input id="sl-kd" type="range" min="0" max="2000" value="0" oninput="setP('kd',this.value)">
        <button onclick="step('kd',10)">+</button>
      </div>
    </div>

    <div class="slider-box">
      <div class="sl-head"><span><b>Ki</b> (chia 1000 — nên để 0)</span><b id="val-ki" style="color:#38bdf8;">0</b></div>
      <div class="sl-ctrl">
        <button onclick="step('ki',-1)">−</button>
        <input id="sl-ki" type="range" min="0" max="50" value="0" oninput="setP('ki',this.value)">
        <button onclick="step('ki',1)">+</button>
      </div>
    </div>

    <div class="slider-box">
      <div class="sl-head"><span><b>Base Speed</b></span><b id="val-base" style="color:#4ade80;">200</b></div>
      <div class="sl-ctrl">
        <button onclick="step('base',-5)">−</button>
        <input id="sl-base" type="range" min="60" max="240" value="200" oninput="setP('base',this.value)">
        <button onclick="step('base',5)">+</button>
      </div>
    </div>

    <div class="slider-box" style="margin-bottom:4px;">
      <div class="sl-head"><span><b>Max Speed</b></span><b id="val-max" style="color:#f59e0b;">240</b></div>
      <div class="sl-ctrl">
        <button onclick="step('max',-5)">−</button>
        <input id="sl-max" type="range" min="100" max="255" value="240" oninput="setP('max',this.value)">
        <button onclick="step('max',5)">+</button>
      </div>
    </div>
  </div>

  <div class="card">
    <div class="toggles">
      <div class="tog" onclick="doAction('toggle_vach')"><span>Đếm vạch 180°</span><b id="v-en-vach">TẮT</b></div>
      <div class="tog" onclick="doAction('quay180')"><span>Test Quay 180°</span><b>🔄</b></div>
    </div>
  </div>

  <div id="toast" class="toast">Đã lưu!</div>

<script>
  let isRunning = false;
  let sendTimer = null;
  let initialized = false;

  function showToast(msg) {
    const t = document.getElementById('toast');
    t.textContent = msg;
    t.style.display = 'block';
    setTimeout(() => t.style.display = 'none', 1600);
  }

  function setP(name, val) {
    document.getElementById('val-' + name).textContent = val;
    document.getElementById('sl-' + name).value = val;
    clearTimeout(sendTimer);
    sendTimer = setTimeout(() => {
      fetch(`/set?${name}=${val}`).catch(()=>{});
    }, 60);
  }

  function step(name, delta) {
    const el = document.getElementById('sl-' + name);
    let v = parseInt(el.value) + delta;
    v = Math.max(parseInt(el.min), Math.min(parseInt(el.max), v));
    setP(name, v);
  }

  function toggleRun() {
    fetch('/cmd?a=' + (isRunning ? 'stop' : 'start')).then(() => poll());
  }

  function doAction(a) {
    if (a === 'cal') showToast('Đang quét 4 giây tiến/lùi...');
    if (a === 'save') showToast('Đã lưu thông số vào Flash ESP32!');
    if (a === 'quay180') showToast('Đang test quay đầu 180°...');
    fetch('/cmd?a=' + a).then(() => poll());
  }

  function poll() {
    fetch('/status').then(r => r.json()).then(d => {
      isRunning = d.run;
      const btn = document.getElementById('btn-run');
      const badge = document.getElementById('st-badge');
      if (d.cal) {
        badge.textContent = 'ĐANG QUÉT 4s...'; badge.className = 'badge warn';
      } else if (d.run) {
        btn.textContent = '⏹ DỪNG XE'; btn.className = 'btn-stop';
        badge.textContent = 'ĐANG CHẠY'; badge.className = 'badge ok';
      } else {
        btn.textContent = '▶ CHẠY XE'; btn.className = 'btn-start';
        badge.textContent = 'ĐANG DỪNG'; badge.className = 'badge';
      }
      document.getElementById('v-err').textContent = d.err;
      document.getElementById('v-pwm').textContent = d.pl + '/' + d.pr;
      document.getElementById('v-avg').textContent = d.avg;
      document.getElementById('v-vach').textContent = d.vach;
      document.getElementById('v-en-vach').textContent = d.evach ? 'BẬT' : 'TẮT';

      const dots = document.getElementById('s-bar').children;
      for (let i = 0; i < 8; i++) {
        dots[i].className = 's-dot' + ((d.bits & (1 << i)) ? ' on' : '');
      }

      if (!initialized) {
        ['kp','kd','ki','base','max'].forEach(k => {
          document.getElementById('sl-' + k).value = d[k];
          document.getElementById('val-' + k).textContent = d[k];
        });
        initialized = true;
      }
    }).catch(()=>{});
  }

  setInterval(poll, 220);
  poll();
</script>
</body>
</html>
)rawliteral";