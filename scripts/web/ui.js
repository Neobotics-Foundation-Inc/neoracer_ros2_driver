/* Page helpers shared by the pages the car serves. Served at /ui/ui.js by
   scripts/webui.py; load it before the page's own script.

   NrUi.$(id), esc(text), icon(name, cls), pill(kind, word)
   NrUi.setHtml(id, html)   touches the DOM only when the markup changes
   NrUi.store.get(key, d), store.set(key, v)   localStorage, never throws
   NrUi.token(name)         a CSS custom property, for drawing on a canvas
   NrUi.font(size, weight)  the sans font at a size, for a canvas
   NrUi.toast(text)         a short confirmation at the bottom of the page
   NrUi.frames(img, path, ms)   live camera frames, one request in flight
   NrUi.keyLabel(key)       a file key as a label: laser_x_mm -> X (mm)
   NrUi.cap(text)           the first letter in upper case */
(function () {
  'use strict';
  const $ = (id) => document.getElementById(id);
  const esc = (s) => String(s).replace(/[&<>"]/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;' }[c]));
  // Hidden from screen readers, as the 8080 page's icons were: the word beside it is read.
  const icon = (name, cls = 'nr-icon') => `<svg class="${cls}" aria-hidden="true"><use href="ui/icons.svg?v={{asset}}#${esc(name)}"/></svg>`;
  const STATUS_ICON = { ok: 'check', warn: 'alert', err: 'cross', off: 'info', info: 'info' };
  // kind: ok | warn | err | off, each with its icon and word. The NeoRacer's
  // pill is the badge; its nr-status is a whole box.
  const pill = (kind, word) => `<span class="nr-badge ${kind}">${icon(STATUS_ICON[kind])}${esc(word)}</span>`;

  const shown = new Map();
  function setHtml(id, html) {
    if (shown.get(id) === html) return;
    shown.set(id, html);
    $(id).innerHTML = html;
  }

  const store = {
    get: (k, d) => { try { return localStorage.getItem(k) ?? d; } catch (err) { return d; } },
    set: (k, v) => { try { localStorage.setItem(k, v); } catch (err) { /* not remembered */ } },
  };

  const token = (name) => getComputedStyle(document.documentElement).getPropertyValue(name).trim();
  const font = (size, weight = 600) => `${weight} ${size}px ${token('--nr-font-sans') || '"Space Grotesk", "Helvetica Neue", Arial, sans-serif'}`;

  // File keys read as labels: laser_x_mm -> X (mm), odometry.speed_scale -> Odometry speed scale,
  // esc_model -> ESC model. A key with a capital or a space is a label already.
  const UNITS = { mm: '(mm)', deg: '(\u00b0)', hz: '(Hz)', v: '(V)', a: '(A)', s: '(s)', m: '(m)' };
  const ACRONYMS = { esc: 'ESC', imu: 'IMU', esp32: 'ESP32', gpu: 'GPU', rtc: 'RTC', led: 'LED', pwm: 'PWM', id: 'ID', fw: 'Firmware' };
  const SAY = { gyroscope: 'gyro' };
  function keyLabel(k) {
    k = String(k);
    if (!k || /[A-Z ]/.test(k)) return k;
    let words = k.split(/[._]/).filter(Boolean);
    if (words.length === 3 && /^(x|y|z|roll|pitch|yaw)$/.test(words[1])) words = words.slice(1);
    const unit = words.length > 1 && UNITS[words[words.length - 1]] ? UNITS[words.pop()] : '';
    let text = words.map((w) => ACRONYMS[w] || w).join(' ');
    for (const [a, b] of Object.entries(SAY)) text = text.replace(a, b);
    text = text[0].toUpperCase() + text.slice(1);
    return unit ? `${text} ${unit}` : text;
  }
  const cap = (s) => (s ? String(s)[0].toUpperCase() + String(s).slice(1) : s);

  let toastTimer = null;
  function toast(text) {
    // neoracer.css styles the toast by its id.
    let el = $('nr-toast');
    if (!el) {
      el = document.createElement('div');
      el.id = 'nr-toast';
      el.setAttribute('role', 'status');
      document.body.append(el);
    }
    el.textContent = text;
    el.classList.add('show');
    clearTimeout(toastTimer);
    toastTimer = setTimeout(() => el.classList.remove('show'), 2200);
  }

  // A congested link lowers the frame rate instead of building a queue.
  // Pauses while the tab is hidden. img may be off the page (drawn by its onload).
  function frames(img, path, ms) {
    (function tick() {
      if (document.hidden) { setTimeout(tick, 250); return; }
      const t = Date.now();
      const done = () => {
        img.removeEventListener('load', done);
        img.removeEventListener('error', done);
        setTimeout(tick, Math.max(20, ms - (Date.now() - t)));
      };
      img.addEventListener('load', done);
      img.addEventListener('error', done);
      img.src = `${path}?${t}`;
    })();
  }

  window.NrUi = { $, esc, icon, pill, STATUS_ICON, setHtml, store, token, font, toast, frames, keyLabel, cap };
})();
