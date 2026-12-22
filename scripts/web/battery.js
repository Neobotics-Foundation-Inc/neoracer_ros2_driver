/* Low-battery banner for the app pages. Served at /ui/battery.js.

   Asks the home page on 8080 for the battery guard's estimate every 3 s and
   shows a banner while the battery is low: Low battery at the guard's first
   level, Charge now at the stronger one. The 8080 page draws its own banner. */
(function () {
  'use strict';
  const PERIOD_MS = 3000;
  const url = `${location.protocol}//${location.hostname}:{{home}}/api/battery`;
  const CHARGE_NOW = 'Charge now: the battery is nearly empty. The motor stops below 10.8 V.';
  let estimate = null;
  let banner = null;

  function build() {
    banner = document.createElement('div');
    banner.className = 'nr-banner';
    banner.setAttribute('role', 'alert');
    banner.hidden = true;
    banner.innerHTML = '<svg class="nr-icon" aria-hidden="true"><use href="/ui/icons.svg?v={{asset}}#battery"/></svg><span></span>';
    const main = document.querySelector('main');
    if (main) main.prepend(banner); else document.body.prepend(banner);
  }

  function render() {
    const e = estimate;
    let text = '';
    if (e && e.level === 'floor') text = CHARGE_NOW;
    else if (e && e.level === 'warn') {
      text = e.minutes_left !== null
        ? `Low battery: ${Math.round(e.minutes_left)} min left. Charge or swap the battery.`
        : 'Low battery. Charge or swap the battery.';
    }
    banner.classList.toggle('warn', !!(e && e.level === 'warn'));
    banner.querySelector('span').textContent = text;
    banner.hidden = !text;
  }

  async function poll() {
    try {
      const b = (await (await fetch(url)).json()).battery;
      estimate = (b && b.estimate) || null;
    } catch (err) {
      // 8080 unreachable: no estimate to show.
      estimate = null;
    }
    render();
  }

  build();
  poll();
  setInterval(poll, PERIOD_MS);
})();
