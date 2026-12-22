/* Low-battery banner for every page. Served at /ui/battery.js.

   Asks the home page on 8080 for the battery guard's estimate every 3 s and
   shows a banner while the battery is low: Low battery at the guard's first
   level, Charge now at the stronger one.

   The 8080 page (<body data-home>) polls the estimate itself, so this file
   does not: it passes each estimate in with NrBattery.update(). */
(function () {
  'use strict';
  const PERIOD_MS = 3000;
  const url = `${location.protocol}//${location.hostname}:{{home}}/api/battery`;
  const CHARGE_NOW = 'Charge now: the battery is nearly empty. The motor stops below 10.8 V.';
  let estimate = null;
  let banner = null;

  const api = { update };
  window.NrBattery = api;

  function build() {
    banner = document.createElement('div');
    banner.className = 'nr-banner';
    banner.id = 'battery-banner';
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

  function update(e) {
    estimate = e || null;
    render();
  }

  async function poll() {
    let e = null;
    try {
      const b = (await (await fetch(url)).json()).battery;
      e = (b && b.estimate) || null;
    } catch (err) {
      // 8080 unreachable: no estimate to show.
    }
    update(e);
  }

  build();
  if (!document.body.hasAttribute('data-home')) {
    poll();
    setInterval(poll, PERIOD_MS);
  }
})();
