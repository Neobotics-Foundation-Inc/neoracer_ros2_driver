/* Page footer for every page the car serves. Served at /ui/footer.js and
   added to each page by scripts/webui.py.

   Shows the car (hostname, and its nickname when it has one), the driver
   version (filled in when the script is sent), and the board's firmware
   version; the car and the firmware come from the home page on 8080, once
   a minute. The firmware span appears only once the board has answered: a car
   whose board has not answered shows no firmware, never "unknown". On a
   page that is not a flex column the footer is pinned to the bottom edge
   (body.nr-footed) and the body keeps room for it. */
(function () {
  'use strict';
  const PERIOD_MS = 60000;
  const url = `${location.protocol}//${location.hostname}:{{home}}/api/about`;
  const footer = document.createElement('footer');
  footer.className = 'nr-footer';
  footer.innerHTML = '<span class="nr-car"></span><span>NeoRacer OS</span>'
    + '<span>Driver {{driver}}</span>';
  const car = footer.querySelector('.nr-car');
  let firmware = null;
  document.body.append(footer);

  if (getComputedStyle(document.body).display !== 'flex') {
    document.body.classList.add('nr-footed');
    const room = () => { document.body.style.paddingBottom = `${footer.offsetHeight}px`; };
    room();
    window.addEventListener('resize', room);
  }

  // The board answers "ProjectVer=<build>, Proto=<version>"; the span reads
  // the version out of the build name ("NEORACER_V1.2-20260714-gab06ac4"
  // reads "V1.2"), shows the whole answer on hover, and a click swaps the
  // two. A build name with no version in it is shown whole.
  function words(payload) {
    const build = (/ProjectVer=([^,\s]+)/.exec(payload) || [])[1] || payload;
    const version = /_V(\d+(?:\.\d+)*)/.exec(build);
    return { short: version ? 'V' + version[1] : build, full: payload };
  }

  function show(payload) {
    if (!firmware) {
      footer.insertAdjacentHTML('beforeend', '<span>Firmware <b></b></span>');
      firmware = footer.querySelector('b');
      firmware.addEventListener('click', () => {
        firmware.textContent = firmware.textContent === firmware.dataset.short ? firmware.title : firmware.dataset.short;
      });
    }
    const { short, full } = words(payload);
    // A poll keeps the form the last click chose.
    const expanded = 'short' in firmware.dataset && firmware.textContent !== firmware.dataset.short;
    firmware.dataset.short = short;
    firmware.title = full;
    firmware.textContent = expanded ? full : short;
  }

  async function poll() {
    try {
      const about = await (await fetch(url)).json();
      if (about.firmware) show(about.firmware);
      if (about.car) car.textContent = about.car;
    } catch (err) {
      // 8080 unreachable: keep the last value.
    }
  }

  poll();
  setInterval(poll, PERIOD_MS);
})();
