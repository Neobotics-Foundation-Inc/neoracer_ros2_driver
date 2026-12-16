/* The Logs section of a lab dashboard: save the live chart as LogN.csv, pick
   a saved log, and draw it. Served at /ui/logs.js by scripts/webui.py; needs
   /ui/ui.js, /ui/api.js and /ui/charts.js.

   NrLogs.mount(el, render) fills `el` (a .nr-panel) with the tools and a chart.
     render(rows, marks, name) -> {info, series, opts, legend}
       rows: number arrays from the CSV, time first; marks: [[t, label], ...]
       info: the line shown beside the picker; series and opts as for
       NrCharts.timeChart (the time axis counts seconds from the first row);
       legend: items for NrCharts.legendHtml, or HTML. */
(function () {
  'use strict';

  function parse(text) {
    const lines = text.trim().split('\n');
    const marks = lines.filter((l) => l.startsWith('# mark')).map((l) => {
      const p = l.split(',');
      return [parseFloat(p[1]), p.slice(2).join(',')];
    });
    const rows = lines.filter((l) => !l.startsWith('#')).slice(1).map((l) => l.split(',').map(Number));
    return { rows, marks };
  }

  function mount(el, render) {
    const id = (name) => `${el.id}-${name}`;
    // The panel is a flex column with its own gap, so nothing here needs a margin.
    el.insertAdjacentHTML('beforeend', `
      <div class="nr-actions">
        <button type="button" class="nr-btn small" id="${id('save')}">Save log</button>
        <select class="nr-input" id="${id('sel')}" aria-label="Log file"></select>
        <button type="button" class="nr-btn small" id="${id('load')}">Load log</button>
        <span class="nr-note" id="${id('info')}"></span>
      </div>
      <div class="nr-chart" id="${id('chart')}" style="height: 200px"></div>
      <div class="nr-legend" id="${id('legend')}"></div>`);
    const $ = NrUi.$;

    function load() {
      const name = $(id('sel')).value;
      if (!name) return;
      fetch('/logs/' + encodeURIComponent(name)).then((r) => r.text()).then((text) => {
        const { rows, marks } = parse(text);
        const out = render(rows, marks, name);
        $(id('info')).textContent = out.info;
        if (!rows.length) return;
        const t0 = rows[0][0], t1 = rows[rows.length - 1][0];
        NrCharts.timeChart($(id('chart')), t0, t1, out.series, NrCharts.elapsedTicks(t0), { gapSec: 0.5, marks, ...out.opts });
        NrUi.setHtml(id('legend'), typeof out.legend === 'string' ? out.legend : NrCharts.legendHtml(out.legend));
      });
    }

    function refresh(loadLatest) {
      fetch('/logs').then((r) => r.json()).then((names) => {
        const sel = $(id('sel'));
        sel.replaceChildren(...names.map((n) => new Option(n, n)));
        sel.selectedIndex = names.length - 1;
        if (loadLatest && names.length) load();
      });
    }

    $(id('save')).onclick = () => NrApi.post('/logs/save').then(() => { refresh(true); NrUi.toast('Log saved.'); });
    $(id('load')).onclick = load;
    refresh(false);
    return { load, refresh };
  }

  window.NrLogs = { mount, parse };
})();
