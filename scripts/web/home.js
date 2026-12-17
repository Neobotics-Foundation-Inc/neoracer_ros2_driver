/* Home shortcut for every page header. Served at /ui/home.js and added to
   each page by scripts/webui.py.

   The NeoRacer logo in the header leads home: it closes this tab, which
   leaves the 8080 home page that opened it in front. A tab the browser
   will not close (opened from a bookmark or a typed address) loads the home
   page instead. Left alone on the home page (its <body> has data-home).
   The logo is already a link on every page, so the script points that link
   home instead of wrapping a mark in a new one as upstream's does. */
(function () {
  'use strict';
  const home = `${location.protocol}//${location.hostname}:{{home}}/`;
  if (document.body.hasAttribute('data-home')) return;
  const link = document.querySelector('.nr-header .nr-logo');
  if (!link) return;
  link.href = home;
  link.title = 'Home';
  link.addEventListener('click', (event) => {
    event.preventDefault();
    window.close();
    setTimeout(() => { location.href = home; }, 300);
  });
})();
