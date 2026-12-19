// The Pages site's top page (web/portal/index.html), served at the site's root, with the
// G1 playground moved to g1/. Loaded in the page's <head>, before anything is drawn:
//
// - Links made when the G1 playground was the root (its share links, #rne=..., and its
//   in-page anchors) carry a hash; this page has none of its own, so any hash forwards
//   to g1/ with the query and hash unchanged, on load or when the hash changes.
// - The language: ?lang=ja or ?lang=en, else the browser's.
(function (root, factory) {
  if (typeof module === 'object' && module.exports) module.exports = factory();
  else root.RNEPortal = factory();
})(typeof self !== 'undefined' ? self : this, function () {
  'use strict';

  /** Where a visit to the top page at `href` belongs: the g1/ URL for an old G1 link, or null. */
  function g1Target(href) {
    const url = new URL(href);
    if (!url.hash || url.hash === '#') return null;
    const dir = url.pathname.endsWith('/') ? url.pathname : url.pathname.replace(/[^/]*$/, '');
    return `${url.origin}${dir}g1/${url.search}${url.hash}`;
  }

  /** 'ja' or 'en' from ?lang, else from the browser's languages. */
  function language(href, languages) {
    const lang = new URL(href).searchParams.get('lang');
    if (lang === 'ja' || lang === 'en') return lang;
    return (languages || []).some((l) => String(l).toLowerCase().startsWith('ja')) ? 'ja' : 'en';
  }

  if (typeof location !== 'undefined' && typeof document !== 'undefined') {
    const forward = () => {
      const target = g1Target(location.href);
      if (target) location.replace(target);
      return !!target;
    };
    // A hash added while the page is open (pasted into the address bar) does not reload it.
    addEventListener('hashchange', forward);
    if (!forward()) document.documentElement.lang = language(location.href, navigator.languages || [navigator.language]);
  }

  return { g1Target, language };
});
