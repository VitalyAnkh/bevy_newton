(function () {
  "use strict";

  var STORAGE_KEY = "bevy_newton_lang";

  function detectCurrentLang() {
    var htmlLang = (document.documentElement.getAttribute("lang") || "").toLowerCase();
    if (htmlLang.indexOf("zh") === 0) return "zh";
    if (htmlLang.indexOf("en") === 0) return "en";
    var path = window.location.pathname;
    if (/\/zh(\/|$)/.test(path)) return "zh";
    if (/\/en(\/|$)/.test(path)) return "en";
    return "zh";
  }

  function computeSwitchHref(currentLang, targetLang) {
    var path = window.location.pathname || "";
    var hash = window.location.hash || "";

    // Case 1: URL ends with `/zh` or `/en` without trailing slash
    if (path.endsWith("/" + currentLang)) {
      return "./" + targetLang + "/index.html" + hash;
    }

    // Case 2: URL ends with `/zh/` or `/en/`
    if (path.endsWith("/")) {
      return "../" + targetLang + "/index.html" + hash;
    }

    // Case 3: Standard chapter HTML page `/.../zh/01-ball-collisions.html`
    var lastSlash = path.lastIndexOf("/");
    var page = lastSlash >= 0 ? path.slice(lastSlash + 1) : "index.html";
    if (!page || page.indexOf(".html") === -1) {
      page = "index.html";
    }
    return "../" + targetLang + "/" + page + hash;
  }

  function saveLangPref(lang) {
    try {
      window.localStorage.setItem(STORAGE_KEY, lang);
    } catch (_e) {
      // Ignore storage errors under strict file:// privacy modes
    }
  }

  function mountLanguageSwitcher() {
    var rightButtons =
      document.querySelector("#menu-bar .right-buttons") ||
      document.querySelector("#mdbook-menu-bar .right-buttons") ||
      document.querySelector(".right-buttons");
    if (!rightButtons) return;
    if (document.getElementById("bn-lang-switcher")) return;

    var currentLang = detectCurrentLang();
    saveLangPref(currentLang);

    var targetLang = currentLang === "zh" ? "en" : "zh";
    var label = currentLang === "zh" ? "English" : "简体中文";
    var titleText =
      currentLang === "zh"
        ? "Switch to English version (切换到英文版)"
        : "切换到简体中文版 (Switch to Simplified Chinese)";

    var link = document.createElement("a");
    link.id = "bn-lang-switcher";
    link.className = "bn-lang-btn";
    link.href = computeSwitchHref(currentLang, targetLang);
    link.title = titleText;
    link.setAttribute("aria-label", titleText);
    link.innerHTML =
      '<span class="bn-lang-icon" aria-hidden="true">🌐</span>' +
      '<span class="bn-lang-label">' +
      label +
      "</span>";

    link.addEventListener("click", function () {
      saveLangPref(targetLang);
      // Refresh href dynamically in case user clicked an in-page section anchor
      link.href = computeSwitchHref(currentLang, targetLang);
    });

    rightButtons.insertBefore(link, rightButtons.firstChild);
  }

  function patchCjkSearch() {
    if (
      typeof window.elasticlunr === "undefined" ||
      !window.elasticlunr.Index ||
      window.elasticlunr.Index.prototype.__bnCjkPatched
    ) {
      return;
    }
    var origSearch = window.elasticlunr.Index.prototype.search;
    window.elasticlunr.Index.prototype.search = function (query, userConfig) {
      var q = (query || "").toString().trim();
      if (!/[\u3400-\u9fff\uf900-\ufaff]/.test(q)) {
        return origSearch.call(this, query, userConfig);
      }
      var terms = q.toLowerCase().split(/\s+/).filter(Boolean);
      if (!terms.length || !this.documentStore || !this.documentStore.docs) {
        return origSearch.call(this, query, userConfig);
      }
      var docs = this.documentStore.docs;
      var hits = [];
      Object.keys(docs).forEach(function (ref) {
        var doc = docs[ref];
        if (!doc) return;
        var title = (doc.title || "").toLowerCase();
        var crumbs = (doc.breadcrumbs || "").toLowerCase();
        var body = (doc.body || "").toLowerCase();
        var combined = title + " " + crumbs + " " + body;
        for (var i = 0; i < terms.length; i++) {
          if (combined.indexOf(terms[i]) === -1) return;
        }
        var score = 0;
        for (var j = 0; j < terms.length; j++) {
          var t = terms[j];
          if (title.indexOf(t) !== -1) score += 10;
          if (crumbs.indexOf(t) !== -1) score += 3;
          var pos = 0;
          while ((pos = body.indexOf(t, pos)) !== -1) {
            score += 1;
            pos += t.length;
          }
        }
        hits.push({ ref: ref, score: score, doc: doc });
      });
      hits.sort(function (a, b) {
        return b.score - a.score;
      });
      return hits;
    };
    window.elasticlunr.Index.prototype.__bnCjkPatched = true;
  }

  function initAll() {
    mountLanguageSwitcher();
    patchCjkSearch();
  }

  if (document.readyState === "loading") {
    document.addEventListener("DOMContentLoaded", initAll);
  } else {
    initAll();
  }
})();
