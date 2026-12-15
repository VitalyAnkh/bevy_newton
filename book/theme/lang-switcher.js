(function () {
  "use strict";

  var LANG_STORAGE_KEY = "bevy_newton_lang";
  var FONT_STORAGE_KEY = "bevy_newton_font_size_v2";
  var LEGACY_FONT_STORAGE_KEY = "bevy_newton_font_size";
  var FONT_DEFAULT = 16;
  var FONT_MIN = 12;
  var FONT_MAX = 24;
  var FONT_STEP = 1;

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

    if (path.endsWith("/" + currentLang)) {
      return "./" + targetLang + "/index.html" + hash;
    }

    if (path.endsWith("/")) {
      return "../" + targetLang + "/index.html" + hash;
    }

    var lastSlash = path.lastIndexOf("/");
    var page = lastSlash >= 0 ? path.slice(lastSlash + 1) : "index.html";
    if (!page || page.indexOf(".html") === -1) {
      page = "index.html";
    }
    return "../" + targetLang + "/" + page + hash;
  }

  function saveStorage(key, val) {
    try {
      window.localStorage.setItem(key, String(val));
    } catch (_e) {}
  }

  function readSavedFontSize() {
    try {
      window.localStorage.removeItem(LEGACY_FONT_STORAGE_KEY);
      var raw = window.localStorage.getItem(FONT_STORAGE_KEY);
      var parsed = parseInt(raw, 10);
      if (parsed >= FONT_MIN && parsed <= FONT_MAX) {
        return parsed;
      }
    } catch (_e) {}
    return FONT_DEFAULT;
  }

  function findRightButtons() {
    return (
      document.querySelector("#menu-bar .right-buttons") ||
      document.querySelector("#mdbook-menu-bar .right-buttons") ||
      document.querySelector(".right-buttons")
    );
  }

  function mountFontSizeControls(rightButtons, currentLang) {
    if (!rightButtons || document.getElementById("bn-font-controls")) return;

    var isZh = currentLang === "zh";
    var currentSize = readSavedFontSize();

    var group = document.createElement("div");
    group.id = "bn-font-controls";
    group.className = "bn-font-group";
    group.setAttribute("role", "group");
    group.setAttribute(
      "aria-label",
      isZh ? "正文字号调节 (Font size controls)" : "Reader font size controls"
    );

    var decBtn = document.createElement("button");
    decBtn.type = "button";
    decBtn.id = "bn-font-dec";
    decBtn.className = "bn-font-btn";
    decBtn.textContent = "A-";
    decBtn.title = isZh ? "减小字号 (Alt + -)" : "Decrease font size (Alt + -)";
    decBtn.setAttribute("aria-label", decBtn.title);

    var resetBtn = document.createElement("button");
    resetBtn.type = "button";
    resetBtn.id = "bn-font-reset";
    resetBtn.className = "bn-font-reset";

    var incBtn = document.createElement("button");
    incBtn.type = "button";
    incBtn.id = "bn-font-inc";
    incBtn.className = "bn-font-btn";
    incBtn.textContent = "A+";
    incBtn.title = isZh ? "增大字号 (Alt + =)" : "Increase font size (Alt + =)";
    incBtn.setAttribute("aria-label", incBtn.title);

    function applyFontSize(newSize, persist) {
      var clamped = Math.max(FONT_MIN, Math.min(FONT_MAX, Math.round(newSize)));
      currentSize = clamped;
      document.documentElement.style.setProperty("--reader-font-size", clamped + "px");
      if (persist) {
        saveStorage(FONT_STORAGE_KEY, clamped);
      }
      var pct = Math.round((clamped / FONT_DEFAULT) * 100) + "%";
      resetBtn.textContent = pct;
      resetBtn.setAttribute("data-font-px", String(clamped));
      var resetTitle = isZh
        ? "当前字号 " + clamped + "px（点击重置为默认 " + FONT_DEFAULT + "px / Alt + 0）"
        : "Font size: " + clamped + "px (click to reset to " + FONT_DEFAULT + "px / Alt + 0)";
      resetBtn.title = resetTitle;
      resetBtn.setAttribute("aria-label", resetTitle);
      decBtn.disabled = clamped <= FONT_MIN;
      incBtn.disabled = clamped >= FONT_MAX;
    }

    decBtn.addEventListener("click", function () {
      applyFontSize(currentSize - FONT_STEP, true);
    });

    incBtn.addEventListener("click", function () {
      applyFontSize(currentSize + FONT_STEP, true);
    });

    resetBtn.addEventListener("click", function () {
      applyFontSize(FONT_DEFAULT, true);
    });

    document.addEventListener("keydown", function (ev) {
      if (!ev.altKey || ev.ctrlKey || ev.metaKey) return;
      var tag = (ev.target && ev.target.tagName) || "";
      if (tag === "INPUT" || tag === "TEXTAREA" || tag === "SELECT") return;
      if (ev.key === "-" || ev.key === "_") {
        ev.preventDefault();
        applyFontSize(currentSize - FONT_STEP, true);
      } else if (ev.key === "=" || ev.key === "+") {
        ev.preventDefault();
        applyFontSize(currentSize + FONT_STEP, true);
      } else if (ev.key === "0") {
        ev.preventDefault();
        applyFontSize(FONT_DEFAULT, true);
      }
    });

    // Apply saved size (or explicit default on desktop) and update UI readout
    if (currentSize !== FONT_DEFAULT || window.innerWidth > 640) {
      applyFontSize(currentSize, false);
    } else {
      resetBtn.textContent = "100%";
      resetBtn.setAttribute("data-font-px", String(FONT_DEFAULT));
      resetBtn.title = isZh ? "重置默认字号" : "Reset default font size";
    }

    group.appendChild(decBtn);
    group.appendChild(resetBtn);
    group.appendChild(incBtn);
    rightButtons.insertBefore(group, rightButtons.firstChild);
  }

  function mountLanguageSwitcher() {
    var rightButtons = findRightButtons();
    if (!rightButtons) return;

    var currentLang = detectCurrentLang();
    saveStorage(LANG_STORAGE_KEY, currentLang);

    if (!document.getElementById("bn-lang-switcher")) {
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
        saveStorage(LANG_STORAGE_KEY, targetLang);
        link.href = computeSwitchHref(currentLang, targetLang);
      });

      rightButtons.insertBefore(link, rightButtons.firstChild);
    }

    // Place font-size pill right before the language switcher pill
    mountFontSizeControls(rightButtons, currentLang);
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

  function openExternalLinksInNewTab() {
    var main = document.querySelector("#content main") || document.querySelector(".content main");
    if (!main) return;
    var links = main.querySelectorAll('a[href^="http://"], a[href^="https://"]');
    for (var i = 0; i < links.length; i++) {
      links[i].setAttribute("target", "_blank");
      links[i].setAttribute("rel", "noopener noreferrer");
    }
  }

  function initAll() {
    mountLanguageSwitcher();
    openExternalLinksInNewTab();
    patchCjkSearch();
  }

  if (document.readyState === "loading") {
    document.addEventListener("DOMContentLoaded", initAll);
  } else {
    initAll();
  }
})();
