(function () {
  "use strict";

  function syncTocMathFromHeadings() {
    var main = document.querySelector("#content main") || document.querySelector("main");
    if (!main) return;
    var headingMap = Object.create(null);
    var headings = main.querySelectorAll("h1[id], h2[id], h3[id], h4[id], h5[id], h6[id]");
    for (var h = 0; h < headings.length; h++) {
      var id = headings[h].getAttribute("id");
      var hdrLink = headings[h].querySelector("a.header");
      if (id && hdrLink && hdrLink.querySelector(".katex-inline-wrap")) {
        headingMap[id] = hdrLink.innerHTML;
      }
    }
    var tocLinks = main.querySelectorAll('ul a[href^="#"]');
    for (var t = 0; t < tocLinks.length; t++) {
      var a = tocLinks[t];
      var rawHash = (a.getAttribute("href") || "").slice(1);
      if (!rawHash) continue;
      var decoded = rawHash;
      try {
        decoded = decodeURIComponent(rawHash);
      } catch (_e) {}
      var richHtml = headingMap[decoded] || headingMap[rawHash];
      if (richHtml && !a.querySelector(".katex-inline-wrap")) {
        a.innerHTML = richHtml;
      }
    }
  }

  function renderProtectedMath() {
    if (typeof window.katex === "undefined") return;
    syncTocMathFromHeadings();

    var inlineNodes = document.querySelectorAll(".katex-inline-wrap[data-tex]");
    for (var i = 0; i < inlineNodes.length; i++) {
      var el = inlineNodes[i];
      if (el.getAttribute("data-rendered") === "1") continue;
      var tex = el.getAttribute("data-tex") || "";
      try {
        window.katex.render(tex, el, {
          displayMode: false,
          throwOnError: false,
          strict: false
        });
        el.setAttribute("data-rendered", "1");
      } catch (err) {
        console.warn("KaTeX inline render warning:", err);
      }
    }

    var displayNodes = document.querySelectorAll(".katex-display-wrap[data-tex]");
    for (var j = 0; j < displayNodes.length; j++) {
      var dEl = displayNodes[j];
      if (dEl.getAttribute("data-rendered") === "1") continue;
      var dTex = dEl.getAttribute("data-tex") || "";
      try {
        window.katex.render(dTex, dEl, {
          displayMode: true,
          throwOnError: false,
          strict: false
        });
        dEl.setAttribute("data-rendered", "1");
      } catch (err2) {
        console.warn("KaTeX display render warning:", err2);
      }
    }

    // Secondary fallback for any raw delimiters outside code/mermaid
    if (typeof window.renderMathInElement === "function") {
      var contentRoot = document.querySelector("#content main") || document.body;
      window.renderMathInElement(contentRoot, {
        delimiters: [
          { left: "$$", right: "$$", display: true },
          { left: "$", right: "$", display: false }
        ],
        ignoredTags: [
          "script",
          "noscript",
          "style",
          "textarea",
          "pre",
          "code",
          "option",
          "svg"
        ],
        ignoredClasses: [
          "mermaid",
          "katex",
          "katex-inline-wrap",
          "katex-display-wrap",
          "hljs"
        ],
        throwOnError: false
      });
    }
  }

  if (document.readyState === "loading") {
    document.addEventListener("DOMContentLoaded", renderProtectedMath);
  } else {
    renderProtectedMath();
  }
})();
