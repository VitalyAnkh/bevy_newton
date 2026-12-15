(function () {
  "use strict";
  if (typeof window.mermaid === "undefined") return;

  var darkThemes = ["ayu", "navy", "coal"];
  var lightThemes = ["light", "rust"];
  var classList = document.documentElement.classList;

  var isLight = true;
  for (var i = 0; i < classList.length; i++) {
    if (darkThemes.indexOf(classList[i]) !== -1) {
      isLight = false;
      break;
    }
  }

  var fontFamily =
    '"Inter", -apple-system, BlinkMacSystemFont, "Segoe UI", "PingFang SC", "Noto Sans CJK SC", "Microsoft YaHei", sans-serif';

  var lightVars = {
    darkMode: false,
    background: "#fdfbf7",
    primaryColor: "#eff6ff",
    primaryTextColor: "#0f172a",
    primaryBorderColor: "#64748b",
    secondaryColor: "#f5f2eb",
    secondaryTextColor: "#1e293b",
    secondaryBorderColor: "#94a3b8",
    tertiaryColor: "#f8fafc",
    tertiaryTextColor: "#1e293b",
    tertiaryBorderColor: "#94a3b8",
    lineColor: "#475569",
    textColor: "#0f172a",
    mainBkg: "#eff6ff",
    nodeBorder: "#64748b",
    clusterBkg: "#f8fafc",
    clusterBorder: "#cbd5e1",
    titleColor: "#0f172a",
    edgeLabelBackground: "#fdfbf7",
    fontFamily: fontFamily,
    fontSize: "13px"
  };

  var darkVars = {
    darkMode: true,
    background: "#1e293b",
    primaryColor: "#1e293b",
    primaryTextColor: "#f1f5f9",
    primaryBorderColor: "#64748b",
    secondaryColor: "#0f172a",
    secondaryTextColor: "#e2e8f0",
    secondaryBorderColor: "#475569",
    tertiaryColor: "#162032",
    tertiaryTextColor: "#e2e8f0",
    tertiaryBorderColor: "#475569",
    lineColor: "#94a3b8",
    textColor: "#f1f5f9",
    mainBkg: "#1e293b",
    nodeBorder: "#64748b",
    clusterBkg: "#151f30",
    clusterBorder: "#334155",
    titleColor: "#f1f5f9",
    edgeLabelBackground: "#1e293b",
    fontFamily: fontFamily,
    fontSize: "13px"
  };

  window.mermaid.initialize({
    startOnLoad: false,
    theme: "base",
    themeVariables: isLight ? lightVars : darkVars,
    flowchart: {
      useMaxWidth: false,
      htmlLabels: true,
      nodeSpacing: 20,
      rankSpacing: 26,
      subGraphTitleMargin: { top: 8, bottom: 12 },
      padding: 6,
      diagramPadding: 8,
      curve: "basis"
    },
    state: {
      useMaxWidth: false,
      dividerMargin: 6,
      sizeUnit: 4,
      padding: 6,
      textHeight: 10,
      titleShift: -12,
      noteMargin: 6
    },
    sequence: {
      useMaxWidth: false,
      actorMargin: 32,
      boxMargin: 6,
      messageMargin: 24,
      diagramMarginX: 12,
      diagramMarginY: 8
    }
  });

  function clampMermaidSvgsToNaturalScale() {
    var svgs = document.querySelectorAll(".mermaid svg");
    for (var k = 0; k < svgs.length; k++) {
      var svg = svgs[k];
      var vb = svg.viewBox && svg.viewBox.baseVal;
      if (vb && vb.width > 0) {
        var naturalWidth = Math.ceil(vb.width);
        svg.removeAttribute("height");
        svg.style.width = naturalWidth + "px";
        svg.style.maxWidth = "100%";
        svg.style.height = "auto";
      }

      var clusters = svg.querySelectorAll(".cluster");
      for (var c = 0; c < clusters.length; c++) {
        var cl = clusters[c];
        var rect = cl.querySelector("rect");
        var fo = cl.querySelector(".cluster-label foreignObject");
        var gLabel = cl.querySelector(".cluster-label");
        if (rect && fo && fo.firstElementChild) {
          var inner = fo.firstElementChild;
          var sw = Math.ceil(inner.scrollWidth) + 8;
          var sh = Math.ceil(inner.scrollHeight) + 4;
          var curW = parseFloat(fo.getAttribute("width") || "0");
          var curH = parseFloat(fo.getAttribute("height") || "0");
          if (sw > curW) {
            var rx = parseFloat(rect.getAttribute("x") || "0");
            var rw = parseFloat(rect.getAttribute("width") || "0");
            var newW = Math.min(sw, Math.max(curW, rw - 12));
            fo.setAttribute("width", String(newW));
            var tr = (gLabel && gLabel.getAttribute("transform")) || "";
            var m = tr.match(/translate\(([^,]+),\s*([^)]+)\)/);
            if (m && gLabel) {
              gLabel.setAttribute(
                "transform",
                "translate(" + (rx + (rw - newW) / 2) + ", " + m[2] + ")"
              );
            }
          }
          if (sh > curH) {
            fo.setAttribute("height", String(sh));
          }
        }
      }
    }
  }

  function renderMermaidCompact() {
    var nodes = document.querySelectorAll(".mermaid");
    if (!nodes.length) return;
    if (typeof window.mermaid.run === "function") {
      window.mermaid
        .run({ nodes: nodes })
        .then(clampMermaidSvgsToNaturalScale)
        .catch(function (err) {
          console.warn("Mermaid render warning:", err);
        });
    } else if (typeof window.mermaid.init === "function") {
      window.mermaid.init(undefined, nodes);
      clampMermaidSvgsToNaturalScale();
    }
  }

  if (document.readyState === "loading") {
    document.addEventListener("DOMContentLoaded", renderMermaidCompact);
  } else {
    renderMermaidCompact();
  }

  darkThemes.forEach(function (darkTheme) {
    var btn =
      document.getElementById("mdbook-theme-" + darkTheme) ||
      document.getElementById(darkTheme);
    if (btn) {
      btn.addEventListener("click", function () {
        if (isLight) window.location.reload();
      });
    }
  });

  lightThemes.forEach(function (lightTheme) {
    var btn =
      document.getElementById("mdbook-theme-" + lightTheme) ||
      document.getElementById(lightTheme);
    if (btn) {
      btn.addEventListener("click", function () {
        if (!isLight) window.location.reload();
      });
    }
  });
})();
