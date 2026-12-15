(function () {
  "use strict";
  if (typeof window.mermaid === "undefined") return;

  var darkThemes = ["ayu", "navy", "coal"];
  var lightThemes = ["light", "rust"];
  var classList = document.documentElement.classList;

  var lastThemeWasLight = true;
  for (var i = 0; i < classList.length; i++) {
    if (darkThemes.indexOf(classList[i]) !== -1) {
      lastThemeWasLight = false;
      break;
    }
  }

  var theme = lastThemeWasLight ? "default" : "dark";
  window.mermaid.initialize({ startOnLoad: true, theme: theme });

  darkThemes.forEach(function (darkTheme) {
    var btn =
      document.getElementById("mdbook-theme-" + darkTheme) ||
      document.getElementById(darkTheme);
    if (btn) {
      btn.addEventListener("click", function () {
        if (lastThemeWasLight) window.location.reload();
      });
    }
  });

  lightThemes.forEach(function (lightTheme) {
    var btn =
      document.getElementById("mdbook-theme-" + lightTheme) ||
      document.getElementById(lightTheme);
    if (btn) {
      btn.addEventListener("click", function () {
        if (!lastThemeWasLight) window.location.reload();
      });
    }
  });
})();
