#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BOOK_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
ASSETS_IMAGES_DIR="${BOOK_DIR}/assets/images"
THEME_DIR="${BOOK_DIR}/theme"
DIST_DIR="${BOOK_DIR}/dist"

export PATH="${HOME}/.local/bin:${HOME}/.cargo/bin:${PATH}"

if [ "${VERIFY_CHAPTERS:-0}" = "1" ] || [ "${1:-}" = "--verify" ]; then
  echo "==> Running 6-gate progressive chapter replay & runtime verifier..."
  python3 "${SCRIPT_DIR}/verify_chapters.py"
fi

echo "==> Checking mdBook & preprocessors..."
for bin in mdbook mdbook-admonish mdbook-mermaid mdbook-toc python3; do
  if ! command -v "${bin}" >/dev/null 2>&1; then
    echo "ERROR: Required tool '${bin}' not found in PATH." >&2
    exit 1
  fi
done

echo "==> Cleaning previous build output at ${DIST_DIR}..."
rm -rf "${DIST_DIR}"
mkdir -p "${DIST_DIR}"

echo "==> Syncing shared images into book/zh/src/images and book/en/src/images..."
for lang in zh en; do
  target_img="${BOOK_DIR}/${lang}/src/images"
  rm -rf "${target_img}"
  mkdir -p "${target_img}"
  if [ -d "${ASSETS_IMAGES_DIR}" ]; then
    cp -a "${ASSETS_IMAGES_DIR}/." "${target_img}/"
  fi
done

copy_theme_assets() {
  local dest_root="$1"
  local dest_assets="${dest_root}/theme-assets"
  mkdir -p "${dest_assets}"
  cp -a "${THEME_DIR}/katex" "${dest_assets}/"
  for asset in mdbook-admonish.css custom.css katex-init.js mermaid.min.js mermaid-init.js syntax-enhance.js lang-switcher.js; do
    cp -a "${THEME_DIR}/${asset}" "${dest_assets}/${asset}"
  done
}

echo "==> Building Simplified Chinese book (book/zh -> book/dist/zh)..."
(cd "${BOOK_DIR}/zh" && mdbook build)
copy_theme_assets "${DIST_DIR}/zh"

echo "==> Building English book (book/en -> book/dist/en)..."
(cd "${BOOK_DIR}/en" && mdbook build)
copy_theme_assets "${DIST_DIR}/en"

echo "==> Post-processing HTML (TOC math sync, external links in new tab)..."
python3 - "${DIST_DIR}" <<'PY'
import re
import sys
from pathlib import Path
from urllib.parse import unquote

dist_dir = Path(sys.argv[1])
heading_re = re.compile(
    r'<h[1-6]\s+id="([^"]+)"[^>]*>\s*<a\s+class="header"\s+href="#[^"]*"[^>]*>([\s\S]*?)</a>\s*</h[1-6]>'
)
link_re = re.compile(r'(<li[^>]*>\s*<a\s+href="#([^"]+)"[^>]*>)([\s\S]*?)(</a>)')

for html_file in sorted(dist_dir.glob("*/*.html")):
    text = html_file.read_text(encoding="utf-8")
    if "<main>" not in text:
        continue
    before_main, rest = text.split("<main>", 1)
    main_body, after_main = rest.split("</main>", 1)
    original_main = main_body

    # External links in chapter prose open in a new tab.
    def add_target(m):
        tag = m.group(0)
        if "target=" in tag:
            return tag
        return tag[:-1] + ' target="_blank" rel="noopener noreferrer">'

    main_body = re.sub(r'<a\s+href="https?://[^"]*"[^>]*>', add_target, main_body)

    # Pre-tag `📄` file header banner paragraphs to prevent any first-paint FOUC.
    main_body = re.sub(
        r'<p>(?=\s*(?:<strong>)?\s*📄)',
        '<p class="bn-file-banner">',
        main_body,
    )

    if "katex-inline-wrap" not in main_body:
        if main_body != original_main:
            html_file.write_text(f"{before_main}<main>{main_body}</main>{after_main}", encoding="utf-8")
        continue

    rich_headings = {}
    for m in heading_re.finditer(main_body):
        hid, inner = m.group(1), m.group(2)
        if "katex-inline-wrap" in inner:
            rich_headings[hid] = inner

    if not rich_headings:
        if main_body != original_main:
            html_file.write_text(f"{before_main}<main>{main_body}</main>{after_main}", encoding="utf-8")
        continue

    def repl_toc_link(m):
        prefix, raw_slug, cur_inner, suffix = m.group(1), m.group(2), m.group(3), m.group(4)
        slug = unquote(raw_slug)
        rich = rich_headings.get(slug) or rich_headings.get(raw_slug)
        if rich and "katex-inline-wrap" not in cur_inner:
            return f"{prefix}{rich}{suffix}"
        return m.group(0)

    new_main = link_re.sub(repl_toc_link, main_body)
    if new_main != original_main:
        html_file.write_text(f"{before_main}<main>{new_main}</main>{after_main}", encoding="utf-8")
PY

echo "==> Writing .nojekyll and bilingual root index.html..."
touch "${DIST_DIR}/.nojekyll"

cat > "${DIST_DIR}/index.html" <<'EOF'
<!DOCTYPE html>
<html lang="zh-CN">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <title>bevy_newton — 2D XPBD Physics Engine Tutorial (简体中文 / English)</title>
  <script>
    (function () {
      var target = "./zh/00-introduction.html";
      try {
        var saved = window.localStorage.getItem("bevy_newton_lang");
        if (saved === "en") {
          target = "./en/00-introduction.html";
        } else if (saved === "zh") {
          target = "./zh/00-introduction.html";
        }
      } catch (_e) {}
      window.location.replace(target);
    })();
  </script>
  <noscript>
    <meta http-equiv="refresh" content="0; url=./zh/00-introduction.html">
  </noscript>
  <style>
    :root {
      color-scheme: dark light;
    }
    * { box-sizing: border-box; }
    body {
      margin: 0;
      min-height: 100vh;
      display: flex;
      align-items: center;
      justify-content: center;
      padding: 24px;
      background: radial-gradient(circle at 50% 20%, #1e293b 0%, #0f172a 70%);
      color: #f8fafc;
      font-family: "Inter", -apple-system, BlinkMacSystemFont, "Segoe UI",
        "PingFang SC", "Noto Sans CJK SC", "Microsoft YaHei", sans-serif;
    }
    .card {
      max-width: 560px;
      width: 100%;
      padding: 36px 32px;
      border-radius: 18px;
      background: rgba(30, 41, 59, 0.82);
      border: 1px solid rgba(148, 163, 184, 0.24);
      box-shadow: 0 20px 50px rgba(0, 0, 0, 0.45);
      text-align: center;
    }
    .badge {
      display: inline-block;
      padding: 4px 12px;
      border-radius: 999px;
      background: rgba(56, 189, 248, 0.16);
      color: #38bdf8;
      font-size: 13px;
      font-weight: 600;
      margin-bottom: 14px;
    }
    h1 {
      margin: 0 0 10px;
      font-size: 26px;
      letter-spacing: -0.02em;
    }
    p {
      margin: 0 0 26px;
      color: #cbd5e1;
      font-size: 15px;
      line-height: 1.65;
    }
    .actions {
      display: flex;
      gap: 14px;
      justify-content: center;
      flex-wrap: wrap;
    }
    a.btn {
      display: inline-flex;
      align-items: center;
      justify-content: center;
      min-width: 180px;
      padding: 12px 22px;
      border-radius: 10px;
      font-weight: 600;
      font-size: 15px;
      text-decoration: none;
      transition: transform 0.14s ease, background 0.16s ease;
    }
    a.btn-primary {
      background: #38bdf8;
      color: #0f172a;
    }
    a.btn-secondary {
      background: rgba(148, 163, 184, 0.16);
      color: #f8fafc;
      border: 1px solid rgba(148, 163, 184, 0.32);
    }
    a.btn:hover {
      transform: translateY(-2px);
    }
  </style>
</head>
<body>
  <div class="card">
    <span class="badge">bevy_newton · Bevy 2D XPBD Physics</span>
    <h1>从零构建 Bevy 2D XPBD 物理引擎</h1>
    <p>Building a 2D XPBD Rigid-Body Physics Engine from Scratch in Modern Bevy</p>
    <div class="actions">
      <a class="btn btn-primary" href="./zh/00-introduction.html"
         onclick="try{localStorage.setItem('bevy_newton_lang','zh')}catch(e){}">
        🌐 简体中文教程
      </a>
      <a class="btn btn-secondary" href="./en/00-introduction.html"
         onclick="try{localStorage.setItem('bevy_newton_lang','en')}catch(e){}">
        🌐 Read in English
      </a>
    </div>
  </div>
</body>
</html>
EOF

echo "==> Build complete! Output ready in ${DIST_DIR}"
