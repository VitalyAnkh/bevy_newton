/* ==========================================================================
   bevy_newton Tutorial Book — Rich IDE-Grade Syntax Highlighter & File Banners
   - Enhances `rust`, `toml`, `bash`/`sh`, `json`, and `text` directory-tree blocks
     after mdBook's `book.js` sets up `.boring` lines and clipboard buttons.
   - Preserves `<span class="boring">` wrappers and exact byte-for-byte
     `code.textContent` / `code.innerText` so mdBook's `👁️` show-hidden-lines
     toggle and `📋` copy-to-clipboard button continue working 100%.
   ========================================================================== */
(function () {
  "use strict";

  var RUST_KEYWORDS = new Set([
    "as", "async", "await", "break", "const", "continue", "crate", "dyn",
    "else", "enum", "extern", "fn", "for", "if", "impl", "in", "let", "loop",
    "match", "mod", "move", "mut", "pub", "ref", "return", "self", "Self",
    "static", "struct", "super", "trait", "type", "unsafe", "use", "where",
    "while"
  ]);

  var RUST_PRIMITIVES = new Set([
    "bool", "char", "str",
    "f32", "f64",
    "i8", "i16", "i32", "i64", "i128", "isize",
    "u8", "u16", "u32", "u64", "u128", "usize"
  ]);

  var RUST_NUM_SUFFIX_RE = /^(?:f32|f64|u8|u16|u32|u64|u128|usize|i8|i16|i32|i64|i128|isize)(?![A-Za-z0-9_])/;

  var BASH_COMMANDS = new Set([
    "cargo", "rustc", "rustup", "git", "cd", "mkdir", "cp", "mv", "rm", "ls",
    "cat", "echo", "export", "env", "python", "python3", "mdbook", "curl",
    "tar", "chmod", "touch", "pwd", "grep", "rg", "find"
  ]);

  var BASH_KEYWORDS = new Set([
    "if", "then", "else", "elif", "fi", "for", "in", "do", "done", "case",
    "esac", "while", "until", "function", "return", "exit", "set", "local"
  ]);

  var CARGO_SUBCOMMANDS = new Set([
    "new", "init", "build", "check", "run", "test", "bench", "doc", "clean",
    "clippy", "fmt", "add", "update", "tree"
  ]);

  function isAsciiDigit(ch) {
    return ch >= "0" && ch <= "9";
  }

  function isHexDigit(ch) {
    return (
      (ch >= "0" && ch <= "9") ||
      (ch >= "a" && ch <= "f") ||
      (ch >= "A" && ch <= "F")
    );
  }

  function isIdentStart(ch) {
    return (
      (ch >= "a" && ch <= "z") ||
      (ch >= "A" && ch <= "Z") ||
      ch === "_"
    );
  }

  function isIdentContinue(ch) {
    return isIdentStart(ch) || isAsciiDigit(ch);
  }

  function isUpperAscii(ch) {
    return ch >= "A" && ch <= "Z";
  }

  function pushToken(tokens, start, end, cls) {
    if (end <= start) return;
    var last = tokens.length > 0 ? tokens[tokens.length - 1] : null;
    if (last && last.cls === cls && last.end === start) {
      last.end = end;
    } else {
      tokens.push({ start: start, end: end, cls: cls });
    }
  }

  /* ------------------------------------------------------------------------
     Rust Single-Pass Scanner
     ------------------------------------------------------------------------ */
  function lexRust(src) {
    var tokens = [];
    var n = src.length;
    var i = 0;

    while (i < n) {
      var ch = src[i];
      var next = i + 1 < n ? src[i + 1] : "";

      // 1. Line comments `//...`
      if (ch === "/" && next === "/") {
        var j = i + 2;
        while (j < n && src[j] !== "\n") j++;
        pushToken(tokens, i, j, "tok-comment");
        i = j;
        continue;
      }

      // 2. Nested block comments `/* ... */`
      if (ch === "/" && next === "*") {
        var depth = 1;
        var k = i + 2;
        while (k < n && depth > 0) {
          if (src[k] === "/" && src[k + 1] === "*") {
            depth++;
            k += 2;
          } else if (src[k] === "*" && src[k + 1] === "/") {
            depth--;
            k += 2;
          } else {
            k++;
          }
        }
        pushToken(tokens, i, k, "tok-comment");
        i = k;
        continue;
      }

      // 3. Attributes `#[...]` and `#![...]`
      if (
        ch === "#" &&
        (next === "[" || (next === "!" && src[i + 2] === "["))
      ) {
        var attrIdx = next === "[" ? i + 2 : i + 3;
        var bracketDepth = 1;
        while (attrIdx < n && bracketDepth > 0) {
          var ac = src[attrIdx];
          if (ac === '"') {
            attrIdx++;
            while (attrIdx < n) {
              if (src[attrIdx] === "\\") {
                attrIdx += 2;
              } else if (src[attrIdx] === '"') {
                attrIdx++;
                break;
              } else {
                attrIdx++;
              }
            }
          } else if (ac === "[") {
            bracketDepth++;
            attrIdx++;
          } else if (ac === "]") {
            bracketDepth--;
            attrIdx++;
          } else {
            attrIdx++;
          }
        }
        pushToken(tokens, i, attrIdx, "tok-attr");
        i = attrIdx;
        continue;
      }

      // 4. Raw strings `r#"..."#` / `br#"..."#`
      if (
        (ch === "r" || (ch === "b" && next === "r")) &&
        (i === 0 || !isIdentContinue(src[i - 1]))
      ) {
        var rPos = ch === "r" ? i + 1 : i + 2;
        var hashes = 0;
        while (rPos + hashes < n && src[rPos + hashes] === "#") hashes++;
        if (rPos + hashes < n && src[rPos + hashes] === '"') {
          var sIdx = rPos + hashes + 1;
          while (sIdx < n) {
            if (src[sIdx] === '"') {
              var ok = true;
              for (var h = 1; h <= hashes; h++) {
                if (src[sIdx + h] !== "#") {
                  ok = false;
                  break;
                }
              }
              if (ok) {
                sIdx += hashes + 1;
                break;
              }
            }
            sIdx++;
          }
          pushToken(tokens, i, sIdx, "tok-str");
          i = sIdx;
          continue;
        }
      }

      // 5. Normal strings `"..."` and byte strings `b"..."`
      if (
        ch === '"' ||
        (ch === "b" && next === '"' && (i === 0 || !isIdentContinue(src[i - 1])))
      ) {
        var qIdx = ch === '"' ? i + 1 : i + 2;
        while (qIdx < n) {
          if (src[qIdx] === "\\") {
            qIdx += 2;
          } else if (src[qIdx] === '"') {
            qIdx++;
            break;
          } else {
            qIdx++;
          }
        }
        pushToken(tokens, i, Math.min(qIdx, n), "tok-str");
        i = Math.min(qIdx, n);
        continue;
      }

      // 6. Byte char literals `b'...'`
      if (
        ch === "b" &&
        next === "'" &&
        (i === 0 || !isIdentContinue(src[i - 1]))
      ) {
        var bcEnd = scanCharLiteral(src, i + 1);
        if (bcEnd > i + 1) {
          pushToken(tokens, i, bcEnd, "tok-str");
          i = bcEnd;
          continue;
        }
      }

      // 7. Char literals `'x'` / `'\n'` vs Lifetimes `'a` / `'static` / `'_`
      if (ch === "'") {
        var charEnd = scanCharLiteral(src, i);
        if (charEnd > i) {
          pushToken(tokens, i, charEnd, "tok-str");
          i = charEnd;
          continue;
        }
        if (isIdentStart(next)) {
          var ltEnd = i + 2;
          while (ltEnd < n && isIdentContinue(src[ltEnd])) ltEnd++;
          pushToken(tokens, i, ltEnd, "tok-lifetime");
          i = ltEnd;
          continue;
        }
      }

      // 8. Numeric literals (`0x...`, `0b...`, `0o...`, floats, ints, suffixes)
      if (isAsciiDigit(ch) && (i === 0 || !isIdentContinue(src[i - 1]))) {
        var numEnd = i;
        if (
          ch === "0" &&
          (next === "x" || next === "X" || next === "b" || next === "B" || next === "o" || next === "O")
        ) {
          numEnd = i + 2;
          while (numEnd < n && (isHexDigit(src[numEnd]) || src[numEnd] === "_")) {
            numEnd++;
          }
        } else {
          while (numEnd < n && (isAsciiDigit(src[numEnd]) || src[numEnd] === "_")) {
            numEnd++;
          }
          if (
            numEnd + 1 < n &&
            src[numEnd] === "." &&
            isAsciiDigit(src[numEnd + 1])
          ) {
            numEnd += 2;
            while (numEnd < n && (isAsciiDigit(src[numEnd]) || src[numEnd] === "_")) {
              numEnd++;
            }
          }
          if (numEnd < n && (src[numEnd] === "e" || src[numEnd] === "E")) {
            var expIdx = numEnd + 1;
            if (src[expIdx] === "+" || src[expIdx] === "-") expIdx++;
            if (expIdx < n && isAsciiDigit(src[expIdx])) {
              numEnd = expIdx + 1;
              while (numEnd < n && (isAsciiDigit(src[numEnd]) || src[numEnd] === "_")) {
                numEnd++;
              }
            }
          }
        }
        var suffixMatch = RUST_NUM_SUFFIX_RE.exec(src.slice(numEnd, numEnd + 8));
        if (suffixMatch) {
          numEnd += suffixMatch[0].length;
        }
        pushToken(tokens, i, numEnd, "tok-const");
        i = numEnd;
        continue;
      }

      // 9. Identifiers, Macros, Keywords, Types, Constants, and Functions
      if (isIdentStart(ch)) {
        var idEnd = i + 1;
        while (idEnd < n && isIdentContinue(src[idEnd])) idEnd++;
        var word = src.slice(i, idEnd);

        // Macro call `vec!`, `println!`, `matches!`, `assert_eq!` (but NOT `a != b`)
        if (idEnd < n && src[idEnd] === "!" && src[idEnd + 1] !== "=") {
          pushToken(tokens, i, idEnd + 1, "tok-macro");
          i = idEnd + 1;
          continue;
        }

        var tokClass = classifyRustIdent(src, i, idEnd, word);
        pushToken(tokens, i, idEnd, tokClass);
        i = idEnd;
        continue;
      }

      // 10. Plain punctuation / whitespace
      var pEnd = i + 1;
      pushToken(tokens, i, pEnd, null);
      i = pEnd;
    }

    return tokens;
  }

  function scanCharLiteral(src, quoteIdx) {
    var n = src.length;
    if (quoteIdx + 2 >= n || src[quoteIdx] !== "'") return -1;
    if (src[quoteIdx + 1] === "\\") {
      var k = quoteIdx + 2;
      var limit = Math.min(n, quoteIdx + 14);
      while (k < limit && src[k] !== "\n") {
        if (src[k] === "'") return k + 1;
        k++;
      }
      return -1;
    }
    if (
      src[quoteIdx + 1] !== "'" &&
      src[quoteIdx + 1] !== "\n" &&
      src[quoteIdx + 2] === "'"
    ) {
      return quoteIdx + 3;
    }
    return -1;
  }

  function classifyRustIdent(src, start, end, word) {
    if (RUST_KEYWORDS.has(word)) return "tok-kw";
    if (word === "true" || word === "false") return "tok-const";
    if (RUST_PRIMITIVES.has(word)) return "tok-type";

    // Uppercase-leading identifiers: `SCREAMING_SNAKE_CASE` constants vs `UpperCamelCase` types
    if (isUpperAscii(word[0])) {
      if (/^[A-Z][A-Z0-9_]*$/.test(word)) {
        if (word.length >= 2) {
          return "tok-const";
        }
        // Single-letter uppercase (`X`, `Y`, `Z` after `::` -> constant; `<T>` -> type)
        if (start >= 2 && src[start - 1] === ":" && src[start - 2] === ":") {
          return "tok-const";
        }
        return "tok-type";
      }
      return "tok-type";
    }

    // Lowercase / snake_case identifier followed by `(` or turbofish `::<` -> function / method
    var look = end;
    var n = src.length;
    while (
      look < n &&
      (src[look] === " " || src[look] === "\t" || src[look] === "\r" || src[look] === "\n")
    ) {
      look++;
    }
    if (look < n) {
      if (src[look] === "(") return "tok-fn";
      if (src[look] === ":" && src[look + 1] === ":" && src[look + 2] === "<") {
        return "tok-fn";
      }
    }

    return null;
  }

  /* ------------------------------------------------------------------------
     TOML Single-Pass Scanner (`Cargo.toml`)
     ------------------------------------------------------------------------ */
  function lexToml(src) {
    var tokens = [];
    var n = src.length;
    var i = 0;
    var atLineStart = true;

    while (i < n) {
      var ch = src[i];

      if (ch === "\n") {
        pushToken(tokens, i, i + 1, null);
        atLineStart = true;
        i++;
        continue;
      }

      if (ch === " " || ch === "\t" || ch === "\r") {
        var wsEnd = i + 1;
        while (wsEnd < n && (src[wsEnd] === " " || src[wsEnd] === "\t" || src[wsEnd] === "\r")) {
          wsEnd++;
        }
        pushToken(tokens, i, wsEnd, null);
        i = wsEnd;
        continue;
      }

      // Comment `#...`
      if (ch === "#") {
        var cEnd = i + 1;
        while (cEnd < n && src[cEnd] !== "\n") cEnd++;
        pushToken(tokens, i, cEnd, "tok-comment");
        i = cEnd;
        continue;
      }

      // Table header `[package]` / `[[example]]` / `[dependencies.bevy]`
      if (atLineStart && ch === "[") {
        var hEnd = i + 1;
        if (src[hEnd] === "[") hEnd++;
        while (hEnd < n && src[hEnd] !== "\n" && src[hEnd] !== "]") hEnd++;
        if (src[hEnd] === "]") hEnd++;
        if (src[hEnd] === "]") hEnd++;
        pushToken(tokens, i, hEnd, "tok-kw");
        atLineStart = false;
        i = hEnd;
        continue;
      }

      atLineStart = false;

      // Multi-line or single-line strings
      if (ch === '"' || ch === "'") {
        var quote = ch;
        var triple = src[i + 1] === quote && src[i + 2] === quote;
        var sEnd = triple ? i + 3 : i + 1;
        while (sEnd < n) {
          if (quote === '"' && src[sEnd] === "\\") {
            sEnd += 2;
          } else if (
            triple &&
            src[sEnd] === quote &&
            src[sEnd + 1] === quote &&
            src[sEnd + 2] === quote
          ) {
            sEnd += 3;
            break;
          } else if (!triple && src[sEnd] === quote) {
            sEnd++;
            break;
          } else {
            sEnd++;
          }
        }
        pushToken(tokens, i, Math.min(sEnd, n), "tok-str");
        i = Math.min(sEnd, n);
        continue;
      }

      // Key before `=` OR boolean / number / bare identifier
      if (isIdentStart(ch) || isAsciiDigit(ch) || ch === "-" || ch === "+") {
        var wEnd = i + 1;
        while (
          wEnd < n &&
          (isIdentContinue(src[wEnd]) || src[wEnd] === "-" || src[wEnd] === "." || src[wEnd] === "+")
        ) {
          wEnd++;
        }
        var tokenText = src.slice(i, wEnd);
        var look = wEnd;
        while (look < n && (src[look] === " " || src[look] === "\t")) look++;
        if (look < n && src[look] === "=" && src[look + 1] !== "=") {
          pushToken(tokens, i, wEnd, "tok-type");
        } else if (
          tokenText === "true" ||
          tokenText === "false" ||
          /^[+-]?\d/.test(tokenText)
        ) {
          pushToken(tokens, i, wEnd, "tok-const");
        } else {
          pushToken(tokens, i, wEnd, null);
        }
        i = wEnd;
        continue;
      }

      pushToken(tokens, i, i + 1, null);
      i++;
    }

    return tokens;
  }

  /* ------------------------------------------------------------------------
     Bash / Shell Single-Pass Scanner
     ------------------------------------------------------------------------ */
  function lexBash(src) {
    var tokens = [];
    var n = src.length;
    var i = 0;
    var expectCmd = true;
    var prevWord = "";

    while (i < n) {
      var ch = src[i];

      if (ch === "\n") {
        pushToken(tokens, i, i + 1, null);
        expectCmd = true;
        prevWord = "";
        i++;
        continue;
      }

      if (ch === " " || ch === "\t" || ch === "\r") {
        var wsEnd = i + 1;
        while (wsEnd < n && (src[wsEnd] === " " || src[wsEnd] === "\t" || src[wsEnd] === "\r")) {
          wsEnd++;
        }
        pushToken(tokens, i, wsEnd, null);
        i = wsEnd;
        continue;
      }

      if (ch === "|" || ch === ";" || (ch === "&" && src[i + 1] === "&")) {
        var opEnd = ch === "&" ? i + 2 : i + 1;
        pushToken(tokens, i, opEnd, "tok-kw");
        expectCmd = true;
        prevWord = "";
        i = opEnd;
        continue;
      }

      // Comment `#...` when at start of line or preceded by whitespace
      if (ch === "#" && (i === 0 || /\s/.test(src[i - 1]))) {
        var cEnd = i + 1;
        while (cEnd < n && src[cEnd] !== "\n") cEnd++;
        pushToken(tokens, i, cEnd, "tok-comment");
        i = cEnd;
        continue;
      }

      // Strings
      if (ch === '"' || ch === "'") {
        var q = ch;
        var sEnd = i + 1;
        while (sEnd < n) {
          if (q === '"' && src[sEnd] === "\\") {
            sEnd += 2;
          } else if (src[sEnd] === q) {
            sEnd++;
            break;
          } else {
            sEnd++;
          }
        }
        pushToken(tokens, i, Math.min(sEnd, n), "tok-str");
        expectCmd = false;
        i = Math.min(sEnd, n);
        continue;
      }

      // Environment variables `$VAR` / `${VAR}`
      if (ch === "$" && (src[i + 1] === "{" || isIdentStart(src[i + 1] || ""))) {
        var vEnd = i + 1;
        if (src[vEnd] === "{") {
          while (vEnd < n && src[vEnd] !== "}" && src[vEnd] !== "\n") vEnd++;
          if (src[vEnd] === "=") vEnd++;
          if (src[vEnd] === "}") vEnd++;
        } else {
          while (vEnd < n && isIdentContinue(src[vEnd])) vEnd++;
        }
        pushToken(tokens, i, vEnd, "tok-type");
        i = vEnd;
        continue;
      }

      // CLI flags `--example`, `--release`, `-p`, `--`
      if (ch === "-" && (i === 0 || /\s/.test(src[i - 1]))) {
        var fEnd = i + 1;
        while (fEnd < n && /[A-Za-z0-9_=-]/.test(src[fEnd])) fEnd++;
        pushToken(tokens, i, fEnd, "tok-const");
        expectCmd = false;
        i = fEnd;
        continue;
      }

      // Words
      if (/[A-Za-z0-9_./:-]/.test(ch)) {
        var wEnd = i + 1;
        while (wEnd < n && /[A-Za-z0-9_./:-]/.test(src[wEnd])) wEnd++;
        var word = src.slice(i, wEnd);
        var cls = null;
        if (BASH_KEYWORDS.has(word)) {
          cls = "tok-kw";
        } else if (expectCmd && BASH_COMMANDS.has(word)) {
          cls = "tok-fn";
          expectCmd = false;
        } else if (prevWord === "cargo" && CARGO_SUBCOMMANDS.has(word)) {
          cls = "tok-kw";
        } else if (/^\d+(?:\.\d+)*$/.test(word)) {
          cls = "tok-const";
        } else {
          expectCmd = false;
        }
        prevWord = word;
        pushToken(tokens, i, wEnd, cls);
        i = wEnd;
        continue;
      }

      pushToken(tokens, i, i + 1, null);
      i++;
    }

    return tokens;
  }

  /* ------------------------------------------------------------------------
     JSON Single-Pass Scanner (`FrameSnapshot` JSON output)
     ------------------------------------------------------------------------ */
  function lexJson(src) {
    var tokens = [];
    var n = src.length;
    var i = 0;

    while (i < n) {
      var ch = src[i];
      if (ch === '"') {
        var sEnd = i + 1;
        while (sEnd < n) {
          if (src[sEnd] === "\\") sEnd += 2;
          else if (src[sEnd] === '"') {
            sEnd++;
            break;
          } else sEnd++;
        }
        sEnd = Math.min(sEnd, n);
        var look = sEnd;
        while (look < n && (src[look] === " " || src[look] === "\t")) look++;
        pushToken(tokens, i, sEnd, src[look] === ":" ? "tok-type" : "tok-str");
        i = sEnd;
        continue;
      }
      if ((ch === "-" && isAsciiDigit(src[i + 1] || "")) || isAsciiDigit(ch)) {
        var numEnd = i + 1;
        while (numEnd < n && /[0-9.eE+-]/.test(src[numEnd])) numEnd++;
        pushToken(tokens, i, numEnd, "tok-const");
        i = numEnd;
        continue;
      }
      if (isIdentStart(ch)) {
        var idEnd = i + 1;
        while (idEnd < n && isIdentContinue(src[idEnd])) idEnd++;
        var w = src.slice(i, idEnd);
        var cls = w === "true" || w === "false" || w === "null" ? "tok-const" : null;
        pushToken(tokens, i, idEnd, cls);
        i = idEnd;
        continue;
      }
      pushToken(tokens, i, i + 1, null);
      i++;
    }
    return tokens;
  }

  /* ------------------------------------------------------------------------
     Directory Tree (`language-text`) Annotation Highlighter
     ------------------------------------------------------------------------ */
  function lexTreeText(src) {
    if (src.indexOf("├──") === -1 && src.indexOf("└──") === -1) {
      return null;
    }
    var tokens = [];
    var lines = src.split("\n");
    var pos = 0;
    for (var idx = 0; idx < lines.length; idx++) {
      var line = lines[idx];
      var hashIdx = line.indexOf("#");
      if (hashIdx !== -1) {
        if (hashIdx > 0) {
          pushToken(tokens, pos, pos + hashIdx, null);
        }
        var commentSlice = line.slice(hashIdx);
        var cCls = commentSlice.indexOf("<--") !== -1 ? "tok-attr" : "tok-comment";
        pushToken(tokens, pos + hashIdx, pos + line.length, cCls);
      } else if (line.length > 0) {
        pushToken(tokens, pos, pos + line.length, null);
      }
      pos += line.length;
      if (idx + 1 < lines.length) {
        pushToken(tokens, pos, pos + 1, null);
        pos += 1;
      }
    }
    return tokens;
  }

  /* ------------------------------------------------------------------------
     Boring-Line-Safe Segment Extraction & DOM Reconstruction
     ------------------------------------------------------------------------ */
  function extractSegments(codeEl) {
    var segments = [];
    var currentBoringEl = null;

    function walk(node, boringAncestor) {
      if (node.nodeType === 3) {
        // Text node
        var text = node.nodeValue || "";
        if (!text) return;
        if (boringAncestor) {
          if (
            segments.length > 0 &&
            segments[segments.length - 1].boring &&
            currentBoringEl === boringAncestor
          ) {
            segments[segments.length - 1].text += text;
          } else {
            currentBoringEl = boringAncestor;
            segments.push({ boring: true, text: text });
          }
        } else {
          currentBoringEl = null;
          if (segments.length > 0 && !segments[segments.length - 1].boring) {
            segments[segments.length - 1].text += text;
          } else {
            segments.push({ boring: false, text: text });
          }
        }
        return;
      }

      if (node.nodeType === 1) {
        var nextBoring =
          boringAncestor ||
          (node.classList && node.classList.contains("boring") ? node : null);
        var children = node.childNodes;
        for (var c = 0; c < children.length; c++) {
          walk(children[c], nextBoring);
        }
      }
    }

    walk(codeEl, null);
    return segments;
  }

  function applyTokensToCode(codeEl, tokens) {
    var originalText = codeEl.textContent || "";
    if (!originalText || !tokens || tokens.length === 0) return;

    var segments = extractSegments(codeEl);
    var joined = "";
    for (var s = 0; s < segments.length; s++) joined += segments[s].text;
    if (joined !== originalText) return; // Strict byte-identity guard

    var frag = document.createDocumentFragment();
    var tIdx = 0;
    var segOffset = 0;

    for (var i = 0; i < segments.length; i++) {
      var seg = segments[i];
      var segStart = segOffset;
      var segEnd = segStart + seg.text.length;
      segOffset = segEnd;

      var container = frag;
      if (seg.boring) {
        var boringSpan = document.createElement("span");
        boringSpan.className = "boring";
        container = boringSpan;
      }

      while (tIdx < tokens.length && tokens[tIdx].end <= segStart) {
        tIdx++;
      }

      var k = tIdx;
      while (k < tokens.length && tokens[k].start < segEnd) {
        var tok = tokens[k];
        var sliceStart = Math.max(segStart, tok.start);
        var sliceEnd = Math.min(segEnd, tok.end);
        if (sliceEnd > sliceStart) {
          var textSlice = originalText.slice(sliceStart, sliceEnd);
          if (tok.cls) {
            var span = document.createElement("span");
            span.className = tok.cls;
            span.appendChild(document.createTextNode(textSlice));
            container.appendChild(span);
          } else {
            container.appendChild(document.createTextNode(textSlice));
          }
        }
        if (tok.end <= segEnd) {
          tIdx = k + 1;
        }
        k++;
      }

      if (seg.boring) {
        frag.appendChild(container);
      }
    }

    codeEl.replaceChildren(frag);
    codeEl.classList.add("bn-highlighted");
  }

  function detectLanguage(codeEl) {
    var cls = codeEl.className || "";
    if (cls.indexOf("language-rust") !== -1) return "rust";
    if (cls.indexOf("language-toml") !== -1) return "toml";
    if (
      cls.indexOf("language-bash") !== -1 ||
      cls.indexOf("language-sh") !== -1 ||
      cls.indexOf("language-shell") !== -1 ||
      cls.indexOf("language-console") !== -1
    ) {
      return "bash";
    }
    if (cls.indexOf("language-json") !== -1) return "json";
    if (
      cls.indexOf("language-text") !== -1 ||
      cls.indexOf("language-plaintext") !== -1 ||
      cls.indexOf("language-txt") !== -1
    ) {
      return "text";
    }
    return null;
  }

  function installFullCodeCopyHook() {
    var orig = window.playground_text;
    if (typeof orig !== "function" || orig.__bnPatched) return;
    function bnPlaygroundText(playground, hidden) {
      var codeBlock = playground ? playground.querySelector("code") : null;
      if (!codeBlock) return orig(playground, hidden);
      if (window.ace && codeBlock.classList.contains("editable")) {
        return window.ace.edit(codeBlock).getValue();
      }
      var full = codeBlock.textContent || "";
      if (full.indexOf("#![allow(unused)]\nfn main() {\n") === 0) {
        return orig(playground, hidden);
      }
      return full;
    }
    bnPlaygroundText.__bnPatched = true;
    window.playground_text = bnPlaygroundText;
  }

  function enhanceAllCodeBlocks() {
    installFullCodeCopyHook();

    // 1. Tag `📄` file-header banner paragraphs and pair with adjacent `<pre>`
    var paragraphs = document.querySelectorAll(".content main p");
    for (var p = 0; p < paragraphs.length; p++) {
      var para = paragraphs[p];
      var trimmed = (para.textContent || "").trim();
      if (trimmed.indexOf("📄") === 0) {
        para.classList.add("bn-file-banner");
        var nextEl = para.nextElementSibling;
        if (nextEl && nextEl.tagName === "PRE") {
          nextEl.classList.add("bn-has-file-banner");
        }
      }
    }

    // 2. Run IDE-grade single-pass lexer over code blocks
    var blocks = document.querySelectorAll(".content main pre code");
    for (var b = 0; b < blocks.length; b++) {
      var codeEl = blocks[b];
      if (codeEl.classList.contains("bn-highlighted")) continue;
      if (codeEl.closest(".mermaid")) continue;

      var lang = detectLanguage(codeEl);
      if (!lang) continue;

      var src = codeEl.textContent || "";
      if (!src) continue;

      var tokens = null;
      if (lang === "rust") tokens = lexRust(src);
      else if (lang === "toml") tokens = lexToml(src);
      else if (lang === "bash") tokens = lexBash(src);
      else if (lang === "json") tokens = lexJson(src);
      else if (lang === "text") tokens = lexTreeText(src);

      if (tokens) {
        applyTokensToCode(codeEl, tokens);
      }
    }
  }

  if (document.readyState === "loading") {
    document.addEventListener("DOMContentLoaded", enhanceAllCodeBlocks);
  } else {
    enhanceAllCodeBlocks();
  }
})();
