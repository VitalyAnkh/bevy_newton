#!/usr/bin/env python3
"""
mdBook Preprocessor: Safe KaTeX Math Protector (`math-preprocess.py`)

Protects inline `$...$` and display `$$...$$` LaTeX math BEFORE `pulldown-cmark`
and `mdbook-admonish` run, preventing Markdown from mangling `_`, `*`, `\\`, `|`,
`<`, `>`, or `[` inside formulas (including inside tables and admonish blocks),
while strictly skipping non-admonish fenced code blocks (`rust`, `mermaid`, etc.)
and inline code spans (`` `...` ``).
"""

import json
import re
import sys

FENCE_OPEN_RE = re.compile(r"^((?:[ \t]*>[ \t]?)*[ \t]{0,3})(`{3,}|~{3,})([^\r\n]*)$")

SENSITIVE_CHARS = set("&<>\"'_*\\|`~[]$#{}()\n\r")


def encode_tex(tex: str) -> str:
    """Numeric-entity-encode characters that Markdown, HTML attributes, or tables parse."""
    out = []
    for ch in tex:
        if ch in SENSITIVE_CHARS:
            out.append(f"&#{ord(ch)};")
        else:
            out.append(ch)
    return "".join(out)


def strip_blockquote_Continuation(raw_tex: str, in_blockquote: bool) -> str:
    if not in_blockquote or "\n" not in raw_tex:
        return raw_tex
    lines = raw_tex.split("\n")
    cleaned = [lines[0]]
    for line in lines[1:]:
        cleaned.append(re.sub(r"^[ \t]*>[ \t]?", "", line))
    return "\n".join(cleaned)


def process_prose_chunk(text: str) -> str:
    n = len(text)
    i = 0
    out = []

    while i < n:
        ch = text[i]

        # 1. HTML comments (e.g. <!-- toc -->)
        if ch == "<" and text.startswith("<!--", i):
            end_comment = text.find("-->", i + 4)
            if end_comment != -1:
                out.append(text[i : end_comment + 3])
                i = end_comment + 3
                continue

        # 2. Inline code spans: `...`, ``...``, etc.
        if ch == "`":
            k = i
            while k < n and text[k] == "`":
                k += 1
            tick_len = k - i
            ticks = "`" * tick_len
            search_pos = k
            found_close = -1
            while True:
                idx = text.find(ticks, search_pos)
                if idx == -1:
                    break
                before_ok = idx == 0 or text[idx - 1] != "`"
                after_pos = idx + tick_len
                after_ok = after_pos >= n or text[after_pos] != "`"
                if before_ok and after_ok:
                    found_close = after_pos
                    break
                search_pos = idx + 1
            if found_close != -1:
                out.append(text[i:found_close])
                i = found_close
                continue
            else:
                out.append(ticks)
                i = k
                continue

        # 3. Escaped characters: \$, \\, \`
        if ch == "\\" and i + 1 < n and text[i + 1] in ("$", "\\", "`"):
            out.append(text[i : i + 2])
            i += 2
            continue

        # 4. Display math: $$...$$
        if ch == "$" and i + 1 < n and text[i + 1] == "$":
            close_idx = text.find("$$", i + 2)
            if close_idx != -1:
                line_start = text.rfind("\n", 0, i) + 1
                line_prefix = text[line_start:i]
                in_bq = bool(re.match(r"^[ \t]*>", line_prefix))
                raw_tex = strip_blockquote_Continuation(text[i + 2 : close_idx], in_bq).strip()
                if raw_tex:
                    enc = encode_tex(raw_tex)
                    out.append(f'<span class="katex-display-wrap" data-tex="{enc}">{enc}</span>')
                    i = close_idx + 2
                    continue

        # 5. Inline math: $...$
        if ch == "$" and (i + 1 < n) and text[i + 1] not in ("$", " ", "\t", "\n", "\r"):
            j = i + 1
            found = -1
            while j < n:
                c = text[j]
                if c == "\n" and j + 1 < n and text[j + 1] == "\n":
                    break
                if c == "`":
                    break
                if c == "\\" and j + 1 < n and text[j + 1] in ("$", "\\"):
                    j += 2
                    continue
                if c == "$":
                    prev_ok = text[j - 1] not in (" ", "\t", "\n", "\r")
                    next_ok = (j + 1 >= n) or (not text[j + 1].isdigit() and text[j + 1] != "$")
                    if prev_ok and next_ok:
                        found = j
                    break
                j += 1
            if found != -1:
                raw_tex = text[i + 1 : found]
                enc = encode_tex(raw_tex)
                out.append(f'<span class="katex-inline-wrap" data-tex="{enc}">{enc}</span>')
                i = found + 1
                continue

        out.append(ch)
        i += 1

    return "".join(out)


def process_markdown(content: str) -> str:
    lines = content.splitlines(keepends=True)
    n = len(lines)
    i = 0
    result = []
    prose_buf = []

    def flush_prose():
        if prose_buf:
            result.append(process_prose_chunk("".join(prose_buf)))
            prose_buf.clear()

    while i < n:
        line = lines[i]
        m = FENCE_OPEN_RE.match(line.rstrip("\r\n"))
        if m:
            fence_chars = m.group(2)
            info = m.group(3).strip()
            fence_char = fence_chars[0]
            fence_len = len(fence_chars)
            # In CommonMark, backtick info strings cannot contain backticks
            if fence_char == "`" and "`" in info:
                prose_buf.append(line)
                i += 1
                continue

            flush_prose()
            lang_token = info.split()[0].lower() if info else ""
            close_re = re.compile(
                r"^(?:[ \t]*>[ \t]?)*[ \t]{0,3}"
                + re.escape(fence_char)
                + r"{"
                + str(fence_len)
                + r",}[ \t]*$"
            )

            open_line = line
            i += 1
            block_lines = []
            closed = False
            while i < n:
                if close_re.match(lines[i].rstrip("\r\n")):
                    close_line = lines[i]
                    i += 1
                    closed = True
                    break
                block_lines.append(lines[i])
                i += 1

            if lang_token == "admonish":
                result.append(open_line)
                result.append(process_markdown("".join(block_lines)))
                if closed:
                    result.append(close_line)
            else:
                result.append(open_line)
                result.extend(block_lines)
                if closed:
                    result.append(close_line)
        else:
            prose_buf.append(line)
            i += 1

    flush_prose()
    return "".join(result)


def walk_items(items):
    for item in items:
        if isinstance(item, dict) and "Chapter" in item:
            ch = item["Chapter"]
            if "content" in ch and isinstance(ch["content"], str):
                ch["content"] = process_markdown(ch["content"])
            if "sub_items" in ch and isinstance(ch["sub_items"], list):
                walk_items(ch["sub_items"])


def main():
    if len(sys.argv) > 1:
        if sys.argv[1] == "supports":
            sys.exit(0)
    data = json.load(sys.stdin)
    _context, book = data[0], data[1]
    if "sections" in book:
        walk_items(book["sections"])
    json.dump(book, sys.stdout)


if __name__ == "__main__":
    main()
