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
import unicodedata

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


# ---------------------------------------------------------------------------
# CJK emphasis safeguard
#
# CommonMark only lets `*`/`**` open emphasis when the delimiter run is
# left-flanking and close it when right-flanking. A run next to punctuation is
# flanking only if the other side is whitespace or punctuation, so Chinese text
# like `以及**子步求解（Substepping）**刚体` leaves the closing `**` stranded and
# the asterisks render literally. For pairs on one line that fail those rules,
# we emit `<strong>`/`<em>` HTML instead. Pairs that already work are untouched.
# ---------------------------------------------------------------------------

_PROTECT_RE = re.compile(
    r"<!--[\s\S]*?-->"  # HTML comments (e.g. <!-- toc -->)
    r"|<span class=\"katex-(?:inline|display)-wrap\"[^>]*>[\s\S]*?</span>"  # protected math
    r"|(`+)[\s\S]*?(?<!`)\1(?!`)"  # inline code spans
    r"|\]\([^)\s]*(?:\s+\"[^\"]*\")?\)"  # link destinations
    r"|<https?://[^>]+>"  # autolinks
    r"|<[A-Za-z/][^>]*>"  # raw HTML tags
)


def _is_ws(ch: str) -> bool:
    return ch == "" or ch.isspace()


def _is_punct(ch: str) -> bool:
    if ch == "":
        return False
    return unicodedata.category(ch)[0] in ("P", "S")


def _left_flanking(prev: str, nxt: str) -> bool:
    if _is_ws(nxt):
        return False
    if not _is_punct(nxt):
        return True
    return _is_ws(prev) or _is_punct(prev)


def _right_flanking(prev: str, nxt: str) -> bool:
    if _is_ws(prev):
        return False
    if not _is_punct(prev):
        return True
    return _is_ws(nxt) or _is_punct(nxt)


def _is_run(line: str, pos: int, marker: str) -> bool:
    """True if an exact-length `marker` run of asterisks starts at `pos`."""
    mlen = len(marker)
    if not line.startswith(marker, pos):
        return False
    if pos > 0 and line[pos - 1] == "*":
        return False
    if pos + mlen < len(line) and line[pos + mlen] == "*":
        return False
    return True


def _fix_line_emphasis(line: str, marker: str, tag: str, placeholders=()) -> str:
    """Convert broken `marker...marker` pairs on one line into `<tag>...</tag>`."""
    mlen = len(marker)
    out = []
    i = 0
    n = len(line)

    def char_before(pos: int) -> str:
        # Character immediately before `pos`, seeing through placeholders.
        if pos <= 0:
            return ""
        if line[pos - 1] == "\x00":
            start = line.rfind("\x00", 0, pos - 1)
            if start != -1:
                tok = placeholders[int(line[start + 1 : pos - 1])]
                return tok[-1] if tok else ""
        return line[pos - 1]

    def char_at(pos: int) -> str:
        # Character at `pos`, seeing through placeholders.
        if pos >= n:
            return ""
        if line[pos] == "\x00":
            end = line.find("\x00", pos + 1)
            if end != -1:
                tok = placeholders[int(line[pos + 1 : end])]
                return tok[0] if tok else ""
        return line[pos]
    while i < n:
        if _is_run(line, i, marker):
            close = -1
            j = i + mlen
            while j < n:
                if _is_run(line, j, marker):
                    close = j
                    break
                j += 1
            if close != -1:
                inner = line[i + mlen : close]
                o_prev = char_before(i)
                o_next = char_at(i + mlen)
                c_prev = char_before(close)
                c_next = char_at(close + mlen)
                can_open = _left_flanking(o_prev, o_next)
                can_close = _right_flanking(c_prev, c_next)
                # A single `*` with whitespace inside both ends is multiplication.
                is_mult = mlen == 1 and (_is_ws(o_next) or _is_ws(c_prev))
                if inner.strip() and not is_mult and (not can_open or not can_close):
                    out.append(f"<{tag}>{inner.strip()}</{tag}>")
                    i = close + mlen
                    continue
                if inner.strip() and not is_mult:
                    # Valid pair: keep verbatim so CommonMark renders it.
                    out.append(line[i : close + mlen])
                    i = close + mlen
                    continue
        out.append(line[i])
        i += 1
    return "".join(out)


def fix_cjk_emphasis(text: str) -> str:
    if "*" not in text:
        return text
    placeholders = []

    def _stash(m):
        placeholders.append(m.group(0))
        return f"\x00{len(placeholders) - 1}\x00"

    masked = _PROTECT_RE.sub(_stash, text)
    fixed_lines = []
    for line in masked.split("\n"):
        stripped = line.lstrip(" >")
        # Leave thematic breaks (`***`, `* * *`) alone.
        if stripped.strip() and re.fullmatch(r"(\*[ \t]*){3,}", stripped.strip()):
            fixed_lines.append(line)
            continue
        prefix_len = len(line) - len(stripped)
        # Skip a leading `* ` bullet marker.
        list_m = re.match(r"\*[ \t]+", stripped)
        if list_m:
            prefix_len += list_m.end()
        head, body = line[:prefix_len], line[prefix_len:]
        body = _fix_line_emphasis(body, "**", "strong", placeholders)
        body = _fix_line_emphasis(body, "*", "em", placeholders)
        fixed_lines.append(head + body)
    result = "\n".join(fixed_lines)
    return re.sub(r"\x00(\d+)\x00", lambda m: placeholders[int(m.group(1))], result)


def process_markdown(content: str) -> str:
    lines = content.splitlines(keepends=True)
    n = len(lines)
    i = 0
    result = []
    prose_buf = []

    def flush_prose():
        if prose_buf:
            result.append(fix_cjk_emphasis(process_prose_chunk("".join(prose_buf))))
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
