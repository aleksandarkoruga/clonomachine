#!/usr/bin/env python3
"""README.md from README.nfo: the NFO inside <pre> (GitHub shows it in its monospace font, the
art intact), with the web addresses and the repository's own paths as links.

  python3 scripts/nfo2md.py          # README.nfo -> README.md

Edit README.nfo (plain text, at most 78 columns), then run this.
"""
import html
import os
import re

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
URL = re.compile(r"https?://[^\s<>()]+[^\s<>().,;:]")
# a path from the repository's top (rtl/x.v, fw/, host/esp32/README ...); only ones that exist
PATH = re.compile(r"(?<![\w./~-])((?:rtl|model|sim|include|soc|fw|esp|e16|scripts|host|tools|deps)/[\w./-]*|"
                  r"LICENSE|README\.nfo|deps\.lock|env\.sh)(?![\w/])")


def link_paths(text):
    def rep(m):
        p = m.group(1).rstrip(".")
        tail = m.group(1)[len(p):]
        if not os.path.exists(os.path.join(ROOT, p)) or p.startswith(("tools/", "deps/")):
            return m.group(0)
        return f'<a href="{p}">{p}</a>{tail}'
    return PATH.sub(rep, text)


def convert(nfo):
    out = []
    for line in nfo.split("\n"):
        parts, last = [], 0
        for m in URL.finditer(line):  # escape and link around the addresses
            parts.append(link_paths(html.escape(line[last:m.start()], quote=False)))
            u = m.group(0)
            parts.append(f'<a href="{html.escape(u)}">{html.escape(u, quote=False)}</a>')
            last = m.end()
        parts.append(link_paths(html.escape(line[last:], quote=False)))
        out.append("".join(parts))
    return ("<!-- made from README.nfo by scripts/nfo2md.py: edit that file, then run this -->\n"
            "<pre>\n" + "\n".join(out).rstrip("\n") + "\n</pre>\n")


if __name__ == "__main__":
    nfo = open(os.path.join(ROOT, "README.nfo"), encoding="utf-8").read()
    md = convert(nfo)
    open(os.path.join(ROOT, "README.md"), "w", encoding="utf-8").write(md)
    print(f"README.md: {len(nfo.splitlines())} lines, {md.count('<a href')} links")
