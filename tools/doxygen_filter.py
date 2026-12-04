#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
# Copyright (c) 2026 Clive Blackledge
"""Input filter for Doxygen (docs/Doxyfile, INPUT_FILTER).

The headers are commented with plain C and C++ comments. Doxygen only reads
comments of its own form, so this turns
  * a comment that starts a line into a documentation comment for what
    follows it, and
  * a comment that follows code on the same line into one for what precedes
    it,
and leaves banner comments (a row of dashes, and the one-line title between
two such rows) and the licence lines alone. A backslash in a // comment is
escaped, so that it is not read as a Doxygen command.
Prints the filtered file; the sources are not changed.
"""
import re
import sys


def convert(text):
    lines = text.split("\n")
    dashes = [bool(re.match(r"^\s*/\*\s*-{4,}", x)) for x in lines]
    out = []
    for i, line in enumerate(lines):
        # A banner: a row of dashes, or the one-line title between two rows.
        title = (re.match(r"^\s*/\*[^*]*\*/\s*$", line) and 0 < i < len(lines) - 1
                 and dashes[i - 1] and dashes[i + 1])
        if dashes[i] or title or "SPDX-License-Identifier" in line or "Copyright (c)" in line:
            out.append(line)
            continue
        m = re.match(r"^(\s*)//(?![/!])(.*)$", line)
        if m:
            # A backslash in the text is text, not a Doxygen command.
            out.append("%s///%s" % (m.group(1), m.group(2).replace("\\", "\\\\")))
            continue
        m = re.match(r"^(.*[;,{]\s+)//(?![/!<])(.*)$", line)
        if m and m.group(1).strip():
            out.append("%s///<%s" % (m.group(1), m.group(2).replace("\\", "\\\\")))
            continue
        m = re.match(r"^(\s*)/\*(?![*!])(.*)$", line)
        if m:
            out.append("%s/**%s" % (m.group(1), m.group(2)))
            continue
        m = re.match(r"^(.*[;,{]\s*)/\*(?![*!<])(.*)$", line)
        if m and m.group(1).strip():
            out.append("%s/**<%s" % (m.group(1), m.group(2)))
            continue
        out.append(line)
    return "\n".join(out)


if __name__ == "__main__":
    with open(sys.argv[1], encoding="utf-8") as f:
        sys.stdout.write(convert(f.read()))
