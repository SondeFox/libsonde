#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
# Copyright (c) 2026 Clive Blackledge
"""Check the documents of this repository against the repository itself.

    tools/check_docs.py            the checks that need no build
    tools/check_docs.py --run      also run the commands the documents show

Without --run:
  * every ```sh block carries a marker on the line above it, one of
        <!-- verify: run -->
        <!-- verify: run; expect 9 lines /^\\[telemetry\\]/ -->
        <!-- verify: skip (the reason) -->
  * a code block marked <!-- include: path --> is an exact, contiguous part
    of that file (the documents show the example programs, not copies);
  * a ```text block marked <!-- verify: stdout --> follows a run block;
  * every relative link leads to a file or directory of the repository;
  * where include/sonde.h and docs/reference/api.md both exist: every
    function, type, macro and enumerator of the header is named in the
    reference, and the reference names nothing the header does not have.

With --run each "run" block is executed with bash from the repository root,
README.md first, then docs/getting-started.md, then the other documents in
name order. A block must exit 0; "expect N lines /RE/" counts the lines of
its output that match; a following "stdout" block must equal its output.
The quick start of README.md builds into build/, which later blocks use.

Standard library only. Exit status 0 when everything holds, 1 otherwise.
"""
import argparse
import os
import re
import subprocess
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
MARK = re.compile(r"^\s*<!--\s*(verify|include):\s*(.*?)\s*-->\s*$")
RUN = re.compile(r"^run(?:;\s*expect\s+(\d+)\s+lines?\s+/(.*)/)?$")
SKIP = re.compile(r"^skip\s*\((.+)\)$")
LINK = re.compile(r"(?<!\!)\[[^\]\n]*\]\(([^)\s]+)\)")
SKIP_DIRS = {".git", "build", "node_modules"}


def documents():
    out = []
    for base, dirs, files in os.walk(ROOT):
        dirs[:] = sorted(d for d in dirs if d not in SKIP_DIRS and not d.startswith("build"))
        for name in sorted(files):
            if name.endswith(".md"):
                out.append(os.path.relpath(os.path.join(base, name), ROOT))

    def order(rel):
        return (0 if rel == "README.md" else 1 if rel == "docs/getting-started.md" else 2, rel)
    return sorted(out, key=order)


def blocks(rel):
    """-> [(line number of the fence, language, marker or None, text)]"""
    with open(os.path.join(ROOT, rel), encoding="utf-8") as f:
        lines = f.read().split("\n")
    out, i = [], 0
    while i < len(lines):
        m = re.match(r"^(\s*)(```+)\s*([\w+-]*)\s*$", lines[i])
        if not m:
            i += 1
            continue
        indent, fence, lang = m.group(1), m.group(2), m.group(3)
        marker = None
        k = i - 1
        while k >= 0 and not lines[k].strip():
            k -= 1
        if k >= 0:
            mm = MARK.match(lines[k])
            if mm:
                marker = (mm.group(1), mm.group(2))
        j = i + 1
        body = []
        while j < len(lines) and not re.match(r"^\s*%s\s*$" % re.escape(fence), lines[j]):
            line = lines[j]
            body.append(line[len(indent):] if line.startswith(indent) else line.lstrip())
            j += 1
        out.append((i + 1, lang, marker, "\n".join(body)))
        i = j + 1
    return out


def check_links(rel, problems):
    with open(os.path.join(ROOT, rel), encoding="utf-8") as f:
        text = f.read()
    text = re.sub(r"(?s)```.*?```", "", text)
    text = re.sub(r"`[^`\n]*`", "", text)
    for m in LINK.finditer(text):
        target = m.group(1)
        if re.match(r"^[a-z][a-z0-9+.-]*:", target) or target.startswith("#"):
            continue
        path = os.path.normpath(os.path.join(ROOT, os.path.dirname(rel), target.split("#")[0]))
        if not path.startswith(ROOT) or not os.path.exists(path):
            problems.append("%s: link to %s leads nowhere" % (rel, target))


def header_names(path):
    with open(path, encoding="utf-8") as f:
        code = f.read()
    code = re.sub(r"(?s)/\*.*?\*/", " ", code)
    code = re.sub(r"//[^\n]*", " ", code)
    names = set(re.findall(r"\b(?:sonde_\w+|SONDE_\w+)\b", code))
    return names - {"SONDE_H"}


def check_api(problems):
    header = os.path.join(ROOT, "include", "sonde.h")
    ref = os.path.join(ROOT, "docs", "reference", "api.md")
    if not (os.path.exists(header) and os.path.exists(ref)):
        return
    have = header_names(header)
    with open(ref, encoding="utf-8") as f:
        text = f.read()
    named = set()
    for span in re.findall(r"`([^`\n]+)`", text):
        named.update(re.findall(r"\b(?:sonde_\w+|SONDE_\w+)\b", span))
    for block in re.findall(r"(?s)```\w*\n(.*?)```", text):
        named.update(re.findall(r"\b(?:sonde_\w+|SONDE_\w+)\b", block))
    # The struct tag behind the opaque handle need not be documented.
    for name in sorted(have - named - {"sonde_context_s"}):
        problems.append("docs/reference/api.md does not name %s of include/sonde.h" % name)
    for name in sorted(named - have):
        problems.append("docs/reference/api.md names %s, which include/sonde.h does not have" % name)


def static_checks():
    problems = []
    for rel in documents():
        check_links(rel, problems)
        previous = None
        for line, lang, marker, text in blocks(rel):
            where = "%s:%d" % (rel, line)
            kind, arg = marker if marker else (None, None)
            if kind == "include":
                path = os.path.join(ROOT, arg)
                if not os.path.isfile(path):
                    problems.append("%s: includes %s, which is not there" % (where, arg))
                else:
                    with open(path, encoding="utf-8") as f:
                        if text.strip("\n") not in f.read():
                            problems.append("%s: the block is not a part of %s" % (where, arg))
            elif lang == "sh":
                if kind != "verify" or not (RUN.match(arg) or SKIP.match(arg)):
                    problems.append("%s: a sh block without a verify marker (run, or skip with a reason)" % where)
            elif kind == "verify" and arg == "stdout":
                if not (previous and previous[0] == "sh" and previous[1] and RUN.match(previous[1])):
                    problems.append("%s: a stdout block that does not follow a run block" % where)
            elif kind == "verify":
                problems.append("%s: a verify marker on a block that is not sh" % where)
            previous = (lang, arg if kind == "verify" else None)
    check_api(problems)
    return problems


def run_blocks(only):
    problems, ran, skipped = [], 0, 0
    env = dict(os.environ, LC_ALL="C")
    for rel in documents():
        if only and rel not in only:
            continue
        last_output = None
        for line, lang, marker, text in blocks(rel):
            where = "%s:%d" % (rel, line)
            kind, arg = marker if marker else (None, None)
            if lang == "sh" and kind == "verify":
                m = RUN.match(arg)
                if not m:
                    skipped += 1
                    last_output = None
                    continue
                print("run  %s" % where, flush=True)
                res = subprocess.run(["bash", "-e", "-o", "pipefail", "-c", text], cwd=ROOT, env=env,
                                     stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True,
                                     errors="replace", timeout=3600)
                ran += 1
                last_output = res.stdout
                if res.returncode != 0:
                    problems.append("%s: exit status %d\n%s" % (where, res.returncode,
                                                               (res.stderr or res.stdout)[-1500:]))
                    continue
                if m.group(1) is not None:
                    want, rx = int(m.group(1)), re.compile(m.group(2))
                    got = sum(1 for x in res.stdout.split("\n") if rx.search(x))
                    if got != want:
                        problems.append("%s: %d line(s) match /%s/, the document says %d"
                                        % (where, got, m.group(2), want))
            elif kind == "verify" and arg == "stdout":
                if last_output is None:
                    problems.append("%s: no output to compare with" % where)
                elif last_output.strip("\n") != text.strip("\n"):
                    problems.append("%s: the output differs from the document:\n%s"
                                    % (where, last_output[-1500:]))
            elif lang == "sh":
                last_output = None
    print("%d block(s) run, %d skipped by their marker" % (ran, skipped))
    return problems


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--run", action="store_true", help="also run the commands the documents show")
    ap.add_argument("--only", action="append", default=[], metavar="FILE",
                    help="with --run: only this document (repeatable; README.md builds what the others use)")
    args = ap.parse_args()
    problems = static_checks()
    if not problems and args.run:
        problems = run_blocks(set(args.only))
    for p in problems:
        print("PROBLEM " + p)
    print("%d document(s), %d problem(s)" % (len(documents()), len(problems)))
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main())
