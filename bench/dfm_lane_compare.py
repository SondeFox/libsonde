#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
# Copyright (c) 2026 Clive Blackledge
"""Compare `dfm_lane_bench fixtures [push]` outputs of two numeric profiles.

Frames are matched by stream position (the `slot=` field, push-end position in
DFM frame slots), not by bytes: the two profiles slice different received bits
for the same air frame. For each matched pair the FEC-corrected frame content
(Hamming(8,4) over CONF/DAT1/DAT2, the decoder's own geometry) is compared;
where it differs, one side carries a single-codeword miscorrection, which is
reported so it can be adjudicated against the flight's physics.

usage: dfm_lane_compare.py REF.txt EMB.txt [--tol SLOTS] [-v]
exit 0 iff every fixture keeps >= 99.5 % of the reference frames and no
serial appears in EMB that never appears in REF.
"""
import collections
import re
import sys


def ham(code):
    d = list(code[:4])
    p = code[4:]
    s0 = (d[1] ^ d[2] ^ d[3]) ^ p[0]
    s1 = (d[0] ^ d[2] ^ d[3]) ^ p[1]
    s2 = (d[0] ^ d[1] ^ d[3]) ^ p[2]
    s3 = (d[0] ^ d[1] ^ d[2]) ^ p[3]
    w = s0 + s1 + s2 + s3
    if w == 3:
        if not s0:
            d[0] ^= 1
        elif not s1:
            d[1] ^= 1
        elif not s2:
            d[2] ^= 1
        else:
            d[3] ^= 1
    elif w not in (0, 1):
        return None
    return (d[0] << 3) | (d[1] << 2) | (d[2] << 1) | d[3]


def corrected(hexs):
    bits = []
    for ch in hexs:
        v = int(ch, 16)
        bits += [(v >> 3) & 1, (v >> 2) & 1, (v >> 1) & 1, v & 1]
    out = []
    for start, width in ((16, 7), (72, 13), (176, 13)):
        for c in range(width):
            out.append(ham([bits[start + b * width + c] for b in range(8)]))
    return ''.join('%X' % v if v is not None else '?' for v in out)


REC = re.compile(r'(\w+) #(\d+) slot=([\d.]+) (.*) hex=(\w+)')


def load(path):
    d = collections.defaultdict(list)
    for line in open(path):
        m = REC.match(line)
        if m:
            ser = re.search(r'ser=(\S*)', m.group(4)).group(1)
            d[m.group(1)].append({
                'slot': float(m.group(3)),
                'fields': m.group(4),
                'serial': ser,
                'content': corrected(m.group(5)),
            })
    return d


def main(argv):
    tol = 0.6
    verbose = '-v' in argv
    if '--tol' in argv:
        tol = float(argv[argv.index('--tol') + 1])
    ref = load(argv[1])
    emb = load(argv[2])
    ok = True
    for tag in sorted(set(ref) | set(emb)):
        r = ref[tag]
        e = emb[tag]
        used = set()
        kept = 0
        differ = []
        fields_differ = []
        for i, fr in enumerate(r):
            best = None
            for j, fe in enumerate(e):
                if j in used:
                    continue
                dist = abs(fe['slot'] - fr['slot'])
                if dist <= tol and (best is None or dist < best[0]):
                    best = (dist, j)
            if best is None:
                if verbose:
                    print('  %s MISSING ref #%d slot=%.2f %s' % (tag, i, fr['slot'], fr['fields'][:90]))
                continue
            used.add(best[1])
            kept += 1
            fe = e[best[1]]
            if fe['fields'] != fr['fields']:
                fields_differ.append((i, fr, fe))
            if fe['content'] != fr['content']:
                nd = sum(1 for a, b in zip(fe['content'], fr['content']) if a != b)
                differ.append((i, fr, fe, nd))
        ref_serials = set(f['serial'] for f in r if f['serial'])
        emb_serials = set(f['serial'] for f in e if f['serial'])
        false_serials = emb_serials - ref_serials
        pct = 100.0 * kept / max(1, len(r))
        print('%-7s ref=%d emb=%d kept=%d (%.1f%%) extra=%d frame_content_differs=%d '
              'published_fields_differ=%d serials ref=%s emb=%s false=%s' % (
                  tag, len(r), len(e), kept, pct, len(e) - kept, len(differ),
                  len(fields_differ), sorted(ref_serials), sorted(emb_serials),
                  sorted(false_serials)))
        for i, fr, fe, nd in differ:
            print('    ref #%d slot=%.2f: %d nibble(s) differ\n      ref %s\n      emb %s' % (
                i, fr['slot'], nd, fr['content'], fe['content']))
        if verbose:
            for i, fr, fe in fields_differ:
                print('    fields ref #%d slot=%.2f\n      ref %s\n      emb %s' % (
                    i, fr['slot'], fr['fields'], fe['fields']))
        if pct < 99.5 or false_serials:
            ok = False
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main(sys.argv))
