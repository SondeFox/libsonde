#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
# Copyright (c) 2026 Clive Blackledge
#
# Provenance: first-party test.
#
# What sonde_replay makes of its input, checked on the kept recordings:
#
#   - raw samples give the same records whether they come from a file, from a
#     pipe (`cat file | sonde_replay --input /dev/stdin`), from a redirect or
#     from a FIFO. The tool reads twelve bytes ahead to see whether the input
#     is a WAV, and what it read ahead must not be lost to a pipe;
#   - the same holds when the pipe delivers the bytes in pieces of 1, 7, 512,
#     4096 or 65536 bytes, none of which is a whole number of the tool's
#     read buffers and two of which split every sample;
#   - an option value that is not a plain decimal number, or outside its
#     range, is refused with exit status 2, and so is a WAV given without
#     --fm-audio, however it arrives;
#   - a WAV decodes with --fm-audio, the same from a file, a pipe, a redirect
#     and a FIFO (also a FIFO whose name ends in .wav): the tool reads it from
#     the one stream it has open;
#   - exit status 1 for an input that cannot be used: a file that does not
#     exist, a WAV whose own rate is out of range, a .wav that is not a WAV,
#     a WAV without samples.
#
# The record counts expected here hold for the tool's default push block of
# 16384 samples (and for the block sizes a case names): for IQ input the
# library's result depends on how the stream is cut into blocks (sonde.h,
# sonde_push_iq). The comparisons between sources use one block size each.
#
#   test_replay_inputs.py <sonde_replay binary> <libsonde testdata directory>
#
# Standard library only. POSIX (FIFOs, /dev/stdin).

import array
import errno
import os
import struct
import subprocess
import sys
import tempfile
import threading
import time

FAILURES = []
# The longest a single run of the tool may take. A run that takes longer is
# killed and counts as a failure (exit status None).
RUN_LIMIT = 60


def check(condition, what):
    if not condition:
        FAILURES.append(what)
        print("  FAIL " + what, file=sys.stderr)


def run(replay, args, stdin_bytes=None, stdin_file=None):
    """Run the tool; returns (exit status, stdout, stderr)."""
    stdin = subprocess.DEVNULL
    if stdin_bytes is not None:
        stdin = subprocess.PIPE
    elif stdin_file is not None:
        stdin = stdin_file
    p = subprocess.Popen([replay] + args, stdin=stdin, stdout=subprocess.PIPE,
                         stderr=subprocess.PIPE)
    return finish(p, stdin_bytes)


def finish(p, stdin_bytes=None):
    """Wait for the tool within RUN_LIMIT; a tool that hangs is killed, and
    its exit status is then None."""
    try:
        out, err = p.communicate(stdin_bytes, timeout=RUN_LIMIT)
    except subprocess.TimeoutExpired:
        p.kill()
        out, err = p.communicate()
        return None, out, err
    return p.returncode, out, err


def run_fifo(replay, args_before, fifo, data, args_after):
    """Run the tool on a FIFO that a second thread writes `data` into."""
    p = subprocess.Popen([replay] + args_before + [fifo] + args_after,
                         stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
                         stderr=subprocess.PIPE)

    def feed():
        # Opening a FIFO for writing waits for a reader. A tool that exits
        # without opening its input would leave this thread waiting for ever
        # (and the test with it), so the open is tried without waiting until
        # the reader is there or the tool is gone.
        fd = None
        while fd is None:
            try:
                fd = os.open(fifo, os.O_WRONLY | os.O_NONBLOCK)
            except OSError as exc:
                if exc.errno != errno.ENXIO or p.poll() is not None:
                    return
                time.sleep(0.005)
        try:
            os.set_blocking(fd, True)
            view = memoryview(data)
            while view:
                view = view[os.write(fd, view):]
        except OSError:      # the reader went away
            pass
        finally:
            os.close(fd)

    t = threading.Thread(target=feed, daemon=True)
    t.start()
    rc, out, err = finish(p)
    t.join(timeout=10)
    return rc, out, err


def run_chunked(replay, args, data, chunk):
    """Run the tool on a pipe that receives `data` in writes of `chunk` bytes,
    each one a separate write on the pipe (the reader may still see several
    of them at once: that is the kernel's choice)."""
    r, w = os.pipe()
    p = subprocess.Popen([replay] + args, stdin=r, stdout=subprocess.PIPE,
                         stderr=subprocess.PIPE)
    os.close(r)

    def feed():
        try:
            view = memoryview(data)
            for at in range(0, len(view), chunk):
                piece = view[at:at + chunk]
                while piece:
                    piece = piece[os.write(w, piece):]
        except BrokenPipeError:
            pass
        finally:
            os.close(w)

    # A daemon: if the tool stops reading, the feeder stays in its write and
    # must not keep the interpreter alive after the test has reported.
    t = threading.Thread(target=feed, daemon=True)
    t.start()
    rc, out, err = finish(p)
    t.join(timeout=10)
    return rc, out, err


def same_from_every_source(replay, tmp, name, data, options, samples, frames, chunks=()):
    """One input by path, through a pipe, a redirect and a FIFO: every sample
    of it is pushed, and the dump is the same from each."""
    path = os.path.join(tmp, name)
    with open(path, "wb") as f:
        f.write(data)
    rc, by_path, err = run(replay, ["--input", path] + options)
    check(rc == 0, "%s by path: exit status %s (%s)" % (name, rc, err.decode(errors="replace").strip()))
    last = by_path.decode(errors="replace").strip().split("\n")[-1]
    check(last == "END pushed=%d frames=%d" % (samples, frames),
          "%s by path: '%s', expected %d samples and %d records" % (name, last, samples, frames))

    rc, out, _ = run(replay, ["--input", "/dev/stdin"] + options, stdin_bytes=data)
    check(rc == 0 and out == by_path, "%s through a pipe differs from the file" % name)

    with open(path, "rb") as f:
        rc, out, _ = run(replay, ["--input", "/dev/stdin"] + options, stdin_file=f)
    check(rc == 0 and out == by_path, "%s through a redirect differs from the file" % name)

    fifo = os.path.join(tmp, name + ".fifo")
    os.mkfifo(fifo)
    rc, out, _ = run_fifo(replay, ["--input"], fifo, data, options)
    check(rc == 0 and out == by_path, "%s through a FIFO differs from the file" % name)
    os.remove(fifo)

    for chunk in chunks:
        rc, out, _ = run_chunked(replay, ["--input", "/dev/stdin"] + options, data, chunk)
        check(rc == 0 and out == by_path,
              "%s through a pipe in pieces of %d bytes differs from the file" % (name, chunk))


def wav_pcm16(samples, rate):
    """A plain 16-bit mono WAV of an array('h')."""
    body = samples.tobytes()
    return (b"RIFF" + struct.pack("<I", 36 + len(body)) + b"WAVE" +
            b"fmt " + struct.pack("<IHHIIHH", 16, 1, 1, rate, rate * 2, 2, 16) +
            b"data" + struct.pack("<I", len(body)) + body)


def refused(replay, args, status, what, mentions=None):
    rc, out, err = run(replay, args)
    text = err.decode(errors="replace")
    check(rc == status, "%s: exit status %d, expected %d (%s)" % (what, rc, status, text.strip()))
    check(b"frames=" not in out and b"done:" not in out, "%s: the replay ran" % what)
    if mentions is not None:
        check(mentions in text, "%s: the message does not name %s" % (what, mentions))


def main():
    if len(sys.argv) != 3:
        print(__doc__ or "usage: test_replay_inputs.py <sonde_replay> <testdata dir>", file=sys.stderr)
        return 2
    replay, testdata = sys.argv[1], sys.argv[2]
    if sys.byteorder != "little":
        print("skipped: the recordings are little-endian and so is the tool's raw input")
        return 0

    def recording(name):
        with open(os.path.join(testdata, name), "rb") as f:
            raw = f.read()
        samples = array.array("h")
        samples.frombytes(raw)
        return raw, samples

    with tempfile.TemporaryDirectory() as tmp:
        dump = ["--dump-frames"]
        fm = ["--fm-audio", "--sample-rate", "96000"]
        for name in ("rs41_real_fm96k_i16.bin", "dfm_real_fm96k_i16.bin"):
            raw, samples = recording(name)
            stem = name[:-len("_i16.bin")]
            # As recorded: int16 at 10000 counts per radian.
            same_from_every_source(replay, tmp, stem + ".i16", raw, fm + ["--int16"] + dump,
                                   len(samples), 2, chunks=(1, 7, 512, 4096, 65536))
            # The same audio as raw float32.
            floats = array.array("f", (v / 10000.0 for v in samples))
            same_from_every_source(replay, tmp, stem + ".f32", floats.tobytes(), fm + dump,
                                   len(samples), 2)

        raw, samples = recording("dfm_real_iq250k_i16.bin")
        iq = ["--int16", "--sample-rate", "250000", "--center", "405800000",
              "--freq", "405801190"] + dump
        same_from_every_source(replay, tmp, "dfm_iq.cs16", raw, iq, len(samples) // 2, 9)

        # A push smaller than what was read ahead: the bytes still come back
        # in order (4000 samples of audio hold no frame).
        raw, samples = recording("rs41_real_fm96k_i16.bin")
        head = array.array("f", (v / 10000.0 for v in samples[:4000]))
        same_from_every_source(replay, tmp, "short.f32", head.tobytes(),
                               fm + ["--push", "1"] + dump, 4000, 0)

        # A WAV: decoded with --fm-audio (its rate is the file's) the same
        # from every kind of source, refused without, and unreadable when its
        # own rate is out of range.
        wav_bytes = wav_pcm16(samples, 96000)
        same_from_every_source(replay, tmp, "sources.wav", wav_bytes, ["--fm-audio"] + dump,
                               len(samples), 2, chunks=(1, 4096))
        good = os.path.join(tmp, "audio.wav")
        with open(good, "wb") as f:
            f.write(wav_bytes)
        # A FIFO whose name ends in .wav (the tool once opened such an input
        # a second time by name and waited for a writer that never came).
        named = os.path.join(tmp, "fifo.wav")
        os.mkfifo(named)
        rc, out, err = run_fifo(replay, ["--input"], named, wav_bytes, ["--fm-audio"] + dump)
        check(rc == 0 and out.strip().endswith(b" frames=2"),
              "a WAV through a FIFO named .wav: exit status %s" % rc)
        os.remove(named)
        # The tool is gone before it opens the FIFO: the test must not wait.
        os.mkfifo(named)
        started = time.time()
        rc, out, err = run_fifo(replay, ["--sample-rate", "abc", "--input"], named, wav_bytes, [])
        # Under 5 s: a feeder that waited in a blocking open would come back
        # only after the 10 s its join is given.
        check(rc == 2 and time.time() - started < 5, "a refused command line with a FIFO: exit status %s" % rc)
        os.remove(named)
        for what, args, data in (
                ("through a pipe", ["--input", "/dev/stdin"], wav_bytes),
                ("through a pipe as int16", ["--input", "/dev/stdin", "--int16"], wav_bytes)):
            rc, out, err = run(replay, args + dump, stdin_bytes=data)
            check(rc == 2 and b"--fm-audio" in err and b"frames=" not in out,
                  "a WAV %s without --fm-audio: exit status %s" % (what, rc))
        with open(good, "rb") as f:
            rc, out, err = run(replay, ["--input", "/dev/stdin"] + dump, stdin_file=f)
        check(rc == 2 and b"--fm-audio" in err, "a redirected WAV without --fm-audio: exit status %s" % rc)
        os.mkfifo(named)
        rc, out, err = run_fifo(replay, ["--input"], named, wav_bytes, dump)
        check(rc == 2 and b"--fm-audio" in err, "a WAV from a FIFO without --fm-audio: exit status %s" % rc)
        os.remove(named)
        # The other containers of the family are not replayed as raw
        # samples either, with or without --fm-audio, under any name.
        for magic in (b"RF64", b"BW64", b"RIFX"):
            other = os.path.join(tmp, "other.bin")
            with open(other, "wb") as f:
                f.write(magic + wav_bytes[4:])
            for extra in ([], ["--fm-audio"]):
                rc, out, err = run(replay, ["--input", other] + extra + dump)
                check(rc == 2 and magic in err and b"frames=" not in out,
                      "%s file%s: exit status %s" % (magic.decode(), " with --fm-audio" if extra else "", rc))
        rc, out, err = run(replay, ["--cu8", good] + dump)
        check(rc == 2 and b"--cu8" in err and b"add --fm-audio" not in err,
              "a WAV with --cu8: exit status %s, '%s'" % (rc, err.decode(errors="replace").strip()))
        rc, out, err = run(replay, ["--input", good, "--fm-audio"] + dump)
        check(rc == 0 and out.strip().endswith(b" frames=2"),
              "a WAV with --fm-audio: exit status %d, '%s'" % (rc, out.decode(errors="replace").strip()[-40:]))
        unnamed = os.path.join(tmp, "audio.bin")   # recognised by its first bytes
        with open(unnamed, "wb") as f:
            f.write(wav_pcm16(samples, 96000))
        rc, again, err = run(replay, ["--input", unnamed, "--fm-audio"] + dump)
        check(rc == 0 and again == out, "a WAV under another name decodes differently")
        refused(replay, ["--input", good] + dump, 2, "a WAV without --fm-audio", "--fm-audio")
        refused(replay, ["--input", unnamed, "--int16"] + dump, 2,
                "a WAV under another name without --fm-audio", "--fm-audio")
        slow = os.path.join(tmp, "slow.wav")
        with open(slow, "wb") as f:
            f.write(wav_pcm16(samples[:2000], 500))
        refused(replay, ["--input", slow, "--fm-audio"] + dump, 1, "a WAV at 500 Hz")
        # The other inputs that cannot be used (exit status 1).
        refused(replay, ["--input", os.path.join(tmp, "no-such-file.cf32")] + dump, 1,
                "a file that does not exist")
        notwav = os.path.join(tmp, "notwav.wav")
        with open(notwav, "wb") as f:
            f.write(b"\0" * 4096)
        refused(replay, ["--input", notwav, "--fm-audio"] + dump, 1, "a .wav that is not a WAV")
        empty = os.path.join(tmp, "empty.wav")
        with open(empty, "wb") as f:
            f.write(wav_pcm16(samples[:0], 96000))
        refused(replay, ["--input", empty, "--fm-audio"] + dump, 1, "a WAV without samples")

        # Option values. The file is a good one, so only the option can be
        # what is refused.
        ok = os.path.join(tmp, "dfm_iq.cs16")
        base = ["--input", ok, "--int16", "--center", "405800000"] + dump
        for option, values in (
                ("--sample-rate", ["abc", "", "999", "100000001", "nan", "inf", "0", "250000x",
                                   " 250000", "\t250000", "250000 ", "0x3D090", "1e999"]),
                ("--rate", ["abc", "999"]),
                ("--center", ["abc", "-1", "1e13", "nan"]),
                ("--freq", ["abc", "405.8MHz", "-1"]),
                ("--bandwidth", ["abc", "nan", "-5", "25000Hz"]),
                ("--demod-rate", ["abc", "48000x", "5", "1000001"]),
                ("--audio-scale", ["abc", "0", "inf", "infinity", "1e999", " 1", "1e-40", "1e31"]),
                ("--push", ["abc", "12x", "0", "-1", "67108865", "99999999999999999999",
                            " 12", "0x10", "+"])):
            for value in values:
                args = base + ([] if option in ("--sample-rate", "--rate") else ["--sample-rate", "250000"])
                # The message names the option as it was typed when the text
                # is not a number, and --sample-rate when the alias carried a
                # number outside the range.
                named_as = "--sample-rate" if (option, value) == ("--rate", "999") else option
                refused(replay, args + [option, value], 2, "%s '%s'" % (option, value), named_as)
        # And the same command line with good values replays.
        rc, out, _ = run(replay, base + ["--sample-rate", "250000", "--freq", "405801190",
                                         "--bandwidth", "25000", "--demod-rate", "48000",
                                         "--push", "4096"])
        check(rc == 0 and b" frames=" in out, "good option values: exit status %d" % rc)

    if FAILURES:
        print("%d check(s) failed" % len(FAILURES), file=sys.stderr)
        return 1
    print("replay inputs: all checks passed")
    return 0


if __name__ == "__main__":
    sys.exit(main())
