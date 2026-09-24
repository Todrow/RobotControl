#!/usr/bin/env python3
"""Read the robot's black-box log, keeping only records whose CRC checks out.

    python3 read_blackbox.py /mnt/blackbox            # every segment, in order
    python3 read_blackbox.py /mnt/blackbox/000042.log # one segment
    python3 read_blackbox.py --report /mnt/blackbox   # damage summary only

A record is one line: "<body> *<crc32 hex>". After a power cut the last line
of a segment is typically cut short or never written; such a line fails its
CRC and is dropped, everything before it is kept. Gaps in the sequence number
(the first field) show where records were lost. Damage goes to stderr, the
valid records to stdout, so `> clean.log` gives a clean copy.
"""
import argparse
import re
import sys
import zlib
from pathlib import Path

SEGMENT = re.compile(r"^\d{6}\.log$")


def segments(paths):
    for path in map(Path, paths):
        if path.is_dir():
            yield from sorted(p for p in path.iterdir() if SEGMENT.match(p.name))
        else:
            yield path


def verify(line: bytes):
    """Returns the record body, or None when the line is damaged."""
    if len(line) < 10 or line[-10:-8] != b" *":
        return None
    try:
        stored = int(line[-8:], 16)
    except ValueError:
        return None
    body = line[:-10]
    return body if zlib.crc32(body) == stored else None


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("paths", nargs="+", help="log directory or segment files")
    parser.add_argument("--report", action="store_true", help="print only the damage summary")
    args = parser.parse_args()

    out = sys.stdout.buffer
    total = bad = gaps = 0
    last_seq = None
    for path in segments(args.paths):
        data = path.read_bytes()
        lines = data.split(b"\n")
        # Text after the last '\n' is a record the power cut interrupted.
        tail = lines.pop()
        if tail:
            lines.append(tail)
        for number, line in enumerate(lines, 1):
            total += 1
            body = verify(line)
            if body is None:
                bad += 1
                where = "unterminated tail" if tail and number == len(lines) else "bad CRC"
                print(f"{path.name}:{number}: {where}, dropped ({len(line)} bytes)", file=sys.stderr)
                continue
            seq_text = body.split(b" ", 1)[0]
            seq = int(seq_text) if seq_text.isdigit() else None
            # The sequence restarts at 0 on each robot start; only a jump
            # forward means records went missing.
            if seq is not None and last_seq is not None and seq > last_seq + 1:
                gaps += 1
                print(f"{path.name}:{number}: {seq - last_seq - 1} record(s) missing before seq {seq}",
                      file=sys.stderr)
            last_seq = seq
            if not args.report:
                out.write(body + b"\n")
    print(f"{total} records, {bad} dropped, {gaps} gap(s)", file=sys.stderr)
    return 1 if bad or gaps else 0


if __name__ == "__main__":
    sys.exit(main())
