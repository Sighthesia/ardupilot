#!/usr/bin/env python3
"""Check that the ESC bus protocol document is identical in both projects.

The protocol is one contract shared by two repositories:

    ArduPilot       /home/Sighthesia/.../Infineon/ardupilot/docs/ESC_BUS_PROTOCOL.md
    AI8051U AM32    /home/Sighthesia/.../STC32/AI8051U_AM32_ESC/docs/ESC_BUS_PROTOCOL.md

Two copies exist because neither project can reach into the other's checkout at
build time.  Two copies drift unless something checks them, so this script does
three things:

  1. the two documents must be byte-identical
  2. the two copies of gen_vectors.py must be byte-identical
  3. every frame quoted in the document must equal what gen_vectors.py emits

(3) is the part that catches a half-applied protocol change: edit the encoder
only, and the document stops matching even though both copies still agree.

Usage:
    python3 tools/escbus/check_sync.py
    python3 tools/escbus/check_sync.py --other /path/to/other/repo

Exit code 0 on success, 1 on any mismatch.
"""

from __future__ import annotations

import argparse
import hashlib
import os
import re
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "..", ".."))

DEFAULT_OTHER = "/home/Sighthesia/0_Files/Producing/Hardware/MCU/STC32/AI8051U_AM32_ESC"

DOC_NAME = "docs/ESC_BUS_PROTOCOL.md"
GEN_NAME = "tools/escbus/gen_vectors.py"

# `| label | `B5 EB ...` | len | time |`
FRAME_ROW = re.compile(r"\|\s*(.+?)\s*\|\s*`(B5(?: [0-9A-F]{2})+)`\s*\|\s*(\d+)\s*\|\s*([0-9.]+)\s*(?:us|µs)\s*\|")


def _norm(text: str) -> str:
    return text.replace("\u00b5", "u").replace(" us", "us").strip()


def sha256(path: str) -> str:
    with open(path, "rb") as handle:
        return hashlib.sha256(handle.read()).hexdigest()


def frames_from(text: str) -> dict[str, str]:
    """Map label -> "bytes | len | time" so a stale timing column also fails."""
    found = {}
    for line in text.splitlines():
        match = FRAME_ROW.match(line)
        if match:
            found[match.group(1)] = "%s | %s | %s" % (
                match.group(2), match.group(3), _norm(match.group(4)))
    return found


def generated_frames(gen_path: str) -> dict[str, str]:
    result = subprocess.run(
        [sys.executable, gen_path, "--markdown"],
        capture_output=True, text=True, check=True,
    )
    return frames_from(result.stdout)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--other", default=DEFAULT_OTHER,
                        help="path to the other repository (default: %(default)s)")
    args = parser.parse_args()

    failures = 0

    def report(ok: bool, label: str, detail: str = "") -> None:
        nonlocal failures
        print("%s  %s%s" % ("PASS" if ok else "FAIL", label,
                            ("  " + detail) if detail else ""))
        if not ok:
            failures += 1

    here_doc = os.path.join(REPO, DOC_NAME)
    here_gen = os.path.join(REPO, GEN_NAME)
    other_doc = os.path.join(args.other, DOC_NAME)
    other_gen = os.path.join(args.other, GEN_NAME)

    report(os.path.isfile(here_doc), "protocol document exists here", here_doc)
    if not os.path.isfile(here_doc):
        return 1

    # (1) the two documents
    if os.path.isfile(other_doc):
        same = sha256(here_doc) == sha256(other_doc)
        report(same, "protocol document identical in both repos",
               "" if same else "sha256 differs: %s vs %s"
               % (sha256(here_doc)[:12], sha256(other_doc)[:12]))
    else:
        report(False, "other repo document present", other_doc)

    # (2) the two generators
    if os.path.isfile(other_gen) and os.path.isfile(here_gen):
        same = sha256(here_gen) == sha256(other_gen)
        report(same, "vector generator identical in both repos")
    else:
        report(False, "other repo generator present", other_gen)

    # (3) document vs generator
    with open(here_doc, encoding="utf-8") as handle:
        doc_frames = frames_from(handle.read())
    gen_frames = generated_frames(here_gen)

    report(len(doc_frames) > 0, "document quotes frame vectors",
           "%d frame(s)" % len(doc_frames))
    report(doc_frames == gen_frames, "document matches generator output",
           "" if doc_frames == gen_frames
           else "%d doc / %d gen, first diff: %s"
           % (len(doc_frames), len(gen_frames),
              next((k for k in set(doc_frames) | set(gen_frames)
                    if doc_frames.get(k) != gen_frames.get(k)), "?")))

    print()
    if failures:
        print("%d check(s) failed" % failures)
        return 1
    print("all checks passed")
    return 0


if __name__ == "__main__":
    sys.exit(main())
