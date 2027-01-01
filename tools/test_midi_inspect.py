#!/usr/bin/env python3
"""Exercise the framing-only CLI with invalid-event, inert SMF/RMID fixtures."""
import json
from pathlib import Path
import struct
import subprocess
import sys
import tempfile


def smf_chunk(kind, payload):
    return kind + struct.pack(">I", len(payload)) + payload


def riff_chunk(kind, payload):
    return kind + struct.pack("<I", len(payload)) + payload + bytes(len(payload) & 1)


def run(executable, *args):
    return subprocess.run([executable, "--inspect-midi", *map(str, args)],
                          capture_output=True, text=True, timeout=10)


def main():
    executable = str(Path(sys.argv[1]).resolve())
    accepted = rejected = 0
    with tempfile.TemporaryDirectory() as root:
        path = Path(root) / "opaque example.mid"
        for fmt, tracks in ((0, [b"\x80"]), (1, [b"\x80", b"\xff\xff"])):
            for division, tpq, tpf, fps in ((480, 480, 0, 0),
                                            (0xe364, 0, 100, 30000/1001)):
                opaque = smf_chunk(b"JUNK", b"\xaa\xbb\xcc")
                midi = smf_chunk(b"MThd", struct.pack(">3H", fmt, len(tracks), division)
                                 + b"\xff\xff") + opaque
                midi += b"".join(smf_chunk(b"MTrk", track) for track in tracks)
                junk = riff_chunk(b"JUNK", b"\xfa\xfb\xfc")
                body = b"RMID" + junk + riff_chunk(b"data", midi) + junk
                wrapper = b"RIFF" + struct.pack("<I", len(body)) + body
                for wrapped, data in ((False, midi), (True, wrapper)):
                    path.write_bytes(data)
                    result = run(executable, path)
                    assert result.returncode == 0 and not result.stderr, result
                    report = json.loads(result.stdout)
                    expected = dict(schema=1, container="RMID" if wrapped else "SMF",
                                    format=fmt, track_count=len(tracks), division=division,
                                    header_payload_bytes=8, smf_offset=20+len(junk) if wrapped else 0,
                                    smf_bytes=len(midi), track_payload_bytes=sum(map(len, tracks)),
                                    opaque_smf_chunks=1, opaque_riff_chunks=2 if wrapped else 0,
                                    ticks_per_quarter=tpq, ticks_per_frame=tpf,
                                    smpte_frames_per_second=fps, events_validated=False)
                    assert report == expected, (report, expected)
                    assert path.read_bytes() == data
                    accepted += 1
                    for truncated in (b"", data[:7], data[:-1], data+b"\0"):
                        path.write_bytes(truncated)
                        result = run(executable, path)
                        assert result.returncode == 2 and not result.stdout and result.stderr, result
                        assert path.read_bytes() == truncated
                        rejected += 1
        for args in ((), (path, "extra"), (Path(root)/"missing",), (root,)):
            result = run(executable, *args)
            assert result.returncode == 2 and not result.stdout and result.stderr, result
            rejected += 1
        assert list(Path(root).iterdir()) == [path], "inspection created another file"
    print(f"MIDI inspection CLI: {accepted} accepted, {rejected} rejected; no event decoding or output file")


if __name__ == "__main__":
    main()
