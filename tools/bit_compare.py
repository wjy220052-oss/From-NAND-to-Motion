#!/usr/bin/env python3
"""Decode the configuration packets of 7-series .bit files and compare them.   python tools/bit_compare.py a.bit b.bit ...
Shows header (design, part), IDCODE, start-up options (COR0/COR1/CTL0/TIMER...), frame-data length, CRC words, and checks that the
packet stream is complete (START ... DESYNC). Read-only, no hardware."""
import hashlib
import struct
import sys
REG = {0: "CRC", 1: "FAR", 2: "FDRI", 4: "CMD", 5: "CTL0", 6: "MASK", 7: "STAT", 9: "COR0", 10: "MFWR", 12: "IDCODE", 13: "AXSS", 14: "COR1",
       16: "WBSTAR", 17: "TIMER", 22: "BOOTSTS", 24: "CTL1", 31: "BSPI"}
CMD = {0: "NULL", 1: "WCFG", 3: "LFRM/DGHIGH", 5: "START", 7: "RCRC", 8: "AGHIGH", 9: "SWITCH", 10: "GRESTORE", 13: "DESYNC", 2: "MFW"}


FRAMES = {}


def parse(path):
    d = open(path, "rb").read()
    p, h = 2 + struct.unpack(">H", d[:2])[0] + 2, {}
    while True:
        k = chr(d[p])
        if k == "e":
            n = struct.unpack(">I", d[p + 1:p + 5])[0]
            body = d[p + 5:]
            break
        n = struct.unpack(">H", d[p + 1:p + 3])[0]
        h[{"a": "design", "b": "part", "c": "date", "d": "time"}[k]] = d[p + 3:p + 3 + n].rstrip(b"\0").decode()
        p += 3 + n
    r = {"part": h["part"], "design": h["design"].split(";")[0], "built": h["date"] + " " + h["time"], "file_bytes": len(d),
         "length_field_ok": n == len(body), "payload_sha256": hashlib.sha256(body).hexdigest()[:16]}
    s = body.find(bytes.fromhex("AA995566"))
    w = struct.unpack(f">{(len(body) - s) // 4}I", body[s:s + (len(body) - s) // 4 * 4])
    i, last, cmds, fdri = 1, None, [], 0
    while i < len(w):
        x = w[i]
        i += 1
        t, op = x >> 29, x >> 27 & 3
        if t == 1:
            last, n = x >> 13 & 0x3FFF, x & 0x7FF
        elif t == 2:
            n = x & 0x7FFFFFF
        else:
            continue
        v = w[i:i + n]
        i += n
        if op != 2 or not n:
            continue
        name = REG.get(last, str(last))
        if name == "FDRI":
            fdri += n
            FRAMES[path] = v
        elif name == "CMD":
            cmds.append(CMD.get(v[0], str(v[0])))
        elif name not in ("CRC", "FAR", "MFWR"):
            r.setdefault(name, []).append("%08X" % v[0])
        elif name == "CRC":
            r["crc_writes"] = r.get("crc_writes", 0) + 1
    for k in list(r):
        if isinstance(r[k], list):
            r[k] = " ".join(r[k])
    r["frame_words"], r["commands"] = fdri, " ".join(c for c in cmds if c not in ("NULL", "MFW"))
    r["complete"] = "START" in cmds and cmds[-1] == "DESYNC"
    return r


def frame_diff(a, b):
    """Differing configuration frames (101 words each). In the XC7A35T full bitstream the frames of block type 0 (logic, routing,
    I/O, clocking) come first and block type 1 (block-RAM contents) last; RAM_FIRST is where the contents start."""
    x, y = FRAMES[a], FRAMES[b]
    d = [i for i in range(len(x) // 101) if any(x[i * 101 + w] != y[i * 101 + w] for w in range(101))]
    return d, len(x) // 101


if __name__ == "__main__":
    rs = [parse(p) for p in sys.argv[1:]]
    for k in dict.fromkeys(k for r in rs for k in r):
        vals = [str(r.get(k)) for r in rs]
        print(f"{'  ' if len(set(vals)) == 1 else '* '}{k:16s} " + " | ".join(vals if len(set(vals)) > 1 else vals[:1]))
    for q in sys.argv[2:]:
        d, n = frame_diff(sys.argv[1], q)
        print(f"frames differing {sys.argv[1].split('/')[-2]} vs {q.split('/')[-2]}: {len(d)} of {n}" + (f", first {d[0]}, last {d[-1]}" if d else ""))
