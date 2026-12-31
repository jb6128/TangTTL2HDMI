#!/usr/bin/env python3
"""pftool.py - convert the Tang TTL2HDMI profile area between binary (.bin) and text (.txt).

    pftool.py bin2txt profiles.bin profiles.txt
    pftool.py txt2bin profiles.txt profiles.bin

The .bin file is the 576 byte flash area at 0x700000 (layout: rtl/profile.v):

    openFPGALoader -b tangnano20k --external-flash --dump-flash -o 0x700000 --file-size 576 profiles.bin
    openFPGALoader -b tangnano20k --external-flash -o 0x700000 profiles.bin
"""
import os
import sys

SIZE = 576
CAP_HZ = 123750000                      # capture clock; stored period = 16 * CAP_HZ / H frequency
MODES = ("CGA/EGA", "EGA2", "MDA", "HERCULES")
MSEL = ("AUTO", "MDA", "CGA/EGA", "EGA2", "HERCULES")
ANCHOR = ("TOP", "BOTTOM")
SCALES = (2, 4, 5, 6)


class Error(Exception):
    pass


# ---------------------------------------------------------------- bin -> text
def freq_text(period):
    return "-" if period == 0 else "%.5f" % (16 * CAP_HZ / period / 1000)


def bin2txt(data):
    if len(data) != SIZE:
        raise Error("the .bin file must be %d bytes, this one is %d" % (SIZE, len(data)))
    if data[0:4] != b"TTLP":
        raise Error("no profile data (the file does not start with TTLP)")
    if data[4] != 1:
        raise Error("unknown format version %d" % data[4])

    slots, warnings = {}, []
    for n in range(1, 9):
        s = data[64 * n:64 * n + 64]
        words = [s[16 + 4 * m:20 + 4 * m] for m in range(4)]
        if not words[0][2] & 0x80:
            continue                                        # empty slot
        msel = (words[0][2] >> 4) & 7
        if msel > 4 or any((w[2] & 7) not in SCALES for w in words):
            warnings.append("slot %d holds invalid values (the firmware treats it as empty): left out" % n)
            continue
        name = s[0:16].split(b"\0")[0]
        name = "".join(chr(c) if 0x20 <= c <= 0x7E else " " for c in name).strip()
        slots[n] = (name, msel, words,
                    int.from_bytes(s[32:35], "little"), int.from_bytes(s[36:39], "little"))

    selected = data[5] if data[5] in slots else 0
    out = ["# Tang TTL2HDMI profiles.  X0, Y0 and N_OFFSET are hex, as shown on the OSD.",
           "# X0: 0040..043C in steps of 4.  Y0: 0000..01FE in steps of 2.  SCALE: 2, 4, 5 or 6.",
           "# N_OFFSET: 00..7F = 0..127, 80..FF = -128..-1.  A name line takes the whole rest of the line.",
           "# freq_*: horizontal frequency (kHz) at which that N_OFFSET was set, - = not set.",
           "",
           "selected = %d                    # profile loaded at power-up, 0 = DEFAULT" % selected]
    for n, (name, msel, words, p_cga, p_ega2) in slots.items():
        out += ["", "[%d]" % n,
                "name         = %s" % name,
                "mode_select  = %s" % MSEL[msel],
                "#              X0    Y0    ANCHOR  SCALE  N_OFFSET"]
        for mode, w in zip(MODES, words):
            out.append("%-12s = %04X  %04X  %-6s  %-5d  %02X" %
                       (mode, 64 + 4 * w[0], 2 * w[1], ANCHOR[(w[2] >> 3) & 1], w[2] & 7, w[3]))
        out += ["freq_cga_ega = %s" % freq_text(p_cga),
                "freq_ega2    = %s" % freq_text(p_ega2)]
    return "\n".join(out) + "\n", warnings


# ---------------------------------------------------------------- text -> bin
def strip_comment(line):
    for i, c in enumerate(line):
        if c == "#" and (i == 0 or line[i - 1] in " \t"):
            return line[:i].strip()
    return line.strip()


def number(text, base, what):
    try:
        return int(text, base)
    except ValueError:
        raise Error("%s: '%s' is not a %snumber" % (what, text, "hex " if base == 16 else ""))


def mode_word(value, mode):
    f = value.split()
    if len(f) != 5:
        raise Error("%s needs 5 values (X0 Y0 ANCHOR SCALE N_OFFSET), found %d" % (mode, len(f)))
    x0 = number(f[0], 16, "X0")
    y0 = number(f[1], 16, "Y0")
    anchor = f[2].upper()
    scale = number(f[3], 10, "SCALE")
    noff = number(f[4], 16, "N_OFFSET")
    if not 0x40 <= x0 <= 0x43C or x0 % 4:
        raise Error("X0 %s: must be 0040..043C in steps of 4" % f[0])
    if not 0 <= y0 <= 0x1FE or y0 % 2:
        raise Error("Y0 %s: must be 0000..01FE in steps of 2" % f[1])
    if anchor not in ANCHOR:
        raise Error("ANCHOR '%s': must be TOP or BOTTOM" % f[2])
    if scale not in SCALES:
        raise Error("SCALE %s: must be 2, 4, 5 or 6" % f[3])
    if not 0 <= noff <= 0xFF:
        raise Error("N_OFFSET %s: must be 00..FF" % f[4])
    return bytearray([(x0 - 64) // 4, y0 // 2, 0x80 | (ANCHOR.index(anchor) << 3) | scale, noff])


def period(value, what):
    if value == "-":
        return 0
    try:
        khz = float(value)
    except ValueError:
        raise Error("%s: '%s' is not a frequency in kHz (or -)" % (what, value))
    if not 10.0 <= khz <= 50.0:
        raise Error("%s %s: must be 10..50 kHz (or -)" % (what, value))
    return round(16 * CAP_HZ / (khz * 1000))


def txt2bin(text):
    keys = {m.lower(): m for m in MODES}
    for k in ("name", "mode_select", "freq_cga_ega", "freq_ega2"):
        keys[k] = k
    selected, slots, cur = None, {}, None
    for no, raw in enumerate(text.splitlines(), 1):
        try:
            line = raw.strip()
            if not line or line.startswith("#"):
                continue
            if line.startswith("["):
                line = strip_comment(line)
                if not line.endswith("]"):
                    raise Error("a section looks like [1]")
                cur = number(line[1:-1].strip(), 10, "slot")
                if not 1 <= cur <= 8:
                    raise Error("slot %d: only 1..8 exist" % cur)
                if cur in slots:
                    raise Error("slot %d appears twice" % cur)
                slots[cur] = {}
                continue
            if "=" not in line:
                raise Error("expected 'key = value'")
            key, value = line.split("=", 1)
            key = key.strip().lower()
            if key != "name":                               # a name may contain '#'
                value = strip_comment(value)
            value = value.strip()
            if cur is None:
                if key != "selected" or selected is not None:
                    raise Error("only one 'selected = n' line may stand before the first section")
                selected = number(value, 10, "selected")
                continue
            if key not in keys:
                raise Error("unknown key '%s'" % key)
            k = keys[key]
            if k in slots[cur]:
                raise Error("'%s' appears twice in slot %d" % (k, cur))
            if k in MODES:
                slots[cur][k] = mode_word(value, k)
            elif k == "name":
                if len(value) > 16:
                    raise Error("name '%s' is longer than 16 characters" % value)
                if any(not 0x20 <= ord(c) <= 0x7E for c in value):
                    raise Error("name '%s': only plain ASCII characters" % value)
                slots[cur][k] = value.encode("ascii")
            elif k == "mode_select":
                if value.upper() not in MSEL:
                    raise Error("mode_select must be one of " + ", ".join(MSEL))
                slots[cur][k] = MSEL.index(value.upper())
            else:
                slots[cur][k] = period(value, k)
        except Error as e:
            raise Error("line %d: %s" % (no, e))

    if selected is None:
        raise Error("the 'selected = n' line is missing")
    if selected != 0 and selected not in slots:
        raise Error("selected = %d, but there is no section [%d]" % (selected, selected))

    data = bytearray(SIZE)
    data[0:6] = b"TTLP" + bytes([1, selected])
    for n, s in slots.items():
        missing = [m for m in MODES if m not in s]
        if missing:
            raise Error("slot %d: missing line(s) %s" % (n, ", ".join(missing)))
        a = 64 * n
        name = s.get("name", b"")
        data[a:a + len(name)] = name
        for i, m in enumerate(MODES):
            data[a + 16 + 4 * i:a + 20 + 4 * i] = s[m]
        data[a + 18] |= s.get("mode_select", 0) << 4
        data[a + 32:a + 36] = s.get("freq_cga_ega", 0).to_bytes(4, "little")
        data[a + 36:a + 40] = s.get("freq_ega2", 0).to_bytes(4, "little")
    return bytes(data)


def main(argv):
    if len(argv) != 4 or argv[1] not in ("bin2txt", "txt2bin"):
        print(__doc__.strip())
        return 2
    cmd, src, dst = argv[1:]
    try:
        if os.path.exists(dst) and os.path.samefile(src, dst):
            raise Error("input and output are the same file")
        if cmd == "bin2txt":
            with open(src, "rb") as f:
                text, warnings = bin2txt(f.read())
            for w in warnings:
                print("warning: " + w, file=sys.stderr)
            with open(dst, "w", encoding="ascii") as f:
                f.write(text)
        else:
            with open(src, encoding="utf-8-sig") as f:
                data = txt2bin(f.read())
            with open(dst, "wb") as f:
                f.write(data)
    except (Error, OSError, UnicodeError) as e:
        print("error: %s" % e, file=sys.stderr)
        return 1
    print("wrote %s" % dst)
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
