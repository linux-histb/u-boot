#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0+
"""Build unsigned GK6323 MV033V02 p1 images and compile v120 register tables."""

import argparse
import hashlib
import struct
from pathlib import Path

AUX_SHA256 = "d8b11de96c162925ccb4549d4c30830d3c82d79380de6d1399c53b1a1ca0e454"
REG_2RANK = "gk6323v100c-mv033v02-lpddr4-2g.reg.txt"
REG_1RANK = "gk6323v100c-mv033v02-lpddr4-2g-1rank.reg.txt"
SLOT_LEN = 0x2000
PRIMARY_OFF = 0x4b0
PRIMARY_LEN = 0x3000 - PRIMARY_OFF
TRAILER_OFF = 0x2fc0 - PRIMARY_OFF
MULTI_MAGIC = 0x83855248
MULTI_SLOTS = 30
P1_LEN = 1 << 20
ENTRY = 0xc10000


def require(condition, message):
    if not condition:
        raise ValueError(message)


def integer(value):
    """Canonical, unsigned, big-endian operand. Zero uses no bytes."""
    require(0 <= value < 1 << 32, "operand outside u32")
    return value.to_bytes((value.bit_length() + 7) // 8, "big")


def encode_op(fields):
    op, addr, low, width, value, delay = fields
    addr, low, width, value, delay = (int(x, 0) for x in fields[1:])
    require(op in ("write", "poll"), "unknown operation")
    require(0 <= addr < 1 << 32 and not addr & 3, "unaligned address")
    require(0 <= low < 32 and 1 <= width <= 32 - low, "bad bit field")
    require(0 <= value < 1 << width, "value exceeds field")
    value, delay = integer(value), integer(delay)
    hdr = bytes([(addr & 255) | (op == "poll"),
                 len(value) << 5 | low, len(delay) << 5 | (width - 1)])
    return addr & ~255, hdr + value + delay


def encode_section(flags, records):
    body = bytearray()
    last = None
    length = 0
    for page, record in records:
        if last != page or body[length] + len(record) > 255:
            body.extend(struct.pack(">IB", page, 0))
            length = len(body) - 1
            last = page
        body[length] += len(record)
        body.extend(record)
    require(0 < flags <= 0xffff and len(body) <= 0xffff, "bad section")
    return struct.pack(">HH", flags, len(body)) + body + bytes(-len(body) % 4)


def compile_slot(source):
    """Compile readable register text into an 8 KiB v120 slot."""
    if isinstance(source, Path):
        source = source.read_text(encoding="ascii")
    meta = {}
    data = bytearray()
    flags = None
    records = []
    for lineno, line in enumerate(source.splitlines(), 1):
        clean = line.partition("#")[0].strip()
        if not clean:
            continue
        fields = clean.split()
        try:
            if fields[0] in ("version", "date", "name"):
                require(flags is None and fields[0] not in meta,
                        f"unexpected {fields[0]} directive")
                val = clean[len(fields[0]):].strip()
                require(bool(val), f"empty {fields[0]}")
                meta[fields[0]] = val
                if len(meta) == 3:
                    ver = meta["version"].encode("ascii")
                    dt = meta["date"].encode("ascii")
                    nm = meta["name"].encode("ascii")
                    require(len(ver) == 6 and len(dt) == 19,
                            "bad version or timestamp width")
                    require(1 <= len(nm) <= 72, "bad register filename length")
                    hlen = (32 + len(nm) + 3) & ~3
                    data.extend(b"v120" + ver + struct.pack("<H", hlen))
                    data.extend(dt.ljust(20, b"\0"))
                    data.extend(nm.ljust(hlen - 32, b"\0"))
            elif fields[0] == "section":
                require(len(meta) == 3 and len(fields) == 2,
                        "bad section header")
                if flags is not None:
                    data.extend(encode_section(flags, records))
                flags, records = int(fields[1], 0), []
            else:
                require(flags is not None and len(fields) == 6,
                        "bad operation line")
                records.append(encode_op(fields))
        except ValueError as exc:
            raise ValueError(f"line {lineno}: {exc}") from exc
    require(flags is not None, "empty table")
    data.extend(encode_section(flags, records))
    require(len(data) + 4 <= SLOT_LEN, "register table exceeds 8 KiB slot")
    return bytes(data.ljust(SLOT_LEN, b"\0"))


def compile_reg(source):
    """Compile into the primary 0x04b0..0x3000 parameter region."""
    slot = compile_slot(source)
    buf = bytearray(slot) + bytearray(PRIMARY_LEN - SLOT_LEN)
    struct.pack_into("<III", buf, TRAILER_OFF,
                     0x69875ab4, 0x435a590d, 0x2a13c812)
    buf[0x2fef - PRIMARY_OFF] = 1
    return bytes(buf)


def decode_page(page, records):
    p = 0
    while p < len(records):
        require(p + 3 <= len(records), "truncated register header")
        offset, x, y = records[p:p + 3]
        require(not offset & 2, "unknown operation")
        size, wait = x >> 5, y >> 5
        p += 3
        require(max(size, wait) <= 4 and p + size + wait <= len(records),
                "truncated or oversized operand")
        value = int.from_bytes(records[p:p + size], "big")
        p += size
        delay = int.from_bytes(records[p:p + wait], "big")
        p += wait
        addr = page + (offset & ~3)
        op = "poll" if offset & 1 else "write"
        yield f"{op} {addr:#010x} {x & 31} {(y & 31) + 1} {value:#x} {delay}"


def decompile_slot(data, description="MV033V02 LPDDR4 register profile"):
    """Decompile an 8 KiB v120 slot and verify exact round-trip compilation."""
    require(len(data) == SLOT_LEN and data[:4] == b"v120", "bad v120 slot")
    ver = data[4:10].decode("ascii")
    hlen = struct.unpack_from("<H", data, 10)[0]
    require(0x38 <= hlen <= 0x80 and not hlen & 3, "bad v120 header length")
    require(data[31] == 0, "unterminated v120 timestamp")
    dt = data[12:31].decode("ascii")
    nm = data[32:hlen].rstrip(b"\0").decode("ascii")
    require((32 + len(nm) + 3) & ~3 == hlen, "noncanonical v120 header pad")
    lines = [
        "# SPDX-License-Identifier: GPL-2.0+",
        f"# {description}",
        f"version {ver}",
        f"date {dt}",
        f"name {nm}",
        "# Each section keeps its original boot condition mask.",
        "# operation  register  low-bit  width  field-value  delay",
    ]
    p = hlen
    while p + 4 <= SLOT_LEN:
        flags, length = struct.unpack_from(">HH", data, p)
        if not flags and not length:
            break
        lines.extend(["", f"section {flags:#06x}"])
        p += 4
        end = p + length
        require(end <= SLOT_LEN, "section overruns slot")
        while p < end:
            require(p + 5 <= end, "truncated page")
            page, count = struct.unpack_from(">IB", data, p)
            p += 5
            require(not page & 255 and count and p + count <= end, "bad page")
            lines.extend(decode_page(page, data[p:p + count]))
            p += count
        p = (end + 3) & ~3
    require(not any(data[p:]), "nonzero bytes after v120 sections")
    text = "\n".join(lines) + "\n"
    require(compile_slot(text) == data, "noncanonical slot")
    return text


def decompile_reg(data, description="MV033V02 LPDDR4 register profile"):
    """Decompile p1[0x04b0:0x3000] and verify the primary trailer."""
    require(len(data) == PRIMARY_LEN, "expected p1[0x4b0:0x3000]")
    text = decompile_slot(data[:SLOT_LEN], description)
    require(compile_reg(text) == data, "noncanonical primary trailer")
    return text


def header(padded, has_multi=True):
    """Build p1[0x000:0x4b0] tracking the 512-byte aligned A32 payload."""
    buf = bytearray(PRIMARY_OFF)
    struct.pack_into("<I", buf, 0, 0xea003ffe)
    struct.pack_into("<III", buf, 0x210, 0x3c78962d, 0x6000, 0x6000)
    for offset in (0x220, 0x230, 0x240):
        struct.pack_into("<I", buf, offset, 0x12345678)
    struct.pack_into("<4I", buf, 0x250, 0x79c4a099, 0x1c030d4a,
                     0x5177679c, 0x9f5b6a15)
    struct.pack_into("<4I", buf, 0x400, 0x1000, padded + 0x100,
                     padded + 0x1200, 0x3c7896e1)
    magic = MULTI_MAGIC if has_multi else 0
    slot_len = SLOT_LEN if has_multi else 0
    slot_cnt = MULTI_SLOTS if has_multi else 0
    struct.pack_into("<9I", buf, 0x420, ENTRY, 0, magic, slot_len,
                     slot_cnt, 0x02200000, 0x16ac, 0x03400000, 0x200000)
    return bytes(buf)


def default_slots():
    here = Path(__file__).resolve().parent
    return {0: here / REG_2RANK, 6: here / REG_1RANK}


def build_image(payload, donor, source, slots=None, aux_sha256=AUX_SHA256):
    """Use only the hashed Auxcode slice from donor; compile all .reg slots."""
    aux = donor[0x3000:0xf000]
    require(hashlib.sha256(aux).hexdigest() == aux_sha256,
            "bad Auxcode SHA-256")
    padded = (len(payload) + 511) & ~511
    if slots is None:
        slots = default_slots()
    for idx in slots:
        require(0 <= idx < MULTI_SLOTS, "multi-reg slot out of range")
    has_multi = bool(slots)
    multi_end = 0x10200 + padded + (MULTI_SLOTS * SLOT_LEN if has_multi else 0)
    require(4 <= len(payload) and multi_end <= P1_LEN,
            "empty or oversized payload")
    primary = compile_reg(source)
    area = header(padded, has_multi=has_multi) + primary + aux + bytes(0x1000)
    require(len(area) == 0x10000, "bad payload offset")
    image = bytearray(P1_LEN)
    image[:0x10000] = area
    image[0x10000:0x10000 + padded] = payload.ljust(padded, b"\xff")
    base = 0x10200 + padded
    for idx, reg_src in sorted(slots.items()):
        off = base + idx * SLOT_LEN
        image[off:off + SLOT_LEN] = compile_slot(reg_src)
    return bytes(image)


def parse_slot_arg(spec):
    idx_s, sep, path_s = spec.partition("=")
    require(sep == "=" and path_s, "expected SLOT=PATH")
    index = int(idx_s, 0)
    require(0 <= index < MULTI_SLOTS, "bad slot index")
    return index, Path(path_s)


def main():
    here = Path(__file__).resolve().parent
    parser = argparse.ArgumentParser(description=__doc__)
    primary = parser.add_mutually_exclusive_group()
    primary.add_argument("--reg", type=Path, default=here / REG_2RANK,
                         help="legacy primary with CM311-5 slot defaults")
    primary.add_argument("--main-reg", type=Path,
                         help="board primary with only the declared slots")
    multi = parser.add_mutually_exclusive_group()
    multi.add_argument("--slot", action="append", type=parse_slot_arg,
                       default=[], metavar="N=PATH",
                       help="declare one slot, repeat for the complete set")
    multi.add_argument("--no-multireg", action="store_true")
    parser.add_argument("--slot-index", type=int,
                        help="decompile multi-reg slot INDEX instead of 0x4b0")
    parser.add_argument("--donor", type=Path, required=True)
    parser.add_argument("--aux-sha256", default=AUX_SHA256,
                        help="expected SHA-256 of donor[0x3000:0xf000]")
    parser.add_argument("--output", type=Path, required=True)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--payload", type=Path)
    mode.add_argument("--decompile", action="store_true")
    args = parser.parse_args()
    donor = args.donor.read_bytes()
    if args.decompile:
        if args.main_reg or args.slot or args.no_multireg:
            parser.error("board register options require --payload")
        if args.slot_index is None:
            text = decompile_reg(donor[PRIMARY_OFF:0x3000])
        else:
            require(len(donor) >= 0x434, "truncated donor header")
            magic, slot_len, slot_cnt = struct.unpack_from("<3I", donor, 0x428)
            require(magic == MULTI_MAGIC and slot_len == SLOT_LEN,
                    "missing multi-reg directory")
            require(0 <= args.slot_index < min(slot_cnt, MULTI_SLOTS),
                    "slot index out of range")
            w408 = struct.unpack_from("<I", donor, 0x408)[0]
            off = 0xf000 + w408 + args.slot_index * SLOT_LEN
            require(off + SLOT_LEN <= len(donor), "slot exceeds donor")
            text = decompile_slot(donor[off:off + SLOT_LEN])
        result = text.encode("ascii")
    else:
        slots = dict(args.slot)
        if len(slots) != len(args.slot):
            parser.error("duplicate DDR slot index")
        if not args.main_reg and not args.slot and not args.no_multireg:
            slots = default_slots()
        source = args.main_reg or args.reg
        result = build_image(args.payload.read_bytes(), donor, source,
                             slots, aux_sha256=args.aux_sha256)
    with args.output.open("xb") as stream:
        stream.write(result)
    require(args.output.read_bytes() == result, "output verification failed")
    print(hashlib.sha256(result).hexdigest(), args.output.name)


if __name__ == "__main__":
    main()
