# SPDX-License-Identifier: GPL-2.0+
"""Offline tests. Point HISTB_P1, HISTB_802_FASTBOOT and HISTB_UBOOT at local files."""

import os
import struct
import sys
from pathlib import Path

import pytest

from mkhistb_boot import (ENTRY, MULTI_MAGIC, MULTI_SLOTS, P1_LEN, PRIMARY_LEN, PRIMARY_OFF,
                         REG_1RANK, REG_2RANK, SLOT_LEN, build_image,
                         compile_reg, compile_slot, decompile_reg,
                         decompile_slot, main)

HERE = Path(__file__).resolve().parent
REG0 = HERE / REG_2RANK
REG6 = HERE / REG_1RANK


def local(name):
    if name == "HISTB_802" and "HISTB_802_FASTBOOT" in os.environ:
        name = "HISTB_802_FASTBOOT"
    if name not in os.environ:
        pytest.skip(f"set {name} for the external fixture")
    return Path(os.environ[name]).read_bytes()


def test_register_sources():
    table0 = compile_reg(REG0)
    assert len(table0) == PRIMARY_LEN
    assert decompile_reg(table0).splitlines()[2:] == REG0.read_text(encoding="ascii").splitlines()[2:]

    slot6 = compile_slot(REG6)
    assert len(slot6) == SLOT_LEN
    assert decompile_slot(slot6).splitlines()[2:] == REG6.read_text(encoding="ascii").splitlines()[2:]


def test_register_slots():
    p1 = local("HISTB_P1")
    assert compile_reg(REG0) == p1[PRIMARY_OFF:0x3000]
    assert compile_slot(REG0) == p1[0x5de00:0x5fe00]
    assert compile_slot(REG6) == p1[0x69e00:0x6be00]


@pytest.mark.parametrize("name, stop, copies0, copies6", [
    ("HISTB_P1", 0x5db48, 503, 496),
    ("HISTB_802", 0x5e360, 509, 502),
])
def test_stock(name, stop, copies0, copies6):
    original = local(name)
    table = original[PRIMARY_OFF:0x3000]
    source0 = decompile_reg(table)
    assert compile_reg(source0) == table
    assert source0.count("\nsection ") == 21
    assert sum(x.startswith(("write ", "poll ")) for x in source0.splitlines()) == copies0

    w408 = struct.unpack_from("<I", original, 0x408)[0]
    base = 0xf000 + w408
    raw6 = original[base + 6 * SLOT_LEN:base + 7 * SLOT_LEN]
    source6 = decompile_slot(raw6)
    assert compile_slot(source6) == raw6
    assert sum(x.startswith(("write ", "poll ")) for x in source6.splitlines()) == copies6

    result = build_image(original[0x10000:stop], original, source0,
                         slots={0: source0, 6: source6})
    end = ((stop + 511) & ~511) + 512
    assert result[:end] == original[:end]
    assert result[base:base + SLOT_LEN] == original[base:base + SLOT_LEN]
    assert result[base + 6 * SLOT_LEN:base + 7 * SLOT_LEN] == raw6


def test_mainline():
    payload = local("HISTB_UBOOT")
    donor = local("HISTB_P1")
    image = build_image(payload, donor, REG0)
    assert len(image) == P1_LEN
    assert struct.unpack_from("<I", image, 0)[0] == 0xea003ffe
    assert image[:0x404] == donor[:0x404]
    assert image[0x40c:0x10000] == donor[0x40c:0x10000]
    assert struct.unpack_from("<I", image, 0x420)[0] == ENTRY
    assert struct.unpack_from("<I", image, 0x428)[0] == MULTI_MAGIC
    size, span = struct.unpack_from("<II", image, 0x404)
    assert size == (len(payload) + 511) // 512 * 512 + 256
    assert len(payload) <= size - 0x100
    assert span == size + 0x1100
    assert image[0x10000:0x10000 + len(payload)] == payload
    base = 0x3000 + struct.unpack_from("<I", image, 0x214)[0] + struct.unpack_from("<I", image, 0x218)[0] + span
    assert base == 0xf000 + span
    assert image[base:base + SLOT_LEN] == donor[0x5de00:0x5fe00]
    assert image[base + 6 * SLOT_LEN:base + 7 * SLOT_LEN] == donor[0x69e00:0x6be00]
    assert not any(image[base + 7 * SLOT_LEN:])
    # Poison everything except the allowed 48 KiB Auxcode slice.
    empty = bytearray(P1_LEN)
    empty[0x3000:0xf000] = donor[0x3000:0xf000]
    assert build_image(payload, empty, REG0) == image
    empty[0x3000] ^= 1
    with pytest.raises(ValueError, match="Auxcode"):
        build_image(payload, empty, REG0)
    with pytest.raises(ValueError, match="oversized"):
        build_image(bytes(P1_LEN), donor, REG0)


@pytest.mark.parametrize("offset", [0x0a, 0x1f, 0x70, 0x2b10, 0x2b4f])
def test_malformed_table(offset):
    table = bytearray(compile_reg(REG0))
    table[offset] = 0xff
    with pytest.raises(ValueError):
        decompile_reg(table)


@pytest.mark.parametrize("record", [
    "write 0x123 0 1 1 0", "write 0 31 2 1 0", "poll 0 0 1 2 0",
    "write 0 0 1 1 -1", "unknown 0 0 1 1 0",
])
def test_bad_operation(record):
    with pytest.raises(ValueError):
        compile_reg(REG0.read_text(encoding="ascii") + record)


def test_rom_reset_vectors():
    payload = local("HISTB_UBOOT")
    # The payload vectors and control tree do not depend on a donor.
    # Decode the two mainline ARM branches into reset and save_boot_params.
    pc = 0
    for _ in range(2):
        op = struct.unpack_from("<I", payload, pc)[0]
        assert op >> 24 == 0xea
        delta = (op & 0xffffff) << 2
        if delta & (1 << 25):
            delta -= 1 << 26
        pc += 8 + delta
        assert 0x20 <= pc < 0x1000
    assert struct.unpack_from("<I", payload, pc)[0] == 0xe10f7000
    # A separated control tree must be inside the ROM payload span.
    dtb = payload.rfind(bytes.fromhex("d00dfeed"))
    assert dtb > 0
    assert dtb + struct.unpack_from(">I", payload, dtb + 4)[0] == len(payload)


@pytest.mark.parametrize("indices", [(), (7,), (0, 6, 7)])
def test_board_slot_isolation(tmp_path, monkeypatch, indices):
    donor = local("HISTB_P1")
    payload = tmp_path / "payload"
    payload.write_bytes(bytes(512))
    output = tmp_path / "image"
    args = ["tool", "--payload", str(payload), "--donor", os.environ["HISTB_P1"],
            "--output", str(output), "--main-reg", str(REG6)]
    for idx in indices:
        args.extend(["--slot", f"{idx}={REG0 if idx == 6 else REG6}"])
    monkeypatch.setattr(sys, "argv", args)
    main()
    image = output.read_bytes()
    assert image[PRIMARY_OFF:0x3000] == compile_reg(REG6)
    assert image[0x3000:0xf000] == donor[0x3000:0xf000]
    base = 0xf000 + struct.unpack_from("<I", image, 0x408)[0]
    expected_magic = MULTI_MAGIC if indices else 0
    assert struct.unpack_from("<I", image, 0x428)[0] == expected_magic
    assert struct.unpack_from("<I", image, 0x430)[0] == (MULTI_SLOTS if indices else 0)
    for idx in range(MULTI_SLOTS):
        pos = base + idx * SLOT_LEN
        expected = bytes(SLOT_LEN)
        if idx in indices:
            expected = compile_slot(REG0 if idx == 6 else REG6)
        assert image[pos:pos + SLOT_LEN] == expected


@pytest.mark.parametrize("opts", [
    ["--slot", "6=x", "--slot", "0x6=y"],
    ["--slot", "7=x", "--no-multireg"],
    ["--slot", "-1=x"], ["--slot", "30=x"], ["--slot", "6="],
    ["--reg", "x", "--main-reg", "y"],
])
def test_reject_conflicting_slots(tmp_path, monkeypatch, opts):
    donor = tmp_path / "donor"
    donor.write_bytes(b"")
    output = tmp_path / "image"
    monkeypatch.setattr(sys, "argv", [
        "tool", "--payload", "unused", "--donor", str(donor),
        "--output", str(output), *opts,
    ])
    with pytest.raises(SystemExit) as err:
        main()
    assert err.value.code == 2
    assert not output.exists()


def test_aux_sha256_override_and_bounds():
    donor = bytearray(P1_LEN)
    donor[0x3000:0xf000] = bytes([0x5a]) * 0xc000
    import hashlib
    digest = hashlib.sha256(donor[0x3000:0xf000]).hexdigest()
    img = build_image(bytes(512), bytes(donor), REG0, slots={29: REG6},
                      aux_sha256=digest)
    assert struct.unpack_from("<I", img, 0x428)[0] == MULTI_MAGIC
    with pytest.raises(ValueError, match="Auxcode"):
        build_image(bytes(512), bytes(donor), REG0, slots={})
    with pytest.raises(ValueError, match="out of range"):
        build_image(bytes(512), bytes(donor), REG0, slots={30: REG6},
                    aux_sha256=digest)
    # Payload > 704 KiB allowed without multi-reg, rejected with multi-reg
    big = bytes(750 * 1024)
    img_nomulti = build_image(big, bytes(donor), REG0, slots={},
                              aux_sha256=digest)
    assert struct.unpack_from("<III", img_nomulti, 0x428) == (0, 0, 0)
    with pytest.raises(ValueError, match="oversized"):
        build_image(big, bytes(donor), REG0, slots={0: REG0},
                    aux_sha256=digest)


def test_mbg01_table_roundtrip():
    mbg01 = Path(__file__).resolve().parent / "gk6323v100c-mbg01-lpddr4-2g.reg.txt"
    compiled = compile_reg(mbg01)
    assert len(compiled) == 0x3000 - PRIMARY_OFF
    assert decompile_reg(compiled, "MBG01 LPDDR4 register profile") == mbg01.read_text(encoding="ascii")
