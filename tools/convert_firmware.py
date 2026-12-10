"""Repack Broadcom 666.2 from the OpenWrt broadcom-wl-5.100.138 archive."""

import argparse
import hashlib
from pathlib import Path
import struct
import tarfile


ARCHIVE_SHA256 = "f1e7067aac5b62b67b8b6e4c517990277804339ac16065eb13c731ff909ae46f"
OBJECT_NAME = "broadcom-wl-5.100.138/linux/wl_apsta.o"
OBJECT_SHA256 = "266d88ad4519f61f15b0b78d123742eb1a289f143977a31bbc2eb15d10a67548"

# Container order, file offsets and full ELF symbol sizes for this object.
# All eight initvals symbols include the final eight-byte terminator.
SECTIONS = (
    (6,  0x15CEE8, 4160),   # d11lcn2initvals24
    (2,  0x15AC28, 4160),   # d11lcn0initvals24
    (12, 0x17314C, 35259),  # d11ucode24_lcn
    (13, 0x17BB08, 4),      # d11ucode24_lcnsz
    (8,  0x1ABC68, 288),    # d11n0bsinitvals16
    (4,  0x15BD88, 4160),   # d11lcn1initvals24
    (3,  0x15CDC8, 288),    # d11lcn1bsinitvals24
    (5,  0x15DF28, 288),    # d11lcn2bsinitvals24
    (9,  0x1AAD68, 3840),   # d11n0initvals16
    (10, 0x1C75CC, 39288),  # d11ucode16_mimo
    (11, 0x1D0F44, 4),      # d11ucode16_mimosz
    (1,  0x15BC68, 288),    # d11lcn0bsinitvals24
    (7,  None, 4),          # ABS initvals placeholder
    (14, None, 4),          # BOM major placeholder
    (15, None, 4),          # BOM minor placeholder
)


def convert(archive, output):
    with archive.open("rb") as stream:
        digest = hashlib.sha256()
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
        if digest.hexdigest() != ARCHIVE_SHA256:
            raise ValueError("archive SHA-256 mismatch; expected broadcom-wl-5.100.138.tar.bz2")
        stream.seek(0)
        with tarfile.open(fileobj=stream, mode="r:bz2") as package:
            obj = package.extractfile(OBJECT_NAME).read()
    if hashlib.sha256(obj).hexdigest() != OBJECT_SHA256:
        raise ValueError("wl_apsta.o SHA-256 mismatch")

    data = bytearray()
    header = bytearray()
    for tag, offset, size in SECTIONS:
        section = bytes(size) if offset is None else obj[offset:offset + size]
        header.extend(struct.pack("<III", len(data), len(section), tag))
        data.extend(section)

    files = {"bcm43xx-0.fw": data, "bcm43xx_hdr-0.fw": header}
    folder = Path("brcm/gateway666")
    manifest = Path(__file__).resolve().parents[1] / "firmware.sha256"
    expected = {}
    for line in manifest.read_text(encoding="ascii").splitlines():
        checksum, name = line.split()
        expected[name] = checksum
    actual = {(folder / name).as_posix(): hashlib.sha256(blob).hexdigest()
              for name, blob in files.items()}
    if actual != expected:
        raise ValueError("converted firmware does not match the RC1.2.8 manifest")
    for name, blob in files.items():
        path = output / folder / name
        if path.exists() and path.read_bytes() != blob:
            raise FileExistsError(f"output already contains a different file: {path}")
    (output / folder).mkdir(parents=True, exist_ok=True)
    for name, blob in files.items():
        path = output / folder / name
        if not path.exists():
            with path.open("xb") as stream:
                stream.write(blob)
        print(f"{actual[(folder / name).as_posix()]}  {path}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("archive", type=Path)
    parser.add_argument("output", type=Path, help="root of the output firmware tree")
    args = parser.parse_args()
    convert(args.archive, args.output)
