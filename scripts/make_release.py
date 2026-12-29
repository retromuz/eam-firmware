#!/usr/bin/env python3
"""Signed firmware update file for SD-card updates (src/firmware_update.h).

  make_release.py pack   --key KEY.pem --out DIR ENV[=BIN] ...  build the .eamfw file
  make_release.py verify --pubkey PUB.pem FILE                    check one (signature, hashes)
  make_release.py extract --pubkey PUB.pem FILE ENV OUT.bin       check it, then write ENV's image
  make_release.py keygen --key KEY.pem --pubkey PUB.pem --header HDR.h

`make release` / `make keygen` run these. Only needs Python 3 and the openssl command
(macOS: LibreSSL is fine).

File layout (little-endian), version 1:
     0  8  magic "EAMFW\\0\\1\\0"
     8  4  header length H (= 60 + 64 * count)
    12  4  version number (MAJOR*1000000 + MINOR*1000 + PATCH)
    16 24  version text, NUL-padded ("2.1.0")
    40 16  git short hash, NUL-padded
    56  4  count
    60     count x 64: PlatformIO environment name (24, NUL-padded), offset (4),
           size (4), SHA-256 of the image (32)
     H  4  signature length S, then S bytes: ECDSA P-256 over SHA-256 of bytes 0..H-1
           (DER, as `openssl dgst -sha256 -sign` writes it)
           then each image (an ESP-IDF app .bin), 16-byte aligned, at its offset.
The signed header carries each image's SHA-256, so the unit checks the signature on the
header, then hashes its own image while writing it and only boots it if they match.
"""
import argparse
import hashlib
import json
import os
import struct
import subprocess
import sys
import tempfile
from datetime import date
from pathlib import Path

MAGIC = b"EAMFW\x00\x01\x00"
ENTRY = struct.Struct("<24sII32s")
HEAD = struct.Struct("<8sII24s16sI")
ROOT = Path(__file__).resolve().parent.parent


def cstr(b):
    return b.split(b"\0", 1)[0].decode()


def openssl(*args, data=None):
    r = subprocess.run(["openssl", *args], input=data, capture_output=True)
    if r.returncode:
        sys.exit(f"openssl {args[0]} failed: {r.stderr.decode(errors='replace').strip()}")
    return r.stdout


def git_version():
    """The same rules as scripts/git_version.py."""
    import re

    def git(*a):
        return subprocess.run(["git", *a], cwd=ROOT, capture_output=True, text=True,
                              check=True).stdout.strip()
    short = git("rev-parse", "--short=7", "HEAD")
    dirty = bool(git("status", "--porcelain", "--", "src", "platformio.ini", "scripts"))
    major = minor = patch = 0
    ahead = None
    try:
        m = re.match(r"v(\d+)\.(\d+)(?:\.(\d+))?-(\d+)-g[0-9a-f]+$",
                     git("describe", "--tags", "--long", "--match", "v[0-9]*"))
        if m:
            major, minor, patch, ahead = int(m[1]), int(m[2]), int(m[3] or 0), int(m[4])
    except subprocess.CalledProcessError:
        pass
    if ahead is None:
        ahead = int(git("rev-list", "--count", "HEAD"))
    text = f"{major}.{minor}.{patch}" + (f"-dev.{ahead}" if ahead else "")
    return text, major * 1000000 + minor * 1000 + patch, short + ("-dirty" if dirty else ""), ahead


def pack(args):
    version, number, short, ahead = git_version()
    if (ahead or short.endswith("-dirty")) and not args.allow_dev:
        sys.exit(f"Version {version} ({short}): a release must be built from a clean, tagged "
                 "commit (git tag v2.1.0). Pass ALLOW_DEV=1 to package it anyway.")
    images = []
    for spec in args.images:
        name, _, path = spec.partition("=")
        path = Path(path or ROOT / ".pio" / "build" / name / "firmware.bin")
        data = path.read_bytes()
        if data[:1] != b"\xE9":
            sys.exit(f"{path}: not an ESP-IDF app image")
        if len(name.encode()) > 23:
            sys.exit(f"{name}: environment name longer than 23 characters")
        images.append((name, data))
    count = len(images)
    hlen = HEAD.size + ENTRY.size * count
    # Signature space: DER ECDSA P-256 is at most 72 bytes.
    first = (hlen + 4 + 80 + 15) & ~15
    entries, off = [], first
    for name, data in images:
        entries.append(ENTRY.pack(name.encode(), off, len(data), hashlib.sha256(data).digest()))
        off = (off + len(data) + 15) & ~15
    header = HEAD.pack(MAGIC, hlen, number, version.encode(), short.encode(), count) + b"".join(entries)
    sig = openssl("dgst", "-sha256", "-sign", str(args.key), data=header)
    blob = bytearray(header + struct.pack("<I", len(sig)) + sig)
    for (name, data), e in zip(images, entries):
        offset = ENTRY.unpack(e)[1]
        blob += b"\0" * (offset - len(blob))
        blob += data
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    fname = f"eam-firmware-{version}.eamfw"
    (out / fname).write_bytes(blob)
    digest = hashlib.sha256(blob).hexdigest()
    (out / (fname + ".sha256")).write_text(f"{digest}  {fname}\n")
    manifest = {"product": "E46 Ashtray Monitor", "version": version, "versionNumber": number,
                "git": short, "date": date.today().isoformat(), "file": fname,
                "bytes": len(blob), "sha256": digest, "variants": [n for n, _ in images]}
    (out / "release.json").write_text(json.dumps(manifest, indent=2) + "\n")
    print(f"{out / fname}: {len(blob)} bytes, {count} images, version {version} ({short})")
    print(f"SHA-256 {digest}")
    if args.pubkey:  # check the file as a unit would, with the key built into the firmware
        args.file = str(out / fname)
        verify(args)


def verify(args):
    blob = Path(args.file).read_bytes()
    magic, hlen, number, ver, git, count = HEAD.unpack_from(blob)
    if magic != MAGIC or hlen != HEAD.size + ENTRY.size * count:
        sys.exit("not an EAM firmware file (or a newer format)")
    (slen,) = struct.unpack_from("<I", blob, hlen)
    sig = blob[hlen + 4:hlen + 4 + slen]
    with tempfile.NamedTemporaryFile(delete=False) as f:
        f.write(sig)
    try:
        subprocess.run(["openssl", "dgst", "-sha256", "-verify", str(args.pubkey), "-signature",
                        f.name], input=blob[:hlen], capture_output=True, check=True)
    except subprocess.CalledProcessError:
        sys.exit("signature: BAD")
    finally:
        os.unlink(f.name)
    print(f"signature OK - version {cstr(ver)} ({cstr(git)}), number {number}")
    ok = True
    for i in range(count):
        name, off, size, sha = ENTRY.unpack_from(blob, HEAD.size + i * ENTRY.size)
        good = hashlib.sha256(blob[off:off + size]).digest() == sha
        ok &= good
        print(f"  {cstr(name):24s} {size:8d} bytes at {off:#x}  {'OK' if good else 'BAD HASH'}")
    if not ok:
        sys.exit(1)


def extract(args):
    """Checks the file like verify, then writes the image for one environment (make restore)."""
    verify(args)
    blob = Path(args.file).read_bytes()
    _, _, _, _, _, count = HEAD.unpack_from(blob)
    for i in range(count):
        name, off, size, _ = ENTRY.unpack_from(blob, HEAD.size + i * ENTRY.size)
        if cstr(name) == args.env:
            Path(args.out).parent.mkdir(parents=True, exist_ok=True)
            Path(args.out).write_bytes(blob[off:off + size])
            print(f"{args.env}: {size} bytes -> {args.out}")
            return
    sys.exit(f"no image for {args.env} in {args.file}")


def keygen(args):
    key, pub, hdr = Path(args.key).expanduser(), Path(args.pubkey), Path(args.header)
    if key.exists():
        print(f"{key} exists - keeping it (delete it yourself to make a new key; units that "
              "trust the old key would then refuse new updates).")
    else:
        key.parent.mkdir(parents=True, exist_ok=True)
        old = os.umask(0o077)
        try:
            key.write_bytes(openssl("ecparam", "-name", "prime256v1", "-genkey", "-noout"))
        finally:
            os.umask(old)
        print(f"New signing key: {key} - back it up somewhere safe and keep it out of git.")
    pem = openssl("pkey", "-in", str(key), "-pubout").decode()
    pub.parent.mkdir(parents=True, exist_ok=True)
    pub.write_text(pem)
    lines = "".join(f'    "{line}\\n"\n' for line in pem.strip().splitlines())
    hdr.write_text("// Public key for SD-card firmware updates (scripts/make_release.py keygen).\n"
                   "// The matching private key stays on the release computer, never in git.\n"
                   "#pragma once\n"
                   "static const char FW_SIGNING_PUBLIC_KEY[] =\n" + lines.rstrip("\n") + ";\n")
    print(f"Public key: {pub} and {hdr} - commit these two.")


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(dest="cmd", required=True)
    a = sub.add_parser("pack")
    a.add_argument("--key", required=True)
    a.add_argument("--out", required=True)
    a.add_argument("--allow-dev", action="store_true")
    a.add_argument("--pubkey", help="verify the new file with this public key")
    a.add_argument("images", nargs="+", help="ENV or ENV=path/to/firmware.bin")
    b = sub.add_parser("verify")
    b.add_argument("--pubkey", required=True)
    b.add_argument("file")
    e = sub.add_parser("extract")
    e.add_argument("--pubkey", required=True)
    e.add_argument("file")
    e.add_argument("env")
    e.add_argument("out")
    c = sub.add_parser("keygen")
    c.add_argument("--key", required=True)
    c.add_argument("--pubkey", required=True)
    c.add_argument("--header", required=True)
    args = p.parse_args()
    {"pack": pack, "verify": verify, "extract": extract, "keygen": keygen}[args.cmd](args)


if __name__ == "__main__":
    main()
