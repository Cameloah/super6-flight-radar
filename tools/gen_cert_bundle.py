#!/usr/bin/env python3
"""Generates data/cert/x509_crt_bundle.bin, the root certificates the firmware trusts for HTTPS.

The source is Mozilla's list of trusted root certificates, as extracted by the curl project, plus
the extra roots in tools/certs/ (each file says why it is needed). The output is the ESP-IDF 4.4
certificate bundle format (as made by its gen_crt_bundle.py): a count, then per certificate the
subject name and public key in DER, sorted by subject so the device can search it. Only the index
is kept in RAM, the bundle stays in flash.

    uv run --with cryptography tools/gen_cert_bundle.py              # downloads cacert.pem
    uv run --with cryptography tools/gen_cert_bundle.py cacert.pem   # uses a local copy
"""

from __future__ import annotations

import argparse
import struct
import urllib.request
from pathlib import Path

from cryptography import x509
from cryptography.hazmat.primitives import serialization

SOURCE_URL = "https://curl.se/ca/cacert.pem"
ROOT = Path(__file__).resolve().parent.parent
OUT = ROOT / "data" / "cert" / "x509_crt_bundle.bin"
EXTRA_DIR = ROOT / "tools" / "certs"


def load(source: str) -> bytes:
    if source.startswith("http"):
        with urllib.request.urlopen(source, timeout=60) as response:
            return response.read()
    return Path(source).read_bytes()


def bundle(certificates: list[x509.Certificate]) -> bytes:
    def subject(cert: x509.Certificate) -> bytes:
        return cert.subject.public_bytes()

    out = struct.pack(">H", len(certificates))
    for cert in sorted(certificates, key=subject):
        key = cert.public_key().public_bytes(
            serialization.Encoding.DER, serialization.PublicFormat.SubjectPublicKeyInfo
        )
        out += struct.pack(">HH", len(subject(cert)), len(key)) + subject(cert) + key
    return out


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("pem", nargs="?", default=SOURCE_URL, help="PEM file (default: download)")
    options = parser.parse_args()

    certificates = x509.load_pem_x509_certificates(load(options.pem))
    subjects = {cert.subject for cert in certificates}
    for extra in sorted(EXTRA_DIR.glob("*.pem")):
        for cert in x509.load_pem_x509_certificates(extra.read_bytes()):
            if cert.subject not in subjects:
                certificates.append(cert)
                subjects.add(cert.subject)
                print(f"added {cert.subject.rfc4514_string()} from {extra.name}")
    data = bundle(certificates)
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_bytes(data)
    print(f"{OUT}: {len(certificates)} certificates, {len(data)} bytes")


if __name__ == "__main__":
    main()
