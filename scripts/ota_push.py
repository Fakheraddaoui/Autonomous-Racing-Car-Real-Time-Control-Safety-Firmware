#!/usr/bin/env python3
"""Push a signed firmware image to the vehicle over the micro-ROS OTA channel."""
import argparse, hashlib, socket, struct, sys, zlib

CHUNK = 512

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--image", required=True)
    ap.add_argument("--target", required=True, help="vehicle IP")
    ap.add_argument("--port", type=int, default=8266)
    args = ap.parse_args()

    data = open(args.image, "rb").read()
    crc = zlib.crc32(data) & 0xFFFFFFFF
    print(f"Image {len(data)} bytes  crc32=0x{crc:08X}  sha256={hashlib.sha256(data).hexdigest()[:16]}…")

    with socket.create_connection((args.target, args.port), timeout=10) as s:
        s.sendall(struct.pack("<4sII", b"OTA0", len(data), crc))
        for off in range(0, len(data), CHUNK):
            chunk = data[off:off + CHUNK]
            s.sendall(struct.pack("<II", off, len(chunk)) + chunk)
            ack = s.recv(1)
            if ack != b"\x00":
                sys.exit(f"NACK at offset {off}")
            print(f"\r{off + len(chunk)}/{len(data)}", end="")
        s.sendall(struct.pack("<II", 0xFFFFFFFF, 0))  # finish marker
    print("\nOTA staged — vehicle rebooting into new image.")

if __name__ == "__main__":
    main()
