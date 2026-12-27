#!/usr/bin/env python3
"""Banc série QBoard2 V3 RC1, Linux, bibliothèque standard uniquement."""
import argparse
import fcntl
import json
import os
import select
import termios
import time
import tty

# Table de checksum originale TheCorpora, licence BSD dans QBoard2Firm.
TABLE = bytes.fromhex("00 77 ee 99 07 70 e9 9e 0e 79 e0 97 09 7e e7 90 1d 6a f3 84 1a 6d f4 83 13 64 fd 8a 14 63 fa 8d 3b 4c d5 a2 3c 4b d2 a5 35 42 db ac 32 45 dc ab 26 51 c8 bf 21 56 cf b8 28 5f c6 b1 2f 58 c1 b6 76 01 98 ef 71 06 9f e8 78 0f 96 e1 7f 08 91 e6 6b 1c 85 f2 6c 1b 82 f5 65 12 8b fc 62 15 8c fb 4d 3a a3 d4 4a 3d a4 d3 43 34 ad da 44 33 aa dd 50 27 be c9 57 20 b9 ce 5e 29 b0 c7 59 2e b7 c0 ed 9a 03 74 ea 9d 04 73 e3 94 0d 7a e4 93 0a 7d f0 87 1e 69 f7 80 19 6e fe 89 10 67 f9 8e 17 60 d6 a1 38 4f d1 a6 3f 48 d8 af 36 41 df a8 31 46 cb bc 25 52 cc bb 22 55 c5 b2 2b 5c c2 b5 2c 5b 9b ec 75 02 9c eb 72 05 95 e2 7b 0c 92 e5 7c 0b 86 f1 68 1f 81 f6 6f 18 88 ff 66 11 8f f8 61 16 a0 d7 4e 39 a7 d0 49 3e ae d9 40 37 a9 de 47 30 bd ca 53 24 ba cd 54 23 b3 c4 5d 2a b4 c3 5a 2d")

def checksum(data):
    h = 0
    for b in data:
        h = TABLE[h ^ b]
    return h

def encode(cmd, data=b""):
    body = bytes((cmd, len(data))) + data
    wire = bytearray([255])
    for b in body + bytes((checksum(body),)):
        wire.extend((253, b-2) if b >= 253 else (b,))
    return bytes(wire + bytes((254,)))

def decode(wire, cmd):
    if wire == bytes((255, 254)):
        return None
    if len(wire) < 5 or wire[0] != 255 or wire[-1] != 254:
        raise ValueError("Invalid framing")
    body = bytearray()
    esc = False
    for b in wire[1:-1]:
        if esc:
            if not 251 <= b <= 253:
                raise ValueError("Invalid escape")
            body.append(b+2)
            esc = False
        elif b == 253:
            esc = True
        elif b >= 254:
            raise ValueError("Unexpected delimiter")
        else:
            body.append(b)
    if esc or len(body) < 3 or len(body) != body[1]+3 or body[0] != cmd or checksum(body[:-1]) != body[-1]:
        raise ValueError("Invalid reply")
    return bytes(body[2:-1])

def status(d):
    if d is None or len(d) != 19 or d[0] != 1:
        raise ValueError("Unexpected status schema")
    return dict(schema=d[0], armed=bool(d[1]&1), fresh=bool(d[1]&2),
                mouth_test=bool(d[1]&4), nose_test=bool(d[1]&8),
                expired=bool(d[1]&16), nose=d[2], manual_nose=d[3],
                level=d[4], manual_mask=f"{int.from_bytes(d[5:8],'big'):06X}",
                active_mask=f"{int.from_bytes(d[8:11],'big'):06X}",
                accepted=int.from_bytes(d[11:13],'little'),
                rejected=int.from_bytes(d[13:15],'little'),
                watchdogs=int.from_bytes(d[15:17],'little'),
                age_ms=int.from_bytes(d[17:19],'little'))

def require(condition, message):
    if not condition:
        raise RuntimeError(message)

class Link:
    def __init__(self, path):
        self.fd = os.open(path, os.O_RDWR | os.O_NOCTTY)
        try:
            fcntl.flock(self.fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
            self.old = termios.tcgetattr(self.fd)
            tty.setraw(self.fd)
            a = termios.tcgetattr(self.fd)
            a[4] = a[5] = termios.B115200
            a[2] |= termios.CLOCAL | termios.CREAD
            termios.tcsetattr(self.fd, termios.TCSANOW, a)
            time.sleep(.2)
            termios.tcflush(self.fd, termios.TCIOFLUSH)
        except BaseException:
            os.close(self.fd)
            raise
        self.latencies = []

    def close(self):
        try:
            termios.tcsetattr(self.fd, termios.TCSANOW, self.old)
        finally:
            os.close(self.fd)

    def call(self, cmd, data=b"", expect_nack=False):
        start = time.monotonic()
        wire = encode(cmd, data)
        while wire:
            wire = wire[os.write(self.fd, wire):]
        deadline = start + 1.0
        reply = bytearray()
        while time.monotonic() < deadline:
            if not select.select([self.fd], [], [], max(0, deadline-time.monotonic()))[0]:
                break
            b = os.read(self.fd, 1)
            if not b:
                raise RuntimeError("Serial disconnected")
            if b == b"\xff":
                reply.clear()
            if reply or b == b"\xff":
                reply.extend(b)
                if len(reply) > 46:
                    raise RuntimeError("Oversized response")
                if b == b"\xfe":
                    payload = decode(reply, cmd)
                    self.latencies.append((time.monotonic()-start)*1000)
                    require((payload is None) == expect_nack, f"Unexpected ACK/NACK for {cmd:02X}")
                    return payload
        raise TimeoutError(f"No response to {cmd:02X}")

    def ack(self, cmd, data=b""):
        require(self.call(cmd, data) == b"", f"Nonempty ACK {cmd:02X}")

    def state(self):
        return status(self.call(0x58))

def exercise(link, visual):
    link.ack(0x53, b"\x00")
    for mask in (0xF80000, 0x842100, 0x084210, 0):
        link.ack(0x44, mask.to_bytes(3, 'big'))
        require(link.state()['active_mask'] == f"{mask:06X}", "Manual mask mismatch")
        print(f"Mask {mask:06X}", flush=True)
        if visual:
            time.sleep(1.5)
    for color in range(8):
        link.ack(0x45, bytes((color,)))
        require(link.state()['nose'] == color, "Nose mismatch")
        if visual:
            print(f"Nose {color}", flush=True)
            time.sleep(.6)
    link.ack(0x45, b"\x00")
    link.ack(0x53, b"\x01")
    for i in range(50):
        t = time.monotonic()
        link.ack(0x56, bytes((i%5,)))
        s = link.state()
        require(s['armed'] and s['fresh'] and s['level'] == i%5, "Animation state mismatch")
        time.sleep(max(0, .04-(time.monotonic()-t)))
    count = link.state()['watchdogs']
    time.sleep(.4)
    s = link.state()
    require(s['expired'] and not s['armed'] and s['active_mask'] == '000000' and s['watchdogs'] == min(65535,count+1), "Watchdog failed")
    link.call(0x56, b"\x01", expect_nack=True)
    link.ack(0x53, b"\x01")
    link.ack(0x56, b"\x02")
    link.ack(0x53, b"\x00")
    require(not link.state()['armed'], "Disarm failed")
    link.ack(0x54)
    link.ack(0x55)
    require(link.state()['mouth_test'] and link.state()['nose_test'], "Nonblocking test not active")
    time.sleep(1.1)
    require(link.state()['active_mask'] == 'FFFFF0', "LED test mask mismatch")
    time.sleep(2.2)
    s = link.state()
    require(not s['mouth_test'] and not s['nose_test'], "LED test did not finish")
    link.call(0x4B, expect_nack=True)
    link.call(0x45, b"\x08", expect_nack=True)
    print("PASS: masks, nose, levels, watchdog, disarm, asynchronous tests, NACK", flush=True)

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default="/dev/ttyQboard2")
    parser.add_argument("--exercise", action="store_true", help="Change LEDs and test animation")
    parser.add_argument("--visual", action="store_true", help="Slow down manual patterns; requires --exercise")
    parser.add_argument("--self-test", action="store_true")
    args = parser.parse_args()
    if args.self_test:
        require(encode(0x40).hex() == "ff4000b9fe", "Checksum reference")
        require(decode(encode(0x44, bytes((253,254,255))),0x44) == bytes((253,254,255)), "Escaping")
        require(decode(bytes((255,254)),0x44) is None, "NACK")
        print("PASS Python wire codec")
        return
    if args.visual and not args.exercise:
        parser.error("--visual requires --exercise")
    link = Link(args.port)
    confirmed = False
    try:
        version = link.call(0x40)
        print("Board version:", version.hex())
        require(version == bytes((1,3)), "Expected QBoard2 ID 1 version 3; no write performed")
        confirmed = True
        print(json.dumps(link.state(), indent=2))
        if args.exercise:
            exercise(link, args.visual)
            print(json.dumps(link.state(), indent=2))
        print(f"Serial RTT: {len(link.latencies)} transactions, mean={sum(link.latencies)/len(link.latencies):.2f} ms, max={max(link.latencies):.2f} ms")
    finally:
        if confirmed and args.exercise:
            for cmd, data in ((0x53,b"\x00"), (0x44,b"\x00"*3), (0x45,b"\x00")):
                try:
                    link.ack(cmd,data)
                except Exception as exc:
                    print(f"Cleanup {cmd:02X}: {exc}")
        link.close()

if __name__ == "__main__":
    main()
