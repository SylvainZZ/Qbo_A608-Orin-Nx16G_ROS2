"""Standalone qualification tool for the Qbo ReSpeaker XVF3800."""

import argparse
import struct
import sys
import time

PARAMETERS = {
    "VERSION": (48, 0, "3B"),
    "GPO_READ_VALUES": (20, 0, "5B"),
    "DOA_VALUE": (20, 18, "2H"),
    "LED_EFFECT": (20, 12, "B"),
    "LED_BRIGHTNESS": (20, 13, "B"),
    "LED_SPEED": (20, 15, "B"),
    "LED_COLOR": (20, 16, "I"),
}
LED_WRITES = {"LED_EFFECT", "LED_COLOR", "LED_BRIGHTNESS", "LED_SPEED"}


class Probe:
    """USB control transport with bounded retries and LED-only writes."""

    def __init__(self, dev):
        self.dev = dev

    def read(self, name):
        resid, cmd, fmt = PARAMETERS[name]
        fmt = "<" + fmt
        length = struct.calcsize(fmt) + 1
        for _ in range(5):
            raw = bytes(self.dev.ctrl_transfer(
                0xC0, 0, 0x80 | cmd, resid, length, timeout=250))
            if raw and raw[0] == 0x40:
                time.sleep(0.020)
                continue
            if len(raw) != length or raw[0] != 0:
                raise RuntimeError(f"{name}: reponse invalide {list(raw)}")
            time.sleep(0.020)
            return struct.unpack(fmt, raw[1:])
        raise RuntimeError(f"{name}: nombre maximal de retries atteint")

    def check_mute(self):
        if self.read("GPO_READ_VALUES")[1] != 0:
            raise RuntimeError("Mute actif ou invalide : ecriture LED interdite")

    def write_led(self, name, value):
        if name not in LED_WRITES:
            raise ValueError(f"Commande d'ecriture interdite : {name}")
        if name == "LED_EFFECT" and not 0 <= value <= 5:
            raise ValueError("Effet LED invalide")
        if name == "LED_COLOR" and not 0 <= value <= 0xFFFFFF:
            raise ValueError("Couleur RGB invalide")
        if name in {"LED_BRIGHTNESS", "LED_SPEED"} and not 0 <= value <= 255:
            raise ValueError(f"{name}: valeur uint8 invalide")
        self.check_mute()
        resid, cmd, fmt = PARAMETERS[name]
        payload = struct.pack("<" + fmt, value)
        written = self.dev.ctrl_transfer(
            0x40, 0, cmd, resid, payload, timeout=250)
        if written != len(payload):
            raise RuntimeError(f"{name}: ecriture incomplete")
        time.sleep(0.030)
        actual = self.read(name)[0]
        # A read-back can lag behind a completed USB OUT transfer.
        # Re-read only, never silently repeat the write.
        for delay in (0.100, 0.250):
            if actual == value:
                break
            time.sleep(delay)
            actual = self.read(name)[0]
        if actual != value:
            raise RuntimeError(f"{name}: attendu={value}, lu={actual}")
        print(f"{name} = {actual} | OK", flush=True)

    def hold(self, seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            self.check_mute()
            time.sleep(max(0, min(0.25, deadline - time.monotonic())))

    def status(self):
        for name in PARAMETERS:
            print(f"{name:20s}: {self.read(name)}")

    def led_basic(self):
        self.check_mute()
        original_effect = self.read("LED_EFFECT")[0]
        original_color = self.read("LED_COLOR")[0]
        print(f"Configuration initiale: effet={original_effect}, "
              f"couleur=0x{original_color:06x}")
        try:
            print("TEST 1 : EXTINCTION", flush=True)
            self.write_led("LED_EFFECT", 0)
            self.hold(4)
            for i, (name, color) in enumerate((
                    ("ROUGE", 0x400000), ("VERT", 0x004000),
                    ("BLEU", 0x000040)), start=2):
                print(f"TEST {i} : {name}", flush=True)
                self.write_led("LED_COLOR", color)
                if i == 2:
                    self.write_led("LED_EFFECT", 3)
                self.hold(4)
        finally:
            print("RESTAURATION CONFIGURATION INITIALE", flush=True)
            # Never override a physical mute or write when it is unknown.
            try:
                self.check_mute()
                self.write_led("LED_COLOR", original_color)
                self.write_led("LED_EFFECT", original_effect)
            except Exception as exc:
                print(f"Restauration impossible : {exc}", file=sys.stderr)
                raise
            print("Configuration initiale restauree")


    def led_effects(self):
        """Qualify native effects, changing one setting at a time."""
        self.check_mute()
        names = ("LED_COLOR", "LED_BRIGHTNESS", "LED_SPEED", "LED_EFFECT")
        original = {name: self.read(name)[0] for name in names}
        print(f"Configuration initiale: {original}", flush=True)
        try:
            print("TEST 1 : RESPIRATION ORANGE - exemple Seeed", flush=True)
            self.write_led("LED_EFFECT", 1)
            self.write_led("LED_COLOR", 0xFF8800)
            self.write_led("LED_SPEED", 1)
            self.write_led("LED_BRIGHTNESS", 255)
            self.hold(8)

            print("TEST 2 : RESPIRATION ORANGE - luminosite 96", flush=True)
            self.write_led("LED_BRIGHTNESS", 96)
            self.hold(8)

            print("TEST 3 : ARC-EN-CIEL - vitesse 4", flush=True)
            self.write_led("LED_EFFECT", 2)
            self.write_led("LED_SPEED", 4)
            self.hold(8)

            print("TEST 4 : ARC-EN-CIEL - vitesse 8", flush=True)
            self.write_led("LED_SPEED", 8)
            self.hold(8)
        finally:
            print("RESTAURATION CONFIGURATION INITIALE", flush=True)
            try:
                for name in names:
                    self.write_led(name, original[name])
            except Exception as exc:
                print(f"Restauration impossible : {exc}", file=sys.stderr)
                raise
            print("Configuration initiale restauree")


def main(argv=None):
    """Run a single explicitly selected test; no ROS node or audio stream."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("test", choices=("status", "led-basic", "led-effects"))
    args = parser.parse_args(argv)
    dev = None
    try:
        import usb.core
        import usb.util

        devices = list(usb.core.find(find_all=True, idVendor=0x2886, idProduct=0x001A))
        if len(devices) != 1:
            raise RuntimeError(f"Un seul ReSpeaker attendu, trouve: {len(devices)}")
        dev = devices[0]
        probe = Probe(dev)
        if args.test == "status":
            probe.status()
        elif args.test == "led-basic":
            probe.led_basic()
        else:
            probe.led_effects()
        return 0
    except KeyboardInterrupt:
        print("Test interrompu", file=sys.stderr)
        return 130
    except Exception as exc:
        print(f"ERROR : {exc}", file=sys.stderr)
        return 1
    finally:
        if dev is not None:
            usb.util.dispose_resources(dev)


if __name__ == "__main__":
    sys.exit(main())
