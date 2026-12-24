"""Standalone qualification tool for the Qbo ReSpeaker XVF3800."""

import argparse
import math
import statistics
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
    "LED_RING_COLOR": (20, 19, "12I"),
}
LED_WRITES = {"LED_EFFECT", "LED_COLOR", "LED_BRIGHTNESS", "LED_SPEED",
              "LED_RING_COLOR"}


class Probe:
    """USB control transport with bounded retries and LED-only writes."""

    def __init__(self, dev):
        self.dev = dev
        self.read_retries = 0

    def read(self, name):
        resid, cmd, fmt = PARAMETERS[name]
        fmt = "<" + fmt
        length = struct.calcsize(fmt) + 1
        for _ in range(5):
            raw = bytes(self.dev.ctrl_transfer(
                0xC0, 0, 0x80 | cmd, resid, length, timeout=250))
            if raw and raw[0] == 0x40:
                self.read_retries += 1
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

    def write_led(self, name, value, *, verbose=True):
        if name not in LED_WRITES:
            raise ValueError(f"Commande d'ecriture interdite : {name}")
        if name == "LED_EFFECT" and not 0 <= value <= 5:
            raise ValueError("Effet LED invalide")
        if name == "LED_COLOR" and not 0 <= value <= 0xFFFFFF:
            raise ValueError("Couleur RGB invalide")
        if name in {"LED_BRIGHTNESS", "LED_SPEED"} and not 0 <= value <= 255:
            raise ValueError(f"{name}: valeur uint8 invalide")
        if name == "LED_RING_COLOR":
            if (not isinstance(value, (tuple, list)) or len(value) != 12
                    or any(type(color) is not int or not 0 <= color <= 0xFFFFFF
                           for color in value)):
                raise ValueError("Anneau LED: 12 couleurs RGB attendues")
            expected = tuple(value)
        else:
            expected = (value,)
        self.check_mute()
        resid, cmd, fmt = PARAMETERS[name]
        payload = struct.pack("<" + fmt, *expected)
        written = self.dev.ctrl_transfer(
            0x40, 0, cmd, resid, payload, timeout=250)
        if written != len(payload):
            raise RuntimeError(f"{name}: ecriture incomplete")
        time.sleep(0.030)
        actual = self.read(name)
        # A read-back can lag behind a completed USB OUT transfer.
        # Re-read only, never silently repeat the write.
        for delay in (0.100, 0.250):
            if actual == expected:
                break
            time.sleep(delay)
            actual = self.read(name)
        if actual != expected:
            wanted = expected if name == "LED_RING_COLOR" else expected[0]
            received = actual if name == "LED_RING_COLOR" else actual[0]
            raise RuntimeError(f"{name}: attendu={wanted}, lu={received}")
        shown = (" ".join(f"0x{color:06X}" for color in actual)
                 if name == "LED_RING_COLOR" else actual[0])
        if verbose:
            print(f"{name} = {shown} | OK", flush=True)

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


    def led_ring(self):
        """Qualify the twelve independent RGB addresses without assuming orientation."""
        self.check_mute()
        original_effect = self.read("LED_EFFECT")[0]
        original_ring = self.read("LED_RING_COLOR")
        print(f"Configuration initiale: effet={original_effect}, "
              f"anneau={original_ring}", flush=True)
        try:
            print("TEST 1 : ANNEAU ETEINT", flush=True)
            self.write_led("LED_RING_COLOR", (0,) * 12)
            self.write_led("LED_EFFECT", 5)
            self.hold(2)

            print("TEST 2 : ADRESSAGE INDIVIDUEL (12 LED)", flush=True)
            for index in range(12):
                colors = [0] * 12
                colors[index] = 0x303030
                print(f"LED index {index:02d}", flush=True)
                self.write_led("LED_RING_COLOR", colors)
                self.hold(3)

            print("TEST 3 : MOTIF RGB REPETE", flush=True)
            self.write_led("LED_RING_COLOR", (0x400000, 0x004000, 0x000040) * 4)
            self.hold(5)
        finally:
            print("RESTAURATION CONFIGURATION INITIALE", flush=True)
            try:
                self.write_led("LED_RING_COLOR", original_ring)
                self.write_led("LED_EFFECT", original_effect)
            except Exception as exc:
                print(f"Restauration impossible : {exc}", file=sys.stderr)
                raise
            print("Configuration initiale restauree")


    def measure_coexistence(self, label, animate=False):
        """Measure 200 scheduled DoA reads in 20 s; skip expired slots."""
        print(f"\n=== {label} : 20 s ===", flush=True)
        print("0-10 s : parler devant (90 deg), avec des pauses", flush=True)
        start = time.monotonic()
        initial_retries = self.read_retries
        times = []
        latencies = []
        errors_by_half = [[], []]
        frames = skipped = errors = 0
        try:
            for slot in range(200):
                deadline = start + slot * 0.1
                time.sleep(max(0, deadline - time.monotonic()))
                if slot == 100:
                    print("10-20 s : parler a droite (180 deg), avec des pauses", flush=True)
                if time.monotonic() >= deadline + 0.1:
                    skipped += 1
                    continue
                try:
                    if animate and slot % 5 == 0:
                        colors = [0] * 12
                        colors[(slot // 5) % 12] = 0x004000
                        self.write_led("LED_RING_COLOR", colors, verbose=False)
                        frames += 1
                    else:
                        self.check_mute()
                    before = time.monotonic()
                    angle, vad = self.read("DOA_VALUE")
                    after = time.monotonic()
                    if not (0 <= angle < 360 and vad in (0, 1)):
                        raise RuntimeError(f"DOA_VALUE invalide : {(angle, vad)}")
                    times.append(after)
                    latencies.append((after - before) * 1000)
                    if vad:
                        target = 90 if slot < 100 else 180
                        errors_by_half[slot // 100].append(abs((angle - target + 180) % 360 - 180))
                except Exception:
                    errors += 1
                    raise
                if (slot + 1) % 50 == 0:
                    print(f"{slot + 1}/200 | DoA={angle:3d} | VAD={vad} | "
                          f"OK={len(times)} | LED={frames}", flush=True)
            time.sleep(max(0, start + 20 - time.monotonic()))
        finally:
            elapsed = time.monotonic() - start
            ordered = sorted(latencies)
            p95 = ordered[math.ceil(0.95 * len(ordered)) - 1] if ordered else 0
            gaps = [(b - a) * 1000 for a, b in zip(times, times[1:])]
            print(f"RESULTAT {label} : {len(times)}/200 | "
                  f"{len(times) / max(elapsed, 1e-9):.2f} Hz | "
                  f"erreurs={errors} | creneaux manques={skipped} | "
                  f"retries={self.read_retries - initial_retries} | LED={frames}", flush=True)
            print(f"Duree={elapsed:.2f} s | Lecture P95={p95:.2f} ms "
                  f"(temporisation incluse) | Intervalle max={max(gaps, default=0):.2f} ms", flush=True)
            for target, values in zip((90, 180), errors_by_half):
                median = f"{statistics.median(values):.1f} deg" if values else "N/A"
                print(f"Cible {target} deg | VAD actif={len(values)} | "
                      f"erreur mediane={median}", flush=True)
        return len(times), frames, skipped

    def led_doa(self):
        """Compare native DoA, rainbow and host-driven ring on one USB handle."""
        self.check_mute()
        original_effect = self.read("LED_EFFECT")[0]
        original_ring = self.read("LED_RING_COLOR")
        print(f"Configuration initiale: effet={original_effect}, anneau={original_ring}", flush=True)
        print("3 phases de 20 s, lecture DoA 10 Hz, animation USB 2 Hz en mode 5.", flush=True)
        try:
            self.write_led("LED_EFFECT", 4)
            self.measure_coexistence("DOA NATIF")
            self.write_led("LED_EFFECT", 2)
            self.measure_coexistence("ARC-EN-CIEL NATIF")
            self.write_led("LED_RING_COLOR", (0,) * 12)
            self.write_led("LED_EFFECT", 5)
            self.measure_coexistence("ANNEAU PERSONNALISE", animate=True)
        finally:
            print("RESTAURATION CONFIGURATION INITIALE", flush=True)
            try:
                self.write_led("LED_RING_COLOR", original_ring)
                self.write_led("LED_EFFECT", original_effect)
            except Exception as exc:
                print(f"Restauration impossible : {exc}", file=sys.stderr)
                raise
            print("Configuration initiale restauree")


def main(argv=None):
    """Run a single explicitly selected test; no ROS node or audio stream."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("test", choices=("status", "led-basic", "led-effects", "led-ring", "led-doa"))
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
        elif args.test == "led-effects":
            probe.led_effects()
        elif args.test == "led-ring":
            probe.led_ring()
        else:
            probe.led_doa()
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
