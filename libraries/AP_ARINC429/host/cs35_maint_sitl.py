#!/usr/bin/env python3
'''
AP_FLAKE8_CLEAN

SITL check of the cold-run and false-start pulses on labels 340, 342 and 344.

The peer is a local TCP server that records RS422-429-1C frames. It is not
an ECU and it does not run an engine. PWM is MAVLink RC override.
'''

import os
import socket
import struct
import subprocess
import sys
import tempfile
import threading
import time

STOP = 1
COLD_BIT = 1 << 3
FALS_BIT = 1 << 4
GROUND_BIT = 1 << 6
STOP_GROUND = STOP | GROUND_BIT
COLD_GROUND = STOP_GROUND | COLD_BIT
FALS_GROUND = STOP_GROUND | FALS_BIT
IDLE_GROUND = 3 | GROUND_BIT
LABELS = (0o340, 0o342, 0o344)


def bitrev(value):
    out = 0
    for _ in range(8):
        out = ((out << 1) | (value & 1)) & 0xFF
        value >>= 1
    return out


def apply_odd(word):
    word &= 0x7FFFFFFF
    x = word
    x ^= x >> 16
    x ^= x >> 8
    x ^= x >> 4
    x ^= x >> 2
    x ^= x >> 1
    if (x & 1) == 0:
        word |= 1 << 31
    return word


LABEL_WIRE = {label: bitrev(label) for label in LABELS}


class EcuSim(threading.Thread):
    def __init__(self, host, port):
        super().__init__(name="cs35-maint-ecu", daemon=True)
        self.host = host
        self.port = port
        self._halt = threading.Event()
        self.ready = threading.Event()
        self.error = None
        self._lock = threading.Lock()
        self.words = []
        self.rx_bytes = 0

    def halt(self):
        self._halt.set()

    def snapshot(self):
        with self._lock:
            return list(self.words)

    def run(self):
        sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        try:
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            sock.bind((self.host, self.port))
            sock.listen(1)
            sock.settimeout(0.5)
            self.ready.set()
            while not self._halt.is_set():
                try:
                    conn, _addr = sock.accept()
                except socket.timeout:
                    continue
                try:
                    conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                    self._read(conn)
                except OSError as exc:
                    self.error = exc
                finally:
                    try:
                        conn.close()
                    except OSError:
                        pass
        except OSError as exc:
            self.error = exc
            self.ready.set()
        finally:
            try:
                sock.close()
            except OSError:
                pass

    def _read(self, conn):
        conn.settimeout(0.2)
        buf = bytearray()
        while not self._halt.is_set():
            try:
                data = conn.recv(4096)
            except socket.timeout:
                continue
            except OSError:
                return
            if not data:
                return
            self.rx_bytes += len(data)
            buf += data
            self._pull(buf)
            if len(buf) > 4096:
                del buf[:-5]

    def _pull(self, buf):
        now = time.monotonic()
        idx = 0
        found = []
        while idx + 5 <= len(buf):
            if buf[idx] != 0xC0:
                idx += 1
                continue
            raw = struct.unpack_from("<I", buf, idx + 1)[0]
            logical = (raw & 0xFFFFFF00) | bitrev(raw & 0xFF)
            label = logical & 0xFF
            if label not in LABEL_WIRE or LABEL_WIRE[label] != (raw & 0xFF):
                idx += 1
                continue
            if apply_odd(logical) != logical:
                idx += 1
                continue
            data = (logical >> 13) & 0xFFFF
            found.append((now, label, data))
            idx += 5
        if idx:
            del buf[:idx]
        if found:
            with self._lock:
                self.words.extend(found)


class Overrides(object):
    def __init__(self, mav):
        self.mav = mav
        self.pwm = [1500] * 8 + [1000, 1000]
        self._last = 0.0

    def set_pwm(self, channel, pwm):
        self.pwm[channel - 1] = pwm
        self.send(force=True)

    def set_many(self, pairs):
        for channel, pwm in pairs:
            self.pwm[channel - 1] = pwm
        self.send(force=True)

    def send(self, force=False):
        now = time.monotonic()
        if not force and (now - self._last) < 0.05:
            return
        self._last = now
        pwm = self.pwm
        # Channels 11..18 stay 0, which means "do not override".
        self.mav.mav.rc_channels_override_send(
            self.mav.target_system,
            self.mav.target_component,
            pwm[0], pwm[1], pwm[2], pwm[3], pwm[4], pwm[5], pwm[6], pwm[7],
            pwm[8], pwm[9], 0, 0, 0, 0, 0, 0, 0, 0,
        )


def nap(overrides, seconds):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        overrides.send()
        time.sleep(0.05)


def set_param(mav, name, value, overrides=None):
    deadline = time.monotonic() + 5
    while time.monotonic() < deadline:
        if overrides is not None:
            overrides.send()
        mav.mav.param_set_send(
            mav.target_system,
            mav.target_component,
            name.encode("utf-8"),
            float(value),
            9,
        )
        msg = mav.recv_match(type="PARAM_VALUE", blocking=True, timeout=0.5)
        if msg is None:
            continue
        got = msg.param_id
        if isinstance(got, bytes):
            got = got.split(b"\x00", 1)[0].decode("ascii", "replace")
        else:
            got = str(got).split("\x00", 1)[0]
        if got == name and abs(float(msg.param_value) - float(value)) < 0.01:
            return
    raise RuntimeError("param %s did not accept %s" % (name, value))


def wait_words(ecu, predicate, timeout, what, overrides=None):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if overrides is not None:
            overrides.send()
        words = ecu.snapshot()
        if predicate(words):
            return words
        time.sleep(0.02)
    raise RuntimeError(what)


def label_words(words, t0, t1, label=0o340):
    return [item for item in words if item[1] == label and t0 <= item[0] < t1]


def assert_same_three(words, t0, t1):
    by_label = {}
    for label in LABELS:
        by_label[label] = [item[2] for item in label_words(words, t0, t1, label)]
        if len(by_label[label]) < 2:
            raise RuntimeError("label %o has %d words in the window" % (label, len(by_label[label])))
    if by_label[0o340] != by_label[0o342] or by_label[0o340] != by_label[0o344]:
        raise RuntimeError("340/342/344 diverged: %s" % by_label)
    return by_label[0o340]


def assert_bits_clear(values, what):
    for data in values:
        if data & (COLD_BIT | FALS_BIT):
            raise RuntimeError("%s saw data %d" % (what, data))


def assert_pulse(values, bit, what):
    high = [data for data in values if data & bit]
    if len(high) < 2:
        raise RuntimeError("%s saw %d high words, values %s" % (what, len(high), values))
    for data in high:
        if (data & (COLD_BIT | FALS_BIT)) != bit:
            raise RuntimeError("%s mixed bits in %d" % (what, data))
        if (data & 7) != STOP:
            raise RuntimeError("%s pulsed while mode was %d" % (what, data & 7))
    if (values[0] & bit) != 0 or (values[-1] & bit) != 0:
        raise RuntimeError("%s did not return to 0: %s" % (what, values))
    # The 1s are one run, not a repeat while the switch stays high.
    seen_high = False
    seen_low_after = False
    for data in values:
        if data & bit:
            if seen_low_after:
                raise RuntimeError("%s repeated: %s" % (what, values))
            seen_high = True
        elif seen_high:
            seen_low_after = True
    return high[0]


def run_check(args):
    from pymavlink import mavutil

    ecu = EcuSim(args.ecu_host, args.ecu_port)
    ecu.start()
    if not ecu.ready.wait(2.0):
        raise RuntimeError("ECU socket did not open")
    if ecu.error is not None:
        raise RuntimeError("ECU socket failed: %s" % ecu.error)

    tmp = tempfile.mkdtemp(prefix="a429-maint-")
    log_path = os.path.join(tmp, "sitl.log")
    sitl_log = open(log_path, "w", encoding="utf-8")
    cmd = [
        args.bin,
        "--model", "heli",
        "--speedup", "1",
        "--defaults", args.defaults,
        "-w",
        "--serial0", "tcp:%d:wait" % args.mav_port,
        "--home", "-35.363261,149.165230,584,353",
    ]
    sitl = subprocess.Popen(
        ["stdbuf", "-oL", "-eL"] + cmd,
        cwd=tmp,
        stdout=sitl_log,
        stderr=subprocess.STDOUT,
    )
    overrides = None
    report = {"tmp": tmp}
    try:
        time.sleep(1.0)
        mav = mavutil.mavlink_connection(
            "tcp:%s:%d" % (args.ecu_host, args.mav_port),
            source_system=255,
        )
        hb = mav.wait_heartbeat(timeout=60)
        if hb is None:
            raise RuntimeError("no heartbeat from heli SITL")
        overrides = Overrides(mav)
        # Engine channel 6 low. Maintenance channels already high, so
        # assigning them must not count as an edge.
        overrides.pwm[5] = 1000
        overrides.pwm[8] = 2000
        overrides.pwm[9] = 2000
        overrides.send(force=True)
        nap(overrides, 0.3)
        set_param(mav, "A429_ENABLE", 1, overrides)
        set_param(mav, "A429_FRAME", 2, overrides)
        set_param(mav, "A429_IP0", 127, overrides)
        set_param(mav, "A429_IP1", 0, overrides)
        set_param(mav, "A429_IP2", 0, overrides)
        set_param(mav, "A429_IP3", 1, overrides)
        set_param(mav, "A429_REM_PORT", args.ecu_port, overrides)
        set_param(mav, "A429_ENG_CH", 6, overrides)
        set_param(mav, "A429_COLD_CH", 0, overrides)
        set_param(mav, "A429_FALS_CH", 0, overrides)
        set_param(mav, "A429_TLM_HZ", 10, overrides)

        def have_stop(words):
            recent = label_words(words, time.monotonic() - 0.25, time.monotonic() + 1)
            return len(recent) >= 4 and all(data == STOP_GROUND for _t, _label, data in recent)

        wait_words(
            ecu, have_stop, 20,
            "stop plus on-ground (data 65) was not sent; rx=%d" % ecu.rx_bytes,
            overrides,
        )

        mark = time.monotonic()
        set_param(mav, "A429_COLD_CH", 9, overrides)
        nap(overrides, 0.30)
        boot = assert_same_three(ecu.snapshot(), mark, time.monotonic())
        assert_bits_clear(boot, "COLD_CH enabled while high")
        report["boot_high"] = boot[-1]

        overrides.set_pwm(9, 1000)
        nap(overrides, 0.20)
        mark = time.monotonic()
        overrides.set_pwm(9, 2000)
        nap(overrides, 0.40)
        cold = assert_same_three(ecu.snapshot(), mark - 0.05, time.monotonic())
        cold_data = assert_pulse(cold, COLD_BIT, "cold-run")
        if cold_data != COLD_GROUND:
            raise RuntimeError("cold-run data %d, want %d" % (cold_data, COLD_GROUND))
        report["cold_pulse"] = cold_data
        report["cold_values"] = cold

        mark = time.monotonic()
        nap(overrides, 0.30)
        held = assert_same_three(ecu.snapshot(), mark, time.monotonic())
        assert_bits_clear(held, "cold-run held high")
        report["cold_held"] = held[-1]

        overrides.set_many(((9, 1000), (10, 1000)))
        nap(overrides, 0.20)
        set_param(mav, "A429_FALS_CH", 10, overrides)
        nap(overrides, 0.20)
        mark = time.monotonic()
        overrides.set_many(((9, 2000), (10, 2000)))
        nap(overrides, 0.30)
        both = assert_same_three(ecu.snapshot(), mark - 0.05, time.monotonic())
        assert_bits_clear(both, "both switches rising")
        report["both"] = both[-1]

        overrides.set_many(((9, 1000), (10, 1000)))
        nap(overrides, 0.20)
        mark = time.monotonic()
        overrides.set_pwm(10, 2000)
        nap(overrides, 0.40)
        fals = assert_same_three(ecu.snapshot(), mark - 0.05, time.monotonic())
        fals_data = assert_pulse(fals, FALS_BIT, "false-start")
        if fals_data != FALS_GROUND:
            raise RuntimeError("false-start data %d, want %d" % (fals_data, FALS_GROUND))
        report["false_pulse"] = fals_data
        report["false_values"] = fals

        overrides.set_pwm(10, 1000)
        nap(overrides, 0.20)
        overrides.set_pwm(6, 2000)
        nap(overrides, 0.20)
        mark = time.monotonic()
        overrides.set_pwm(10, 2000)
        nap(overrides, 0.30)
        idle = assert_same_three(ecu.snapshot(), mark - 0.05, time.monotonic())
        if any(data != IDLE_GROUND for data in idle):
            raise RuntimeError("engine run did not stay idle without a maintenance bit: %s" % idle)
        report["idle"] = idle[-1]

        overrides.set_pwm(6, 1000)
        nap(overrides, 0.20)
        mark = time.monotonic()
        nap(overrides, 0.25)
        back = assert_same_three(ecu.snapshot(), mark, time.monotonic())
        assert_bits_clear(back, "stop with false-start still high")
        report["stop_again"] = back[-1]
        report["ecu_rx_bytes"] = ecu.rx_bytes
        return report
    except Exception:
        sitl_log.flush()
        try:
            with open(log_path, "r", encoding="utf-8", errors="replace") as logf:
                tail = logf.readlines()[-40:]
        except OSError:
            tail = []
        sys.stderr.write("".join(tail))
        if ecu.words:
            sys.stderr.write("last words %s\n" % ecu.snapshot()[-12:])
        raise
    finally:
        ecu.halt()
        ecu.join(timeout=2)
        if sitl.poll() is None:
            sitl.terminate()
            try:
                sitl.wait(timeout=5)
            except subprocess.TimeoutExpired:
                sitl.kill()
        sitl_log.close()


def main():
    import argparse

    parser = argparse.ArgumentParser(description="SITL check for cold-run and false-start pulses")
    root = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
    parser.add_argument("--bin", default=os.path.join(root, "build", "sitl", "bin", "arducopter-heli"))
    parser.add_argument("--defaults", default=os.path.join(root, "Tools", "autotest", "default_params", "copter-heli.parm"))
    parser.add_argument("--ecu-host", default="127.0.0.1")
    parser.add_argument("--ecu-port", type=int, default=8892)
    parser.add_argument("--mav-port", type=int, default=5770)
    args = parser.parse_args()
    if not os.path.isfile(args.bin):
        print("missing SITL binary %s" % args.bin, file=sys.stderr)
        return 2
    try:
        report = run_check(args)
    except Exception as exc:
        print("FAIL: %s" % exc, file=sys.stderr)
        return 1
    print("SITL maintenance words, not an engine test")
    print("  boot-high data %d" % report["boot_high"])
    print("  cold-run pulse data %d values %s" % (report["cold_pulse"], report["cold_values"]))
    print("  cold-run held data %d" % report["cold_held"])
    print("  both-switches data %d" % report["both"])
    print("  false-start pulse data %d values %s" % (report["false_pulse"], report["false_values"]))
    print("  engine-run idle data %d" % report["idle"])
    print("  stop with switch held data %d" % report["stop_again"])
    print("  ecu rx bytes %d" % report["ecu_rx_bytes"])
    print("  workdir %s" % report["tmp"])
    return 0


if __name__ == "__main__":
    sys.exit(main())
