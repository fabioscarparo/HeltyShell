#!/usr/bin/env python3
"""Tests for HeltyShell against a Helty Flow unit simulated on a pseudo-terminal (pty).

Neither the unit nor the adapter is needed: the shell talks to a simulated Modbus
slave that answers like a Helty Flow40/Flow120 (Green or Blue PCB) and, on request,
corrupts its responses. State and log files go to a temporary directory, the real
ones are never touched.

    python3 -m unittest -v test_helty_shell
"""

import contextlib
import errno
import io
import os
import select
import signal
import struct
import tempfile
import threading
import unittest
from typing import Optional
from unittest import mock

import helty_shell as hs

hs._COLOR = False    # output without ANSI sequences, to compare it as text


class Flow40:
    """Simulated Modbus RTU slave that answers like a Helty Flow unit, served by a thread on a pty.

    Supports Green PCB (default), Blue PCB, or minimal register sets (pcb=None).
    Handles FC 03, 04 and 06; a register missing from hr or ir produces exception 2.
    """

    def __init__(self, slave: int = 2, pcb: Optional[str] = hs.PCB_GREEN):
        """Creates the pty, sets the registers of a unit that is off and has no alarms, starts the thread."""
        self.slave = slave
        self.hr = {1000: 0}
        if pcb == hs.PCB_GREEN:
            self.hr.update({
                1051: 20,       # manual free-cooling timer (min)
                1060: 0,        # ConfigStatus bitmask
                1063: 0,        # Power LED intensity (Elite)
                1064: 0,        # Light timer (Elite)
                1070: 0xFF74,   # -14.0 °C Heater ON
                1072: 30,       # +3.0 °C Heater OFF
            })
        elif pcb == hs.PCB_BLUE:
            self.hr.update({
                1051: 20,       # manual free-cooling timer (min)
                1070: 0xFF74,   # -14.0 °C Heater ON
                1072: 30,       # +3.0 °C Heater OFF
                1085: 0,        # sensors active
                1096: 0,        # panel LED on
                1100: 0,        # filter reset command register
                1101: 1,        # free-cooling auto
                1117: slave,    # Modbus slave ID
            })
        self.ir = {a: 0 for a in range(1000, 1021)}
        self.ir.update({
            1000: 215,
            1001: 0xFFE2,
            1004: 400,
            1006: 0x5000,
            1010: 2197,
            1012: 117,
            1013: 0x1102,
            1020: 2197,
        })
        self.garble = 0          # number of responses to send with a wrong CRC
        self.noise = 0           # number of responses to prefix with a stray 0x00 byte
        self.writes = []         # (register, value) of every accepted FC 06, in order
        self.on_write = None     # called when an FC 06 arrives, before the response
        # the slave side stays open here too, so reads from the master do not fail with EIO
        # when the shell closes and reopens the port
        self.master, self._slave_fd = os.openpty()
        self.path = os.ttyname(self._slave_fd)
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._serve, daemon=True)
        self._thread.start()

    def close(self) -> None:
        """Stops the thread and closes both sides of the pty."""
        self._stop.set()
        self._thread.join()
        os.close(self.master)
        os.close(self._slave_fd)

    def _serve(self) -> None:
        """Reads requests from the master side and answers the valid ones addressed to self.slave.

        On a wrong CRC it drops one byte and tries again, to resynchronise on the frame.
        """
        buf = bytearray()
        while not self._stop.is_set():
            if not select.select([self.master], [], [], 0.05)[0]:
                continue
            buf += os.read(self.master, 256)
            while len(buf) >= 8:             # FC 03, 04 and 06 requests are 8 bytes long
                frame = bytes(buf[:8])
                if hs.crc16(frame[:6]) != frame[6] | (frame[7] << 8):
                    del buf[0]
                    continue
                del buf[:8]
                if frame[0] == self.slave:
                    os.write(self.master, self._answer(frame))

    def _answer(self, frame: bytes) -> bytes:
        """Builds the response to a valid request and applies the requested disturbances (garble, noise)."""
        fc = frame[1]
        addr, val = struct.unpack(">HH", frame[2:6])
        if fc in (3, 4):
            regs = self.hr if fc == 3 else self.ir
            if all(a in regs for a in range(addr, addr + val)):
                data = b"".join(struct.pack(">H", regs[a]) for a in range(addr, addr + val))
                pdu = bytes([fc, len(data)]) + data
            else:
                pdu = bytes([fc | 0x80, 2])
        elif fc == 6 and addr in self.hr:
            if self.on_write:
                self.on_write()
            self.hr[addr] = val
            self.writes.append((addr, val))
            pdu = frame[1:6]
        else:
            pdu = bytes([fc | 0x80, 2 if fc == 6 else 1])
        out = hs.with_crc(bytes([self.slave]) + pdu)
        if self.garble:
            self.garble -= 1
            out = out[:-1] + bytes([out[-1] ^ 0xFF])
        if self.noise:
            self.noise -= 1
            out = b"\x00" + out
        return out


class ShellTestCase(unittest.TestCase):
    """Base of the tests: simulated Flow40, temporary state and log files, shorter bus listening."""

    def setUp(self):
        """Prepares a temporary directory for state and log, shortens bus listening and starts the Flow40."""
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.tmp = tmp.name
        for name, value in (("STATE_FILE", os.path.join(tmp.name, "state.json")),
                            ("WRITE_LOG", os.path.join(tmp.name, "writes.log")),
                            ("BUS_LISTEN_OPEN", 0.05),
                            ("BUS_LISTEN_WRITE", 0.05)):
            patcher = mock.patch.object(hs, name, value)
            patcher.start()
            self.addCleanup(patcher.stop)
        # On a pty, tcdrain waits until the simulator thread has read the request, and
        # older Python versions keep the GIL during that wait: the two threads would
        # deadlock. The bytes are already in the pty buffer, so skipping it changes nothing.
        patcher = mock.patch.object(hs.termios, "tcdrain", lambda fd: None)
        patcher.start()
        self.addCleanup(patcher.stop)
        self.unit = Flow40()
        self.addCleanup(self.unit.close)

    def run_cmd(self, *argv, stdin="", port=True):
        """Runs main() like './helty --port <pty> argv...' and returns (exit code, output).

        stdin provides the answers to confirmations. With port=False the port is not
        given and the shell picks it by itself.
        """
        out = io.StringIO()
        prefix = ["--port", self.unit.path] if port else []
        with mock.patch("sys.stdin", io.StringIO(stdin)), contextlib.redirect_stdout(out):
            rc = hs.main([*prefix, *argv])
        return rc, out.getvalue()

    def shell(self, *argv, open_port=True):
        """Creates a HeltyShell on the pty; with open_port the port is already open, as after start-up."""
        sh = hs.HeltyShell(hs.parse_args(["--port", self.unit.path, *argv]))
        if open_port:
            with contextlib.redirect_stdout(io.StringIO()):
                self.assertTrue(sh.open_port(quiet=True))
        self.addCleanup(sh.close_port)
        return sh

    def onecmd(self, sh, line):
        """Runs one line in shell sh with an empty stdin and returns the output."""
        out = io.StringIO()
        with mock.patch("sys.stdin", io.StringIO("")), contextlib.redirect_stdout(out):
            sh.onecmd(line)
        return out.getvalue()

    def interactive(self, lines, sh=None):
        """Runs cmdloop as from a terminal with the given lines and returns the output.

        A KeyboardInterrupt item in lines simulates Ctrl+C at the prompt. readline is
        not configured, so the real history is left alone.
        """
        sh = sh or self.shell(open_port=False)
        out = io.StringIO()
        with mock.patch.object(hs, "_setup_readline"), \
                mock.patch("builtins.input", side_effect=lines), \
                contextlib.redirect_stdout(out):
            sh.cmdloop()
        return out.getvalue()


class TestReadings(ShellTestCase):
    """Protocol and basic readings."""

    def test_crc_known_vector(self):
        """The CRC of 01 03 00 00 00 0A is C5 CD, the Modbus reference value."""
        self.assertEqual(hs.with_crc(bytes.fromhex("01030000000A"))[-2:], bytes.fromhex("C5CD"))

    def test_status(self):
        """'status' identifies the unit, shows signed temperatures, air counters and no alarms, hiding unfitted sensors."""
        rc, out = self.run_cmd("status")
        self.assertEqual(rc, 0, out)
        self.assertIn("Helty Flow (Flow40 / Flow120)", out)
        self.assertIn("21.5 °C", out)
        self.assertIn("-3.0 °C", out)
        self.assertIn("21970 m³", out)
        self.assertIn("none", out)
        self.assertNotIn("Humidity", out)
        self.assertNotIn("CO2", out)
        self.assertNotIn("VOC", out)

    def test_status_with_sensors_and_operational_flags(self):
        """Fitted sensors and Free-cooling/Free-heating/Auto-FC flags appear in status without triggering alarms."""
        self.unit.ir.update({
            1004: 523,
            1005: 640,
            1006: hs.FLAG_FREE_HEATING | hs.FLAG_FREE_COOLING | hs.FLAG_AUTO_FC,
            1015: 115,
        })
        rc, out = self.run_cmd("status")
        self.assertEqual(rc, 0, out)
        self.assertIn("52.3 %", out)
        self.assertIn("640 ppm", out)
        self.assertIn("115", out)
        self.assertIn("Free-heating, Free-cooling, Auto free-cooling", out)
        self.assertIn("Alarms", out)
        self.assertIn("none", out)
        self.assertNotIn("unknown bits", out)

    def test_alarms_separates_real_alarms_from_status_flags(self):
        """Operational flags (0x0800, 0x2000, 0x8000) are info bits, not alarms."""
        val = 0x0400 | hs.FLAG_FREE_COOLING | hs.FLAG_AUTO_FC
        alarms, infos = hs.decode_alarms(val)
        self.assertEqual(alarms, ["Filter alarm"])
        self.assertIn("Free-cooling active", infos)
        self.assertIn("Automatic free-cooling", infos)
        self.unit.ir[1006] = val
        rc, out = self.run_cmd("alarms")
        self.assertEqual(rc, 0, out)
        self.assertIn("0x0400", out)
        self.assertIn("Filter alarm", out)
        self.assertIn("Free-cooling active", out)
        self.assertIn("Automatic free-cooling", out)


class TestPCBAndConfig(ShellTestCase):
    """Green vs Blue PCB auto-detection, 'info' and 'config' commands."""

    def test_green_pcb_info_and_config(self):
        """On Green PCB, 'info' and 'config' detect Green and decode HR 1060, Elite and Heater registers."""
        rc, out = self.run_cmd("info")
        self.assertEqual(rc, 0, out)
        self.assertIn("Green", out)
        self.assertIn("temperature", out)

        rc, out = self.run_cmd("config")
        self.assertEqual(rc, 0, out)
        self.assertIn("Green", out)
        self.assertIn("Auto free-cooling   off", out)
        self.assertIn("Manual FC timer     20 min", out)
        self.assertIn("Sensors             active", out)
        self.assertIn("Panel LED           on", out)
        self.assertIn("Heater ON temp.     -14.0 °C", out)
        self.assertIn("Heater OFF temp.    3.0 °C", out)
        self.assertIn("Elite power LED     0 %", out)
        self.assertIn("Elite light timer   infinite (0)", out)

        self.unit.hr[1060] = hs.CFG_AUTO_FC | hs.CFG_NO_SENSORS | hs.CFG_LED_OFF
        self.unit.hr[1063] = 75
        self.unit.hr[1064] = 120
        rc, out = self.run_cmd("config")
        self.assertEqual(rc, 0, out)
        self.assertIn("Auto free-cooling   on", out)
        self.assertIn("Sensors             excluded", out)
        self.assertIn("Panel LED           off", out)
        self.assertIn("Elite power LED     75 %", out)
        self.assertIn("Elite light timer   120 s", out)

    def test_blue_pcb_info_and_config(self):
        """On Blue PCB, 'info' and 'config' detect Blue and decode HR 1051/1085/1096/1101/1117."""
        blue = Flow40(pcb=hs.PCB_BLUE)
        self.addCleanup(blue.close)
        blue.ir[1006] = hs.FLAG_NO_CO2 | hs.FLAG_AUTO_FC  # humidity sensor fitted, CO2 absent

        def run_blue(*argv):
            out = io.StringIO()
            with mock.patch("sys.stdin", io.StringIO("")), contextlib.redirect_stdout(out):
                rc = hs.main(["--port", blue.path, *argv])
            return rc, out.getvalue()

        rc, out = run_blue("info")
        self.assertEqual(rc, 0, out)
        self.assertIn("Blue", out)
        self.assertIn("temperature, humidity", out)

        rc, out = run_blue("config")
        self.assertEqual(rc, 0, out)
        self.assertIn("Blue", out)
        self.assertIn("Auto free-cooling   auto", out)
        self.assertIn("Manual FC timer     20 min", out)
        self.assertIn("Sensors             active", out)
        self.assertIn("Panel LED           on", out)
        self.assertIn("Heater ON temp.     -14.0 °C", out)
        self.assertIn("Heater OFF temp.    3.0 °C", out)
        self.assertIn("Modbus ID           2", out)
        self.assertNotIn("Elite power LED", out)

        blue.hr.update({1085: 1, 1096: 1, 1101: 0})
        rc, out = run_blue("config")
        self.assertEqual(rc, 0, out)
        self.assertIn("Auto free-cooling   manual", out)
        self.assertIn("Sensors             excluded", out)
        self.assertIn("Panel LED           off", out)

    def test_unknown_pcb_fallback(self):
        """A unit exposing neither Green nor Blue config registers reports 'unknown' without failing."""
        minimal = Flow40(pcb=None)
        self.addCleanup(minimal.close)
        out = io.StringIO()
        with mock.patch("sys.stdin", io.StringIO("")), contextlib.redirect_stdout(out):
            rc = hs.main(["--port", minimal.path, "config"])
        self.assertEqual(rc, 0, out.getvalue())
        self.assertIn("unknown", out.getvalue())

    def test_pcb_detection_not_cached_on_comm_error(self):
        """A corrupted reply during PCB detection is not cached as 'unknown'."""
        sh = self.shell()
        self.unit.garble = 1
        with self.assertRaises(hs.ModbusError):
            sh.detect_pcb()
        self.assertEqual(sh.pcb_cache, {})
        self.assertEqual(sh.detect_pcb(), hs.PCB_GREEN)


class TestModelProfile(ShellTestCase):
    """Optional Flow40/Flow120 model profile (--model and 'model' command)."""

    def test_model_command_persists_and_shows_specs(self):
        """Setting 'model flow120' persists per unit and enriches 'status', 'mode' and 'info'."""
        self.unit.hr[1000] = 2
        rc, out = self.run_cmd("model")
        self.assertEqual(rc, 0, out)
        self.assertIn("not set", out)
        rc, out = self.run_cmd("status")
        self.assertEqual(rc, 0, out)
        self.assertNotIn("Nominal", out)

        rc, out = self.run_cmd("model", "flow120")
        self.assertEqual(rc, 0, out)
        self.assertIn("Helty Flow120", out)

        rc, out = self.run_cmd("status")
        self.assertEqual(rc, 0, out)
        self.assertIn("45 m³/h, 9 W, 75%, 23.5 dB(A)", out)
        self.assertIn("Helty Flow120", out)

        rc, out = self.run_cmd("mode")
        self.assertEqual(rc, 0, out)
        self.assertIn("120 m³/h", out)
        self.assertIn("16.3 W", out)
        self.assertIn("39 W", out)
        self.assertIn("18.5 dB(A)", out)

        rc, out = self.run_cmd("info")
        self.assertEqual(rc, 0, out)
        self.assertIn("Helty Flow120", out)
        self.assertIn("intake ePM2.5 65% (F7), exhaust Coarse 60% (G1)", out)

        rc, out = self.run_cmd("model")
        self.assertEqual(rc, 0, out)
        self.assertIn("Helty Flow120", out)
        self.assertIn("13 m³/h", out)

        rc, out = self.run_cmd("model", "clear")
        self.assertEqual(rc, 0, out)
        rc, out = self.run_cmd("status")
        self.assertEqual(rc, 0, out)
        self.assertNotIn("Nominal", out)

    def test_model_cli_override_does_not_overwrite_saved_profile(self):
        """Passing --model overrides specs for that run without changing the saved profile."""
        self.unit.hr[1000] = 2
        rc, out = self.run_cmd("model", "flow120")
        self.assertEqual(rc, 0, out)

        rc, out = self.run_cmd("--model", "flow40", "status")
        self.assertEqual(rc, 0, out)
        self.assertIn("17 m³/h, 6 W, 80%, 20.9 dB(A)", out)
        self.assertIn("Helty Flow40", out)

        rc, out = self.run_cmd("info")
        self.assertEqual(rc, 0, out)
        self.assertIn("Helty Flow120", out)

    def test_invalid_model_and_completion(self):
        """An unknown model returns code 1 and Tab completes flow40, flow120 and clear."""
        rc, out = self.run_cmd("model", "flow99")
        self.assertEqual(rc, 1)
        self.assertIn("unknown model", out)

        sh = hs.HeltyShell(hs.parse_args([]))
        self.assertEqual(sh.complete_model("f", "model f", 6, 7), ["flow40", "flow120"])
        self.assertEqual(sh.complete_model("c", "model c", 6, 7), ["clear"])


class TestSafeguards(ShellTestCase):
    """Write safeguards."""

    def test_minimum_interval_and_off(self):
        """A second write within WRITE_COOLDOWN is blocked, turning the unit off is not."""
        rc, out = self.run_cmd("speed", "2")
        self.assertEqual(rc, 0, out)
        rc, out = self.run_cmd("speed", "3")
        self.assertEqual(rc, 1)
        self.assertIn("too soon", out)
        rc, out = self.run_cmd("off")
        self.assertEqual(rc, 0, out)
        self.assertEqual(self.unit.writes, [(1000, 2), (1000, 0)])

    def test_minimum_interval_without_state_file(self):
        """If STATE_FILE is not writable the minimum interval still applies within the session, with a warning."""
        missing_dir = os.path.join(self.tmp, "missing", "state.json")
        with mock.patch.object(hs, "STATE_FILE", missing_dir):
            sh = self.shell()
            first = self.onecmd(sh, "speed 2")
            second = self.onecmd(sh, "speed 3")
        self.assertIn("applies to this session only", first)
        self.assertIn("too soon", second)
        self.assertEqual(self.unit.writes, [(1000, 2)])

    def test_registers_and_values_not_allowed(self):
        """Protected registers, registers outside WRITE_RULES, out-of-range values and read-only mode write nothing."""
        for argv, msg in ((("write", "5", "1"), "protected"),
                          (("write", "1001", "1"), "is not writable"),
                          (("write", "1000", "9"), "outside the allowed range"),
                          (("--expert", "write", "1051", "-5"), "outside the allowed range"),
                          (("-r", "speed", "1"), "read-only")):
            with self.subTest(argv=argv):
                rc, out = self.run_cmd(*argv)
                self.assertEqual(rc, 1)
                self.assertIn(msg, out)
        self.assertEqual(self.unit.writes, [])

    def test_expert_signed_heater_write(self):
        """In --expert mode, negative signed values work for Heater ON/OFF registers (HR 1070/1072)."""
        rc, out = self.run_cmd("--expert", "write", "1070", "-120", stdin="1070\n")
        self.assertEqual(rc, 0, out)
        self.assertIn("-14.0 °C", out)
        self.assertIn("-12.0 °C", out)
        self.assertEqual(self.unit.writes, [(1070, 0xFF88)])

    def test_missing_pid_requires_ignore_pid(self):
        """A slave that does not expose IR 1013 blocks writes by default, but allows them with --ignore-pid."""
        del self.unit.ir[1013]
        sh = self.shell()
        out = self.onecmd(sh, "speed 1")
        sh.close_port()
        self.assertFalse(sh.last_ok)
        self.assertIn("Write blocked", out)
        self.assertEqual(self.unit.writes, [])

        rc, out = self.run_cmd("--ignore-pid", "speed", "1")
        self.assertEqual(rc, 0, out)
        self.assertEqual(self.unit.writes, [(1000, 1)])


class TestNoise(ShellTestCase):
    """Corrupted responses on the bus."""

    def test_one_corrupted_frame_does_not_block_writes(self):
        """A wrong CRC during identification is overcome by reading the PID again."""
        sh = self.shell()
        self.unit.garble = 1
        with contextlib.redirect_stdout(io.StringIO()):
            self.assertTrue(sh.identify())
        self.onecmd(sh, "speed 2")
        self.assertTrue(sh.last_ok)
        self.assertEqual(self.unit.writes, [(1000, 2)])

    def test_unreadable_pid_is_checked_again(self):
        """A PID unreadable at start-up is not cached: it is read again before the write."""
        sh = self.shell()
        self.unit.garble = hs.PID_ATTEMPTS        # every start-up attempt fails
        with contextlib.redirect_stdout(io.StringIO()) as out:
            self.assertFalse(sh.identify())
        self.assertIn("is unreadable", out.getvalue())
        self.onecmd(sh, "speed 2")               # the bus is clean now
        self.assertTrue(sh.last_ok)
        self.assertEqual(self.unit.writes, [(1000, 2)])

    def test_persistent_noise_blocks_writes(self):
        """With responses always corrupted the write is blocked."""
        sh = self.shell()
        self.unit.garble = 1000
        out = self.onecmd(sh, "speed 2")
        self.assertFalse(sh.last_ok)
        self.assertIn("Write blocked", out)
        self.assertEqual(self.unit.writes, [])

    def test_stray_byte_before_the_response(self):
        """A 0x00 byte before the response (typical of RS-485 direction switching) does not fail the command."""
        self.unit.noise = 1
        rc, out = self.run_cmd("temp")
        self.assertEqual(rc, 0, out)
        self.assertIn("21.5 °C", out)


class TestExitCode(ShellTestCase):
    """Exit code in single-command mode."""

    def test_start_cancelled_with_fault(self):
        """Start with an active fault and the confirmation refused: code 1, no write."""
        self.unit.ir[1006] = 0x5004               # internal fan fault
        rc, out = self.run_cmd("speed", "1")     # empty stdin: the confirmation means no
        self.assertEqual(rc, 1)
        self.assertIn("Command cancelled", out)
        self.assertEqual(self.unit.writes, [])

    def test_expert_write_cancelled(self):
        """Wrong expert-mode confirmation: code 1, no write."""
        self.unit.hr[1001] = 0                    # fictitious register, only for expert mode
        rc, out = self.run_cmd("--expert", "write", "1001", "5", stdin="1000\n")
        self.assertEqual(rc, 1)
        self.assertIn("Write cancelled", out)
        self.assertEqual(self.unit.writes, [])

    def test_mode_already_set(self):
        """Mode already set: code 0, no write."""
        self.unit.hr[1000] = 2
        rc, out = self.run_cmd("speed", "2")
        self.assertEqual(rc, 0, out)
        self.assertIn("already set", out)
        self.assertEqual(self.unit.writes, [])


class TestCtrlC(ShellTestCase):
    """Ctrl+C handling in the interactive shell."""

    def test_at_prompt_does_not_close_the_shell(self):
        """Ctrl+C at the prompt explains how to quit, the shell accepts more commands and start-up is not repeated."""
        out = self.interactive([KeyboardInterrupt, "temp", "exit"])
        self.assertIn("To quit type 'exit'", out)
        self.assertIn("21.5 °C", out)
        self.assertEqual(out.count("HeltyShell - Helty Flow control"), 1)

    def test_during_a_command_returns_to_prompt(self):
        """Ctrl+C during a command interrupts it and returns to the prompt."""
        sh = self.shell(open_port=False)
        with mock.patch.object(sh, "snapshot", side_effect=KeyboardInterrupt):
            out = self.interactive(["status", "exit"], sh)
        self.assertIn("Command interrupted", out)

    def test_at_confirmation_means_no(self):
        """Ctrl+C at a confirmation prompt cancels the command without writing."""
        self.unit.ir[1006] = 0x5004               # internal fan fault
        sh = self.shell()
        with mock.patch("builtins.input", side_effect=KeyboardInterrupt):
            out = self.onecmd(sh, "speed 1")
        self.assertIn("Command cancelled", out)
        self.assertFalse(sh.last_ok)
        self.assertEqual(self.unit.writes, [])

    def test_does_not_interrupt_a_write_in_progress(self):
        """A SIGINT arriving while the unit receives the write does not prevent read-back and log."""
        sh = self.shell()
        self.unit.on_write = lambda: os.kill(os.getpid(), signal.SIGINT)
        try:
            out = self.onecmd(sh, "speed 2")
        except KeyboardInterrupt:
            self.fail("Ctrl+C interrupted the write before read-back and log")
        self.assertIn("Mode: Speed 2", out)
        with open(hs.WRITE_LOG, encoding="utf-8") as f:
            self.assertIn("result=ok", f.read())


class TestMonitor(ShellTestCase):
    """The monitor command."""

    def test_unreadable_alarms(self):
        """With IR 1006 unreadable the monitor shows "alarms n/a" and not "no alarms"."""
        del self.unit.ir[1006]
        sh = self.shell()
        real, calls = sh.snapshot, []

        def one_round():
            """First call: real snapshot; second: Ctrl+C, which stops the monitor."""
            if calls:
                raise KeyboardInterrupt
            calls.append(True)
            return real()

        with mock.patch.object(sh, "snapshot", side_effect=one_round):
            out = self.onecmd(sh, "monitor 1")
        self.assertIn("alarms n/a", out)
        self.assertNotIn("no alarms", out)

    def test_monitor_shows_fitted_sensors_and_active_flags(self):
        """When humidity/CO2 sensors are fitted and free-cooling is active, monitor displays them cleanly."""
        self.unit.ir.update({1004: 512, 1005: 700, 1006: hs.FLAG_FREE_COOLING})
        sh = self.shell()
        real, calls = sh.snapshot, []

        def one_round():
            if calls:
                raise KeyboardInterrupt
            calls.append(True)
            return real()

        with mock.patch.object(sh, "snapshot", side_effect=one_round):
            out = self.onecmd(sh, "monitor 1")
        self.assertIn("rh 51.2 %", out)
        self.assertIn("co2  700 ppm", out)
        self.assertIn("[Free-cooling]", out)
        self.assertIn("no alarms", out)


class TestRememberedPort(ShellTestCase):
    """Port choice with several serial devices connected."""

    def setUp(self):
        """Adds a second pty, served by nobody, to the results of find_ports."""
        super().setUp()
        master, slave = os.openpty()             # another board plugged in, for example an ESP32
        self.addCleanup(os.close, master)
        self.addCleanup(os.close, slave)
        self.other = os.ttyname(slave)
        patcher = mock.patch.object(hs, "find_ports", return_value=[self.other, self.unit.path])
        patcher.start()
        self.addCleanup(patcher.stop)

    def test_without_remembered_port_asks_which_one(self):
        """Without a remembered port the shell lists the ports and exits with 1."""
        rc, out = self.run_cmd("status", port=False)
        self.assertEqual(rc, 1)
        self.assertIn("Several serial ports found", out)

    def test_uses_the_port_where_the_unit_was_found(self):
        """After a successful identification the port is remembered and picked automatically."""
        rc, out = self.run_cmd("status")          # the first time the port must be given
        self.assertEqual(rc, 0, out)
        rc, out = self.run_cmd("status", port=False)
        self.assertEqual(rc, 0, out)
        self.assertIn(f"using {self.unit.path}", out)
        self.assertIn("21.5 °C", out)


class TestPort(ShellTestCase):
    """Port opening and completion."""

    def test_exclusive_port(self):
        """A second opening of the same port fails with EBUSY; once the first is closed, it opens again."""
        first = hs.SerialPort(self.unit.path)
        try:
            with self.assertRaises(OSError) as ctx:
                hs.SerialPort(self.unit.path)
            self.assertEqual(ctx.exception.errno, errno.EBUSY)
            rc, out = self.run_cmd("status")
            self.assertEqual(rc, 1)
            self.assertIn("already open in another program", out)
        finally:
            first.close()
        hs.SerialPort(self.unit.path).close()

    def test_tab_completes_the_port_path(self):
        """Tab on 'port' completes the path even though readline splits the word on '/' and '-'."""
        sh = hs.HeltyShell(hs.parse_args([]))
        with mock.patch.object(hs, "find_ports", return_value=["/dev/cu.usbserial-A10K"]):
            # the arguments mimic what readline passes: text is the piece after the last delimiter
            self.assertEqual(sh.complete_port("cu.usbs", "port /dev/cu.usbs", 10, 17),
                             ["cu.usbserial-A10K"])
            self.assertEqual(sh.complete_port("A", "port /dev/cu.usbserial-A", 23, 24),
                             ["A10K"])
            self.assertEqual(sh.complete_port("", "port ", 5, 5),
                             ["/dev/cu.usbserial-A10K"])


if __name__ == "__main__":
    unittest.main()
