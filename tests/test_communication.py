"""Tests for how the library talks over the wire, against a small fake mount.

The fake behaves like the network port of a real CEM120: one serial line, and every answer goes
to every connected client. Run with: python -m pytest tests/ or python tests/test_communication.py"""
import logging
import os
import queue
import re
import socket
import sys
import threading
import time
import unittest
from unittest import mock

REPO_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
for p in (REPO_DIR, os.path.join(REPO_DIR, 'ioptron')):
    if p not in sys.path:
        sys.path.insert(0, p)

from ioptron import TelescopeController  # noqa: E402

J2000 = 946728000  # unix time of 2000-01-01 12:00 UTC
PARKED = '+00360000' '50400000' '260511#'  # 1 deg east, 50 deg north, GPS locked, parked
NOISE = {  # what another program on the same mount might be told
    'time': lambda: '+0001%013d#' % int((time.time() - J2000) * 1000),
    'firmware': lambda: '210105210105#',
    'model': lambda: '0120',
    'position': lambda: '+18000000129596407#',
}


class FakeMount:
    """One serial line behind a TCP port. mangle(command, answer, nth) may change or drop an answer."""

    def __init__(self, mangle=None, delay=0.01):
        self.mangle, self.delay = mangle, delay
        self.received, self.clients, self.line = [], [], queue.Queue()
        self.clock = 0.0  # seconds the mount clock is off
        self.server = socket.create_server(('127.0.0.1', 0))
        self.port = self.server.getsockname()[1]
        for work in (self._accept, self._serial):
            threading.Thread(target=work, daemon=True).start()

    def _accept(self):
        while True:
            try:
                client, _ = self.server.accept()
            except OSError:
                return
            self.clients.append(client)
            threading.Thread(target=self._read, args=(client,), daemon=True).start()

    def _read(self, client):
        buffer = ''
        while True:
            try:
                data = client.recv(256).decode()
            except OSError:
                data = ''
            if not data:
                self.clients.remove(client)
                return
            buffer += data
            while '#' in buffer:
                command, buffer = buffer.split('#', 1)
                self.line.put(command + '#')

    def _serial(self):
        while True:
            command = self.line.get()
            if command is None:
                return
            time.sleep(self.delay)
            self.received.append(command)
            answer = self.answer(command)
            if self.mangle:
                answer = self.mangle(command, answer, self.received.count(command))
            self.say(answer)

    def say(self, text):
        for client in list(self.clients):
            try:
                client.sendall(text.encode())
            except OSError:
                pass

    def answer(self, command):
        if command.startswith(':SUT'):
            self.clock = int(command[4:-1]) / 1000 + J2000 - time.time()
            return '1'
        if re.match(':(m[nesw]|Z)', command):
            return ''
        return {
            ':GLS#': PARKED, ':GAC#': '+00003606129596407#', ':GEP#': '+1440000000325860001#',
            ':GUT#': '+0001%013d#' % int((time.time() + self.clock - J2000) * 1000),
            ':GPC#': '00003600129596400#', ':FW1#': '210105210105#', ':FW2#': '210105xxxxxx#',
            ':MountInfo#': '0120',
        }.get(command, '1')

    def close(self):
        self.server.close()
        self.line.put(None)
        for client in list(self.clients):
            client.close()


class CommunicationTest(unittest.TestCase):
    def setUp(self):
        logging.disable(logging.CRITICAL)
        self.addCleanup(logging.disable, logging.NOTSET)

    def mount(self, **options):
        mount = FakeMount(**options)
        self.addCleanup(mount.close)
        return mount

    def connect(self, mount, **options):
        scope = TelescopeController('127.0.0.1', mount.port, **options)
        scope.__enter__()
        self.addCleanup(scope.__exit__, None, None, None)
        scope.assign_defaults()
        return scope


class TestQuestions(CommunicationTest):
    def test_all_values_are_read(self):
        scope = self.connect(self.mount())
        scope.assign_init_values()
        scope.refresh_status()
        scope.get_parking_position()
        self.assertEqual(scope.system_status.description, 'parked')
        self.assertEqual((scope.altitude.degrees, scope.azimuth.degrees), (0, 359))
        self.assertEqual((scope.declination.degrees, scope.right_ascension.hours), (40, 0))
        self.assertEqual(scope.parking.azimuth.degrees, 359)
        self.assertEqual(scope.firmware.mainboard, '210105')
        self.assertFalse(scope.hand_controller_attached is None)

    def test_answers_for_someone_else_are_skipped(self):
        for name, noise in NOISE.items():
            with self.subTest(before=name):
                mount = self.mount(mangle=lambda c, a, n, noise=noise: noise() + a)
                scope = self.connect(mount)
                scope.get_all_kinds_of_status()
                self.assertEqual(scope.system_status.description, 'parked')
                self.assertEqual(mount.received, [':GLS#'])

    def test_the_time_is_never_taken_for_a_position(self):
        mount = self.mount(mangle=lambda c, a, n: NOISE['time']() + a if c == ':GAC#' else a)
        scope = self.connect(mount)
        scope.get_alt_and_az()
        self.assertEqual((scope.altitude.degrees, scope.azimuth.degrees), (0, 359))

    def test_lost_and_cut_off_answers_are_asked_for_again(self):
        for name, damage in (('lost', lambda a: ''), ('cut off', lambda a: a[3:]), ('no end', lambda a: a[:-1])):
            with self.subTest(answer=name):
                mount = self.mount(mangle=lambda c, a, n, damage=damage: damage(a) if n == 1 else a)
                scope = self.connect(mount)
                self.assertEqual(scope.send(':GLS#', timeout=0.3), PARKED[:-1])
                self.assertEqual(mount.received, [':GLS#'] * 2)

    def test_no_answer_at_all(self):
        mount = self.mount(mangle=lambda c, a, n: '')
        self.assertEqual(self.connect(mount).send(':GLS#', timeout=0.1), '')
        self.assertEqual(len(mount.received), 3)

    def test_a_mount_clock_that_is_years_out_is_still_reported(self):
        mount = self.mount()
        mount.clock = -20 * 365 * 86400
        answer = self.connect(mount).send(':GUT#', timeout=0.1)
        self.assertAlmostEqual(int(answer[5:]) / 1000 + J2000, time.time() + mount.clock, delta=5)


class TestCommands(CommunicationTest):
    def test_commands_are_sent_once_and_return_at_once(self):
        for call in ('park', 'unpark', 'stop_all_movement', 'stop_n_or_s_movement', 'stop_tracking', 'move_south', 'move_west'):
            with self.subTest(command=call):
                mount = self.mount()
                scope = self.connect(mount)
                start = time.monotonic()
                getattr(scope, call)()
                self.assertLess(time.monotonic() - start, 0.5)
                time.sleep(0.1)
                self.assertEqual(len(mount.received), 1)

    def test_a_command_is_not_repeated_when_its_answer_is_lost(self):
        mount = self.mount(mangle=lambda c, a, n: '')
        self.assertEqual(self.connect(mount).send(':MP1#', timeout=0.2), '')
        self.assertEqual(mount.received, [':MP1#'])

    def test_refusal_is_reported(self):
        mount = self.mount(mangle=lambda c, a, n: '0')
        self.assertFalse(self.connect(mount).slew_to_ra_dec())

    def test_the_clock_is_set_to_now(self):
        mount = self.mount()
        mount.clock = -40
        self.connect(mount).set_time()
        time.sleep(0.1)
        self.assertLess(abs(mount.clock), 0.5)
        self.assertEqual(len(mount.received), 1)


class TestTakingTurns(CommunicationTest):
    def test_two_scripts_at_once(self):
        mount, wrong = self.mount(), []

        def ask(command):
            with TelescopeController('127.0.0.1', mount.port) as scope:
                for _ in range(15):
                    answer = scope.send(command)
                    if not answer or len(answer) != {':GLS#': 23, ':GPC#': 17, ':FW1#': 12}[command]:
                        wrong.append((command, answer))
        scripts = [threading.Thread(target=ask, args=(c,)) for c in (':GLS#', ':GPC#', ':FW1#')]
        for script in scripts:
            script.start()
        for script in scripts:
            script.join(30)
        self.assertEqual(wrong, [])
        self.assertEqual(len(mount.received), 45, 'nothing had to be asked twice')

    def test_stop_does_not_wait_for_its_turn(self):
        mount = self.mount(mangle=lambda c, a, n: '' if c == ':GLS#' else a)
        busy, scope = self.connect(mount), self.connect(mount)
        other = threading.Thread(target=busy.send, args=(':GLS#',), kwargs={'timeout': 1.5, 'retries': 1})
        other.start()
        time.sleep(0.1)
        start = time.monotonic()
        scope.stop_all_movement()
        self.assertLess(time.monotonic() - start, 0.6)
        other.join(5)


class TestListeningFirst(CommunicationTest):
    """iOptron Commander drops its connection if it keeps receiving the answers to our questions."""
    QUESTIONS = (':GUT#', ':GEP#', ':GAC#', ':GLS#')

    def other_program(self, mount, questions, every=0.2):
        """Poll the mount the way iOptron Commander does."""
        client = socket.create_connection(('127.0.0.1', mount.port))
        self.addCleanup(client.close)

        def poll():
            while True:
                for question in questions:
                    try:
                        client.sendall(question.encode())
                    except OSError:
                        return
                    time.sleep(every / len(questions))
        threading.Thread(target=poll, daemon=True).start()

    def test_nothing_is_sent_while_another_program_polls(self):
        mount = self.mount()
        self.other_program(mount, self.QUESTIONS)
        scope = self.connect(mount)
        with mock.patch.object(scope, '_exchange', side_effect=AssertionError('asked the mount')):
            self.assertTrue(scope.overhear(self.QUESTIONS))
            scope.refresh_status()
        self.assertTrue(scope.line_in_use)
        self.assertEqual(scope.system_status.description, 'parked')
        self.assertEqual((scope.altitude.degrees, scope.azimuth.degrees, scope.declination.degrees), (0, 359, 40))
        self.assertAlmostEqual(scope.time.unix_utc, time.time(), delta=5)

    def test_asks_after_a_short_silence(self):
        mount = self.mount()
        scope = self.connect(mount)
        start = time.monotonic()
        self.assertFalse(scope.overhear([':GLS#'], quiet=0.3))
        self.assertLess(time.monotonic() - start, 0.6)
        self.assertFalse(scope.line_in_use)
        scope.get_all_kinds_of_status()
        self.assertEqual((scope.system_status.description, mount.received), ('parked', [':GLS#']))

    def test_only_asks_for_what_it_did_not_hear(self):
        mount = self.mount()
        self.other_program(mount, [':GLS#'])
        scope = self.connect(mount)
        self.assertFalse(scope.overhear(self.QUESTIONS, quiet=0.5, longest=0.8))
        scope.refresh_status()
        self.assertEqual([mount.received.count(q) for q in (':GUT#', ':GEP#', ':GAC#')], [1, 1, 1])
        self.assertEqual((scope.system_status.description, scope.altitude.degrees), ('parked', 0))

    def test_an_overheard_time_is_not_a_position(self):
        mount = self.mount()
        self.other_program(mount, [':GUT#'])
        scope = self.connect(mount)
        self.assertFalse(scope.overhear([':GAC#'], longest=0.6))
        self.assertEqual(scope.overheard, {})

    def test_an_overheard_answer_is_used_once(self):
        mount = self.mount()
        scope = self.connect(mount)
        scope.overheard[':GLS#'] = 'heard earlier'
        self.assertEqual(scope.send(':GLS#'), 'heard earlier')
        self.assertEqual(scope.send(':GLS#'), PARKED[:-1])


class TestBudget(CommunicationTest):
    def test_gives_up_in_time(self):
        mount = self.mount(mangle=lambda c, a, n: '')
        start = time.monotonic()
        with self.assertRaises(TimeoutError):
            with TelescopeController('127.0.0.1', mount.port, budget=1) as scope:
                while True:
                    scope.send(':GLS#')
        self.assertLess(time.monotonic() - start, 1.5)

    def test_a_closed_connection_gives_no_answer(self):
        mount = self.mount()
        scope = self.connect(mount)
        mount.close()
        time.sleep(0.1)
        self.assertEqual(scope.send(':GLS#'), '')


if __name__ == '__main__':
    unittest.main()
