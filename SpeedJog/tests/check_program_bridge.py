"""Linux pipes + anonymous seqpacket pair only; never opens a runtime endpoint."""
import contextlib
import importlib.util
import json
import os
from pathlib import Path
import select
import socket
import struct
import threading
import unittest

spec = importlib.util.spec_from_file_location('program_bridge', Path(__file__).parents[1]/'web/ipc_link.py')
bridge = importlib.util.module_from_spec(spec)
spec.loader.exec_module(bridge)
ID = 0x12345678abcdef


def boundary(kind, count=2):
    return bridge.CMD.pack(60, kind, 2, 0, ID, count, 0, *([0]*6))


def knot(index=0, value=0.):
    return bridge.PROGRAM_KNOT.pack(132, bridge.PROGRAM_NODE, 2, 0,
                                    ID, index, index*1000, *([value]*12))


def feedback(stamp=1000000):
    return bridge.SAMPLE.pack(stamp, 0, 1, 0, 1, 1, *([0.]*9))


class Harness:
    def __init__(self, program=True):
        self.source, self.write = os.pipe()
        self.read, self.destination = os.pipe()
        self.relay, self.controller = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
        self.controller.settimeout(1.)
        self.errors = []
        self.buffer = bytearray()
        def run():
            try:
                bridge.relay(self.relay, self.source, self.destination,
                             point_move=True, program_move=program)
            except BaseException as error:
                self.errors.append(error)
        self.thread = threading.Thread(target=run, daemon=True)
        self.thread.start()

    def output(self):
        while b'\n' not in self.buffer:
            assert select.select([self.read], [], [], 1.)[0], 'missing relay output'
            self.buffer.extend(os.read(self.read, 8192))
        line, _, remaining = self.buffer.partition(b'\n')
        self.buffer = bytearray(remaining)
        return json.loads(line)

    def stopped(self):
        self.thread.join(.5)
        assert not self.thread.is_alive(), 'relay did not reject malformed packet'
        assert not self.errors, self.errors

    def close(self):
        with contextlib.suppress(OSError):
            os.close(self.write)
        self.thread.join(1.)
        self.relay.close()
        self.controller.close()
        for fd in (self.source, self.read, self.destination):
            with contextlib.suppress(OSError):
                os.close(fd)
        assert not self.thread.is_alive(), 'relay thread leaked'

    def __enter__(self):
        return self

    def __exit__(self, *args):
        self.close()


class BridgeTests(unittest.TestCase):
    def test_fragmented_mixed_frames_and_ack(self):
        with Harness() as h:
            h.controller.send(feedback())
            self.assertTrue(h.output()['program_move'])
            packets = [boundary(bridge.PROGRAM_BEGIN), knot(), knot(1), boundary(bridge.PROGRAM_COMMIT)]
            joined = b''.join(packets)
            os.write(h.write, joined[:3])
            os.write(h.write, joined[3:73])
            os.write(h.write, joined[73:])
            self.assertEqual([h.controller.recv(200) for _ in packets], packets)
            ack = bridge.PROGRAM_ACK.pack(28, bridge.PROGRAM_COMMIT, 3, 0, ID, 2)
            h.controller.send(ack)
            self.assertEqual(h.output(), {'protocol':'AxisProgram/1', 'program_id':ID, 'nodes':2, 'ok':True})
            # A hold still needs a genuine recent controller echo.
            low = ID & 0xffffffff
            low = low if low < 2**31 else low-2**32
            hold = bridge.CMD.pack(60, bridge.PROGRAM_MAGIC, 2, 0, 1, 1, 1000000,
                                   low, ID >> 32, 0, 0, 0, 0)
            os.write(h.write, hold)
            self.assertEqual(h.controller.recv(200), hold)
            self.assertFalse(h.errors)

    def test_upload_does_not_starve_feedback(self):
        with Harness() as h:
            count = 320
            packets = [boundary(bridge.PROGRAM_BEGIN, count)] + [knot(i) for i in range(count)]
            payload = b''.join(packets)
            def write():
                for offset in range(0, len(payload), 2048):
                    os.write(h.write, payload[offset:offset+2048])
            writer = threading.Thread(target=write, daemon=True)
            writer.start()
            observed = 0
            for i, packet in enumerate(packets):
                self.assertEqual(h.controller.recv(200), packet)
                if i % 8 == 0:
                    h.controller.send(feedback(1000000+i*1000))
                    self.assertEqual(h.output()['protocol'], 'AxisJog/1')
                    observed += 1
            writer.join(1.)
            self.assertFalse(writer.is_alive())
            self.assertGreater(observed, 30)
            self.assertFalse(h.errors)

    def test_old_capability_rejects_program(self):
        with Harness(program=False) as h:
            os.write(h.write, boundary(bridge.PROGRAM_BEGIN))
            h.stopped()
            h.controller.settimeout(.02)
            with self.assertRaises(TimeoutError):
                h.controller.recv(200)

    def test_oversize_rejected_at_length(self):
        for length in (-1, 0, 128, 1048576):
            with self.subTest(length=length), Harness() as h:
                os.write(h.write, struct.pack('<i', length))
                h.stopped()

    def test_nonfinite_node_rejected(self):
        with Harness() as h:
            os.write(h.write, knot(value=float('nan')))
            h.stopped()

    def test_incomplete_or_mismatched_ack_rejected(self):
        ack = bridge.PROGRAM_ACK.pack(28, bridge.PROGRAM_COMMIT, 3, 0, ID, 2)
        for packet in (ack[:-1], b'\0'*32, ack+b'\0'):
            with self.subTest(size=len(packet)), Harness() as h:
                h.controller.send(packet)
                h.stopped()


if __name__ == '__main__':
    unittest.main()
