import runpy
import unittest
from pathlib import Path
from threading import Event

import serial

# The package initializer loads device drivers unrelated to serial framing.
SerialComm = runpy.run_path(str(Path(__file__).resolve().parents[1] / "pika/serial_comm.py"))["SerialComm"]


class SerialReadTest(unittest.TestCase):
    def setUp(self):
        self.reader = SerialComm()
        self.reader.serial = serial.serial_for_url("loop://", timeout=1)
        self.reader.is_connected = True
        self.addCleanup(self.reader.disconnect)

    def test_delivers_a_burst_before_another_read(self):
        received = []
        ready = Event()

        def receive(frame):
            received.append(frame)
            if len(received) == 3:
                ready.set()

        self.reader.serial.write(b'{"id":1}\r\n{"id":2,}{"id":3}')
        self.reader.start_reading_thread(receive)
        self.assertTrue(ready.wait(1), received)
        self.reader.stop_reading_thread()
        self.assertEqual(received, [{"id": 1}, {"id": 2}, {"id": 3}])
        self.assertEqual(self.reader.get_latest_data(), {"id": 3})

    def test_keeps_an_incomplete_tail_after_a_bad_frame(self):
        received = []
        first = Event()
        last = Event()

        def receive(frame):
            received.append(frame)
            if frame["id"] == 1:
                first.set()
            if frame["id"] == 2:
                last.set()

        self.reader.serial.write(b'{broken}{}{"id":1}{"id":')
        self.reader.start_reading_thread(receive)
        self.assertTrue(first.wait(1), received)
        self.reader.serial.write(b'2}')
        self.assertTrue(last.wait(1), received)
        self.reader.stop_reading_thread()
        self.assertEqual(received, [{"id": 1}, {"id": 2}])


if __name__ == "__main__":
    unittest.main()
