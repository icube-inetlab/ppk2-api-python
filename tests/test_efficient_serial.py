"""``EfficientSerial.readline``: line framing over chunked reads.

The driver frames the calibration metadata itself (``_read_metadata``), so this
buffered ``readline`` is there for callers that read the device's ASCII output
line by line. A byte lost or duplicated here would corrupt whatever they parse.
The scripted port below never opens anything: it replays a fixed sequence of
``in_waiting`` values and read results, and records the sizes ``readline`` asked
for.
"""

from collections import deque

from ppk2 import EfficientSerial


class ScriptedSerial(EfficientSerial):
    """An ``EfficientSerial`` whose reads are scripted instead of hardware-backed."""

    def __init__(self, chunks, waiting):
        # Deliberately not calling super().__init__: it would open a port. The
        # buffer it installs is set up here instead.
        self.buffer = bytearray()
        self._chunks = deque(chunks)
        self._waiting = deque(waiting)
        self.requested: list[int] = []

    def __del__(self):
        pass                      # nothing to close

    @property
    def in_waiting(self) -> int:
        return self._waiting[0] if self._waiting else 0

    def read(self, size: int) -> bytes:
        self.requested.append(size)
        if self._waiting:
            self._waiting.popleft()
        return self._chunks.popleft() if self._chunks else b""


class TestBufferOwnership:
    def test_the_buffer_belongs_to_the_instance_not_to_the_class(self):
        # readline mutates the buffer in place, so a class-level bytearray would
        # be one buffer shared by every open port: two PPK2s on the same host
        # would interleave their bytes.
        assert "buffer" not in vars(EfficientSerial)

    def test_two_ports_keep_their_partial_lines_apart(self):
        first = ScriptedSerial(chunks=[b"one\n"], waiting=[4])
        second = ScriptedSerial(chunks=[b"two\n"], waiting=[4])
        first.buffer.extend(b"half-")
        second.buffer.extend(b"other-")

        assert first.readline() == b"half-one\n"
        assert second.readline() == b"other-two\n"


class TestReadline:
    def test_returns_a_line_already_in_the_buffer_without_reading(self):
        port = ScriptedSerial(chunks=[], waiting=[])
        port.buffer = bytearray(b"first\nsecond\n")

        assert port.readline() == b"first\n"

        assert port.requested == []
        assert bytes(port.buffer) == b"second\n"

    def test_consecutive_lines_come_out_in_order(self):
        port = ScriptedSerial(chunks=[], waiting=[])
        port.buffer = bytearray(b"one\ntwo\nthree\n")

        assert [port.readline() for _ in range(3)] == [b"one\n", b"two\n", b"three\n"]
        assert bytes(port.buffer) == b""

    def test_assembles_a_line_spread_over_several_reads(self):
        port = ScriptedSerial(chunks=[b"Cali", b"brated", b": 0\nR0: 1"],
                              waiting=[4, 6, 8])

        assert port.readline() == b"Calibrated: 0\n"

        # What followed the newline is kept for the next line, not dropped.
        assert bytes(port.buffer) == b"R0: 1"

    def test_read_size_follows_in_waiting_within_its_bounds(self):
        # max(1, min(2048, in_waiting)): never ask for 0 bytes (that would spin),
        # never ask for more than 2048.
        port = ScriptedSerial(chunks=[b"a", b"b", b"c", b"d\n"],
                              waiting=[0, 5000, 2048, 100])

        assert port.readline() == b"abcd\n"

        assert port.requested == [1, 2048, 2048, 100]

    def test_a_line_ending_exactly_on_a_read_boundary(self):
        port = ScriptedSerial(chunks=[b"END", b"\n"], waiting=[3, 1])

        assert port.readline() == b"END\n"
        assert bytes(port.buffer) == b""

    def test_an_empty_line_is_returned_as_such(self):
        port = ScriptedSerial(chunks=[], waiting=[])
        port.buffer = bytearray(b"\nrest")

        assert port.readline() == b"\n"
        assert bytes(port.buffer) == b"rest"

    def test_the_newline_is_kept_on_the_returned_line(self):
        port = ScriptedSerial(chunks=[b"data\n"], waiting=[5])

        assert port.readline().endswith(b"\n")
