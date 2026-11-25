# Tests for the UART protocol (board.py); run without the board

import random

from pi_plus_display.board import (
    _frame,
    IMAGE_BYTES,
    MAGIC,
    REFRESH_S,
    FrameParser,
    FramebufferReceiver,
    StatusBoardUart,
    cobs_encode,
    crc8,
    from_pages,
    image_frame,
    joystick_events,
    joystick_frame,
    to_pages,
)
from pi_plus_display.pages import render_status
from pi_plus_display.state import RobotState


def _image(page=0, **state):
    return render_status(RobotState(role="STRIKER", **state), page)


# ------------------------------------------------------------- COBS, CRC and frames


def _h(text):
    return bytes.fromhex(text.replace(" ", ""))


# The examples from the COBS paper / Wikipedia
def test_cobs_published_vectors():
    r = range
    vectors = [
        ("00", "01 01"),
        ("00 00", "01 01 01"),
        ("00 11 00", "01 02 11 01"),
        ("11 22 00 33", "03 11 22 02 33"),
        ("11 22 33 44", "05 11 22 33 44"),
        ("11 00 00 00", "02 11 01 01 01"),
    ]
    for data, encoded in vectors:
        assert cobs_encode(_h(data)) == _h(encoded)
    assert cobs_encode(bytes(r(1, 255))) == bytes([255, *r(1, 255)])  # 254 bytes without 00: one full block
    assert cobs_encode(bytes(r(0, 255))) == bytes([1, 255, *r(1, 255)])
    assert cobs_encode(bytes(r(1, 256))) == bytes([255, *r(1, 255), 2, 255])
    assert cobs_encode(bytes([*r(2, 256), 0])) == bytes([255, *r(2, 256), 1, 1])
    assert cobs_encode(bytes([*r(3, 256), 0, 1])) == bytes([254, *r(3, 256), 2, 1])


def test_cobs_output_has_no_zero_and_bounded_overhead():
    rng = random.Random(5)
    for payload in (bytes(IMAGE_BYTES), bytes([1]) * IMAGE_BYTES, bytes(rng.randrange(256) for _ in range(IMAGE_BYTES))):
        encoded = cobs_encode(payload)
        assert 0 not in encoded
        assert len(payload) + 1 <= len(encoded) <= len(payload) + -(-len(payload) // 254)


def test_crc8_check_value_and_basics():
    assert crc8(b"123456789") == 0xF4  # CRC-8/SMBUS
    assert crc8(b"") == 0 and crc8(bytes(1024)) == 0


def test_key_frame_vectors():
    # AA | CRC nibbles | COBS(key) XOR AA | AA, for example right: COBS 02 03 -> A8 A9, CRC-8 of A8 A9 = E6 -> 0E 06
    assert joystick_frame("up") == _h("AA 0D 07 AB AB AA")
    assert joystick_frame("down") == _h("AA 0E 08 A8 AB AA")
    assert joystick_frame("left") == _h("AA 0E 01 A8 A8 AA")
    assert joystick_frame("right") == _h("AA 0E 06 A8 A9 AA")
    assert joystick_frame("center") == _h("AA 0F 03 A8 AE AA")
    assert crc8(_h("A8 A9")) == 0xE6
    for key in ("up", "down", "left", "right", "center"):
        assert joystick_events(FrameParser(1).feed(joystick_frame(key))) == [key]


def test_image_frame_vectors():
    zeros = image_frame(bytes(IMAGE_BYTES))  # every 00 becomes a code byte 01 (AB after the XOR), plus one
    assert zeros == _h("AA 00 01") + bytes([0xAB]) * 1025 + bytes([MAGIC]) and len(zeros) == 1029
    no_zero = image_frame(bytes([1]) * IMAGE_BYTES)  # 1024 bytes without 00 need 5 code bytes: the longest frame
    assert no_zero[:5] == _h("AA 01 04 55 AB") and no_zero[-1] == MAGIC and len(no_zero) == 1033
    all_aa = image_frame(bytes([MAGIC]) * IMAGE_BYTES)  # AA is an ordinary data byte, 00 after the XOR
    assert all_aa[:6] == _h("AA 06 06 55 00 00") and len(all_aa) == 1033
    for frame, payload in ((zeros, bytes(IMAGE_BYTES)), (no_zero, bytes([1]) * IMAGE_BYTES), (all_aa, bytes([MAGIC]) * IMAGE_BYTES)):
        assert FrameParser(IMAGE_BYTES).feed(frame) == [payload]


def test_the_marker_only_delimits_frames_whatever_the_data():
    rng = random.Random(7)
    payloads = [bytes([MAGIC]) * IMAGE_BYTES, bytes([0xFF]) * IMAGE_BYTES, bytes(IMAGE_BYTES), bytes([1]) * IMAGE_BYTES]
    for ratio in (0.05, 0.3, 0.9):
        payloads.append(bytes(rng.choice((MAGIC, 0)) if rng.random() < ratio else rng.randrange(256) for _ in range(IMAGE_BYTES)))
    for payload in payloads:
        frame = image_frame(payload)
        assert frame[0] == frame[-1] == MAGIC and MAGIC not in frame[1:-1]
        assert frame[1] <= 0x0F and frame[2] <= 0x0F  # the CRC nibbles can never be AA
        assert len(frame) <= 1033  # worst case for any image: 89.7 ms at 115200 baud
        assert FrameParser(IMAGE_BYTES).feed(frame) == [payload]


def test_pages_bit_layout_and_roundtrip():
    img = _image().point(lambda _: 0)
    img.putpixel((5, 9), 1)  # page 1, bit 1
    data = to_pages(img)
    assert data[1 * 128 + 5] == 0b10 and sum(data) == 0b10
    full = _image(1)
    assert from_pages(to_pages(full)).tobytes() == full.convert("1").tobytes()


# ------------------------------------------------------------- Parser


def _raw_frame(wire):  # a frame around COBS bytes that were already XORed, with a correct CRC
    crc = crc8(wire)
    return bytes([MAGIC, crc >> 4, crc & 0x0F]) + wire + bytes([MAGIC])


def test_parser_split_garbage_and_back_to_back_frames():
    parser = FrameParser(1)
    stream = b"\x00\x13" + joystick_frame("right") + b"\x99" + joystick_frame("left") + joystick_frame("center")
    payloads = []
    for i in range(0, len(stream), 2):  # in small pieces like from the UART
        payloads += parser.feed(stream[i : i + 2])
    assert joystick_events(payloads) == ["right", "left", "center"]


def test_every_marker_restarts_the_frame():
    good = joystick_frame("up")
    assert joystick_events(FrameParser(1).feed(good[:4] + good)) == ["up"]  # cut-off frame, then a good one
    assert joystick_events(FrameParser(1).feed(bytes([MAGIC, MAGIC, MAGIC]) + good)) == ["up"]  # empty frames


def test_parser_rejects_bad_crc_and_wrong_structure():
    good = joystick_frame("up")
    flipped = bytearray(joystick_frame("down"))
    flipped[3] ^= 0x01  # one bit in the data
    xor = bytes(i ^ MAGIC for i in range(256))
    bad_frames = {
        "bit flip": bytes(flipped),
        "too short": _frame(b""),  # decodes to no byte, one is expected
        "too long": _frame(b"\x01\x02"),  # two bytes where one is expected
        "block overruns": _raw_frame(bytes([0x09 ^ MAGIC, 0x01 ^ MAGIC])),  # promises 8 bytes, the frame ends
        "bad nibble": bytes([MAGIC, 0x10, 0x00]) + cobs_encode(b"\x01").translate(xor) + bytes([MAGIC]),
        "no crc": bytes([MAGIC, MAGIC]),
    }
    for name, bad in bad_frames.items():
        assert FrameParser(1).feed(bad + good) == [bytes([0])], name  # only the good frame (key "up" is code 0)


def test_parser_ignores_unknown_key_codes():
    assert joystick_events(FrameParser(1).feed(_frame(b"\x09"))) == []


def test_pixel_data_full_of_any_value_is_fine():
    for byte in (MAGIC, 0x00, 0xFF, 0x55):
        data = bytes([byte]) * IMAGE_BYTES
        receiver = FramebufferReceiver()
        receiver.feed(image_frame(data))
        assert receiver.data == data


def test_pathological_streams_give_nothing_and_do_not_disturb_the_next_frame():
    frame = image_frame(bytes([MAGIC]) * IMAGE_BYTES)
    noise = bytes(random.Random(1).randrange(256) for _ in range(20000))
    for stream in (bytes([MAGIC]) * 20000, bytes([0x55]) * 20000, bytes(20000), bytes([0xFF]) * 20000, noise):
        parser = FrameParser(IMAGE_BYTES)
        assert parser.feed(stream) == []
        assert parser.feed(frame) == [bytes([MAGIC]) * IMAGE_BYTES]


# The CRC covers the bytes that are sent, including the COBS length bytes, so a flipped bit anywhere in the frame is a
# single-bit error and always changes the CRC. (With the CRC over the decoded data, about 1 in 1000 flips of a length
# byte got through: the blocks shift and the CRC only catches that with probability 255/256.)
def test_no_single_bit_flip_gives_a_wrong_image():
    rng = random.Random(1)
    for data in (
        bytes(rng.choice((0, MAGIC, 1, rng.randrange(256))) for _ in range(IMAGE_BYTES)),  # adversarial mix
        bytes(rng.choice((0, 0, 0, 0x7F, 0xFF)) for _ in range(IMAGE_BYTES)),  # like a sparse image
        bytes([1]) * IMAGE_BYTES,  # the longest frame
    ):
        frame = image_frame(data)
        for i in [*range(0, 80), *range(80, len(frame), 3), len(frame) - 1]:
            for bit in range(8):
                broken = bytearray(frame)
                broken[i] ^= 1 << bit
                got = FrameParser(IMAGE_BYTES).feed(bytes(broken))
                assert all(payload == data for payload in got), (i, bit)


def test_a_flipped_delimiter_between_frames_never_gives_a_wrong_frame():
    first, second = joystick_frame("left"), joystick_frame("right")
    for i in (len(first) - 1, len(first)):  # the closing AA of the first frame, the opening AA of the second
        for bit in range(8):
            stream = bytearray(first + second)
            stream[i] ^= 1 << bit
            assert all(p in (bytes([2]), bytes([3])) for p in FrameParser(1).feed(bytes(stream)))  # left=2, right=3


def test_receiver_recovers_after_lost_byte():
    first = bytes(random.Random(2).randrange(256) for _ in range(IMAGE_BYTES))
    second = bytes(random.Random(3).randrange(256) for _ in range(IMAGE_BYTES))
    receiver = FramebufferReceiver()
    receiver.feed(image_frame(first)[:-5] + image_frame(first)[-4:])  # one byte lost
    assert receiver.data == bytes(IMAGE_BYTES)
    receiver.feed(image_frame(second))
    assert receiver.data == second


# ------------------------------------------------------------- StatusBoardUart


class _Serial:  # board that reads everything and sends keys back
    def __init__(self):
        self.board, self.rx, self.writes = FramebufferReceiver(), bytearray(), 0

    def write(self, data):
        self.writes += 1
        self.board.feed(data)

    @property
    def in_waiting(self):
        return len(self.rx)

    def read(self, n):
        data, self.rx = bytes(self.rx[:n]), self.rx[n:]
        return data

    def close(self):
        pass


def test_uart_sends_changes_at_once_and_unchanged_images_once_per_refresh():
    t = [0.0]
    ser = _Serial()
    uart = StatusBoardUart(ser, clock=lambda: t[0])
    first, second = _image(0), _image(1)
    assert uart.send_image(first)
    assert ser.board.image().tobytes() == first.convert("1").tobytes()
    assert not uart.send_image(first)  # unchanged
    t[0] += REFRESH_S / 2
    assert not uart.send_image(first)
    t[0] += REFRESH_S
    assert uart.send_image(first)  # refresh
    assert uart.send_image(second)  # changed: immediately
    assert ser.board.image().tobytes() == second.convert("1").tobytes()
    assert ser.writes == 3


def test_failed_write_is_retried_with_the_next_image():
    class Broken(_Serial):
        def write(self, data):
            raise OSError("gone")

    uart = StatusBoardUart(Broken())
    img = _image()
    for _ in range(2):
        try:
            uart.send_image(img)
        except OSError:
            pass
    assert uart._last is None  # nothing recorded as sent


def test_uart_reads_joystick_frames():
    ser = _Serial()
    ser.rx += joystick_frame("right") + joystick_frame("down")
    uart = StatusBoardUart(ser)
    assert uart.read_keys() == ["right", "down"]
    assert uart.read_keys() == []
