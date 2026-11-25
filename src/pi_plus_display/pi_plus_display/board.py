# Connection to the status board (STM32 with custom firmware, SSD1309 display) over UART, 8N1.
# Each direction has exactly one message of fixed length:
#   robot -> board: image, 1024 bytes in SSD1309 layout
#   board -> robot: key code, 1 byte
# Both are sent as   AA | CRC-8 as two nibbles | COBS(payload) XOR AA | AA
# COBS (Consistent Overhead Byte Stuffing, Cheshire & Baker 1999) rewrites the bytes so that no 00 occurs in them:
# every 00 is replaced by a length byte that points to the next 00. It adds at most 1 byte per 254, so the
# frame length is bounded whatever the data is. XORing the result with AA turns the absent 00 into an absent AA,
# so AA never occurs inside a frame and every AA on the line is a frame delimiter (leading and trailing).
# The CRC-8 is computed over the bytes as they are sent (the COBS part after the XOR), so a flipped bit anywhere in
# the frame body, including a COBS length byte, is a single-bit error that the CRC always catches. It is sent first,
# as two bytes 0x0_ (high nibble, low nibble), because a plain CRC byte could be AA.
# A receiver works byte by byte with constant work per byte: it decodes the COBS bytes and runs the CRC over them, and
# at the closing AA accepts the frame if its blocks end exactly there, it decoded to the expected length and the CRC
# matches. A frame is at most 1033 bytes for the image (89.7 ms at 115200 baud), whatever the image looks like.
# The image is sent on change and otherwise once per second (REFRESH_S), so the board heals itself after
# disturbances. There are no acknowledgements. Key codes: JOYSTICK_KEYS; only key presses are sent.
# The frames are a proposal and must be agreed with the firmware.

import time
from collections.abc import Callable
from typing import Literal, Protocol

from PIL import Image

MAGIC = 0xAA  # frame delimiter, never occurs inside a frame
_XOR_MAGIC = bytes(i ^ MAGIC for i in range(256))

WIDTH, HEIGHT = 128, 64
PAGES = HEIGHT // 8  # SSD1309 in page mode: 8 pages of 8 rows
IMAGE_BYTES = PAGES * WIDTH  # one byte per column and page: 8 vertical pixels, bit 0 at the top
REFRESH_S = 1.0  # an unchanged image is also sent this often, so the board is correct again after disturbances

Key = Literal["up", "down", "left", "right", "center"]
JOYSTICK_KEYS: dict[int, Key] = {0: "up", 1: "down", 2: "left", 3: "right", 4: "center"}
KEY_CODES = {name: code for code, name in JOYSTICK_KEYS.items()}


# PIL image 128x64 -> 1024 bytes in SSD1309 layout
def to_pages(img: Image.Image) -> bytes:
    img = img.convert("1")
    px = img.load()
    assert px is not None
    out = bytearray(IMAGE_BYTES)
    for page in range(PAGES):
        for x in range(WIDTH):
            b = 0
            for bit in range(8):
                if px[x, page * 8 + bit]:
                    b |= 1 << bit
            out[page * WIDTH + x] = b
    return bytes(out)


# 1024 bytes in SSD1309 layout -> PIL image 128x64 (counterpart of to_pages)
def from_pages(data: bytes | bytearray) -> Image.Image:
    img = Image.new("1", (WIDTH, HEIGHT))
    px = img.load()
    assert px is not None
    for page in range(PAGES):
        for x in range(WIDTH):
            b = data[page * WIDTH + x]
            for bit in range(8):
                px[x, page * 8 + bit] = (b >> bit) & 1
    return img


def _crc8_step(crc: int) -> int:
    for _ in range(8):
        crc = ((crc << 1) ^ 0x07) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


_CRC8_TABLE = [_crc8_step(i) for i in range(256)]


# CRC-8 with polynomial 0x07, initial value 0, no reflection and no final XOR (CRC-8/SMBUS)
def crc8(data: bytes | bytearray) -> int:
    crc = 0
    for byte in data:
        crc = _CRC8_TABLE[crc ^ byte]
    return crc


# COBS: the data without any 00. Each block is a code byte (1 + number of data bytes before the next 00, or 255 for a
# full block of 254 bytes without 00) followed by those data bytes; the 00 that ended a block is not sent.
def cobs_encode(data: bytes) -> bytes:
    out = bytearray()
    block = bytearray()
    for byte in data:
        if len(block) == 254:  # a full block is only closed when more data follows
            out.append(255)
            out += block
            block.clear()
        if byte == 0:
            out.append(len(block) + 1)
            out += block
            block.clear()
        else:
            block.append(byte)
    out.append(len(block) + 1)
    out += block
    return bytes(out)


def _frame(payload: bytes) -> bytes:
    wire = cobs_encode(payload).translate(_XOR_MAGIC)
    crc = crc8(wire)
    return bytes([MAGIC, crc >> 4, crc & 0x0F]) + wire + bytes([MAGIC])


def image_frame(data: bytes) -> bytes:
    assert len(data) == IMAGE_BYTES
    return _frame(data)


def joystick_frame(key: Key) -> bytes:
    return _frame(bytes([KEY_CODES[key]]))


class FrameParser:
    # Byte-by-byte receiver for frames AA | CRC nibbles | COBS(payload_len bytes) XOR AA | AA (see top). The closing AA
    # finishes a frame, which is accepted if its blocks end exactly there, it decoded to payload_len bytes and the
    # CRC over the received bytes matches. Every AA also starts a new frame, so garbage before a frame costs nothing.

    def __init__(self, payload_len: int) -> None:
        self._size = payload_len
        self._reset()

    def _reset(self) -> None:
        self._data = bytearray()
        self._nibbles = bytearray()  # the two CRC bytes at the start of the frame
        self._crc = 0  # CRC over the received COBS bytes
        self._left = 0  # data bytes left in the current block
        self._zero_follows = False  # the previous block ended with a 00 that is part of the data
        self._started = False  # bytes received since the last AA
        self._bad = False  # invalid or too long, wait for the next AA

    def _complete(self) -> bool:
        return (
            self._started
            and not self._bad
            and self._left == 0
            and len(self._data) == self._size
            and len(self._nibbles) == 2
            and self._crc == (self._nibbles[0] << 4 | self._nibbles[1])
        )

    # Returns the payloads of all frames completed by data that have a valid CRC
    def feed(self, data: bytes) -> list[bytes]:
        payloads: list[bytes] = []
        for byte in data:
            if byte == MAGIC:
                if self._complete():
                    payloads.append(bytes(self._data))
                self._reset()
                continue
            self._started = True
            if self._bad:
                continue
            if len(self._nibbles) < 2:  # the CRC comes first
                if byte > 0x0F:
                    self._bad = True
                else:
                    self._nibbles.append(byte)
                continue
            self._crc = _CRC8_TABLE[self._crc ^ byte]
            byte ^= MAGIC  # now a COBS byte, never 00
            if self._left:
                self._data.append(byte)
                self._left -= 1
            else:  # a code byte
                if self._zero_follows:
                    self._data.append(0)
                self._left, self._zero_follows = byte - 1, byte != 255
            if len(self._data) > self._size:
                self._bad = True
        return payloads


# Counterpart of the board: rebuilds the display contents from the image frames
class FramebufferReceiver:
    def __init__(self) -> None:
        self._parser = FrameParser(IMAGE_BYTES)
        self.data = bytes(IMAGE_BYTES)

    def feed(self, raw: bytes) -> None:
        for payload in self._parser.feed(raw):
            self.data = payload

    def image(self) -> Image.Image:
        return from_pages(self.data)


# key codes -> key names
def joystick_events(payloads: list[bytes]) -> list[Key]:
    return [JOYSTICK_KEYS[p[0]] for p in payloads if p[0] in JOYSTICK_KEYS]


# What StatusBoardUart needs from the serial port (pyserial.Serial satisfies it)
class SerialPort(Protocol):
    @property
    def in_waiting(self) -> int: ...

    def write(self, data: bytes, /) -> int | None: ...

    def read(self, size: int, /) -> bytes: ...

    def close(self) -> None: ...


class StatusBoardUart:
    def __init__(self, ser: SerialPort, clock: Callable[[], float] = time.monotonic) -> None:
        self.ser = ser
        self._clock = clock
        self._last: bytes | None = None  # last image sent
        self._sent_at = 0.0
        self._keys = FrameParser(1)

    # Sends the image if it has changed or the last send was REFRESH_S ago; True if sent.
    # If the write fails, the old state is kept, so the next image tries again.
    def send_image(self, img: Image.Image) -> bool:
        data = to_pages(img)
        now = self._clock()
        if data == self._last and now - self._sent_at < REFRESH_S:
            return False
        self.ser.write(image_frame(data))
        self._last, self._sent_at = data, now
        return True

    def read_keys(self) -> list[Key]:
        waiting = self.ser.in_waiting
        if not waiting:
            return []
        return joystick_events(self._keys.feed(self.ser.read(waiting)))

    def close(self) -> None:
        self.ser.close()
