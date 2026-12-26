import json
import re

ACTIONS = ("none", "follow", "read", "happy", "sleep")


def checksum(body):
    """Add the bytes, keep the lowest 8 bits, flip them all."""
    return ~sum(body) & 0xFF


def packet(motor, degrees):
    """The 9 bytes that send a servo to an angle: FF FF ID 05 03 2A LOW HIGH CHECKSUM.
    0° is step 2048 and a full turn is 4096 steps. The checksum covers everything after FF FF."""
    pos = round(2048 + degrees * 4096 / 360)
    body = bytes([motor, 5, 3, 0x2A, pos & 0xFF, pos >> 8])
    return b"\xff\xff" + body + bytes([checksum(body)])


def read_packet(data):
    """Return (motor, degrees), or None if it isn't 9 bytes, or the start or checksum is wrong."""
    if len(data) != 9 or data[:2] != b"\xff\xff" or checksum(data[2:8]) != data[8]:
        return None
    return data[2], (data[6] + 256 * data[7] - 2048) * 360 / 4096


def parse(text):
    """Turn an AI's raw text into (say, action). Find the {...} part, read it as JSON
    and take the keys "say" and "action". Judge them separately: a say that isn't text becomes "",
    an action not in ACTIONS becomes "none". If there is no valid JSON, return ("", "none"). Never raise."""
    try:
        d = json.loads(re.search(r"\{.*\}", text, re.S)[0])
    except (TypeError, ValueError):
        return "", "none"
    say, act = d.get("say"), d.get("action")
    return say if isinstance(say, str) else "", act if isinstance(act, str) and act in ACTIONS else "none"


class Watchdog:
    """Trips when nothing has fed it for `patience` seconds."""

    def __init__(self, patience):  # given
        self.patience, self.last = patience, None

    def feed(self, now):
        """Record that the program is alive."""
        self.last = now

    def tripped(self, now):
        """True if it was fed once, but not within the last `patience` seconds."""
        return self.last is not None and now - self.last > self.patience


class Gate:
    """Lets an answer through only if nobody has said stop since the question."""

    def __init__(self):  # given
        self.turn = 0

    def ask(self):
        """Return a ticket for a new question."""
        return self.turn

    def stop(self):
        """Cancel every ticket handed out so far."""
        self.turn += 1

    def allows(self, ticket):
        """True if this ticket has not been cancelled."""
        return ticket == self.turn
