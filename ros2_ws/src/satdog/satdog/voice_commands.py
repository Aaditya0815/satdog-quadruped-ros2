"""Turn short spoken phrases into robot commands. Pure Python, no ROS, so it is easy to test.

parse("walk forward for 5 seconds") -> Command("forward", 0.3, 0.0, 5.0, "Walking forward.")
Anything that isn't a short command returns None and goes to the LLM as normal conversation.
"""
import re
from typing import NamedTuple, Optional

SPEED = 0.3          # m/s sent on /cmd_vel for forward/back
TURN = 0.8           # rad/s for turns
DEFAULT_SECONDS = 3.0
MAX_WORDS = 7        # longer sentences are conversation ("Stop. Just tell me where she studied.")


class Command(NamedTuple):
    name: str
    vx: float
    wz: float
    seconds: float   # 0 = hold until the next command
    reply: str


# (name, pattern, vx, wz, reply). First match wins, so "stop" comes first.
COMMANDS = [
    ("stop",     r"\b(stop|halt|freeze|stay|don'?t move)\b",                  0.0, 0.0, "Stopping."),
    ("sit",      r"\b(sit( down)?|stand( up)?|rest|go home|home position)\b",  0.0, 0.0, "Okay, standing still."),
    ("forward",  r"\b(move|walk|go|come|run)\b.*\b(forward|ahead|straight)\b|\bcome here\b", SPEED, 0.0, "Walking forward."),
    ("backward", r"\b(move|walk|go|step|come)\b.*\bback(wards?)?\b|\bback up\b",           -SPEED, 0.0, "Going back."),
    ("left",     r"\b(turn|go|rotate|spin)\b.*\bleft\b",                       0.0, TURN, "Turning left."),
    ("right",    r"\b(turn|go|rotate|spin)\b.*\bright\b",                      0.0, -TURN, "Turning right."),
]
NUMBERS = {"one": 1, "two": 2, "three": 3, "four": 4, "five": 5, "six": 6, "seven": 7, "eight": 8, "nine": 9, "ten": 10}


def parse(text: str) -> Optional[Command]:
    t = re.sub(r"[^\w\s']", " ", text.lower())
    t = re.sub(r"\b(hey |hi |ok |okay )?(satdog|sat dog|doggy|dog)\b", " ", t).strip()
    if not t or len(t.split()) > MAX_WORDS:
        return None
    for name, pattern, vx, wz, reply in COMMANDS:
        if re.search(pattern, t):
            secs = DEFAULT_SECONDS if (vx or wz) else 0.0
            m = re.search(r"\bfor (\d+|" + "|".join(NUMBERS) + r") seconds?\b", t)
            if m and (vx or wz):
                secs = float(NUMBERS.get(m.group(1), m.group(1)))
            return Command(name, vx, wz, min(secs, 15.0), reply)
    return None


if __name__ == "__main__":
    assert parse("Move forward.").name == "forward"
    assert parse("Hey SatDog, walk forward for 5 seconds").seconds == 5.0
    assert parse("go back").vx < 0
    assert parse("Turn left please").wz > 0
    assert parse("turn right").wz < 0
    assert parse("Stop!").name == "stop" and parse("stop").vx == 0
    assert parse("sit down").name == "sit"
    assert parse("walk forward for ten seconds").seconds == 10.0
    assert parse("Stop. Just tell me where she did her PhD.") is None   # conversation, not a command
    assert parse("What is SatDog?") is None
    assert parse("Who is on my left right now?") is None
    print("voice_commands ok")
