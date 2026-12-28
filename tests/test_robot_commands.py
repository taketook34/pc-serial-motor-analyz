import json

import pytest

from robot_commands import COMMAND_TOPIC, RobotCommands


class FakeClient:
    def __init__(self, connected=True):
        self._connected = connected
        self.sent = []

    def is_connected(self):
        return self._connected

    def publish(self, topic, payload, qos, retain):
        self.sent.append((topic, json.loads(payload), qos, retain))

        class Info:
            rc = 0
        return Info


def commands(connected=True):
    c = RobotCommands()
    c._client = FakeClient(connected)
    return c


def test_command_format():
    c = commands()
    assert c.set_speed(150) and c.set_speed(0) and c.stop()
    assert c._client.sent == [
        (COMMAND_TOPIC, {"cmd": "speed", "rpm": 150}, 0, False),
        (COMMAND_TOPIC, {"cmd": "speed", "rpm": 0}, 0, False),
        (COMMAND_TOPIC, {"cmd": "stop"}, 0, False),
    ]


def test_without_a_connection_nothing_is_queued():
    c = commands(connected=False)
    assert not c.set_speed(150) and not c.stop()
    assert c._client.sent == []


@pytest.mark.parametrize("rpm", [-1, 301])
def test_speed_out_of_range(rpm):
    c = commands()
    with pytest.raises(ValueError):
        c.set_speed(rpm)
    assert c._client.sent == []
