"""Commands to the robot over MQTT (the firmware listens to esp/command).

    {"cmd": "speed", "rpm": 150}    new target of both motors, 0..MAX_RPM
    {"cmd": "stop"}                 full stop until the next speed command
"""

from __future__ import annotations

import json

import paho.mqtt.client as mqtt

DEFAULT_MQTT_HOST = "localhost"
DEFAULT_MQTT_PORT = 1883
COMMAND_TOPIC = "esp/command"       # MQTT_COMMAND_TOPIC in esp-fw/netHandler.h
MAX_RPM = 300                       # MAX_RPM in esp-fw/motor.h


class RobotCommands:
    """Keeps the broker connection in a background thread and sends commands.

    A command either goes out at once or is refused (False). It is never queued:
    a speed command delivered minutes later would start the robot unexpectedly.
    For the same reason QoS is 0 and nothing is retained.
    """

    def __init__(self, host: str = DEFAULT_MQTT_HOST, port: int = DEFAULT_MQTT_PORT) -> None:
        self.host = host
        self.port = port
        self._client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)
        self._client.reconnect_delay_set(min_delay=1, max_delay=5)

    def start(self) -> None:
        self._client.connect_async(self.host, self.port, keepalive=15)
        self._client.loop_start()   # also retries the first connection

    def close(self) -> None:
        self._client.disconnect()
        self._client.loop_stop()

    @property
    def connected(self) -> bool:
        """Connected to the broker. Says nothing about the robot being there."""
        return self._client.is_connected()

    def set_speed(self, rpm: int) -> bool:
        if not 0 <= rpm <= MAX_RPM:
            raise ValueError(f"rpm must be 0..{MAX_RPM}, got {rpm}")
        return self._send({"cmd": "speed", "rpm": rpm})

    def stop(self) -> bool:
        return self._send({"cmd": "stop"})

    def _send(self, command: dict) -> bool:
        if not self.connected:
            return False
        info = self._client.publish(COMMAND_TOPIC, json.dumps(command), qos=0, retain=False)
        return info.rc == mqtt.MQTT_ERR_SUCCESS
