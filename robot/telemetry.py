# telemetry.py
# Fire-and-forget UDP JSON. Losing a packet is fine.
import json
import socket
import time
from . import config


class Telemetry:
    def __init__(self):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.addr = (config.TELEMETRY_HOST, config.TELEMETRY_PORT)

    def send(self, **fields):
        fields["t"] = time.time()
        self.sock.sendto(json.dumps(fields).encode(), self.addr)
