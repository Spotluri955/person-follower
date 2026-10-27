# telemetry_viewer.py
# Run on the laptop. Prints incoming telemetry packets.
import json
import socket

PORT = 5005

sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.bind(("0.0.0.0", PORT))
print(f"listening on {PORT}")
while True:
    data, _ = sock.recvfrom(2048)
    print(json.loads(data))
