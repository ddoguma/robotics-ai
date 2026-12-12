"""Forward JSON lines from stdin to leader_teleop (backend:=udp) as UDP datagrams on localhost."""
import socket
import sys

port = int(sys.argv[1]) if len(sys.argv) > 1 else 9870
s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
for line in sys.stdin:
    if line.startswith("{"):
        s.sendto(line.encode(), ("127.0.0.1", port))
