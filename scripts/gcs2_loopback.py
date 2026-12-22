#!/usr/bin/env python3
"""Forward a host loopback port to the GCS Gateway inside skysentinel-dev."""

import argparse
import os
import socket
import sys
from threading import Thread


def port_number(value: str) -> int:
    port = int(value)
    if not 1024 <= port <= 65535:
        raise argparse.ArgumentTypeError("port must be between 1024 and 65535")
    return port


def forward(gateway_port: int) -> None:
    with socket.create_connection(("127.0.0.1", gateway_port), timeout=3) as upstream:
        upstream.settimeout(None)

        def upload() -> None:
            try:
                while chunk := os.read(sys.stdin.fileno(), 65536):
                    upstream.sendall(chunk)
                upstream.shutdown(socket.SHUT_WR)
            except OSError:
                pass

        Thread(target=upload, daemon=True).start()
        while chunk := upstream.recv(65536):
            sys.stdout.buffer.write(chunk)
            sys.stdout.buffer.flush()


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=port_number, default=18765, help="host port")
    parser.add_argument("--gateway-port", type=port_number, default=8765)
    parser.add_argument("--stream", action="store_true", help=argparse.SUPPRESS)
    args = parser.parse_args()
    if args.stream:
        forward(args.gateway_port)
        return
    os.execlp(
        "socat", "socat",
        f"TCP-LISTEN:{args.port},bind=127.0.0.1,reuseaddr,fork",
        "EXEC:docker exec -i skysentinel-dev python3 "
        "/workspace/SkySentinel/scripts/gcs2_loopback.py "
        f"--stream --gateway-port {args.gateway_port}",
    )


if __name__ == "__main__":
    main()
