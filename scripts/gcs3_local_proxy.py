#!/usr/bin/env python3
"""Forward a local browser port to the Gateway in skysentinel-dev.

Unlike a shell background pipeline, this process owns each docker exec child
and keeps the client socket open for SSE and media responses.
"""

import argparse
import signal
import socket
import subprocess
import threading


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", type=int, default=18765)
    parser.add_argument("--container", default="skysentinel-dev")
    parser.add_argument("--gateway-port", type=int, default=8765)
    args = parser.parse_args()

    listener = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    listener.bind(("127.0.0.1", args.port))
    listener.listen(16)
    listener.settimeout(1.0)
    stopping = threading.Event()
    print(f"GCS local proxy listening http://127.0.0.1:{args.port}", flush=True)

    def stop_proxy(_signum: int, _frame: object) -> None:
        stopping.set()
        listener.close()

    signal.signal(signal.SIGINT, stop_proxy)
    signal.signal(signal.SIGTERM, stop_proxy)

    def handle_client(client: socket.socket) -> None:
        child = subprocess.Popen(
            ["docker", "exec", "-i", args.container, "python3",
             "/workspace/SkySentinel/scripts/gcs2_loopback.py", "--stream",
             "--gateway-port", str(args.gateway_port)],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE,
        )
        def browser_to_gateway() -> None:
            try:
                while data := client.recv(65536):
                    child.stdin.write(data)
                    child.stdin.flush()
            except (BrokenPipeError, OSError):
                pass

        threading.Thread(target=browser_to_gateway, daemon=True).start()
        try:
            while data := child.stdout.read(65536):
                try:
                    client.sendall(data)
                except OSError:
                    break
        finally:
            client.close()
            child.stdin.close()
            child.terminate()
            try:
                child.wait(timeout=3)
            except subprocess.TimeoutExpired:
                child.kill()
                child.wait()

    while not stopping.is_set():
        try:
            client, _ = listener.accept()
        except socket.timeout:
            continue
        except OSError:
            if stopping.is_set():
                break
            raise
        threading.Thread(target=handle_client, args=(client,), daemon=True).start()


if __name__ == "__main__":
    main()
