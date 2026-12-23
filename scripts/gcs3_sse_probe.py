#!/usr/bin/env python3
"""Measure event cadence and content type for the Gateway SSE endpoint."""

import argparse
import json
import time
import urllib.request


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument('--url', default='http://127.0.0.1:18769/events')
    parser.add_argument('--duration', type=float, default=60)
    args = parser.parse_args()

    start = time.time()
    events = 0
    gaps = []
    last = None
    with urllib.request.urlopen(args.url, timeout=10) as response:
        content_type = response.headers.get('Content-Type', '')
        buffer = b''
        while time.time() - start < args.duration:
            chunk = response.read(65536)
            if not chunk:
                break
            buffer += chunk
            while b'\n\n' in buffer:
                frame, buffer = buffer.split(b'\n\n', 1)
                if frame.startswith(b'data: '):
                    now = time.time()
                    if last is not None:
                        gaps.append(now - last)
                    last = now
                    events += 1
    print(json.dumps({
        'duration_s': round(time.time() - start, 2),
        'events': events,
        'content_type': content_type,
        'max_gap_s': round(max(gaps), 3) if gaps else None,
        'avg_interval_s': round(sum(gaps) / len(gaps), 3) if gaps else None,
    }, ensure_ascii=False))


if __name__ == '__main__':
    main()
