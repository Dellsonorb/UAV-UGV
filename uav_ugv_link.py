#!/usr/bin/env python3
"""Send and receive a test target over a direct TCP connection."""

import argparse
import json
import math
import socket
import sys
import time
from uuid import uuid4


PORT = 8765
TIMEOUT = 5
MAX_LINE_BYTES = 4096


def encode_message(message):
    return (json.dumps(message, ensure_ascii=False, allow_nan=False) + "\n").encode("utf-8")


def read_message(stream):
    line = stream.readline(MAX_LINE_BYTES + 1)
    if not line or len(line) > MAX_LINE_BYTES or not line.endswith(b"\n"):
        raise ValueError("expected one newline-terminated JSON message (max 4096 bytes)")
    message = json.loads(line.decode("utf-8"))
    if not isinstance(message, dict):
        raise ValueError("expected a JSON object")
    return message


def validate_target(message):
    if message.get("type") != "test_target":
        raise ValueError("unsupported message type")
    for field in ("task_id", "frame_id"):
        value = message.get(field)
        if not isinstance(value, str) or not value.strip() or len(value) > 80:
            raise ValueError("invalid " + field)
    if type(message.get("stamp_ms")) is not int or message["stamp_ms"] <= 0:
        raise ValueError("stamp_ms must be a positive Unix timestamp in milliseconds")
    for axis in ("x_m", "y_m", "z_m"):
        value = message.get(axis)
        if type(value) not in (int, float):
            raise ValueError("invalid " + axis)
        try:
            finite = math.isfinite(value)
        except OverflowError:
            finite = False
        if not finite:
            raise ValueError("invalid " + axis)


def receive(args):
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as server:
        if sys.platform == "win32":
            server.setsockopt(socket.SOL_SOCKET, socket.SO_EXCLUSIVEADDRUSE, 1)
        else:
            server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        server.bind((args.bind, args.port))
        server.listen(8)
        address, port = server.getsockname()
        print("Listening on {}:{}".format(address, port), flush=True)
        while True:
            conn, peer = server.accept()
            with conn:
                conn.settimeout(TIMEOUT)
                try:
                    with conn.makefile("rb") as stream:
                        message = read_message(stream)
                    validate_target(message)
                    received_ms = int(time.time() * 1000)
                    print("Target from {}: {}".format(peer[0], json.dumps(message)), flush=True)
                    conn.sendall(encode_message({
                        "type": "ack",
                        "task_id": message["task_id"],
                        "status": "received",
                        "received_ms": received_ms,
                    }))
                except (OSError, ValueError) as error:
                    print("Rejected from {}: {}".format(peer[0], error), file=sys.stderr, flush=True)
                    continue
            if args.once:
                return


def send(args):
    message = {
        "type": "test_target",
        "task_id": args.task_id or uuid4().hex,
        "frame_id": args.frame,
        "stamp_ms": int(time.time() * 1000),
        "x_m": args.x,
        "y_m": args.y,
        "z_m": args.z,
    }
    validate_target(message)
    with socket.create_connection((args.host, args.port), timeout=TIMEOUT) as conn:
        started = time.monotonic()
        conn.sendall(encode_message(message))
        with conn.makefile("rb") as stream:
            reply = read_message(stream)
        elapsed_ms = (time.monotonic() - started) * 1000
    if (reply.get("type"), reply.get("task_id"), reply.get("status")) != (
        "ack", message["task_id"], "received"
    ):
        raise ValueError("unexpected acknowledgement for " + message["task_id"])
    print("ACK from {}:{} for task {} ({:.1f} ms round trip)".format(
        args.host, args.port, message["task_id"], elapsed_ms
    ))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command")
    sender = commands.add_parser("send", help="send one target and wait for its ACK")
    sender.add_argument("--host", default="192.168.3.217")
    sender.add_argument("--port", type=int, default=PORT)
    sender.add_argument("--task-id")
    sender.add_argument("--frame", default="site")
    sender.add_argument("--x", type=float, required=True)
    sender.add_argument("--y", type=float, required=True)
    sender.add_argument("--z", type=float, default=0.0)
    receiver = commands.add_parser("receive", help="receive targets and send ACKs")
    receiver.add_argument("--bind", default="127.0.0.1")
    receiver.add_argument("--port", type=int, default=PORT)
    receiver.add_argument("--once", action="store_true", help="exit after one acknowledged target")
    args = parser.parse_args()
    if args.command is None:
        parser.error("choose send or receive")
    if not 1 <= args.port <= 65535:
        parser.error("--port must be between 1 and 65535")
    try:
        if args.command == "send":
            send(args)
        else:
            receive(args)
    except (OSError, ValueError) as error:
        print("Communication error: {}".format(error), file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        return 130
    return 0


if __name__ == "__main__":
    sys.exit(main())
