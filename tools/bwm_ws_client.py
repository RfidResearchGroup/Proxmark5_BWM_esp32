#!/usr/bin/env python3
#-----------------------------------------------------------------------------
# Copyright (C) Proxmark3 contributors. See AUTHORS.md for details.
#
# This program is free software: you can redistribute it and/or modify
# it under the terms of the GNU General Public License as published by
# the Free Software Foundation, either version 3 of the License, or
# (at your option) any later version.
#
# This program is distributed in the hope that it will be useful,
# but WITHOUT ANY WARRANTY; without even the implied warranty of
# MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
# GNU General Public License for more details.
#
# See LICENSE.txt for the text of the license.
#-----------------------------------------------------------------------------
# Reference client for the BWM WebSocket forward server (app_ws_server).
#
# Logs in (HMAC-SHA256 challenge) and bridges the link to a local TCP port, so
# the stock proxmark3 client can run over it:
#
#   tools/bwm_ws_client.py --url ws://pm5.local:81/pm5 --key <hex> --listen 7891
#   pm3 -p tcp:localhost:7891
#
# Other uses:
#   tools/bwm_ws_client.py --gen-key          print a random 32-byte key (hex)
#   tools/bwm_ws_client.py --url ... --key ... --login-only
#
# Needs: pip install websockets
#-----------------------------------------------------------------------------

import argparse
import asyncio
import hashlib
import hmac
import secrets
import struct
import sys

try:
    import websockets
except ImportError:
    print("needs the websockets package: pip install websockets", file=sys.stderr)
    sys.exit(2)

MAGIC_CHALLENGE = b"PM5A"
MAGIC_OK = b"PM5K"
NONCE_LEN = 16
AUTH_VERSION = 1


class LoginError(Exception):
    pass


async def login(ws, key, timeout=5.0):
    """Answer the server's challenge. Returns the server's max frame length.

    With login off on the server, no challenge arrives: returns None.
    """
    if key is None:
        return None
    try:
        msg = await asyncio.wait_for(ws.recv(), timeout)
    except asyncio.TimeoutError:
        raise LoginError("no challenge from the server (is login off?)")
    if not isinstance(msg, bytes) or len(msg) != 4 + 1 + NONCE_LEN + 2 or msg[:4] != MAGIC_CHALLENGE:
        raise LoginError(f"unexpected first message: {msg!r}")
    if msg[4] != AUTH_VERSION:
        raise LoginError(f"unsupported login version {msg[4]}")
    nonce = msg[5:5 + NONCE_LEN]
    (max_frame,) = struct.unpack_from("<H", msg, 5 + NONCE_LEN)
    await ws.send(hmac.new(key, nonce, hashlib.sha256).digest())
    try:
        reply = await asyncio.wait_for(ws.recv(), timeout)
    except websockets.ConnectionClosed as e:
        raise LoginError(f"server closed the link: {e.rcvd.code if e.rcvd else '?'} (wrong key?)")
    if reply != MAGIC_OK:
        raise LoginError(f"unexpected login reply: {reply!r}")
    return max_frame


async def bridge(url, key, port):
    """Serve one local TCP client at a time, each over a fresh WebSocket link."""

    async def handle(reader, writer):
        peer = writer.get_extra_info("peername")
        print(f"[+] local client {peer}, connecting to {url}")
        try:
            async with websockets.connect(url, max_size=None, ping_interval=None) as ws:
                max_frame = await login(ws, key) or 4096
                print(f"[+] logged in, max frame {max_frame} bytes")

                async def tcp_to_ws():
                    while True:
                        data = await reader.read(max_frame)
                        if not data:
                            break
                        await ws.send(data)
                    await ws.close()

                async def ws_to_tcp():
                    async for msg in ws:
                        if isinstance(msg, bytes):
                            writer.write(msg)
                            await writer.drain()

                done, pending = await asyncio.wait(
                    [asyncio.create_task(tcp_to_ws()), asyncio.create_task(ws_to_tcp())],
                    return_when=asyncio.FIRST_COMPLETED)
                for task in pending:
                    task.cancel()
        except (LoginError, OSError, websockets.WebSocketException) as e:
            print(f"[!] {e}")
        finally:
            writer.close()
            print(f"[-] local client {peer} closed")

    server = await asyncio.start_server(handle, "127.0.0.1", port)
    print(f"[=] bridge on tcp:127.0.0.1:{port} -> {url}")
    async with server:
        await server.serve_forever()


async def login_only(url, key):
    async with websockets.connect(url, max_size=None) as ws:
        max_frame = await login(ws, key)
        print(f"[+] logged in, max frame {max_frame} bytes" if key else "[+] connected (no login)")


def main():
    ap = argparse.ArgumentParser(description="BWM WebSocket forward client")
    ap.add_argument("--url", help="e.g. ws://192.168.1.50:81/pm5")
    ap.add_argument("--key", help="login key, hex (16..64 bytes); omit when login is off")
    ap.add_argument("--listen", type=int, metavar="PORT", help="bridge to a local TCP port")
    ap.add_argument("--login-only", action="store_true", help="log in, report, exit")
    ap.add_argument("--gen-key", action="store_true", help="print a random 32-byte key")
    args = ap.parse_args()

    if args.gen_key:
        print(secrets.token_hex(32))
        return 0
    if not args.url or not (args.listen or args.login_only):
        ap.error("--url and one of --listen / --login-only are required")

    key = None
    if args.key:
        key = bytes.fromhex(args.key)
        if not 16 <= len(key) <= 64:
            ap.error("key must be 16..64 bytes")

    try:
        if args.login_only:
            asyncio.run(login_only(args.url, key))
        else:
            asyncio.run(bridge(args.url, key, args.listen))
    except LoginError as e:
        print(f"[!] {e}", file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        pass
    return 0


if __name__ == "__main__":
    sys.exit(main())
