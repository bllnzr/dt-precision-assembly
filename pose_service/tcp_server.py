"""
Minimal TCP server for the pose request protocol used by the Unity client
(unity/Scripts/PoseServiceClient.cs):

    client -> server : the ASCII text "get pose"
    server -> client : one JSON object {"translation": [tx, ty, tz], "Rotation": [rx, ry, rz]}

The server answers a pending request with the next pose the estimator produces.
If no pose is produced in time, the client times out and reconnects.
"""
from __future__ import annotations

import logging
import socket
import threading

log = logging.getLogger(__name__)

REQUEST = "get pose"


class PoseServer:
    def __init__(self, host: str = "0.0.0.0", port: int = 5000):
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self._sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._sock.bind((host, port))
        self._sock.listen(1)
        self._conn: socket.socket | None = None
        self._lock = threading.Lock()
        self._pending = False
        log.info("Pose server listening on %s:%d", host, port)

    @property
    def client_connected(self) -> bool:
        return self._conn is not None

    def start(self) -> None:
        threading.Thread(target=self._accept_loop, daemon=True).start()

    def request_pending(self) -> bool:
        return self._pending

    def send_pose(self, payload: bytes) -> bool:
        """Send a pose if the client has an unanswered request. Returns True if sent."""
        with self._lock:
            if self._conn is None or not self._pending:
                return False
            try:
                self._conn.sendall(payload)
                self._pending = False
                return True
            except OSError as e:
                log.warning("Send failed: %s", e)
                self._drop()
                return False

    # ------------------------------------------------------------------ internals

    def _accept_loop(self) -> None:
        while True:
            conn, addr = self._sock.accept()
            log.info("Client connected from %s:%d", *addr)
            with self._lock:
                self._drop()           # one client at a time; a reconnect replaces the old one
                self._conn = conn
                self._pending = False
            threading.Thread(target=self._read_loop, args=(conn,), daemon=True).start()

    def _read_loop(self, conn: socket.socket) -> None:
        while True:
            try:
                data = conn.recv(1024)
            except OSError:
                data = b""
            if not data:
                with self._lock:
                    if self._conn is conn:
                        log.info("Client disconnected")
                        self._drop()
                return
            if REQUEST in data.decode("ascii", errors="ignore"):
                with self._lock:
                    if self._conn is conn:
                        self._pending = True

    def _drop(self) -> None:
        if self._conn is not None:
            try:
                self._conn.close()
            except OSError:
                pass
        self._conn = None
        self._pending = False
