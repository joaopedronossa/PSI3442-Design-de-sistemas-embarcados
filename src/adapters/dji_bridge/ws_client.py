"""Cliente e servidor WebSocket RFC 6455 mínimos usando apenas a biblioteca padrão Python.

Justificativa (R09 — Reprodutibilidade):
Mantém zero dependências externas pip no núcleo Python, comunicando diretamente por
WebSocket (RFC 6455) com o servidor `org.java-websocket` no app Android Kotlin.
"""

from __future__ import annotations

import base64
import hashlib
import os
import socket
import struct
import threading
from typing import Callable

_WS_GUID = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"

OPCODE_CONTINUATION = 0x0
OPCODE_TEXT = 0x1
OPCODE_BINARY = 0x2
OPCODE_CLOSE = 0x8
OPCODE_PING = 0x9
OPCODE_PONG = 0xA


class WebSocketError(OSError):
    """Erro de protocolo ou conexão WebSocket."""


def _recv_exact(sock: socket.socket, n: int) -> bytes:
    buf = bytearray()
    while len(buf) < n:
        chunk = sock.recv(n - len(buf))
        if not chunk:
            raise EOFError("Conexão WebSocket encerrada pelo par remoto.")
        buf.extend(chunk)
    return bytes(buf)


def _compute_accept_key(sec_key: str) -> str:
    digest = hashlib.sha1((sec_key.strip() + _WS_GUID).encode("ascii")).digest()
    return base64.b64encode(digest).decode("ascii")


def build_frame(opcode: int, payload: bytes, masked: bool) -> bytes:
    """Serializa um quadro WebSocket RFC 6455 (FIN=1)."""
    header = bytearray()
    header.append(0x80 | (opcode & 0x0F))

    length = len(payload)
    mask_bit = 0x80 if masked else 0x00
    if length < 126:
        header.append(mask_bit | length)
    elif length < 65536:
        header.append(mask_bit | 126)
        header.extend(struct.pack("!H", length))
    else:
        header.append(mask_bit | 127)
        header.extend(struct.pack("!Q", length))

    if masked:
        mask_key = os.urandom(4)
        header.extend(mask_key)
        masked_payload = bytes(b ^ mask_key[i & 3] for i, b in enumerate(payload))
        return bytes(header) + masked_payload
    return bytes(header) + payload


def read_frame(sock: socket.socket) -> tuple[int, bytes]:
    """Lê um quadro WebSocket RFC 6455 (suporta mensagens fragmentadas)."""
    chunks: list[bytes] = []
    first_opcode: int | None = None

    while True:
        b1, b2 = _recv_exact(sock, 2)
        fin = (b1 & 0x80) != 0
        opcode = b1 & 0x0F
        masked = (b2 & 0x80) != 0
        length = b2 & 0x7F

        if length == 126:
            length = struct.unpack("!H", _recv_exact(sock, 2))[0]
        elif length == 127:
            length = struct.unpack("!Q", _recv_exact(sock, 8))[0]

        mask_key = _recv_exact(sock, 4) if masked else None
        payload = _recv_exact(sock, length) if length > 0 else b""
        if mask_key is not None:
            payload = bytes(b ^ mask_key[i & 3] for i, b in enumerate(payload))

        # Quadros de controle (CLOSE, PING, PONG) nunca são fragmentados
        if opcode >= 0x8:
            return opcode, payload

        if first_opcode is None:
            first_opcode = opcode
        chunks.append(payload)
        if fin:
            return first_opcode, b"".join(chunks)


class SimpleWebSocketClient:
    """Cliente WebSocket RFC 6455 thread-safe (sem dependências externas)."""

    def __init__(self, host: str, port: int, path: str = "/", timeout_s: float = 5.0) -> None:
        self.host = host
        self.port = port
        self.path = path if path.startswith("/") else f"/{path}"
        self.timeout_s = timeout_s

        self._sock: socket.socket | None = None
        self._send_lock = threading.Lock()
        self._connected = False

    @property
    def is_connected(self) -> bool:
        return self._connected and self._sock is not None

    def connect(self) -> None:
        sock = socket.create_connection((self.host, self.port), timeout=self.timeout_s)
        sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)

        sec_key = base64.b64encode(os.urandom(16)).decode("ascii")
        request = (
            f"GET {self.path} HTTP/1.1\r\n"
            f"Host: {self.host}:{self.port}\r\n"
            f"Upgrade: websocket\r\n"
            f"Connection: Upgrade\r\n"
            f"Sec-WebSocket-Key: {sec_key}\r\n"
            f"Sec-WebSocket-Version: 13\r\n"
            f"\r\n"
        ).encode("ascii")
        sock.sendall(request)

        # Lê cabeçalho HTTP até \r\n\r\n
        response = bytearray()
        while b"\r\n\r\n" not in response:
            chunk = sock.recv(4096)
            if not chunk:
                sock.close()
                raise WebSocketError("Servidor fechou a conexão durante o handshake WebSocket.")
            response.extend(chunk)
            if len(response) > 16384:
                sock.close()
                raise WebSocketError("Cabeçalho HTTP de handshake WebSocket excedeu limite.")

        header_text = bytes(response.split(b"\r\n\r\n", 1)[0]).decode("iso-8859-1")
        lines = header_text.split("\r\n")
        if not lines or " 101 " not in lines[0]:
            sock.close()
            raise WebSocketError(f"Handshake WebSocket rejeitado: {lines[0] if lines else 'vazio'}")

        headers: dict[str, str] = {}
        for line in lines[1:]:
            if ":" in line:
                k, v = line.split(":", 1)
                headers[k.strip().lower()] = v.strip()

        expected = _compute_accept_key(sec_key)
        if headers.get("sec-websocket-accept") != expected:
            sock.close()
            raise WebSocketError("Sec-WebSocket-Accept inválido no handshake.")

        self._sock = sock
        self._connected = True

    def send_text(self, text: str) -> None:
        self._send_frame(OPCODE_TEXT, text.encode("utf-8"))

    def send_pong(self, payload: bytes = b"") -> None:
        self._send_frame(OPCODE_PONG, payload)

    def _send_frame(self, opcode: int, payload: bytes) -> None:
        with self._send_lock:
            if not self._connected or self._sock is None:
                raise WebSocketError("Cliente WebSocket não conectado.")
            frame = build_frame(opcode, payload, masked=True)
            self._sock.sendall(frame)

    def recv_text(self, timeout_s: float | None = None) -> str | None:
        """Recebe a próxima mensagem de texto; retorna None em timeout."""
        sock = self._sock
        if not self._connected or sock is None:
            raise WebSocketError("Cliente WebSocket não conectado.")

        if timeout_s is not None:
            sock.settimeout(timeout_s)

        while True:
            try:
                opcode, payload = read_frame(sock)
            except socket.timeout:
                return None

            if opcode == OPCODE_TEXT:
                return payload.decode("utf-8")
            if opcode == OPCODE_PING:
                self.send_pong(payload)
                continue
            if opcode == OPCODE_PONG:
                continue
            if opcode == OPCODE_CLOSE:
                self._connected = False
                raise EOFError("Servidor enviou quadro CLOSE WebSocket.")
            # Ignora outros opcodes (ex.: binário não esperado)

    def close(self) -> None:
        sock = self._sock
        if sock is not None:
            try:
                if self._connected:
                    self._send_frame(OPCODE_CLOSE, b"")
            except OSError:
                pass
            finally:
                self._connected = False
                self._sock = None
                try:
                    sock.close()
                except OSError:
                    pass


class SimpleWebSocketServer:
    """Servidor WebSocket RFC 6455 mínimo para mocks e testes de integração locais."""

    def __init__(
        self,
        host: str = "127.0.0.1",
        port: int = 0,
        on_text: Callable[[str, Callable[[str], None]], None] | None = None,
        on_connect: Callable[[Callable[[str], None]], None] | None = None,
        on_disconnect: Callable[[], None] | None = None,
    ) -> None:
        self.host = host
        self.requested_port = port
        self._on_text = on_text
        self._on_connect = on_connect
        self._on_disconnect = on_disconnect

        self._server_sock: socket.socket | None = None
        self._client_sock: socket.socket | None = None
        self._client_send_lock = threading.Lock()
        self._stop_event = threading.Event()
        self._accept_thread: threading.Thread | None = None
        self.port: int = port

    def start(self) -> int:
        srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv.bind((self.host, self.requested_port))
        srv.listen(4)
        srv.settimeout(0.2)
        self._server_sock = srv
        self.port = int(srv.getsockname()[1])
        self._stop_event.clear()
        self._accept_thread = threading.Thread(target=self._accept_loop, daemon=True)
        self._accept_thread.start()
        return self.port

    def send_text_to_client(self, text: str) -> bool:
        with self._client_send_lock:
            sock = self._client_sock
            if sock is None:
                return False
            try:
                sock.sendall(build_frame(OPCODE_TEXT, text.encode("utf-8"), masked=False))
                return True
            except OSError:
                return False

    def _accept_loop(self) -> None:
        assert self._server_sock is not None
        while not self._stop_event.is_set():
            try:
                conn, _ = self._server_sock.accept()
            except socket.timeout:
                continue
            except OSError:
                break
            conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            self._handle_client(conn)

    def _handle_client(self, conn: socket.socket) -> None:
        try:
            conn.settimeout(2.0)
            req = bytearray()
            while b"\r\n\r\n" not in req:
                chunk = conn.recv(4096)
                if not chunk:
                    conn.close()
                    return
                req.extend(chunk)
            header_text = bytes(req.split(b"\r\n\r\n", 1)[0]).decode("iso-8859-1")
            sec_key = ""
            for line in header_text.split("\r\n")[1:]:
                if ":" in line:
                    k, v = line.split(":", 1)
                    if k.strip().lower() == "sec-websocket-key":
                        sec_key = v.strip()
                        break
            if not sec_key:
                conn.close()
                return

            accept_val = _compute_accept_key(sec_key)
            resp = (
                "HTTP/1.1 101 Switching Protocols\r\n"
                "Upgrade: websocket\r\n"
                "Connection: Upgrade\r\n"
                f"Sec-WebSocket-Accept: {accept_val}\r\n"
                "\r\n"
            ).encode("ascii")
            conn.sendall(resp)

            with self._client_send_lock:
                self._client_sock = conn

            if self._on_connect is not None:
                self._on_connect(self.send_text_to_client)

            conn.settimeout(0.1)
            while not self._stop_event.is_set():
                try:
                    opcode, payload = read_frame(conn)
                except socket.timeout:
                    continue
                except (EOFError, OSError):
                    break

                if opcode == OPCODE_TEXT and self._on_text is not None:
                    self._on_text(payload.decode("utf-8"), self.send_text_to_client)
                elif opcode == OPCODE_PING:
                    with self._client_send_lock:
                        conn.sendall(build_frame(OPCODE_PONG, payload, masked=False))
                elif opcode == OPCODE_CLOSE:
                    break
        finally:
            with self._client_send_lock:
                if self._client_sock is conn:
                    self._client_sock = None
            try:
                conn.close()
            except OSError:
                pass
            if self._on_disconnect is not None:
                self._on_disconnect()

    def stop(self) -> None:
        self._stop_event.set()
        with self._client_send_lock:
            if self._client_sock is not None:
                try:
                    self._client_sock.close()
                except OSError:
                    pass
                self._client_sock = None
        if self._server_sock is not None:
            try:
                self._server_sock.close()
            except OSError:
                pass
            self._server_sock = None
        if self._accept_thread is not None:
            self._accept_thread.join(timeout=2.0)
