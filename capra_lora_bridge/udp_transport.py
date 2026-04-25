"""
capra_lora_bridge.udp_transport
================================
Thin UDP helpers that mirror the capra_udp_bridge approach:
  - one TX socket for sending
  - one RX socket bound to a local port, polled in a background thread
"""

import socket
import threading
from typing import Callable


class UdpTransport:
    """
    Non-blocking UDP sender + blocking-receive background thread.

    Parameters
    ----------
    remote_ip   : str   – destination IP
    remote_port : int   – destination port (TX)
    local_port  : int   – port to bind for RX
    on_receive  : Callable[[bytes], None] – called from RX thread on each datagram
    logger      : rclcpp-style logger (needs .info / .error / .warn)
    """

    BUFFER_SIZE = 65536

    def __init__(
        self,
        remote_ip: str,
        remote_port: int,
        local_port: int,
        on_receive: Callable[[bytes], None],
        logger,
    ):
        self._remote = (remote_ip, remote_port)
        self._on_receive = on_receive
        self._logger = logger
        self._running = False

        # TX socket (same pattern as udp_bridge – plain SOCK_DGRAM, no bind)
        self._tx_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

        # RX socket – bound to local_port on all interfaces
        self._rx_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._rx_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._rx_sock.bind(("", local_port))
        self._rx_sock.settimeout(1.0)   # allows clean shutdown

        logger.info(f"[UDP] TX → {remote_ip}:{remote_port}  |  RX ← :{local_port}")

    def send(self, data: bytes) -> None:
        try:
            self._tx_sock.sendto(data, self._remote)
        except OSError as exc:
            self._logger.error(f"[UDP TX FAIL] {exc}")

    def start(self) -> None:
        self._running = True
        self._thread = threading.Thread(target=self._rx_loop, daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._running = False
        self._tx_sock.close()
        self._rx_sock.close()

    def _rx_loop(self) -> None:
        self._logger.info("[UDP RX] thread started")
        while self._running:
            try:
                data, _ = self._rx_sock.recvfrom(self.BUFFER_SIZE)
                self._on_receive(data)
            except socket.timeout:
                continue
            except OSError:
                break
