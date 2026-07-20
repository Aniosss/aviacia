from __future__ import annotations

import json
import socket
import threading
import unittest

from scripts.send_xppython_fault_profile import send_payload


class FaultProfileUdpClientTests(unittest.TestCase):
    def test_ignores_binary_datagram_before_bridge_reply(self) -> None:
        ready = threading.Event()
        port_holder: list[int] = []

        def server() -> None:
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
                sock.bind(("127.0.0.1", 0))
                port_holder.append(sock.getsockname()[1])
                ready.set()
                _request, client = sock.recvfrom(65535)
                sock.sendto(b"\xff\x00not-json", client)
                sock.sendto(json.dumps({"ok": True, "action": "fault_status"}).encode("utf-8"), client)

        thread = threading.Thread(target=server, daemon=True)
        thread.start()
        self.assertTrue(ready.wait(timeout=1.0))
        reply = send_payload({"action": "fault_status"}, "127.0.0.1", port_holder[0], 1.0)
        thread.join(timeout=1.0)

        self.assertEqual(reply, {"ok": True, "action": "fault_status"})


if __name__ == "__main__":
    unittest.main()
