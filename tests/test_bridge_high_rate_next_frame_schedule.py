from __future__ import annotations

from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT / "plugin" / "PI_ISMPU_UDP_Bridge.py"


def test_high_rate_transport_probe_requests_each_next_simulator_frame() -> None:
    source = SOURCE.read_text(encoding="utf-8")
    assert 'if float(self.config["send_rate_hz"]) >= 45.0:' in source
    assert "return -1.0" in source
    assert "never fabricates duplicate packets" in source
