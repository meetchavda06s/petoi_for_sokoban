import json
import socket
import time

from sokoban import config
from sokoban.link import Link


def test_pocketbot_status_and_estop_received():
    cfg = config.load()
    # port 0 = a free port chosen by the OS (fixed ports like 50606 can fall into a Windows reserved range)
    cfg.link["listen_port"] = 0
    cfg.link["send_to"] = ["127.0.0.1"]
    link = Link(cfg)
    assert link.rx is not None, "could not open a UDP listening port"
    port = link.rx.getsockname()[1]
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    msg = {"v": 1, "t": time.time(), "from": "pocketbot", "mode": "moving", "goal": [1, 2], "radius_mm": 80, "estop": True}
    s.sendto(json.dumps(msg).encode(), ("127.0.0.1", port))
    s.sendto(json.dumps(dict(msg, v=99)).encode(), ("127.0.0.1", port))  # wrong version is rejected
    time.sleep(0.2)
    st = link.poll()
    assert st is not None and st["estop"] is True and st["radius_mm"] == 80
    assert link.bad_count == 1
    link.close()
    s.close()


def test_remote_stop_survives_timeout_until_a_newer_clear(monkeypatch):
    from sokoban import link as link_module

    cfg = config.load()
    cfg.link["listen_port"] = 0
    clock = [10.0]
    monkeypatch.setattr(link_module.time, "monotonic", lambda: clock[0])
    link = Link(cfg)
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sender:
        def send(stamp, **status):
            data = {"v": 1, "from": "pocketbot", "t": stamp, "radius_mm": 80, **status}
            sender.sendto(json.dumps(data).encode(), ("127.0.0.1", link.rx.getsockname()[1]))
            return link.poll()

        assert send(100, estop=True)["estop"]
        clock[0] += 2
        assert not link.online and link.poll() == {"estop": True}
        assert send(99, estop=False)["estop"]  # a delayed pre-stop packet
        assert send(101)["estop"]  # telemetry alone does not clear a stop
        assert not send(102, estop=False)["estop"]
    link.close()
