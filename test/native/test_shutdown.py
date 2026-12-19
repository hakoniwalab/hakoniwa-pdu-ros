"""A terminal may signal the group before launch forwards SIGINT again."""

import signal

import pytest

from hakoniwa_pdu_ros.shutdown import shutdown_requested


def test_duplicate_interrupt_during_cleanup():
    previous = signal.getsignal(signal.SIGINT)
    events = []
    with shutdown_requested() as stopping:
        assert not stopping()
        try:
            signal.raise_signal(signal.SIGINT)
            assert stopping()
        finally:
            events.append("joining")
            signal.raise_signal(signal.SIGINT)
            events.append("joined")
    assert events == ["joining", "joined"]
    assert signal.getsignal(signal.SIGINT) is previous


def test_cleanup_error_is_visible():
    previous = signal.getsignal(signal.SIGINT)
    with pytest.raises(RuntimeError, match="cleanup"):
        with shutdown_requested():
            raise RuntimeError("cleanup")
    assert signal.getsignal(signal.SIGINT) is previous


@pytest.mark.parametrize("service", [False, True])
def test_launch_interrupts_during_spin_and_destroy(monkeypatch, service):
    from unittest.mock import Mock

    pytest.importorskip("rclpy")
    from hakoniwa_pdu_ros import bridge_node, service_server_node

    module = service_server_node if service else bridge_node
    node = Mock()
    executor = Mock()

    def spin_once(*, timeout_sec):
        assert timeout_sec > 0
        assert executor.spin_once.call_count == 1
        signal.raise_signal(signal.SIGINT)

    executor.spin_once.side_effect = spin_once
    node.destroy_node.side_effect = lambda: signal.raise_signal(signal.SIGINT)
    original = signal.getsignal(signal.SIGINT)
    if service:
        binding = Mock()
        monkeypatch.setattr(module, "load_service_binding", lambda _: binding)
        monkeypatch.setattr(module, "resolve_shm_services", lambda *_: [])
        monkeypatch.setattr(module, "HakoniwaRosServiceServerNode", lambda *_: node)
        monkeypatch.setattr(module, "MultiThreadedExecutor", lambda: executor)
        module.run("test.json", rpc_library="test.so")
    else:
        monkeypatch.setattr(module, "HakoniwaRosBridgeNode", lambda _: node)
        monkeypatch.setattr(module, "SingleThreadedExecutor", lambda: executor)
        module.run()

    node.destroy_node.assert_called_once()
    executor.shutdown.assert_called_once()
    assert not module.rclpy.ok()
    assert signal.getsignal(signal.SIGINT) is original
