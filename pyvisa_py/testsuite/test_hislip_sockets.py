"""Tests for HiSLIP socket handling: readiness waits, timeouts and open failures."""

import select
import socket
import struct
import threading
from unittest.mock import patch

import pytest

from pyvisa_py.protocols import hislip
from pyvisa_py.protocols.hislip import (
    HEADER_FORMAT,
    MESSAGETYPE,
    CancellableSocket,
    wait_readable,
)


class TestWaitReadable:
    """wait_readable must cope with the timeouts VISA can produce."""

    def setup_method(self):
        self.a, self.b = socket.socketpair()

    def teardown_method(self):
        self.a.close()
        self.b.close()

    def test_infinite_visa_timeout_does_not_overflow(self):
        self.b.sendall(b"x")
        # What the session layer sets for VI_TMO_INFINITE (0xFFFFFFFF ms).
        assert wait_readable([self.a], 1e-3 * 0xFFFFFFFF) == [self.a]

    @pytest.mark.skipif(
        not hasattr(select, "poll"), reason="select.poll is not available (Windows)"
    )
    def test_timeout_is_clamped_to_the_largest_poll_value(self):
        with patch.object(select, "poll") as poll_factory:
            poller = poll_factory.return_value
            poller.poll.return_value = []
            wait_readable([self.a], 1e-3 * 0xFFFFFFFF)

        poller.poll.assert_called_once_with((1 << 31) - 1)

    def test_falls_back_to_select_without_poll(self, monkeypatch):
        """Platforms without select.poll (Windows) use select.select."""
        monkeypatch.delattr(select, "poll", raising=False)

        assert wait_readable([self.a], 0) == []
        self.b.sendall(b"x")
        assert wait_readable([self.a], 1e-3 * 0xFFFFFFFF) == [self.a]

    def test_immediate_timeout(self):
        assert wait_readable([self.a], 0) == []

    def test_none_waits_until_data_arrives(self):
        threading.Timer(0.05, lambda: self.b.sendall(b"x")).start()

        assert wait_readable([self.a], None) == [self.a]

    def test_reports_only_the_readable_sockets(self):
        c, d = socket.socketpair()
        try:
            self.b.sendall(b"x")
            assert wait_readable([self.a, c], 0.5) == [self.a]
        finally:
            c.close()
            d.close()

    def test_zero_timeout_raises_socket_timeout_not_blocking_error(self):
        sock = CancellableSocket(self.a.dup())
        try:
            sock.settimeout(0)
            with pytest.raises(socket.timeout):
                sock.recv_into(bytearray(4), 4)
        finally:
            sock.close()


# --------------------------------------------------------------------------- #
# Instrument.__init__ must not leak connections or threads when it fails
# --------------------------------------------------------------------------- #
def _header(msg_type, control_code=0, parameter=0, length=0):
    return struct.pack(
        HEADER_FORMAT, b"HS", MESSAGETYPE[msg_type], control_code, parameter, length
    )


def _recv_exact(sock, n):
    data = b""
    while len(data) < n:
        chunk = sock.recv(n - len(data))
        if not chunk:
            raise ConnectionError
        data += chunk
    return data


class _Peer:
    """The server end of a socketpair, answering just enough HiSLIP.

    ``closed`` is set once the client end has been closed (the peer sees EOF).
    """

    def __init__(self, role, *, garbage=False, answer_max_msg_size=True):
        self.sock, client = socket.socketpair()
        self.closed = threading.Event()
        self.client = _TcpLike(fileno=client.detach())
        self.role = role
        self.garbage = garbage
        self.answer_max_msg_size = answer_max_msg_size
        self.thread = threading.Thread(target=self._serve, daemon=True)
        self.thread.start()

    def _serve(self):
        try:
            *_, length = struct.unpack(HEADER_FORMAT, _recv_exact(self.sock, 16))
            if length:
                _recv_exact(self.sock, length)
            if self.garbage:
                self.sock.sendall(b"XX" + b"\0" * 14)
            elif self.role == "sync":
                self.sock.sendall(_header("InitializeResponse", 0, (0x0100 << 16) | 5))
            else:
                self.sock.sendall(_header("AsyncInitializeResponse"))
                if self.answer_max_msg_size:
                    _recv_exact(self.sock, 16 + 8)
                    self.sock.sendall(
                        _header("AsyncMaxMsgSizeResponse", length=8)
                        + struct.pack("!Q", 1 << 20)
                    )
            while self.sock.recv(4096):  # until the client closes its end
                pass
        except (ConnectionError, OSError):
            pass
        finally:
            self.closed.set()
            self.sock.close()


class _TcpLike(socket.socket):
    """socketpair end that tolerates TCP-only socket options."""

    def setsockopt(self, *args, **kwargs):
        try:
            super().setsockopt(*args, **kwargs)
        except OSError:
            pass


@pytest.fixture
def connections(monkeypatch):
    """Make socket.create_connection hand out the given peers in order."""
    peers = []

    def fake_create_connection(address, timeout=None, **kwargs):
        peer = peers.pop(0)
        peer.client.settimeout(timeout)
        return peer.client

    monkeypatch.setattr(socket, "create_connection", fake_create_connection)
    return peers


def _threads():
    return {t for t in threading.enumerate() if t.is_alive()}


# In the tests below the exception is kept (``as excinfo``) while the peers are
# checked. That keeps the failed constructor's frame, and so its sockets, alive:
# without explicit cleanup they would otherwise be closed by garbage collection
# as soon as the exception is dropped, which would hide a leak.


def test_failing_sync_initialisation_closes_the_connection(connections):
    sync = _Peer("sync", garbage=True)
    connections.append(sync)

    with pytest.raises(RuntimeError, match="synchronization") as excinfo:
        hislip.Instrument("host", timeout=1)

    assert sync.closed.wait(2), "the sync connection was left open"
    assert excinfo.value is not None


def test_failing_async_initialisation_closes_both_connections(connections):
    sync = _Peer("sync")
    async_ = _Peer("async", garbage=True)
    connections.extend([sync, async_])

    with pytest.raises(RuntimeError, match="synchronization") as excinfo:
        hislip.Instrument("host", timeout=1)

    assert sync.closed.wait(2), "the sync connection was left open"
    assert async_.closed.wait(2), "the async connection was left open"
    assert excinfo.value is not None


def test_failure_after_the_async_channel_started_stops_its_thread(connections):
    """A server that never answers AsyncMaxMsgSize makes the open time out."""
    before = _threads()
    sync = _Peer("sync")
    async_ = _Peer("async", answer_max_msg_size=False)
    connections.extend([sync, async_])

    with pytest.raises(socket.timeout) as excinfo:
        hislip.Instrument("host", timeout=0.3)

    assert sync.closed.wait(2), "the sync connection was left open"
    assert async_.closed.wait(2), "the async connection was left open"
    leaked = [
        t
        for t in _threads() - before
        if t is not sync.thread and t is not async_.thread and t.is_alive()
    ]
    assert not leaked, f"threads left running: {leaked}"
    assert excinfo.value is not None


def test_connections_use_create_connection_so_ipv6_hosts_work(monkeypatch):
    calls = []

    def fake_create_connection(address, timeout=None, **kwargs):
        calls.append((address, timeout))
        raise OSError("not connecting")

    monkeypatch.setattr(socket, "create_connection", fake_create_connection)

    with pytest.raises(OSError):
        hislip.Instrument("fe80::1", port=4880, open_timeout=2500)

    assert calls == [(("fe80::1", 4880), 2.5)]
