"""Exercise an early XRPC response with actual, deterministic Unix socket I/O."""

import http.client
import socket
import subprocess
import sys
import threading
import unittest
from unittest.mock import patch

from harness import Client, ToolsClient, UnixConnection


class EarlyResponseTest(unittest.TestCase):
    def exchange(self, response):
        sent = []
        client, peer = socket.socketpair()
        self.addCleanup(client.close)
        self.addCleanup(peer.close)
        client.settimeout(2)
        peer.settimeout(2)

        class Connection(UnixConnection):
            def connect(self):
                self.sock = client

            def send(self, data):
                if sent:
                    # The host rejected the headers. Finish the response before
                    # the client's second send, so that the body hits EPIPE.
                    peer.sendall(response)
                    peer.shutdown(socket.SHUT_WR)
                    client.shutdown(socket.SHUT_WR)
                sent.append(data)
                super().send(data)

        with patch("harness.UnixConnection", Connection):
            try:
                return ToolsClient("unused").request("POST", "/api/v1/publish", {}, "stale")
            finally:
                self.assertEqual(len(sent), 2)
                self.assertIn(b"X-Xrpc-Instance-ID: stale", sent[0])
                with peer.makefile("rb") as stream:
                    self.assertEqual(stream.read(), sent[0])

    def test_conflict_is_read_without_replaying_the_post(self):
        status, _, body = self.exchange(
            b"HTTP/1.1 409 Conflict\r\nContent-Length: 19\r\n\r\n" b'{"code":"conflict"}')
        self.assertEqual((status, body), (409, {"code": "conflict"}))

    def test_eof_is_not_a_conflict(self):
        with self.assertRaises(http.client.RemoteDisconnected):
            self.exchange(b"")

    def test_incomplete_post_cannot_appear_successful(self):
        with self.assertRaises(BrokenPipeError):
            self.exchange(b"HTTP/1.1 200 OK\r\nContent-Length: 0\r\n\r\n")


class ControlWatchTest(unittest.TestCase):
    def test_closed_and_already_exited_watch_releases_its_pipes(self):
        fixture = Client.__new__(Client)
        fixture.renew_stop = threading.Event()
        fixture.renew_thread = None
        watch = subprocess.Popen([sys.executable, "-c", "pass"], text=True,
                                 stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        fixture.control_watch = watch
        self.addCleanup(fixture.close)
        watch.wait(timeout=10)
        fixture.close()
        for pipe in (watch.stdin, watch.stdout, watch.stderr):
            self.assertTrue(pipe.closed)
        self.assertIsNone(fixture.control_watch)
