import socket
import threading
import time
import unittest

from vb300_nodes.mqtt_client import MqttClient, PINGREQ, PINGRESP


class MqttClientTest(unittest.TestCase):
    def test_pingreq_is_two_bytes_and_clears_on_pingresp(self):
        client_sock, broker_sock = socket.socketpair()
        try:
            client_sock.settimeout(0.2)
            broker_sock.settimeout(2.0)

            client = MqttClient('127.0.0.1', keepalive=5)
            client._sock = client_sock
            client._connected.set()
            # Force immediate PINGREQ on first iteration
            client.keepalive = 0.2

            received = bytearray()

            def broker():
                data = broker_sock.recv(16)
                received.extend(data)
                broker_sock.sendall(bytes([PINGRESP, 0x00]))
                time.sleep(0.05)
                client._stop.set()
                broker_sock.close()

            t = threading.Thread(target=broker, daemon=True)
            t.start()
            try:
                client._rx_loop()
            except ConnectionError:
                pass
            t.join(timeout=2.0)

            self.assertEqual(bytes(received), bytes([PINGREQ, 0x00]))
            self.assertIsNone(client._ping_pending_since)
        finally:
            client_sock.close()
            broker_sock.close()

    def test_missing_pingresp_raises_timeout(self):
        client_sock, broker_sock = socket.socketpair()
        try:
            client_sock.settimeout(0.05)
            client = MqttClient('127.0.0.1', keepalive=5)
            client._sock = client_sock
            client._connected.set()
            client.keepalive = 0.2

            with self.assertRaisesRegex(ConnectionError, 'PINGRESP timeout'):
                client._rx_loop()
        finally:
            client_sock.close()
            broker_sock.close()

    def test_stop_does_not_block_when_outq_is_full(self):
        client = MqttClient('127.0.0.1')
        while not client._outq.full():
            client._outq.put_nowait(b'x')

        t0 = time.monotonic()
        client.stop()
        self.assertLess(time.monotonic() - t0, 1.0)


if __name__ == '__main__':
    unittest.main()
