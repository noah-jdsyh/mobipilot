"""最小 MQTT 3.1.1 客户端（明文 TCP，无 TLS/无认证）。

只实现本车远程驾驶需要的最小子集：CONNECT / SUBSCRIBE / PUBLISH(QoS0,1) /
PUBACK / PINGREQ / PINGRESP / DISCONNECT，带自动重连与订阅恢复。

之所以不用 paho-mqtt：车端控制器为离线部署环境，不便安装第三方包；
平台侧接口是明文 MQTT、JSON、QoS0/1，协议子集足够。
"""

import queue
import socket
import struct
import threading
import time
import logging

log = logging.getLogger('mqtt_client')

CONNECT = 0x10
CONNACK = 0x20
PUBLISH = 0x30
PUBACK = 0x40
SUBSCRIBE = 0x82
SUBACK = 0x90
PINGREQ = 0xC0
PINGRESP = 0xD0
DISCONNECT = 0xE0


def _encode_remaining_length(n: int) -> bytes:
    out = bytearray()
    while True:
        b = n % 128
        n //= 128
        if n > 0:
            b |= 0x80
        out.append(b)
        if n == 0:
            return bytes(out)


def _encode_str(s: str) -> bytes:
    raw = s.encode('utf-8')
    return struct.pack('!H', len(raw)) + raw


def _decode_remaining_length(sock) -> int:
    multiplier = 1
    value = 0
    while True:
        b = sock.recv(1)
        if not b:
            raise ConnectionError('socket closed while reading length')
        byte = b[0]
        value += (byte & 0x7F) * multiplier
        if (byte & 0x80) == 0:
            return value
        multiplier *= 128
        if multiplier > 128 ** 3:
            raise ConnectionError('malformed remaining length')


def _recv_exact(sock, n: int) -> bytes:
    buf = bytearray()
    while len(buf) < n:
        chunk = sock.recv(n - len(buf))
        if not chunk:
            raise ConnectionError('socket closed')
        buf.extend(chunk)
    return bytes(buf)


class MqttClient:
    """线程安全的最小 MQTT 客户端。

    on_message(topic: str, payload: bytes, qos: int) 在接收线程内回调，
    回调里不要做耗时操作。
    """

    def __init__(self, host, port=1883, client_id='vb300', keepalive=30,
                 on_message=None, connect_timeout=5.0):
        self.host = host
        self.port = port
        self.client_id = client_id
        self.keepalive = max(5, int(keepalive))
        self.on_message = on_message
        self.connect_timeout = connect_timeout

        self._sock = None
        self._lock = threading.Lock()
        self._send_lock = threading.Lock()
        self._pid = 0
        self._subscriptions = []
        self._connected = threading.Event()
        self._stop = threading.Event()
        self._thread = None
        self._ping_pending_since = None
        # 发送走独立线程: 4G 链路一次停顿可达 5s 以上, 若在 ROS 定时器里同步
        # sendall, 会连带把控制/看门狗定时器一起卡住, 也会拖慢 PINGREQ 被 broker 踢线
        self._outq = queue.Queue(maxsize=200)
        self._tx_thread = None
        self._dropped = 0
        self._sent = 0

    # ---------------- 连接管理 ----------------
    @property
    def connected(self):
        return self._connected.is_set()

    def start(self):
        self._thread = threading.Thread(target=self._run, name='mqtt-rx', daemon=True)
        self._thread.start()
        self._tx_thread = threading.Thread(target=self._tx_loop, name='mqtt-tx', daemon=True)
        self._tx_thread.start()

    def stop(self):
        self._stop.set()
        self._close()
        try:
            self._outq.put_nowait(None)
        except queue.Full:
            try:
                self._outq.get_nowait()
            except queue.Empty:
                pass
            try:
                self._outq.put_nowait(None)
            except queue.Full:
                pass
        if self._thread:
            self._thread.join(timeout=2.0)
        if self._tx_thread:
            self._tx_thread.join(timeout=2.0)

    def subscribe(self, topic, qos=1):
        with self._lock:
            self._subscriptions.append((topic, qos))
            connected = self._connected.is_set()
        if connected:
            self._send_subscribe(topic, qos)

    def publish(self, topic, payload: bytes, qos=0):
        if not self._connected.is_set():
            return False
        if isinstance(payload, str):
            payload = payload.encode('utf-8')
        body = _encode_str(topic)
        if qos > 0:
            pid = self._next_pid()
            body += struct.pack('!H', pid)
        body += payload
        header = bytes([PUBLISH | ((qos & 0x3) << 1)])
        packet = header + _encode_remaining_length(len(body)) + body
        try:
            self._outq.put_nowait(packet)
        except queue.Full:
            self._dropped += 1       # 积压时丢最旧的, 保留最新状态
            try:
                self._outq.get_nowait()
            except queue.Empty:
                pass
            try:
                self._outq.put_nowait(packet)
            except queue.Full:
                return False
        return True

    def _tx_loop(self):
        while not self._stop.is_set():
            try:
                packet = self._outq.get(timeout=0.5)
            except queue.Empty:
                continue
            if packet is None:
                break
            if not self._connected.is_set():
                continue             # 断线期间的状态帧直接丢弃
            if self._send(packet):
                self._sent += 1

    # ---------------- 内部 ----------------
    def _next_pid(self):
        with self._lock:
            self._pid = (self._pid + 1) % 65535
            return self._pid or 1

    def _send(self, data: bytes) -> bool:
        with self._send_lock:
            sock = self._sock
            if sock is None:
                return False
            try:
                sock.sendall(data)
                return True
            except OSError as e:
                log.warning('MQTT 发送失败: %s', e)
                self._close()
                return False

    def _close(self):
        self._connected.clear()
        sock = self._sock
        self._sock = None
        if sock is not None:
            try:
                sock.close()
            except OSError:
                pass

    def _run(self):
        backoff = 1.0
        while not self._stop.is_set():
            try:
                self._connect_once()
                backoff = 1.0
                self._rx_loop()
            except Exception as e:  # noqa: BLE001 连接异常统一重连
                if not self._stop.is_set():
                    log.warning('MQTT 连接异常(%s)，%.0fs 后重连', e, backoff)
            finally:
                self._close()
            if self._stop.wait(backoff):
                break
            backoff = min(backoff * 2, 30.0)

    def _connect_once(self):
        # 握手阶段给足超时: 4G 拥塞时 CONNACK 可拖到 10s 以上(实测正常 1.9s)
        handshake_timeout = max(self.connect_timeout, 20.0)
        sock = socket.create_connection((self.host, self.port), timeout=handshake_timeout)
        sock.settimeout(handshake_timeout)
        self._sock = sock

        flags = 0x02  # clean session
        var = _encode_str('MQTT') + bytes([0x04, flags]) + struct.pack('!H', self.keepalive)
        var += _encode_str(self.client_id)
        packet = bytes([CONNECT]) + _encode_remaining_length(len(var)) + var
        sock.sendall(packet)

        header = _recv_exact(sock, 1)[0]
        if header & 0xF0 != CONNACK:
            raise ConnectionError(f'unexpected packet 0x{header:02X}, want CONNACK')
        body = _recv_exact(sock, _decode_remaining_length(sock))
        if len(body) < 2 or body[1] != 0:
            raise ConnectionError(f'CONNACK refused rc={body[1] if len(body) > 1 else -1}')

        try:
            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        except OSError:
            pass
        # 4G 弱网: 上行被挤占时 RTT 可到 600ms, 半包/慢包可能 >5s, 用 15s 超时避免误判断线
        sock.settimeout(min(15.0, max(1.0, self.keepalive / 2.0)))
        self._ping_pending_since = None
        self._connected.set()
        log.info('MQTT 已连接 %s:%s (client_id=%s)', self.host, self.port, self.client_id)

        with self._lock:
            subs = list(self._subscriptions)
        for topic, qos in subs:
            self._send_subscribe(topic, qos)

    def _send_subscribe(self, topic, qos):
        pid = self._next_pid()
        var = struct.pack('!H', pid) + _encode_str(topic) + bytes([qos & 0x3])
        self._send(bytes([SUBSCRIBE]) + _encode_remaining_length(len(var)) + var)

    def _rx_loop(self):
        half_ka = self.keepalive / 2.0
        keepalive_deadline = time.monotonic() + half_ka
        while not self._stop.is_set() and self._connected.is_set():
            now = time.monotonic()
            if self._ping_pending_since is not None and now - self._ping_pending_since >= half_ka:
                raise ConnectionError('PINGRESP timeout')
            if now >= keepalive_deadline:
                if not self._send(bytes([PINGREQ, 0x00])):
                    raise ConnectionError('ping send failed')
                if self._ping_pending_since is None:
                    self._ping_pending_since = now
                keepalive_deadline = now + half_ka

            sock = self._sock
            if sock is None:
                raise ConnectionError('socket closed')
            try:
                header = _recv_exact(sock, 1)[0]
            except socket.timeout:
                continue          # 空闲, 继续等
            except (ConnectionError, OSError):
                raise
            try:
                remaining = _decode_remaining_length(sock)
                body = _recv_exact(sock, remaining) if remaining else b''
            except socket.timeout:
                raise ConnectionError('packet body timeout (partial packet)')
            self._handle(header, body)

    def _handle(self, header, body):
        ptype = header & 0xF0
        if ptype == PUBLISH:
            qos = (header >> 1) & 0x3
            tlen = struct.unpack('!H', body[:2])[0]
            topic = body[2:2 + tlen].decode('utf-8', 'replace')
            offset = 2 + tlen
            if qos > 0:
                pid = struct.unpack('!H', body[offset:offset + 2])[0]
                offset += 2
                self._send(bytes([PUBACK]) + _encode_remaining_length(2) + struct.pack('!H', pid))
            payload = body[offset:]
            log.debug('MQTT 收到 PUBLISH topic=%s qos=%d len=%d', topic, qos, len(payload))
            if self.on_message:
                try:
                    self.on_message(topic, payload, qos)
                except Exception:  # noqa: BLE001 回调异常不能影响收包线程
                    log.exception('MQTT 消息回调异常 topic=%s', topic)
        elif ptype == SUBACK:
            log.debug('MQTT SUBACK rc=%s', list(body))
        elif ptype == PINGRESP:
            self._ping_pending_since = None

    # ---------------- 调试 ----------------
    def __enter__(self):
        self.start()
        return self

    def __exit__(self, *exc):
        self.stop()
        return False
