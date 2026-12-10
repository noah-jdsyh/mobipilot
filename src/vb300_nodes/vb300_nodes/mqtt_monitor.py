#!/usr/bin/env python3
"""MQTT 日志打印工具：订阅平台主题，把连接过程与收到的每一条消息打到终端。

用法:
  ros2 run vb300_nodes mqtt_monitor                      # 默认 cabr/mobipilot/mobipilot001/#
  ros2 run vb300_nodes mqtt_monitor --device mobipilot002 # 看别的设备
  ros2 run vb300_nodes mqtt_monitor --pattern 'cabr/mobipilot/+/#' --broker 222.249.116.234
  ros2 run vb300_nodes mqtt_monitor --raw                 # 不解析 JSON, 原样打印
  ros2 run vb300_nodes mqtt_monitor --out /tmp/mqtt.log   # 同时落文件

Ctrl-C 退出时会打印按主题的收包统计。连接/断线/重连由 MqttClient 自带日志输出。
"""

import argparse
import json
import sys
import time

from vb300_nodes.mqtt_client import MqttClient


def ts(epoch=None):
    return time.strftime('%H:%M:%S', time.localtime(epoch)) + '.%03d' % (
        int((epoch if epoch is not None else time.time()) * 1000) % 1000)


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    p = argparse.ArgumentParser(description='打印平台 MQTT 主题日志')
    p.add_argument('--broker', default='222.249.116.234', help='broker 地址(默认平台 IP)')
    p.add_argument('--port', type=int, default=1883)
    p.add_argument('--device', default='mobipilot001', help='设备ID')
    p.add_argument('--prefix', default='cabr/mobipilot', help='主题前缀')
    p.add_argument('--pattern', default='', help='自定义订阅过滤器, 如 cabr/mobipilot/+/state/#')
    p.add_argument('--raw', action='store_true', help='原始字节打印, 不解析 JSON')
    p.add_argument('--out', default='', help='同时写入文件')
    p.add_argument('--client-id', default='', help='自定义 client_id')
    args = p.parse_args(argv)

    topic = args.pattern or '{}/{}/#'.format(args.prefix, args.device)
    counts = {}
    sink = open(args.out, 'a', encoding='utf-8') if args.out else None

    def emit(line):
        print(line, flush=True)
        if sink:
            sink.write(line + '\n')
            sink.flush()

    def on_message(t, payload, qos):
        counts[t] = counts.get(t, 0) + 1
        if args.raw:
            body = payload.decode('utf-8', 'replace')
        else:
            try:
                body = json.dumps(json.loads(payload.decode('utf-8')),
                                  ensure_ascii=False, separators=(',', ':'))
            except (ValueError, UnicodeDecodeError):
                body = payload.decode('utf-8', 'replace')
        emit('{}  q{}  {:<40}  {}'.format(ts(), qos, t, body))

    client = MqttClient(
        args.broker, args.port,
        client_id=args.client_id or 'vb300-mon-%d' % int(time.time()),
        keepalive=60,
        on_message=on_message,
    )
    client.subscribe(topic, qos=1)
    client.start()
    emit('{}  # 连接 {}:{}  订阅 {}'.format(ts(), args.broker, args.port, topic))

    t_last = time.time()
    try:
        while True:
            time.sleep(0.5)
            if time.time() - t_last >= 30.0:
                t_last = time.time()
                emit('{}  # 状态: connected={} 累计={}'.format(ts(), client.connected, counts))
    except KeyboardInterrupt:
        pass
    finally:
        client.stop()
        total = sum(counts.values())
        emit('{}  # 退出, 共收到 {} 条'.format(ts(), total))
        for k in sorted(counts):
            emit('    {:<40} {}'.format(k, counts[k]))
        if sink:
            sink.close()


if __name__ == '__main__':
    main()
