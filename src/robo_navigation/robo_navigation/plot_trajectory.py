#!/usr/bin/env python3
import csv
import math

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Circle

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import NavSatFix, NavSatStatus

# ---- edite aqui ----
WAYPOINTS = [(0.0, 0.0), (-10.0, 0.0)]   # (x, y) em metros
OBSTACLES = [(-5.0, 0.0, 0.5)]           # (x, y, raio)
GPS_TOPIC = '/navsat'
NOME = 'C1'
# --------------------


def to_xy(lat, lon, lat0, lon0):
    r = 6371000.0
    x = math.radians(lon - lon0) * r * math.cos(math.radians(lat0))
    y = math.radians(lat - lat0) * r
    return x, y


class Recorder(Node):
    def __init__(self):
        super().__init__('plot_simples')
        self.origin = None
        self.xs, self.ys = [], []
        self.create_subscription(
            NavSatFix, GPS_TOPIC, self.cb, qos_profile_sensor_data)
        self.get_logger().info(f'Aguardando GPS em {GPS_TOPIC}...')

    def cb(self, msg):
        if msg.status.status == NavSatStatus.STATUS_NO_FIX:
            return
        if msg.latitude == 0.0 and msg.longitude == 0.0:
            return
        if self.origin is None:
            self.origin = (msg.latitude, msg.longitude)
            self.get_logger().info('Origem definida. Gravando...')
        x, y = to_xy(msg.latitude, msg.longitude, *self.origin)
        self.xs.append(x)
        self.ys.append(y)
        if len(self.xs) % 20 == 0:
            self.get_logger().info(
                f'{len(self.xs)} pontos | x={x:.2f} y={y:.2f}')


def salvar(xs, ys):
    if not xs:
        print('Nenhum ponto registrado.')
        return

    with open(f'amostras_{NOME}.csv', 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['x', 'y'])
        w.writerows(zip(xs, ys))

    fig, ax = plt.subplots(figsize=(8, 6))
    wx, wy = zip(*WAYPOINTS)
    ax.plot(wx, wy, 'k--', marker='o', label='Planejado')
    ax.plot(xs, ys, 'b-', label='Executado')
    for (ox, oy, r) in OBSTACLES:
        ax.add_patch(Circle((ox, oy), r, color='red', alpha=0.5))
    ax.set_aspect('equal')
    ax.grid(True)
    ax.set_xlabel('x (m) - leste')
    ax.set_ylabel('y (m) - norte')
    ax.set_title(f'Trajetória - {NOME}')
    ax.legend()
    fig.savefig(f'trajetoria_{NOME}.png', dpi=200, bbox_inches='tight')
    print(f'Salvo: trajetoria_{NOME}.png e amostras_{NOME}.csv')


def main():
    rclpy.init()
    node = Recorder()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    salvar(node.xs, node.ys)
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()