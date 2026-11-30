#!/usr/bin/env python3
"""
Registrador de trajetória com 3 cenários prontos.

Uso (com o robô parado, antes de iniciar o navigation_node):
    python3 plot_cenarios.py C1     # reta
    python3 plot_cenarios.py C2     # reta com obstáculo no meio
    python3 plot_cenarios.py C3     # curva

Ctrl+C ao fim do percurso gera trajetoria_<cenario>.png e amostras_<cenario>.csv
na pasta onde o comando foi executado.
"""
import csv
import math
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Circle

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import NavSatFix, NavSatStatus

GPS_TOPIC = '/navsat'

# Coordenadas em metros, relativas ao ponto de partida do robô
# (x = leste, y = norte). Mesmo sentido do seu YAML (x negativo).
SCENARIOS = {
    'C1': {
        'titulo': 'Reta',
        'waypoints': [(0.0, 0.0), (-10.0, 0.0)],
        'obstacles': [],
    },
    'C2': {
        'titulo': 'Reta com obstáculo',
        'waypoints': [(0.0, 0.0), (-10.0, 0.0)],
        'obstacles': [(-4.5, 0.0, 0.5)],   # (x, y, raio)
    },
    'C3': {
        'titulo': 'Curva',
        # reta de 3 m, arco de raio ~5 m para a direita, reta final
        'waypoints': [(0.0, 0.0), (-3.0, 0.0), (-5.5, 0.67),
                      (-7.33, 2.5), (-8.0, 5.0), (-8.0, 8.0)],
        'obstacles': [],
    },
}


def to_xy(lat, lon, lat0, lon0):
    r = 6371000.0
    x = math.radians(lon - lon0) * r * math.cos(math.radians(lat0))
    y = math.radians(lat - lat0) * r
    return x, y


class Recorder(Node):
    def __init__(self):
        super().__init__('plot_cenarios')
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


def salvar(nome, cen, xs, ys):
    if not xs:
        print('Nenhum ponto registrado.')
        return

    with open(f'amostras_{nome}.csv', 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['x', 'y'])
        w.writerows(zip(xs, ys))

    fig, ax = plt.subplots(figsize=(8, 6))
    wx, wy = zip(*cen['waypoints'])
    ax.plot(wx, wy, 'k--', marker='o', label='Planejado')
    ax.plot(xs, ys, 'b-', label='Executado')
    for (ox, oy, r) in cen['obstacles']:
        ax.add_patch(Circle((ox, oy), r, color='red', alpha=0.5))
    ax.set_aspect('equal')
    ax.grid(True)
    ax.set_xlabel('x (m) - leste')
    ax.set_ylabel('y (m) - norte')
    ax.set_title(f'{nome} - {cen["titulo"]}')
    ax.legend()
    fig.savefig(f'trajetoria_{nome}.png', dpi=200, bbox_inches='tight')
    print(f'Salvo: trajetoria_{nome}.png e amostras_{nome}.csv')


def main():
    if len(sys.argv) < 2 or sys.argv[1] not in SCENARIOS:
        print('Uso: python3 plot_cenarios.py [C1|C2|C3]')
        sys.exit(1)

    nome = sys.argv[1]
    cen = SCENARIOS[nome]

    rclpy.init()
    node = Recorder()
    node.get_logger().info(f'Cenário {nome}: {cen["titulo"]}')
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    salvar(nome, cen, node.xs, node.ys)
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
