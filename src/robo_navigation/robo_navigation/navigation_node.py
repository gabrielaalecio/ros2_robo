
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import NavSatFix, NavSatStatus, Imu, LaserScan
from geometry_msgs.msg import Twist


def wrap_angle(angle):
    """Mantém o ângulo no intervalo [-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


def haversine_local_xy(lat, lon, lat0, lon0):
    """
    Converte latitude e longitude para coordenadas ENU locais.

    x = leste
    y = norte

    Retorna coordenadas em metros.
    """
    radius = 6371000.0

    p1 = math.radians(lat0)
    p2 = math.radians(lat)

    dp = math.radians(lat - lat0)
    dl = math.radians(lon - lon0)

    a = (
        math.sin(dp / 2.0) ** 2
        + math.cos(p1)
        * math.cos(p2)
        * math.sin(dl / 2.0) ** 2
    )

    distance = 2.0 * radius * math.asin(
        min(1.0, math.sqrt(a))
    )

    bearing = math.atan2(
        math.sin(dl) * math.cos(p2),
        math.cos(p1) * math.sin(p2)
        - math.sin(p1)
        * math.cos(p2)
        * math.cos(dl)
    )

    x = distance * math.sin(bearing)
    y = distance * math.cos(bearing)

    return x, y


class NavigationNode(Node):

    def __init__(self):
        super().__init__('navigation_node')

        # =====================================================
        # PARÂMETROS
        # =====================================================

        self.declare_parameter('gps_topic', '/navsat')
        self.declare_parameter('imu_topic', '/imu')

        self.declare_parameter(
            'cmd_vel_topic',
            '/model/robo/cmd_vel'
        )

        # Waypoints representados em uma lista plana:
        # (0,0), (0,5), (5,5)

        self.declare_parameter(
            'waypoints',
            [0.0, 0.0, 0.0, 5.0, 5.0, 5.0]
        )

        self.declare_parameter('enable_motion', True)

        self.declare_parameter('cruise_speed', 0.25)
        self.declare_parameter('min_speed', 0.08)

        self.declare_parameter(
            'lookahead_distance',
            1.0
        )

        self.declare_parameter(
            'goal_tolerance',
            0.35
        )

        self.declare_parameter(
            'imu_yaw_offset',
            0.0
        )

        self.declare_parameter(
            'max_yaw_rate',
            0.55
        )

        self.declare_parameter(
            'obstacle_stop_distance',
            0.35
        )

        # Com direcao Ackermann o raio minimo de curva e
        # wheel_base / sin(steering_limit) = 1.03 / sin(0.5) ~ 2.15 m.
        # O desvio precisa comecar cedo o bastante para o robo
        # conseguir se deslocar para o lado antes de chegar ao obstaculo.
        self.declare_parameter(
            'obstacle_trigger_distance',
            1.80
        )

        # Os tres sensores frontais cobrem so ~0.6 m de largura e a
        # caixa tem ~0.95 m. Depois que a frente fica livre, o robo
        # continua virando por mais esta distancia para ganhar folga
        # lateral para o resto do corpo.
        self.declare_parameter(
            'obstacle_clear_margin',
            0.50
        )

        # Depois que a frente fica livre, o robo nao vira de volta para
        # o lado do obstaculo ate percorrer (distancia em que o
        # obstaculo foi visto pela ultima vez + este valor). O valor
        # cobre o comprimento do robo do sensor ate a traseira (~1.3 m).
        self.declare_parameter(
            'obstacle_pass_distance',
            1.50
        )

        self.declare_parameter(
            'obstacle_turn_rate',
            0.35
        )

        self.declare_parameter(
            'control_rate',
            10.0
        )

        # Proteção contra saltos de GPS.
        self.declare_parameter(
            'gps_max_speed',
            2.0
        )

        self.declare_parameter(
            'gps_jump_tolerance',
            1.0
        )

        # =====================================================
        # LEITURA DOS PARÂMETROS
        # =====================================================

        self.gps_topic = self.get_parameter(
            'gps_topic'
        ).value

        self.imu_topic = self.get_parameter(
            'imu_topic'
        ).value

        self.cmd_topic = self.get_parameter(
            'cmd_vel_topic'
        ).value

        waypoint_values = [
            float(v)
            for v in self.get_parameter('waypoints').value
        ]

        if (
            len(waypoint_values) < 4
            or len(waypoint_values) % 2 != 0
        ):
            raise ValueError(
                'Informe pelo menos dois waypoints '
                'como pares x,y.'
            )

        self.waypoints = list(zip(
            waypoint_values[::2],
            waypoint_values[1::2]
        ))

        self.enable_motion = bool(
            self.get_parameter('enable_motion').value
        )

        self.cruise_speed = float(
            self.get_parameter('cruise_speed').value
        )

        self.min_speed = float(
            self.get_parameter('min_speed').value
        )

        self.lookahead = float(
            self.get_parameter('lookahead_distance').value
        )

        self.goal_tolerance = float(
            self.get_parameter('goal_tolerance').value
        )

        self.imu_yaw_offset = float(
            self.get_parameter('imu_yaw_offset').value
        )

        self.max_yaw_rate = float(
            self.get_parameter('max_yaw_rate').value
        )

        self.stop_distance = float(
            self.get_parameter('obstacle_stop_distance').value
        )

        self.trigger_distance = float(
            self.get_parameter('obstacle_trigger_distance').value
        )

        self.turn_rate = float(
            self.get_parameter('obstacle_turn_rate').value
        )

        self.clear_margin = float(
            self.get_parameter('obstacle_clear_margin').value
        )

        self.pass_distance = float(
            self.get_parameter('obstacle_pass_distance').value
        )

        self.gps_max_speed = float(
            self.get_parameter('gps_max_speed').value
        )

        self.gps_jump_tolerance = float(
            self.get_parameter('gps_jump_tolerance').value
        )

        # =====================================================
        # ESTADO DO ROBÔ
        # =====================================================

        self.origin = None
        self.position = None
        self.yaw = None

        self.gps_received = False
        self.imu_received = False

        self.last_gps_time = None
        self.last_gps_log_time = self.get_clock().now()

        self.current_waypoint = 0

        self.finished = False

        # Maquina de estados do desvio de obstaculos:
        #   'follow' = seguindo a trajetoria
        #   'avoid'  = obstaculo a frente, virando para o lado escolhido
        #   'pass'   = frente livre, passando ao lado do obstaculo
        #   'backup' = obstaculo muito proximo, dando re
        self.avoid_state = 'follow'
        self.avoid_direction = 1.0
        self.clear_start = None
        self.last_obstacle_range = 0.0

        self.last_log_time = self.get_clock().now()

        # =====================================================
        # SENSORES LIDAR
        # =====================================================

        self.scans = {
            'front': None,
            'front_left': None,
            'front_right': None,
            'left': None,
            'right': None
        }

        self.scan_topics = {
            'front': '/us_frente_centro',
            'front_left': '/us_frente_esq',
            'front_right': '/us_frente_dir',
            'left': '/us_lado_esq',
            'right': '/us_lado_dir'
        }

        # =====================================================
        # ASSINATURAS DOS SENSORES
        # =====================================================

        self.create_subscription(
            NavSatFix,
            self.gps_topic,
            self.gps_callback,
            qos_profile_sensor_data
        )

        self.create_subscription(
            Imu,
            self.imu_topic,
            self.imu_callback,
            qos_profile_sensor_data
        )

        for key, topic in self.scan_topics.items():

            self.create_subscription(
                LaserScan,
                topic,
                self.make_scan_callback(key),
                qos_profile_sensor_data
            )

        # =====================================================
        # PUBLICADOR DE VELOCIDADE
        # =====================================================

        self.cmd_pub = self.create_publisher(
            Twist,
            self.cmd_topic,
            10
        )

        # =====================================================
        # TEMPORIZADOR DO CONTROLADOR
        # =====================================================

        rate = float(
            self.get_parameter('control_rate').value
        )

        self.timer = self.create_timer(
            1.0 / max(rate, 1.0),
            self.control_loop
        )

        # =====================================================
        # LOGS INICIAIS
        # =====================================================

        self.get_logger().info(
            'Navegacao iniciada.'
        )

        self.get_logger().info(
            'Sensores: GPS + IMU + 5 LiDARs.'
        )

        self.get_logger().info(
            'Odometria: nao utilizada.'
        )

        self.get_logger().info(
            f'Topico de comandos: {self.cmd_topic}'
        )

        self.get_logger().info(
            f'Quantidade de waypoints: {len(self.waypoints)}'
        )

        self.get_logger().info(
            f'Movimento habilitado: {self.enable_motion}'
        )

    # =========================================================
    # GPS
    # =========================================================

    def gps_callback(self, msg):

        if not math.isfinite(msg.latitude):
            return

        if not math.isfinite(msg.longitude):
            return

        if (
            msg.status.status == NavSatStatus.STATUS_NO_FIX  
        ):
            return

        if msg.latitude == 0.0 and msg.longitude == 0.0:
            return

        now = self.get_clock().now()

        # Define a origem GPS na primeira leitura válida.

        if self.origin is None:

            self.origin = (
                msg.latitude,
                msg.longitude
            )

            self.position = (0.0, 0.0)

            self.last_gps_time = now

            self.gps_received = True

            self.get_logger().info(
                'Origem GPS definida: '
                f'lat={msg.latitude:.8f}, '
                f'lon={msg.longitude:.8f}'
            )

            return

        # Converte a posição atual para coordenadas locais.

        new_position = haversine_local_xy(
            msg.latitude,
            msg.longitude,
            self.origin[0],
            self.origin[1]
        )

        # Proteção contra saltos impossíveis de GPS.

        dt = (
            now - self.last_gps_time
        ).nanoseconds / 1e9

        dt = max(dt, 0.01)

        distance = math.hypot(
            new_position[0] - self.position[0],
            new_position[1] - self.position[1]
        )

        max_displacement = (
            self.gps_max_speed * dt
            + self.gps_jump_tolerance
        )

        if distance > max_displacement:

            if (
                now - self.last_gps_log_time
            ).nanoseconds > 1e9:

                self.get_logger().warn(
                    'Leitura GPS rejeitada: '
                    f'deslocamento de {distance:.2f} m '
                    f'em {dt:.2f} s.'
                )

                self.last_gps_log_time = now

            return

        self.position = new_position

        self.last_gps_time = now

        self.gps_received = True

    # =========================================================
    # IMU
    # =========================================================

    def imu_callback(self, msg):

        q = msg.orientation

        norm = math.sqrt(
            q.x * q.x
            + q.y * q.y
            + q.z * q.z
            + q.w * q.w
        )

        if norm < 1e-6:
            return

        raw_yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        )

        self.yaw = wrap_angle(
            raw_yaw + self.imu_yaw_offset
        )

        self.imu_received = True

    # =========================================================
    # LIDAR
    # =========================================================

    def make_scan_callback(self, key):

        def callback(msg):

            valid = [
                r
                for r in msg.ranges
                if (
                    math.isfinite(r)
                    and msg.range_min <= r <= msg.range_max
                )
            ]

            if valid:
                self.scans[key] = min(valid)
            else:
                self.scans[key] = msg.range_max

        return callback

    def all_lidars_received(self):

        return all(
            self.scans[key] is not None
            for key in self.scans
        )

    # =========================================================
    # PUBLICAÇÃO DOS COMANDOS
    # =========================================================

    def publish_cmd(self, linear=0.0, angular=0.0):

        msg = Twist()

        # Convenção padrão do comando Ackermann:
        # linear.x = velocidade longitudinal
        # angular.z = velocidade angular

        msg.linear.x = float(linear)

        msg.angular.z = float(angular)

        self.cmd_pub.publish(msg)

    # =========================================================
    # SELEÇÃO DO WAYPOINT
    # =========================================================

    def passed_waypoint(self, index, x, y):

        # Verdadeiro se o robo ja cruzou a linha perpendicular ao
        # trecho (waypoint anterior -> waypoint index) passando pelo
        # waypoint. Com raio minimo de curva de ~2.15 m o robo nem
        # sempre consegue chegar a menos de lookahead_distance de um
        # waypoint; sem este teste ele ficaria orbitando o ponto.

        if index == 0:
            return False

        px, py = self.waypoints[index - 1]
        wx, wy = self.waypoints[index]

        return (x - wx) * (wx - px) + (y - wy) * (wy - py) > 0.0

    def choose_target(self, x, y):

        while (
            self.current_waypoint
            < len(self.waypoints) - 1
        ):

            point = self.waypoints[
                self.current_waypoint
            ]

            distance = math.hypot(
                point[0] - x,
                point[1] - y
            )

            if (
                distance > self.lookahead
                and not self.passed_waypoint(
                    self.current_waypoint, x, y
                )
            ):
                break

            self.current_waypoint += 1

        return self.waypoints[
            self.current_waypoint
        ]

    # =========================================================
    # DETECÇÃO E DESVIO DE OBSTÁCULOS
    # =========================================================

    def preferred_side(self, x, y):

        # Lado em que esta o waypoint atual:
        # +1 = esquerda, -1 = direita.
        # Usado para desempatar quando os dois lados
        # estao igualmente livres. Waypoint bem a frente
        # (|alpha| pequeno) desempata para a esquerda.

        target = self.choose_target(x, y)

        desired_heading = math.atan2(
            target[1] - y,
            target[0] - x
        )

        alpha = wrap_angle(desired_heading - self.yaw)

        return -1.0 if alpha < -0.05 else 1.0

    def choose_avoid_direction(self, x, y):

        # Lado mais livre; em empate, o lado do waypoint.

        left_clearance = min(
            self.scans['front_left'],
            self.scans['left']
        )

        right_clearance = min(
            self.scans['front_right'],
            self.scans['right']
        )

        if abs(left_clearance - right_clearance) < 0.05:
            return self.preferred_side(x, y)

        return 1.0 if left_clearance > right_clearance else -1.0

    def distance_since_clear(self, x, y):

        # Distancia percorrida (pelo GPS) desde que a frente ficou livre.

        return math.hypot(
            x - self.clear_start[0],
            y - self.clear_start[1]
        )

    def obstacle_command(self, x, y):

        # Retorna (velocidade, angular, status) quando o desvio
        # assume o controle, ou None para seguir a trajetoria.
        # Nunca para o robo: um Ackermann nao gira no lugar,
        # entao parar diante de um obstaculo travaria tudo.

        if not self.all_lidars_received():
            return None

        nearest_front = min(
            self.scans['front'],
            self.scans['front_left'],
            self.scans['front_right']
        )

        slow = min(self.min_speed, self.cruise_speed)

        release_distance = 0.5 * (
            self.stop_distance + self.trigger_distance
        )

        # Obstaculo muito proximo: re, em qualquer estado.

        if nearest_front <= self.stop_distance:

            if self.avoid_state in ('follow', 'pass'):
                self.avoid_direction = self.choose_avoid_direction(x, y)

            self.avoid_state = 'backup'
            self.clear_start = None

        # Recuo: re ate abrir folga. angular.z e a taxa de guinada
        # desejada; em re o plugin Ackermann vira as rodas para o
        # lado oposto e a frente do robo gira para o lado livre.

        if self.avoid_state == 'backup':

            if nearest_front < release_distance:

                return (
                    -slow,
                    self.avoid_direction * self.turn_rate,
                    'Obstaculo muito proximo: recuando'
                )

            self.avoid_state = 'avoid'

        # Obstaculo a frente: comeca (ou retoma) o desvio.
        # O lado escolhido fica fixo ate o fim do desvio, para
        # o robo nao ficar indeciso entre esquerda e direita.

        if (
            self.avoid_state in ('follow', 'pass')
            and nearest_front < self.trigger_distance
        ):

            if self.avoid_state == 'follow':
                self.avoid_direction = self.choose_avoid_direction(x, y)

            self.avoid_state = 'avoid'

        # Desvio: vira para o lado escolhido ate a frente ficar livre
        # e depois mais obstacle_clear_margin metros.

        if self.avoid_state == 'avoid':

            if nearest_front < self.trigger_distance + 0.1:

                self.last_obstacle_range = nearest_front
                self.clear_start = None

                return (
                    slow,
                    self.avoid_direction * self.turn_rate,
                    'Desvio reativo de obstaculo'
                )

            if self.clear_start is None:
                self.clear_start = (x, y)

            if self.distance_since_clear(x, y) < self.clear_margin:

                return (
                    slow,
                    self.avoid_direction * self.turn_rate,
                    'Desvio reativo: ganhando folga lateral'
                )

            self.avoid_state = 'pass'

        # Passagem: segue a trajetoria, mas sem virar de volta para
        # o lado do obstaculo ate ter passado por ele.

        if self.avoid_state == 'pass':

            pass_length = self.last_obstacle_range + self.pass_distance

            if self.distance_since_clear(x, y) >= pass_length:

                self.avoid_state = 'follow'

                return None

            speed, angular = self.trajectory_command(x, y)

            if angular * self.avoid_direction < 0.0:
                angular = 0.0

            return (
                speed,
                angular,
                'Contornando obstaculo'
            )

        return None

    # =========================================================
    # CONTROLADOR DE TRAJETÓRIA
    # =========================================================

    def trajectory_command(self, x, y):

        target = self.choose_target(x, y)

        dx = target[0] - x

        dy = target[1] - y

        desired_heading = math.atan2(
            dy,
            dx
        )

        alpha = wrap_angle(
            desired_heading - self.yaw
        )

        # Controlador inspirado no Pure Pursuit.

        speed = min(
            self.cruise_speed,
            max(
                self.min_speed,
                0.12 + 0.08 * math.hypot(
                    self.waypoints[-1][0] - x,
                    self.waypoints[-1][1] - y
                )
            )
        )

        angular = (
            2.0
            * speed
            * math.sin(alpha)
            / max(self.lookahead, 0.1)
        )

        angular = max(
            -self.max_yaw_rate,
            min(self.max_yaw_rate, angular)
        )

        return speed, angular

    # =========================================================
    # LOOP PRINCIPAL
    # =========================================================

    def control_loop(self):

        # Verifica GPS.

        if not self.gps_received or self.position is None:

            self.publish_cmd()

            self.log_status(
                'Aguardando primeira leitura valida do GPS.'
            )

            return

        # Verifica IMU.

        if not self.imu_received or self.yaw is None:

            self.publish_cmd()

            self.log_status(
                'Aguardando leitura valida da IMU.'
            )

            return

        # Verifica os cinco LiDARs.

        if not self.all_lidars_received():

            self.publish_cmd()

            self.log_status(
                'Aguardando dados dos cinco LiDARs.'
            )

            return

        # Se o destino já foi alcançado, permanece parado.

        if self.finished:

            self.publish_cmd()

            return

        x, y = self.position

        goal = self.waypoints[-1]

        goal_distance = math.hypot(
            goal[0] - x,
            goal[1] - y
        )

        # Verifica chegada ao destino.

        # Destino alcancado: dentro da tolerancia, ou ja passou do
        # ponto final a menos de lookahead_distance (o Ackermann nao
        # consegue fazer a curva fechada para voltar a ele).

        passed_goal = (
            goal_distance <= self.lookahead
            and self.passed_waypoint(
                len(self.waypoints) - 1, x, y
            )
        )

        if goal_distance <= self.goal_tolerance or passed_goal:

            self.finished = True

            self.publish_cmd()

            self.get_logger().info(
                'Destino final alcancado. Robo parado.'
            )

            return

        # Verifica obstáculos.

        obstacle = self.obstacle_command(x, y)

        if obstacle is not None:

            speed, angular, status = obstacle

        else:

            speed, angular = self.trajectory_command(
                x,
                y
            )

            status = 'Seguindo trajetoria'

        # Habilitação de movimento.

        if self.enable_motion:

            self.publish_cmd(
                speed,
                angular
            )

        else:

            self.publish_cmd()

            status = (
                'TESTE: movimento desabilitado; '
                + status
            )

        # Informações de diagnóstico.

        self.log_status(
            status,
            x,
            y,
            goal_distance
        )

    # =========================================================
    # LOGS
    # =========================================================

    def log_status(
        self,
        status,
        x=None,
        y=None,
        goal_distance=None
    ):

        now = self.get_clock().now()

        if (
            now - self.last_log_time
        ).nanoseconds < 1e9:

            return

        if x is not None:

            message = (
                f'Posicao: x={x:.2f} m, y={y:.2f} m | '
                f'Yaw={math.degrees(self.yaw):.1f} graus | '
                f'Waypoint={self.current_waypoint + 1}/'
                f'{len(self.waypoints)} | '
                f'Destino={goal_distance:.2f} m | '
                f'{status}'
            )

        else:

            message = status

        self.get_logger().info(message)

        self.last_log_time = now


# =============================================================
# INICIALIZAÇÃO
# =============================================================

def main(args=None):

    rclpy.init(args=args)

    node = None

    try:

        node = NavigationNode()

        rclpy.spin(node)

    except KeyboardInterrupt:

        pass

    except Exception as error:

        if node is not None:

            node.get_logger().error(
                f'Erro no controlador: {error}'
            )

        raise

    finally:

        if node is not None:

            node.publish_cmd(0.0, 0.0)

            node.destroy_node()

        if rclpy.ok():

            rclpy.shutdown()


if __name__ == '__main__':

    main()
