import math
import statistics
 
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
 
from sensor_msgs.msg import NavSatFix, NavSatStatus, Imu, LaserScan
from geometry_msgs.msg import Twist
 
 
def wrap_angle(angle):
    """Mantem o angulo no intervalo [-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))
 
 
def haversine_local_xy(lat, lon, lat0, lon0):
    """
    Converte latitude/longitude para coordenadas ENU locais (metros).
    x = leste, y = norte.
    """
    radius = 6371000.0
 
    p1 = math.radians(lat0)
    p2 = math.radians(lat)
 
    dp = math.radians(lat - lat0)
    dl = math.radians(lon - lon0)
 
    a = (
        math.sin(dp / 2.0) ** 2
        + math.cos(p1) * math.cos(p2) * math.sin(dl / 2.0) ** 2
    )
 
    distance = 2.0 * radius * math.asin(min(1.0, math.sqrt(a)))
 
    bearing = math.atan2(
        math.sin(dl) * math.cos(p2),
        math.cos(p1) * math.sin(p2)
        - math.sin(p1) * math.cos(p2) * math.cos(dl)
    )
 
    return distance * math.sin(bearing), distance * math.cos(bearing)
 
 
def achievable_yaw_rate(v, w, wheelbase, max_steer):
    """
    Taxa de guinada que o robo Ackermann realmente consegue executar
    para o comando (v, w). Com v pequeno e w grande a direcao satura
    e a guinada real fica bem menor que a comandada.
    """
    if abs(v) < 1e-3:
        return 0.0
 
    steer = math.atan(wheelbase * w / v)
    steer = max(-max_steer, min(max_steer, steer))
 
    return v * math.tan(steer) / wheelbase
 
 
class HeadingEstimator:
    """
    Estima o rumo (yaw ENU) sem IMU, usando so o GPS.
 
    1. Partida: o rumo e desconhecido. O robo anda reto ate o GPS
       deslocar 'bootstrap_distance'; o rumo inicial e a direcao do
       deslocamento.
    2. Predicao: entre leituras o rumo e integrado a partir do comando
       (limitado pela geometria Ackermann).
    3. Correcao: a cada 'baseline' metros percorridos, a direcao do
       deslocamento (course over ground) corrige o rumo previsto.
       A corda de um arco aponta para o rumo do ponto medio, por isso
       soma-se metade da guinada acumulada no trecho.
    """
 
    def __init__(self, wheelbase, max_steer, baseline, gain,
                 bootstrap_distance):
        self.wheelbase = wheelbase
        self.max_steer = max_steer
        self.baseline = baseline
        self.gain = gain
        self.bootstrap_distance = bootstrap_distance
 
        self.heading = None
        self.anchor = None
        self.delta = 0.0      # guinada acumulada desde a ancora
        self.lin_int = 0.0    # integral de v desde a ancora (sinal = re/frente)
 
    def predict(self, v, w, dt):
        self.lin_int += v * dt
 
        if self.heading is None:
            return
 
        rate = achievable_yaw_rate(v, w, self.wheelbase, self.max_steer)
        self.heading = wrap_angle(self.heading + rate * dt)
        self.delta += rate * dt
 
    def update_position(self, x, y):
        if self.anchor is None:
            self._reset_anchor(x, y)
            return
 
        dx = x - self.anchor[0]
        dy = y - self.anchor[1]
        dist = math.hypot(dx, dy)
 
        needed = (
            self.bootstrap_distance
            if self.heading is None
            else self.baseline
        )
 
        if dist < needed:
            return
 
        course = math.atan2(dy, dx)
 
        # Se o trecho foi percorrido de re, a frente aponta ao contrario.
        if self.lin_int < 0.0:
            course = wrap_angle(course + math.pi)
 
        if self.heading is None:
            self.heading = course
        else:
            measured = wrap_angle(course + 0.5 * self.delta)
            self.heading = wrap_angle(
                self.heading + self.gain * wrap_angle(measured - self.heading)
            )
 
        self._reset_anchor(x, y)
 
    def restart(self, x, y):
        # Reinicia a medicao de deslocamento a partir daqui.
        self._reset_anchor(x, y)
 
    def _reset_anchor(self, x, y):
        self.anchor = (x, y)
        self.delta = 0.0
        self.lin_int = 0.0
 
 
class NavigationNode(Node):
 
    def __init__(self):
        super().__init__('navigation_node')
 
        # =====================================================
        # PARAMETROS
        # =====================================================
 
        self.declare_parameter('gps_topic', '/navsat')
        self.declare_parameter('imu_topic', '/imu')
        self.declare_parameter('cmd_vel_topic', '/model/robo/cmd_vel')
 
        # Lista plana: (0,0), (0,5), (5,5)
        self.declare_parameter('waypoints', [0.0, 0.0, 0.0, 5.0])
 
        self.declare_parameter('enable_motion', True)
 
        self.declare_parameter('cruise_speed', 0.25)
        self.declare_parameter('min_speed', 0.08)
        self.declare_parameter('lookahead_distance', 1.0)
        self.declare_parameter('goal_tolerance', 0.35)
        self.declare_parameter('max_yaw_rate', 0.55)
 
        # ---- Rumo (heading) ----
        # false = sem IMU: rumo estimado pelo GPS (ver HeadingEstimator).
        self.declare_parameter('use_imu', False)
        self.declare_parameter('imu_yaw_offset', 0.0)
        self.declare_parameter('heading_bootstrap_distance', 0.6)
        self.declare_parameter('heading_baseline', 0.4)
        self.declare_parameter('heading_gain', 0.6)
 
        # Geometria Ackermann (usada para prever a guinada real).
        self.declare_parameter('wheelbase', 1.03)
        self.declare_parameter('max_steer_angle', 0.5)
 
        # ---- Obstaculos / Dist-Bug ----
        self.declare_parameter('obstacle_stop_distance', 0.35)
        self.declare_parameter('obstacle_trigger_distance', 1.80)
        self.declare_parameter('obstacle_turn_rate', 0.35)
 
        # Dist-Bug: so abandona o contorno se o caminho livre ate o
        # destino reduzir a distancia minima em pelo menos este valor.
        self.declare_parameter('dist_bug_step', 0.20)
 
        # Lado do contorno: 'auto', 'left' (vira a esquerda, obstaculo
        # fica a direita) ou 'right'.
        self.declare_parameter('bypass_side', 'auto')
 
        # Os sensores frontais sao estreitos e o corpo e mais largo:
        # depois que a frente fica livre o robo continua virando por
        # esta distancia para a quina do obstaculo nao tocar o corpo.
        # O Dist-Bug tambem so sai do contorno depois dela.
        self.declare_parameter('obstacle_clear_margin', 0.50)
 
        # Seguimento de contorno (parede) com o sensor lateral.
        self.declare_parameter('follow_distance', 0.80)
        self.declare_parameter('follow_gain', 0.80)
        self.declare_parameter('follow_speed', 0.12)
 
        # Parede perdida (fim do obstaculo): segue reto esta distancia
        # (cobre o comprimento do robo) antes de curvar em volta da quina.
        self.declare_parameter('obstacle_pass_distance', 1.50)
 
        # Ao sair do contorno virando EM DIRECAO ao obstaculo, exige
        # que o sensor lateral leia pelo menos isto.
        self.declare_parameter('leave_side_clearance', 1.50)
 
        # Destino inalcancavel: volta ao ponto de impacto depois de
        # percorrer pelo menos 'loop_min_length' no contorno.
        self.declare_parameter('loop_min_length', 4.0)
        self.declare_parameter('loop_radius', 0.6)
 
        # Orientacao dos sensores no robo (rad, 0 = frente, + = esquerda).
        # Os dois frontais laterais ficam em +/- este angulo.
        self.declare_parameter('front_side_sensor_angle', 0.0)
        # Meio-campo de visao usado para estimar o espaco livre na
        # direcao do destino.
        self.declare_parameter('sensor_fov_half', 0.35)
 
        # Filtro de chao dos sensores frontais (inclinados para baixo,
        # com leque vertical): cada raio atinge o chao a uma distancia
        # propria. No inicio (robo parado, chao livre) o no mede essa
        # leitura de chao raio a raio; depois, so conta como obstaculo o
        # raio que le MENOS que o seu chao menos a tolerancia.
        self.declare_parameter('ground_filter', True)
        self.declare_parameter('ground_calib_scans', 15)
        self.declare_parameter('ground_tolerance_abs', 0.10)
        self.declare_parameter('ground_tolerance_rel', 0.12)
 
        # Geometria do leque dos sensores frontais (igual ao model.sdf):
        # a leitura de um raio inclinado e a distancia ao longo do raio;
        # a distancia horizontal ate a planta e leitura * cos(angulo).
        self.declare_parameter('front_sensor_pitch', 0.8)
        self.declare_parameter('front_vertical_half', 0.35)
        self.declare_parameter('front_vertical_samples', 15)
 
        # Memoria de obstaculos (em coordenadas do mundo). Os sensores
        # frontais sao finos e inclinados: a planta sai do campo de visao
        # antes de o corpo passar por ela.
        self.declare_parameter('sensor_forward_offset', 0.59)
        self.declare_parameter('sensor_lateral_offset', 0.30)
        self.declare_parameter('memory_corridor_half_width', 0.55)
        self.declare_parameter('obstacle_memory_ttl', 180.0)
 
        self.declare_parameter('control_rate', 10.0)
 
        # Protecao contra saltos de GPS.
        self.declare_parameter('gps_max_speed', 2.0)
        self.declare_parameter('gps_jump_tolerance', 1.0)
 
        # =====================================================
        # LEITURA DOS PARAMETROS
        # =====================================================
 
        p = lambda name: self.get_parameter(name).value
 
        self.gps_topic = p('gps_topic')
        self.imu_topic = p('imu_topic')
        self.cmd_topic = p('cmd_vel_topic')
 
        waypoint_values = [float(v) for v in p('waypoints')]
 
        if len(waypoint_values) < 4 or len(waypoint_values) % 2 != 0:
            raise ValueError(
                'Informe pelo menos dois waypoints como pares x,y.'
            )
 
        self.waypoints = list(zip(
            waypoint_values[::2],
            waypoint_values[1::2]
        ))
 
        self.enable_motion = bool(p('enable_motion'))
 
        self.cruise_speed = float(p('cruise_speed'))
        self.min_speed = float(p('min_speed'))
        self.lookahead = float(p('lookahead_distance'))
        self.goal_tolerance = float(p('goal_tolerance'))
        self.max_yaw_rate = float(p('max_yaw_rate'))
 
        self.use_imu = bool(p('use_imu'))
        self.imu_yaw_offset = float(p('imu_yaw_offset'))
 
        self.stop_distance = float(p('obstacle_stop_distance'))
        self.trigger_distance = float(p('obstacle_trigger_distance'))
        self.turn_rate = float(p('obstacle_turn_rate'))
 
        self.dist_bug_step = float(p('dist_bug_step'))
 
        bypass = str(p('bypass_side')).lower()
        if bypass not in ('auto', 'left', 'right'):
            raise ValueError("bypass_side deve ser 'auto', 'left' ou 'right'.")
        self.bypass_side = bypass
 
        self.follow_distance = float(p('follow_distance'))
        self.follow_gain = float(p('follow_gain'))
        self.follow_speed = float(p('follow_speed'))
        self.clear_margin = float(p('obstacle_clear_margin'))
        self.pass_distance = float(p('obstacle_pass_distance'))
        self.leave_side_clearance = float(p('leave_side_clearance'))
        self.loop_min_length = float(p('loop_min_length'))
        self.loop_radius = float(p('loop_radius'))
        self.sensor_fov_half = float(p('sensor_fov_half'))
 
        self.ground_filter = bool(p('ground_filter'))
        self.ground_calib_scans = max(3, int(p('ground_calib_scans')))
        self.ground_tol_abs = float(p('ground_tolerance_abs'))
        self.ground_tol_rel = float(p('ground_tolerance_rel'))
        self.ground_keys = ('front_left', 'front_right')
        self.front_pitch = float(p('front_sensor_pitch'))
        self.front_vhalf = float(p('front_vertical_half'))
        self.front_vsamples = max(1, int(p('front_vertical_samples')))
        self.ground_cos = {}
 
        self.sensor_fwd = float(p('sensor_forward_offset'))
        self.sensor_lat = float(p('sensor_lateral_offset'))
        self.mem_half_width = float(p('memory_corridor_half_width'))
        self.mem_ttl = float(p('obstacle_memory_ttl'))
        self.obstacles = []   # (x, y, tempo_s)
        self.ground_base = {}
        self.ground_acc = {}
 
        fs = float(p('front_side_sensor_angle'))
        self.sensor_angles = {
            'front_left': fs,
            'front_right': -fs,
            'left': math.pi / 2.0,
            'right': -math.pi / 2.0,
        }
 
        self.gps_max_speed = float(p('gps_max_speed'))
        self.gps_jump_tolerance = float(p('gps_jump_tolerance'))
 
        # =====================================================
        # ESTADO
        # =====================================================
 
        self.origin = None
        self.position = None
        self.yaw = None
 
        self.gps_received = False
        self.imu_received = False
 
        self.last_gps_time = None
        self.last_gps_log_time = self.get_clock().now()
        self.last_loop_time = self.get_clock().now()
 
        self.current_waypoint = 0
        self.finished = False
 
        self.last_cmd = (0.0, 0.0)
        self.loop_dt = 0.0
        self.boot_reverse = False
 
        # Estimador de rumo (so quando nao ha IMU).
        self.heading_est = None
        if not self.use_imu:
            self.heading_est = HeadingEstimator(
                wheelbase=float(p('wheelbase')),
                max_steer=float(p('max_steer_angle')),
                baseline=float(p('heading_baseline')),
                gain=float(p('heading_gain')),
                bootstrap_distance=float(p('heading_bootstrap_distance')),
            )
 
        # Maquina de estados Dist-Bug:
        #   'goal'        = movimento em direcao ao destino (Pure Pursuit)
        #   'boundary'    = contornando o obstaculo
        #                   fase 'turn'   : virando ate a frente ficar livre
        #                   fase 'follow' : acompanhando a borda
        #   'unreachable' = deu a volta no obstaculo sem achar saida
        # 'backing' = re de emergencia (Ackermann nao gira no lugar).
        self.bug_state = 'goal'
        self.bug_phase = 'turn'
        self.bug_waypoint = 0
        self.backing = False
        self.warned_range = False
        self.dbg_clear = 0.0
        self.dbg_mem = float('inf')
 
        self.bypass_dir = 1.0       # +1 vira a esquerda, -1 a direita
        self.hit_point = None
        self.d_min = float('inf')
        self.boundary_path = 0.0
        self.wall_lost_start = None
        self.clear_start = None
 
        self.last_log_time = self.get_clock().now()
 
        # =====================================================
        # SENSORES LIDAR
        # =====================================================
 
        # range_max real de cada sensor (preenchido no 1o scan). Os limiares
        # de distancia sao limitados por ele: um sensor que nao enxerga
        # alem de 'trigger_distance' deixaria o robo contornando para sempre.
        self.range_max = {}
 
        self.scans = {
            'front_left': None,
            'front_right': None,
            'left': None,
            'right': None
        }
 
        self.scan_topics = {
            'front_left': '/us_frente_esq',
            'front_right': '/us_frente_dir',
            'left': '/us_lado_esq',
            'right': '/us_lado_dir'
        }
 
        # =====================================================
        # ASSINATURAS
        # =====================================================
 
        self.create_subscription(
            NavSatFix, self.gps_topic,
            self.gps_callback, qos_profile_sensor_data
        )
 
        if self.use_imu:
            self.create_subscription(
                Imu, self.imu_topic,
                self.imu_callback, qos_profile_sensor_data
            )
 
        for key, topic in self.scan_topics.items():
            self.create_subscription(
                LaserScan, topic,
                self.make_scan_callback(key), qos_profile_sensor_data
            )
 
        self.cmd_pub = self.create_publisher(Twist, self.cmd_topic, 10)
 
        rate = float(p('control_rate'))
 
        self.timer = self.create_timer(
            1.0 / max(rate, 1.0),
            self.control_loop
        )
 
        # =====================================================
        # LOGS INICIAIS
        # =====================================================
 
        self.get_logger().info('Navegacao iniciada (desvio: Dist-Bug).')
 
        if self.use_imu:
            self.get_logger().info('Sensores: GPS + IMU + 4 ultrassônico.')
        else:
            self.get_logger().info(
                'Sensores: GPS + 4 Ultrassônico. IMU NAO utilizada: o rumo e '
                'estimado pelo deslocamento do GPS (o robo avanca reto '
                'por alguns decimetros ao iniciar).'
            )
 
        self.get_logger().info('Odometria: nao utilizada.')
        self.get_logger().info(f'Topico de comandos: {self.cmd_topic}')
        self.get_logger().info(f'Quantidade de waypoints: {len(self.waypoints)}')
        self.get_logger().info(f'Movimento habilitado: {self.enable_motion}')
 
    # =========================================================
    # GPS
    # =========================================================
 
    def gps_callback(self, msg):
 
        if not math.isfinite(msg.latitude):
            return
 
        if not math.isfinite(msg.longitude):
            return
 
        if msg.status.status == NavSatStatus.STATUS_NO_FIX:
            return
 
        if msg.latitude == 0.0 and msg.longitude == 0.0:
            return
 
        now = self.get_clock().now()
 
        # Origem GPS na primeira leitura valida.
 
        if self.origin is None:
 
            self.origin = (msg.latitude, msg.longitude)
            self.position = (0.0, 0.0)
            self.last_gps_time = now
            self.gps_received = True
 
            if self.heading_est is not None:
                self.heading_est.update_position(0.0, 0.0)
 
            self.get_logger().info(
                'Origem GPS definida: '
                f'lat={msg.latitude:.8f}, lon={msg.longitude:.8f}'
            )
 
            return
 
        new_position = haversine_local_xy(
            msg.latitude, msg.longitude,
            self.origin[0], self.origin[1]
        )
 
        # Protecao contra saltos impossiveis.
 
        dt = (now - self.last_gps_time).nanoseconds / 1e9
        dt = max(dt, 0.01)
 
        distance = math.hypot(
            new_position[0] - self.position[0],
            new_position[1] - self.position[1]
        )
 
        max_displacement = self.gps_max_speed * dt + self.gps_jump_tolerance
 
        if distance > max_displacement:
 
            if (now - self.last_gps_log_time).nanoseconds > 1e9:
                self.get_logger().warn(
                    'Leitura GPS rejeitada: '
                    f'deslocamento de {distance:.2f} m em {dt:.2f} s.'
                )
                self.last_gps_log_time = now
 
            return
 
        self.position = new_position
        self.last_gps_time = now
        self.gps_received = True
 
        if self.heading_est is not None:
            self.heading_est.update_position(*new_position)
 
    # =========================================================
    # IMU (opcional: use_imu=true)
    # =========================================================
 
    def imu_callback(self, msg):
 
        q = msg.orientation
 
        norm = math.sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w)
 
        if norm < 1e-6:
            return
 
        raw_yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        )
 
        self.yaw = wrap_angle(raw_yaw + self.imu_yaw_offset)
        self.imu_received = True
 
    # =========================================================
    # LIDAR
    # =========================================================
 
    def make_scan_callback(self, key):
 
        def callback(msg):
 
            self.range_max[key] = msg.range_max
 
            ranges = list(msg.ranges)
 
            def ok(r):
                return math.isfinite(r) and msg.range_min <= r <= msg.range_max
 
            base = None
 
            if self.ground_filter and key in self.ground_keys:
 
                base = self.ground_base.get(key)
 
                if base is not None and len(base) != len(ranges):
                    base = None
                    self.ground_base.pop(key, None)
 
                if base is None:
                    # Calibracao: guarda varias leituras e usa a mediana
                    # de cada raio como leitura de chao.
                    acc = self.ground_acc.setdefault(key, [])
 
                    if acc and len(acc[0]) != len(ranges):
                        acc.clear()
 
                    acc.append([r if ok(r) else msg.range_max for r in ranges])
 
                    if len(acc) < self.ground_calib_scans:
                        return
 
                    base = [statistics.median(col) for col in zip(*acc)]
                    self.ground_base[key] = base
                    self.ground_cos[key] = self.ray_cosines(base)
                    acc.clear()
 
                    self.get_logger().info(
                        f'Chao calibrado em {key}: {len(base)} raios, '
                        f'leitura de chao de {min(base):.2f} a '
                        f'{max(base):.2f} m.'
                    )
 
            valid = []
            cosines = self.ground_cos.get(key)
 
            for i, r in enumerate(ranges):
 
                if not ok(r):
                    continue
 
                if base is not None:
                    tol = max(self.ground_tol_abs, self.ground_tol_rel * base[i])
                    if r >= base[i] - tol:
                        continue  # chao
 
                    # Distancia horizontal (nao ao longo do raio inclinado).
                    if cosines is not None:
                        r = r * cosines[i]
 
                valid.append(r)
 
            self.scans[key] = min(valid) if valid else msg.range_max
 
        return callback
 
    def ray_cosines(self, base):
        # O angulo de cada raio e deduzido pela ordem da leitura de chao
        # (chao mais longe = raio menos inclinado), sem depender da ordem
        # em que o bridge entrega os raios.
        n = len(base)
        nv = self.front_vsamples
 
        if nv < 1 or n % nv != 0:
            self.get_logger().warn(
                'Leque vertical diferente do configurado: distancia '
                'horizontal nao corrigida.'
            )
            return None
 
        nh = n // nv
 
        if nv == 1:
            angles = [self.front_pitch]
        else:
            angles = [
                self.front_pitch - self.front_vhalf
                + 2.0 * self.front_vhalf * j / (nv - 1)
                for j in range(nv)
            ]  # do menos para o mais inclinado
 
        order = sorted(range(n), key=lambda i: -base[i])
        cosines = [1.0] * n
 
        for rank, i in enumerate(order):
            cosines[i] = math.cos(angles[min(rank // nh, nv - 1)])
 
        return cosines
 
    # ---- memoria de obstaculos ----
 
    def update_memory(self, x, y):
 
        if self.yaw is None:
            return
 
        t = self.get_clock().now().nanoseconds / 1e9
 
        self.obstacles = [o for o in self.obstacles if t - o[2] < self.mem_ttl]
 
        c, s_ = math.cos(self.yaw), math.sin(self.yaw)
 
        for key, lat in (
            ('front_left', self.sensor_lat),
            ('front_right', -self.sensor_lat),
        ):
            r = self.scans[key]
 
            if r is None or r >= self.sensor_limit(key):
                continue
 
            fwd = self.sensor_fwd + r
            px = x + fwd * c - lat * s_
            py = y + fwd * s_ + lat * c
 
            if any(
                math.hypot(px - ox, py - oy) < 0.12
                for ox, oy, _ in self.obstacles
            ):
                continue
 
            self.obstacles.append((px, py, t))
 
        if len(self.obstacles) > 400:
            self.obstacles = self.obstacles[-400:]
 
    def mem_clear(self, x, y, heading):
        # Distancia (a partir do sensor) ate o obstaculo lembrado mais
        # proximo dentro do corredor do corpo, na direcao 'heading'.
 
        best = float('inf')
 
        if heading is None:
            return best
 
        c, s_ = math.cos(heading), math.sin(heading)
 
        for ox, oy, _ in self.obstacles:
 
            dx, dy = ox - x, oy - y
            lx = dx * c + dy * s_
            ly = -dx * s_ + dy * c
 
            if abs(ly) > self.mem_half_width:
                continue
 
            d = lx - self.sensor_fwd
 
            if d < -0.2:
                continue  # ja ficou ao lado/atras do corpo
 
            best = min(best, max(0.0, d))
 
        return best
 
    def sensor_limit(self, key=None):
        # Maior distancia confiavel (90% do alcance) do sensor, ou do
        # pior sensor quando key=None.
        if key is not None:
            return 0.9 * self.range_max.get(key, float('inf'))
        if not self.range_max:
            return float('inf')
        return 0.9 * min(self.range_max.values())
 
    def trigger_eff(self):
        # Distancia de gatilho que os sensores realmente conseguem medir.
        return min(self.trigger_distance, self.sensor_limit())
 
    def all_lidars_received(self):
        return all(v is not None for v in self.scans.values())
 
    # =========================================================
    # PUBLICACAO DOS COMANDOS
    # =========================================================
 
    def publish_cmd(self, linear=0.0, angular=0.0):
 
        msg = Twist()
        msg.linear.x = float(linear)
        msg.angular.z = float(angular)
 
        self.last_cmd = (float(linear), float(angular))
 
        self.cmd_pub.publish(msg)
 
    # =========================================================
    # SELECAO DO WAYPOINT
    # =========================================================
 
    def passed_waypoint(self, index, x, y):
 
        # Verdadeiro se o robo ja cruzou a linha perpendicular ao
        # trecho (waypoint anterior -> waypoint index) no waypoint.
 
        if index == 0:
            return False
 
        px, py = self.waypoints[index - 1]
        wx, wy = self.waypoints[index]
 
        return (x - wx) * (wx - px) + (y - wy) * (wy - py) > 0.0
 
    def choose_target(self, x, y):
 
        while self.current_waypoint < len(self.waypoints) - 1:
 
            point = self.waypoints[self.current_waypoint]
 
            distance = math.hypot(point[0] - x, point[1] - y)
 
            if (
                distance > self.lookahead
                and not self.passed_waypoint(self.current_waypoint, x, y)
            ):
                break
 
            self.current_waypoint += 1
 
        return self.waypoints[self.current_waypoint]
 
    # =========================================================
    # DIST-BUG
    # =========================================================
 
    def preferred_side(self, x, y, target):
 
        # +1 = destino a esquerda, -1 = a direita (desempate).
 
        desired_heading = math.atan2(target[1] - y, target[0] - x)
        alpha = wrap_angle(desired_heading - self.yaw)
 
        return -1.0 if alpha < -0.05 else 1.0
 
    def choose_bypass_direction(self, x, y, target):
 
        if self.bypass_side == 'left':
            return 1.0
 
        if self.bypass_side == 'right':
            return -1.0
 
        left_clearance = min(self.scans['front_left'], self.scans['left'])
        right_clearance = min(self.scans['front_right'], self.scans['right'])
 
        if abs(left_clearance - right_clearance) < 0.05:
            return self.preferred_side(x, y, target)
 
        return 1.0 if left_clearance > right_clearance else -1.0
 
    def free_range_toward(self, alpha):
 
        # Espaco livre F na direcao do destino (alpha, relativo a
        # frente do robo), a partir dos sensores que apontam para ela.
        # Sem sensor naquela direcao, F = 0 (conservador).
 
        # Entre dois sensores (ex.: 45 graus, entre frente e lateral) usa
        # o minimo dos dois vizinhos; atras do robo nao ha sensor (F = 0).
        # Antes, qualquer destino fora de +/-20 graus da frente dava F = 0
        # e o robo nunca saia do contorno.
 
        if abs(alpha) >= math.pi / 2.0:
            return 0.0
 
        front = min(self.scans['front_left'], self.scans['front_right'])
 
        if abs(alpha) <= self.sensor_fov_half:
            return front
 
        lateral = self.scans['left'] if alpha > 0.0 else self.scans['right']
 
        return min(front, lateral)
 
    def start_boundary(self, x, y, d_cur, target):
 
        self.bug_state = 'boundary'
        self.bug_phase = 'turn'
        self.hit_point = (x, y)
        self.d_min = d_cur
        self.boundary_path = 0.0
        self.wall_lost_start = None
        self.clear_start = None
        self.bypass_dir = self.choose_bypass_direction(x, y, target)
 
        side = 'esquerda' if self.bypass_dir > 0 else 'direita'
 
        self.get_logger().info(
            f'Dist-Bug: obstaculo em ({x:.2f}, {y:.2f}), '
            f'd_min={d_cur:.2f} m. Contornando pela {side}.'
        )
 
    def obstacle_command(self, x, y):
 
        # Retorna (velocidade, angular, status) quando o Dist-Bug
        # assume o controle, ou None para seguir a trajetoria.
 
        if not self.all_lidars_received():
            return None
 
        target = self.choose_target(x, y)
 
        # Mudou de waypoint: a memoria do Dist-Bug (d_min) era do alvo
        # anterior, entao o contorno e abandonaado.
 
        if self.current_waypoint != self.bug_waypoint:
            self.bug_waypoint = self.current_waypoint
            self.bug_state = 'goal'
            self.backing = False
 
        if self.bug_state == 'unreachable':
            return (0.0, 0.0, 'Dist-Bug: destino inalcancavel, parado')
 
        self.update_memory(x, y)
 
        mem_front = self.mem_clear(x, y, self.yaw)
        self.dbg_mem = mem_front
 
        nearest_front = min(
            self.scans['front_left'],
            self.scans['front_right'],
            mem_front
        )
 
        direct_front = min(
            self.scans['front_left'],
            self.scans['front_right']
        )
 
        slow = min(self.min_speed, self.cruise_speed)
        trigger = self.trigger_eff()
        release_distance = 0.5 * (self.stop_distance + trigger)
 
        if not self.warned_range and trigger < self.trigger_distance:
            self.warned_range = True
            self.get_logger().warn(
                f'Alcance dos sensores ({min(self.range_max.values()):.2f} m) '
                f'menor que obstacle_trigger_distance '
                f'({self.trigger_distance:.2f} m): usando {trigger:.2f} m.'
            )
 
        d_cur = math.hypot(target[0] - x, target[1] - y)

        # Detectar a perda da parede antes da emergencia de re, para que
        # uma leitura lateral livre tenha prioridade sobre um estado backing
        # iniciado em um ciclo anterior.
        dir_ = self.bypass_dir
        side_range = self.scans['right'] if dir_ > 0 else self.scans['left']
        side_key = 'right' if dir_ > 0 else 'left'
        lost_threshold = min(
            2.0 * self.follow_distance, self.sensor_limit(side_key)
        )
        wall_lost = side_range >= lost_threshold

        if wall_lost:
            self.backing = False
            if self.wall_lost_start is None:
                self.wall_lost_start = (x, y)

        # ---- Re de emergencia (qualquer estado) ----

        if direct_front <= self.stop_distance and not wall_lost and not self.backing:

            if self.bug_state == 'goal':
                self.start_boundary(x, y, d_cur, target)

            self.backing = True

        if self.backing:

            if direct_front < release_distance:
                return (
                    -slow,
                    self.bypass_dir * self.turn_rate,
                    'Obstaculo muito proximo: recuando'
                )

            self.backing = False
            self.bug_phase = 'turn'

        # ---- Movimento em direcao ao destino ----

        if self.bug_state == 'goal':

            if nearest_front >= trigger:
                return None

            self.start_boundary(x, y, d_cur, target)
 
        # ---- Contorno ----
 
        # Comprimento percorrido a partir da velocidade comandada
        # (o jitter do GPS inflaria a soma de deslocamentos).
 
        self.boundary_path += abs(self.last_cmd[0]) * self.loop_dt
 
        self.d_min = min(self.d_min, d_cur)
 
        dir_ = self.bypass_dir
        side_range = self.scans['right'] if dir_ > 0 else self.scans['left']
 
        # Criterio de saida do Dist-Bug: d_reach = d - F_util, onde
        # F_util e o espaco livre na direcao do destino alem da
        # distancia de seguranca. Sai se d_reach <= d_min - step.
 
        desired_heading = math.atan2(target[1] - y, target[0] - x)
        alpha = wrap_angle(desired_heading - self.yaw)
 
        free = min(
            self.free_range_toward(alpha),
            self.mem_clear(x, y, desired_heading)
        )
 
        if free >= d_cur:
            d_reach = 0.0
        else:
            d_reach = d_cur - max(0.0, free - trigger)
 
        # Distancia percorrida desde que a frente ficou livre.
 
        if nearest_front < trigger + min(0.1, 0.05 * trigger):
            self.clear_start = None
            clear_dist = 0.0
        else:
            if self.clear_start is None:
                self.clear_start = (x, y)
            clear_dist = math.hypot(
                x - self.clear_start[0], y - self.clear_start[1]
            )
 
        self.dbg_clear = clear_dist
        margin_ok = clear_dist >= self.clear_margin
 
        toward_obstacle = alpha * dir_ < -0.1
        side_key = 'right' if dir_ > 0 else 'left'
        side_need = min(self.leave_side_clearance, self.sensor_limit(side_key))
        side_ok = (not toward_obstacle) or side_range >= side_need
 
        if (
            d_reach <= self.d_min - self.dist_bug_step
            and side_ok
            and margin_ok
        ):
            self.bug_state = 'goal'
            self.get_logger().info(
                f'Dist-Bug: saindo do contorno em ({x:.2f}, {y:.2f}); '
                f'd={d_cur:.2f} m, d_reach={d_reach:.2f} m, '
                f'd_min={self.d_min:.2f} m.'
            )
            return None
 
        # Fase 1: vira ate a frente ficar livre.
 
        if self.bug_phase == 'turn':
 
            if not margin_ok:
                return (
                    slow,
                    dir_ * self.turn_rate,
                    'Dist-Bug: virando para contornar'
                )
 
            self.bug_phase = 'follow'
            self.wall_lost_start = None
 
        # Deu a volta completa sem achar saida: destino inalcancavel.
 
        if (
            self.boundary_path > self.loop_min_length
            and math.hypot(
                x - self.hit_point[0], y - self.hit_point[1]
            ) < self.loop_radius
        ):
            self.bug_state = 'unreachable'
            self.get_logger().error(
                'Dist-Bug: voltou ao ponto de impacto sem encontrar '
                'saida. Destino inalcancavel; robo parado.'
            )
            return (0.0, 0.0, 'Dist-Bug: destino inalcancavel, parado')
 
        # Fase 2: acompanha a borda ou contorna a quina quando ela aparece.

        lost_threshold = min(
            2.0 * self.follow_distance, self.sensor_limit(side_key)
        )

        if side_range >= lost_threshold:

            # A parede lateral acabou: termina a manobra da quina sem voltar
            # ao estado de re enquanto passa pelo comprimento do obstaculo.

            if self.wall_lost_start is None:
                self.wall_lost_start = (x, y)

            lost = math.hypot(
                x - self.wall_lost_start[0],
                y - self.wall_lost_start[1]
            )

            if lost < self.pass_distance:
                return (
                    self.follow_speed, 0.0,
                    'Dist-Bug: passando pelo fim do obstaculo'
                )

            return (
                slow, -dir_ * self.turn_rate,
                'Dist-Bug: contornando a quina'
            )

        # Se a parede ainda esta detectada, uma quina frontal real continua
        # uma barreira: vira para contornar ou entra em re apenas antes dela.

        self.wall_lost_start = None

        if nearest_front < trigger:
            return (
                slow,
                dir_ * self.turn_rate,
                'Dist-Bug: quina a frente'
            )

        error = side_range - self.follow_distance

        angular = -dir_ * self.follow_gain * error
        angular = max(-self.turn_rate, min(self.turn_rate, angular))

        return (
            self.follow_speed,
            angular,
            'Dist-Bug: seguindo contorno'
        )
 
    # =========================================================
    # CONTROLADOR DE TRAJETORIA (Pure Pursuit)
    # =========================================================
 
    def trajectory_command(self, x, y):
 
        target = self.choose_target(x, y)
 
        desired_heading = math.atan2(target[1] - y, target[0] - x)
 
        alpha = wrap_angle(desired_heading - self.yaw)
 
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
 
        angular = 2.0 * speed * math.sin(alpha) / max(self.lookahead, 0.1)
 
        angular = max(-self.max_yaw_rate, min(self.max_yaw_rate, angular))
 
        return speed, angular
 
    # =========================================================
    # LOOP PRINCIPAL
    # =========================================================
 
    def control_loop(self):
 
        now = self.get_clock().now()
        dt = (now - self.last_loop_time).nanoseconds / 1e9
        self.last_loop_time = now
        self.loop_dt = max(0.0, min(dt, 0.5))
 
        # Predicao do rumo com o ultimo comando publicado.
 
        if self.heading_est is not None:
            self.heading_est.predict(
                self.last_cmd[0], self.last_cmd[1], max(0.0, min(dt, 0.5))
            )
            self.yaw = self.heading_est.heading
 
        if not self.gps_received or self.position is None:
 
            self.publish_cmd()
            self.log_status('Aguardando primeira leitura valida do GPS.')
            return
 
        if self.use_imu and (not self.imu_received or self.yaw is None):
 
            self.publish_cmd()
            self.log_status('Aguardando leitura valida da IMU.')
            return
 
        if not self.all_lidars_received():
 
            self.publish_cmd()
 
            if self.ground_filter and any(
                k not in self.ground_base for k in self.ground_keys
            ):
                self.log_status(
                    'Calibrando leitura do chao dos sensores frontais '
                    '(mantenha o robo parado em chao livre).'
                )
            else:
                self.log_status('Aguardando dados dos LiDARs.')
 
            return
 
        if self.finished:
 
            self.publish_cmd()
            return
 
        x, y = self.position
 
        goal = self.waypoints[-1]
 
        goal_distance = math.hypot(goal[0] - x, goal[1] - y)
 
        # Destino alcancado: dentro da tolerancia, ou ja passou do
        # ponto final a menos de lookahead_distance.
 
        passed_goal = (
            goal_distance <= self.lookahead
            and self.passed_waypoint(len(self.waypoints) - 1, x, y)
        )
 
        if goal_distance <= self.goal_tolerance or passed_goal:
 
            self.finished = True
            self.publish_cmd()
            self.get_logger().info('Destino final alcancado. Robo parado.')
            return
 
        # Sem IMU e sem rumo ainda: anda reto devagar ate o GPS
        # permitir calcular a direcao.
 
        if self.yaw is None:
 
            front = min(
                self.scans['front_left'],
                self.scans['front_right']
            )
 
            if front <= self.stop_distance and not self.boot_reverse:
                # Obstaculo na partida: recua reto ate o GPS fornecer
                # o rumo (o estimador trata o sentido de re). A
                # medicao recomeca daqui e o recuo nao e interrompido
                # pelo sensor, senao o robo oscilaria no limiar.
                # Nao ha sensor traseiro.
                self.boot_reverse = True
                self.heading_est.restart(x, y)
 
            if self.boot_reverse:
                speed, angular = -min(self.min_speed, self.cruise_speed), 0.0
                status = 'Estimando rumo: obstaculo a frente, recuando reto'
            else:
                speed, angular = min(self.min_speed, self.cruise_speed), 0.0
                status = 'Estimando rumo pelo GPS: avancando reto'
 
            if self.enable_motion:
                self.publish_cmd(speed, angular)
            else:
                self.publish_cmd()
                status = (
                    'TESTE: movimento desabilitado; mova o robo '
                    'manualmente para estimar o rumo'
                )
 
            self.log_status(status, x, y, goal_distance)
            return
 
        obstacle = self.obstacle_command(x, y)
 
        if obstacle is not None:
            speed, angular, status = obstacle
        else:
            speed, angular = self.trajectory_command(x, y)
            status = 'Seguindo trajetoria'
 
        if self.enable_motion:
            self.publish_cmd(speed, angular)
        else:
            self.publish_cmd()
            status = 'TESTE: movimento desabilitado; ' + status
 
        self.log_status(status, x, y, goal_distance)
 
    # =========================================================
    # LOGS
    # =========================================================
 
    def log_status(self, status, x=None, y=None, goal_distance=None):
 
        now = self.get_clock().now()
 
        if (now - self.last_log_time).nanoseconds < 1e9:
            return
 
        if x is not None:
 
            yaw_txt = (
                f'{math.degrees(self.yaw):.1f} graus'
                if self.yaw is not None else 'desconhecido'
            )
 
            source = 'IMU' if self.use_imu else 'GPS'
 
            message = (
                f'Posicao: x={x:.2f} m, y={y:.2f} m | '
                f'Yaw({source})={yaw_txt} | '
                f'Waypoint={self.current_waypoint + 1}/{len(self.waypoints)} | '
                f'Destino={goal_distance:.2f} m | '
                f'{status}'
            )
 
        else:
 
            message = status
 
        if self.bug_state != 'goal' and self.all_lidars_received():
            message += (
                f' | [DBG fase={self.bug_phase} '
                f'FL={self.scans["front_left"]:.2f} '
                f'FR={self.scans["front_right"]:.2f} '
                f'L={self.scans["left"]:.2f} '
                f'R={self.scans["right"]:.2f} '
                f'range_max={min(self.range_max.values(), default=0.0):.2f} '
                f'trigger_eff={self.trigger_eff():.2f} '
                f'clear_dist={self.dbg_clear:.2f}/{self.clear_margin:.2f} '
                f'mem={len(self.obstacles)}pts/frente_mem={self.dbg_mem:.2f} '
                f'd_min={self.d_min:.2f} '
                f'lado={"esq" if self.bypass_dir > 0 else "dir"}]'
            )
 
        self.get_logger().info(message)
 
        self.last_log_time = now
 
 
# =============================================================
# INICIALIZACAO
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
            node.get_logger().error(f'Erro no controlador: {error}')
 
        raise
 
    finally:
 
        if node is not None:
            node.publish_cmd(0.0, 0.0)
            node.destroy_node()
 
        if rclpy.ok():
            rclpy.shutdown()
 
 
if __name__ == '__main__':
    main()