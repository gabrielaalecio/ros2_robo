# robo_navigation — ROS 2 Humble

Pacote de navegação experimental para Gazebo Harmonic:
- GPS (`/navsat`) para posição local ENU em metros;
- IMU (`/imu`) para orientação yaw;
- cinco `sensor_msgs/LaserScan` para detecção reativa de obstáculos;
- Pure Pursuit para seguimento de waypoints;
- publicação de `geometry_msgs/Twist` em `/model/robo/cmd_vel`.

**A odometria não é utilizada.** O movimento fica desabilitado por padrão (`enable_motion: false`).

## 1. Dependências

```bash
sudo apt update
sudo apt install ros-humble-rclpy ros-humble-sensor-msgs ros-humble-geometry-msgs ros-humble-launch ros-humble-launch-ros ros-humble-ament-index-python python3-colcon-common-extensions
```

## 2. Instalação

Extraia a pasta `robo_navigation` dentro de `~/ros2_ws/src/`. O resultado deve ser:
`~/ros2_ws/src/robo_navigation/package.xml`.

```bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-select robo_navigation
source install/setup.bash
```

## 3. Pontes Gazebo ↔ ROS

Pare pontes antigas duplicadas (Ctrl+C em cada terminal de bridge) e inicie uma única ponte combinada enquanto o Gazebo estiver rodando:

```bash
source /opt/ros/humble/setup.bash
ros2 run ros_gz_bridge parameter_bridge /navsat@sensor_msgs/msg/NavSatFix[gz.msgs.NavSat /imu@sensor_msgs/msg/Imu[gz.msgs.IMU /us_frente_centro@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan /us_frente_esq@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan /us_frente_dir@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan /us_lado_esq@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan /us_lado_dir@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan /model/robo/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist
```

As sete primeiras entradas são Gazebo → ROS. A última é ROS → Gazebo.

## 4. Teste somente de leitura

Com Gazebo e ponte em execução, abra outro terminal:

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 run robo_navigation sensor_monitor
```

Confira se chegam GPS, IMU e os cinco LaserScan. Este nó não envia movimento.

## 5. Teste do controlador sem movimento

```bash
ros2 launch robo_navigation navigation.launch.py
```

Com `enable_motion: false`, o nó calcula posição, yaw, waypoint e estado dos obstáculos, mas publica velocidade zero.

## 6. Configurar trajetória

Edite:
`~/ros2_ws/src/robo_navigation/config/navigation_params.yaml`

Os pontos são coordenadas locais em metros:
- x positivo: leste;
- y positivo: norte;
- a primeira posição GPS válida vira (0,0).

A trajetória de exemplo é:
`(0,0) → (0,5) → (5,5)`.

Ajuste os waypoints à área de teste. O primeiro segmento deve ser compatível com a orientação inicial real do robô.

Após alterar YAML, não precisa recompilar; reinicie o launch.

## 7. Habilitar movimento — somente após validar

1. Eleve o robô ou deixe a área de teste livre e sem pessoas.
2. Confirme que o yaw muda no sentido esperado ao girar o robô.
3. Confirme que os cinco sensores medem distâncias coerentes.
4. Confirme que a trajetória está no referencial ENU correto.
5. Edite `enable_motion: true`.
6. Comece com `cruise_speed: 0.10` e `max_yaw_rate: 0.20`.
7. Faça o primeiro teste com supervisão e acesso imediato ao Ctrl+C.

O nó publica `Twist.linear.x` e `Twist.angular.z`. O plugin Ackermann e a orientação física do modelo precisam aceitar essa convenção. Como o robô foi descrito com frente no eixo +Y, valide cuidadosamente o sentido de avanço e de curva antes de aumentar a velocidade. Se avançar no eixo errado ou virar ao contrário, pare e ajuste o mapeamento dos comandos; não compense aumentando velocidade.

## Limitações importantes

- O GPS de 5 Hz pode oscilar alguns centímetros ou mais; Pure Pursuit simples pode oscilar perto dos pontos.
- O yaw da IMU precisa estar no mesmo referencial ENU do GPS. `imu_yaw_offset` permite corrigir um deslocamento constante após medição.
- O desvio de obstáculo é reativo: quando um obstáculo aparece à frente, o nó escolhe o lado com maior leitura livre; se não houver lado claramente livre ou a distância for crítica, para. Ele não planeja um caminho global ao redor do obstáculo nem garante que o robô retorne suavemente à trajetória em todos os cenários.
- A conversão GPS local usa distância e rumo de Haversine, adequada para pequenas áreas de teste.
- A ponte `/model/robo/cmd_vel` depende de o plugin Ackermann estar inscrito nesse tópico e de aceitar `gz.msgs.Twist`.
