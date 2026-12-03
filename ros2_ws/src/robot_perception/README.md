# Robô Diferencial 2WD — Validação no CoppeliaSim com ROS 2 Lyrical

Este projeto reúne a configuração, perceção ultrassónica, teleoperação e validação experimental de um robô móvel diferencial de duas rodas motrizes (**2WD**) simulado no **CoppeliaSim** e integrado ao **ROS 2 Lyrical** (`ROS_DOMAIN_ID=218`) através do pacote `robot_perception`.

## Visão Geral do Sistema

* **Plataforma móvel:** Robô diferencial 2WD equipado com 2 motores TT e 2 sensores ultrassónicos **US-100** (`frontal` e `traseiro`).
* **Convenção de eixos (padrão ROS 2):** $\hat{x}$ para a frente, $\hat{z}$ para cima e rotação positiva no sentido anti-horário.
* **Parâmetros cinemáticos e de segurança:**
  * `WHEEL_RADIUS = 0.0300 m`
  * `WHEEL_SEPARATION = 0.1291 m`
  * `MAX_WHEEL_SPEED = 20.94 rad/s` (velocidade linear máxima teórica em translação pura $\approx 0{,}68\text{ m/s}$)
  * `CMD_TIMEOUT = 0.5 s`

## Arquitetura de Nós e Tópicos

O sistema integra a simulação no CoppeliaSim (`sim_ros2_interface`), o processamento dos sonares (`sonar_processor_node`), o registo de odometria/`ground_truth` (`odom_logger_node`) e as interfaces de comando:

* **Comando:** `/cmd_vel` (`geometry_msgs/msg/Twist`) — publicado por `teleop_twist_keyboard` ou `teleop_twist_joy` (ex.: comando de Xbox One) e subscrito pela simulação no CoppeliaSim.
* **Odometria e referência:** `/odom` e `/ground_truth` (`nav_msgs/msg/Odometry`), com árvore TF `odom -> base_link` (`~20 Hz`) e transformadas estáticas `base_link -> sonar_front_link` e `base_link -> sonar_rear_link`.
* **Sonares US-100:**
  * Entradas: `/sonar/frontal` e `/sonar/traseiro` (`sensor_msgs/msg/Range`).
  * Saídas de perceção e diagnóstico (`sonar_processor_node`): `/sonar/points_robot` (`sensor_msgs/msg/PointCloud2`), `/sonar/map_points` (`sensor_msgs/msg/PointCloud2`) e `/sonar/cones` (`visualization_msgs/msg/MarkerArray`).

## Como Executar

##1. **Garantir o ambiente ROS 2:**
   ```bash
   source /opt/ros/lyrical/setup.bash
   source ~/ros2_ws/install/setup.bash
   export ROS_DOMAIN_ID=218
   
### 2. Instalar Pacotes Auxiliares do ROS 2 Lyrical
Instala as ferramentas de teleoperação, grafo de nós, árvore TF e visualização 3D:

```bash
sudo apt update
sudo apt install -y \
  ros-lyrical-teleop-twist-keyboard \
  ros-lyrical-joy \
  ros-lyrical-teleop-twist-joy \
  ros-lyrical-rqt-graph \
  ros-lyrical-tf2-tools \
  ros-lyrical-rviz2
```
## Localização do Pacote, Pré-requisitos e Compilação

### 3. Onde a Pasta `robot_perception` Deve Estar
A pasta do pacote `robot_perception` deve estar obrigatoriamente dentro de `~/ros2_ws/src/` (no diretório `src/` do seu *workspace* ROS 2):

```
~/ros2_ws/
├── build/                          # Gerado automaticamente na compilação
├── install/                        # Gerado automaticamente na compilação
├── log/                            # Gerado automaticamente na compilação
└── src/
    └── robot_perception/           # <-- A pasta do pacote deve ficar AQUI
        ├── config/
        │   └── robot_params.yaml   # Parâmetros do robô e dos 2 sonares
        ├── launch/
        │   └── bringup.launch.py   # Launchfile principal do pacote
        ├── resource/
        │   └── robot_perception
        ├── robot_perception/
        │   ├── __init__.py
        │   ├── sonar_processor_node.py
        │   └── odom_logger_node.py
        ├── package.xml
        ├── setup.cfg
        └── setup.py
```
 
##4. Compilar o Pacote e Configurar o Ambiente
Compila apenas o robot_perception e configura o ambiente do ROS 2 Lyrical com ROS_DOMAIN_ID=218:
```
source /opt/ros/lyrical/setup.bash
cd ~/ros2_ws
colcon build --packages-select robot_perception
source install/setup.bash
```
# 5 Como Executar e Teleoperar
Iniciar a cena no CoppeliaSim e carregar o bringup do pacote:
    
```    Bash

    ros2 launch robot_perception bringup.launch.py
```

Teleoperação via teclado (teleop_twist_keyboard):
```    Bash

    ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

