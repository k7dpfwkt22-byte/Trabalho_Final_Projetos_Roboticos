    sim = require('sim')
    simROS2 = require('simROS2')

-- =========================================================================
-- PARÂMETROS CONFIGURÁVEIS DO ROBÔ (MOTOR TT + US-100)
-- =========================================================================
    local WHEEL_RADIUS = 0.0325       -- Raio da roda (m)
    local WHEEL_SEPARATION = 0.1291   -- Distância entre rodas d = 129.1 mm (m)
    local MAX_WHEEL_SPEED = 20.94     -- Saturação Motor TT (~200 RPM em rad/s)
    local MAX_MOTOR_TORQUE = 0.0785   -- Torque máximo Motor TT (~0.8 kgf.cm em N.m)
    local CMD_TIMEOUT = 0.5           -- Timeout de segurança (s)

    -- Configuração de Ruído na Odometria
    local ENABLE_NOISE = true         -- Ligue/desligue o ruído aqui
    local NOISE_STD_DEV = 0.35        -- Desvio-padrão do ruído nas rodas (rad/s)

    -- Parâmetros do Sonar US-100
    local SONAR_MIN_RANGE = 0.02      -- 2 cm
    local SONAR_MAX_RANGE = 4.50      -- 450 cm
    local SONAR_FOV = 0.2618          -- 15 graus em radianos
    local SONAR_NOISE_STD = 0.005     -- Ruído de medição do sonar (5 mm)

-- =========================================================================
-- VARIÁVEIS DE ESTADO
-- =========================================================================
    local baseHandle, leftJoint, rightJoint
    local sonars = {} -- Lista de {handle, frame_id, pub}
    local cmdSub, odomPub, gtPub, clockPub

    local v_cmd, w_cmd = 0.0, 0.0
    local lastCmdTime = 0.0

    -- Pose estimada por odometria no referencial inercial {I} (odom)
    local x_odom, y_odom, theta_odom = 0.0, 0.0, 0.0
    local lastSimTime = 0.0

    -- Gerador de ruído Gaussiano (Box-Muller)
    function gaussianNoise(mean, std)
        if std <= 0.0 then return mean end
        local u1 = math.random()
        local u2 = math.random()
        if u1 < 1e-10 then u1 = 1e-10 end
        local z0 = math.sqrt(-2.0 * math.log(u1)) * math.cos(2.0 * math.pi * u2)
        return mean + z0 * std
    end

    -- Normaliza ângulo para [-pi, pi]
    function normalizeAngle(a)
        return math.atan2(math.sin(a), math.cos(a))
    end

    -- Converte yaw (2D) para quaternion
    function yawToQuaternion(yaw)
        return {
            x = 0.0,
            y = 0.0,
            z = math.sin(yaw * 0.5),
            w = math.cos(yaw * 0.5)
        }
    end

    -- Callback do tópico /cmd_vel
    function cmdVelCallback(msg)
        v_cmd = msg.linear.x
        w_cmd = msg.angular.z
        lastCmdTime = sim.getSimulationTime()
    end

function sysCall_init()
    math.randomseed(os.time())

    -- Handles da cena (ajuste os nomes conforme sua árvore no CoppeliaSim)
    baseHandle = sim.getObject('.')
    leftJoint = sim.getObject('/Motor_Esq')
    rightJoint = sim.getObject('/Motor_Dir')

    -- Configura limite de torque dos motores TT
    sim.setJointTargetForce(leftJoint, MAX_MOTOR_TORQUE)
    sim.setJointTargetForce(rightJoint, MAX_MOTOR_TORQUE)

    -- Configuração dos 2 sonares US-100 na hierarquia
    local sonarConfigs = {
        {path = '/US100F', topic = '/sonar/frontal',  frame = 'sonar_front_link'},
        {path = '/US100R', topic = '/sonar/traseiro', frame = 'sonar_rear_link'}
    }

    for _, cfg in ipairs(sonarConfigs) do
        local ok, h = pcall(sim.getObject, cfg.path)
        if ok and h ~= -1 then
            local pub = simROS2.createPublisher(cfg.topic, 'sensor_msgs/msg/Range')
            table.insert(sonars, {handle = h, frame_id = cfg.frame, pub = pub})
        end
    end

    -- Publishers e Subscribers ROS 2
    cmdSub = simROS2.createSubscription('/cmd_vel', 'geometry_msgs/msg/Twist', 'cmdVelCallback')
    odomPub = simROS2.createPublisher('/odom', 'nav_msgs/msg/Odometry')
    gtPub = simROS2.createPublisher('/ground_truth', 'nav_msgs/msg/Odometry')

    -- Publisher do /clock para sincronização com use_sim_time:=true
    clockPub = simROS2.createPublisher('/clock', 'rosgraph_msgs/msg/Clock')

    lastSimTime = sim.getSimulationTime()
    lastCmdTime = lastSimTime

    if clockPub then
        simROS2.publish(clockPub, {clock = simROS2.getSimulationTime()})
    end
end

function sysCall_actuation()
    local currentTime = sim.getSimulationTime()

    -- 1. Timeout de segurança
    if (currentTime - lastCmdTime) > CMD_TIMEOUT then
            v_cmd = 0.0
            w_cmd = 0.0
    end

    -- 2. Cinemática Inversa do Robô Diferencial
    local wl_des = (v_cmd - (w_cmd * WHEEL_SEPARATION * 0.5)) / WHEEL_RADIUS
    local wr_des = (v_cmd + (w_cmd * WHEEL_SEPARATION * 0.5)) / WHEEL_RADIUS

    -- 3. Saturação proporcional (preserva a curvatura se uma roda saturar)
    local max_req = math.max(math.abs(wl_des), math.abs(wr_des))
    if max_req > MAX_WHEEL_SPEED then
        local scale = MAX_WHEEL_SPEED / max_req
        wl_des = wl_des * scale
        wr_des = wr_des * scale
    end

    -- Aplica velocidades nas juntas
    sim.setJointTargetVelocity(leftJoint, wl_des)
    sim.setJointTargetVelocity(rightJoint, wr_des)
end

function sysCall_sensing()
    local rosTime = simROS2.getSimulationTime()

    -- Publica /clock a cada passo de sensing usando o mesmo tempo das mensagens
    if clockPub then
        simROS2.publish(clockPub, {clock = rosTime})
    end

    local currentTime = sim.getSimulationTime()
    local dt = currentTime - lastSimTime
    if dt <= 0.0 then return end
    lastSimTime = currentTime

    -- 1. Leitura da velocidade real das juntas + injeção de ruído configurável
    local wl_meas = sim.getJointVelocity(leftJoint)
    local wr_meas = sim.getJointVelocity(rightJoint)

    if ENABLE_NOISE then
        wl_meas = gaussianNoise(wl_meas, NOISE_STD_DEV)
        wr_meas = gaussianNoise(wr_meas, NOISE_STD_DEV)
    end

    -- 2. Cinemática Direta e Odometria Discreta
    local v_est = WHEEL_RADIUS * (wr_meas + wl_meas) * 0.5
    local w_est = WHEEL_RADIUS * (wr_meas - wl_meas) / WHEEL_SEPARATION

    -- Integração de Runge-Kutta de 2ª ordem (ponto médio)
    local d_theta = w_est * dt
    local d_s = v_est * dt
    x_odom = x_odom + d_s * math.cos(theta_odom + 0.5 * d_theta)
    y_odom = y_odom + d_s * math.sin(theta_odom + 0.5 * d_theta)
    theta_odom = normalizeAngle(theta_odom + d_theta)

    local q_odom = yawToQuaternion(theta_odom)

    -- 3. Publicação da TF dinâmica odom -> base_link
    simROS2.sendTransform({
        header = {stamp = rosTime, frame_id = 'odom'},
        child_frame_id = 'base_link',
        transform = {
            translation = {x = x_odom, y = y_odom, z = 0.0},
            rotation = q_odom
        }
    })

    -- 4. Publicação de /odom
    simROS2.publish(odomPub, {
        header = {stamp = rosTime, frame_id = 'odom'},
        child_frame_id = 'base_link',
        pose = {
            pose = {
                position = {x = x_odom, y = y_odom, z = 0.0},
                orientation = q_odom
            }
        },
        twist = {
            twist = {
                linear = {x = v_est, y = 0.0, z = 0.0},
                angular = {x = 0.0, y = 0.0, z = w_est}
            }
        }
    })

    -- 5. Publicação do Ground Truth (para análise quantitativa de erro)
    local pose_gt = sim.getObjectPose(baseHandle, -1)
    local ori_gt = sim.getObjectOrientation(baseHandle, -1)
    simROS2.publish(gtPub, {
        header = {stamp = rosTime, frame_id = 'odom'},
        child_frame_id = 'base_link_gt',
        pose = {
            pose = {
                position = {x = pose_gt[1], y = pose_gt[2], z = pose_gt[3]},
                orientation = yawToQuaternion(ori_gt[3])
            }
        }
    })

    -- 6. Leitura e Publicação dos Sonares US-100
    for _, s in ipairs(sonars) do
        local res, dist = sim.readProximitySensor(s.handle)
        local range_val = math.huge -- inf quando não há detecção válida

        if res > 0 then
            local noisy_dist = gaussianNoise(dist, SONAR_NOISE_STD)
            if noisy_dist >= SONAR_MIN_RANGE and noisy_dist <= SONAR_MAX_RANGE then
                range_val = noisy_dist
            end
        end

        simROS2.publish(s.pub, {
            header = {stamp = rosTime, frame_id = s.frame_id},
            radiation_type = 0, -- ULTRASOUND
            field_of_view = SONAR_FOV,
            min_range = SONAR_MIN_RANGE,
            max_range = SONAR_MAX_RANGE,
            range = range_val
        })
    end
end

function sysCall_cleanup()
    if cmdSub then simROS2.shutdownSubscription(cmdSub) end
    if odomPub then simROS2.shutdownPublisher(odomPub) end
    if gtPub then simROS2.shutdownPublisher(gtPub) end
    if clockPub then simROS2.shutdownPublisher(clockPub) end
    for _, s in ipairs(sonars) do
        simROS2.shutdownPublisher(s.pub)
    end
end
