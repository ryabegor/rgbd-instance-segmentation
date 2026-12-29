
import pybullet as p
import pybullet_data
import time

# Подключение к симулятору
p.connect(p.GUI)
p.setAdditionalSearchPath(pybullet_data.getDataPath())
p.setGravity(0, 0, -9.81)

# Создание сцены
p.loadURDF("plane.urdf")
p.loadURDF("table/table.urdf", [0, 0, 0], useFixedBase=True)

# Размещение объектов
p.loadURDF("cube_small.urdf", [0.1, 0.1, 0.7])
p.loadURDF("sphere_small.urdf", [-0.15, 0.1, 0.7])
p.loadURDF("duck_vhacd.urdf", [0, -0.15, 0.7])

# Настройка обзорной камеры
p.resetDebugVisualizerCamera(
    cameraDistance=1.2,
    cameraYaw=45,
    cameraPitch=-40,
    cameraTargetPosition=[0, 0, 0.6]
)

# Запуск физической симуляции
while p.isConnected():
    p.stepSimulation()
    time.sleep(1 / 240)