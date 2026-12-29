
import pybullet as p
import pybullet_data
import time

from src.simulation.ycb_loader import load_ycb_object


p.connect(p.GUI)
p.setAdditionalSearchPath(pybullet_data.getDataPath())
p.setGravity(0, 0, -9.81)
p.setTimeStep(1 / 240)

p.loadURDF("plane.urdf")
p.loadURDF(
    "table/table.urdf",
    useFixedBase=True
)

p.setAdditionalSearchPath(".")

objects = [
    ("003_cracker_box", [-0.23, 0.15, 0.9]),
    ("004_sugar_box", [0.0, 0.15, 0.9]),
    ("006_mustard_bottle", [0.23, 0.15, 0.9]),
    ("011_banana", [-0.23, -0.15, 0.9]),
    ("025_mug", [0.0, -0.15, 0.9]),
    ("056_tennis_ball", [0.23, -0.15, 0.9])
]

object_ids = {}

for name, position in objects:
    object_id = load_ycb_object(
        object_name=name,
        position=position
    )

    object_ids[name] = object_id

    print(f"Loaded: {name}, ID: {object_id}")

p.resetDebugVisualizerCamera(
    cameraDistance=1.3,
    cameraYaw=45,
    cameraPitch=-45,
    cameraTargetPosition=[0, 0, 0.65]
)

for _ in range(720):
    p.stepSimulation()

print("\nFinal object positions:")

for name, object_id in object_ids.items():
    position, orientation = (
        p.getBasePositionAndOrientation(object_id)
    )

    print(name, position)

while p.isConnected():
    p.stepSimulation()
    time.sleep(1 / 240)
