
import pybullet as p
import pybullet_data
import time
from pathlib import Path

# Connect to simulator
p.connect(p.GUI)
p.setAdditionalSearchPath(pybullet_data.getDataPath())
p.setGravity(0, 0, -9.81)

# Load environment
p.loadURDF("plane.urdf")
p.loadURDF("table/table.urdf", useFixedBase=True)

# YCB model directory
model_dir = Path(
    "data/ycb/003_cracker_box/google_16k"
)

p.setAdditionalSearchPath(".")

# Visual geometry
visual_id = p.createVisualShape(
    shapeType=p.GEOM_MESH,
    fileName=(model_dir / "textured.obj").as_posix(),
    meshScale=[1, 1, 1]
)

# Collision geometry
collision_id = p.createCollisionShape(
    shapeType=p.GEOM_MESH,
    fileName=(model_dir / "nontextured.stl").as_posix(),
    meshScale=[1, 1, 1]
)

# Create physical object
object_id = p.createMultiBody(
    baseMass=0.4,
    baseCollisionShapeIndex=collision_id,
    baseVisualShapeIndex=visual_id,
    basePosition=[0, 0, 0.9]
)

# Apply texture
texture_id = p.loadTexture(
    (model_dir / "texture_map.png").as_posix()
)

p.changeVisualShape(
    object_id,
    -1,
    textureUniqueId=texture_id,
    rgbaColor=[1, 1, 1, 1]
)

# Camera position
p.resetDebugVisualizerCamera(
    cameraDistance=1.0,
    cameraYaw=45,
    cameraPitch=-35,
    cameraTargetPosition=[0, 0, 0.7]
)

# Check object dimensions
aabb_min, aabb_max = p.getAABB(object_id)

dimensions = [
    aabb_max[i] - aabb_min[i]
    for i in range(3)
]

print("Object ID:", object_id)
print("Dimensions (m):", dimensions)

# Simulation loop
while p.isConnected():
    p.stepSimulation()
    time.sleep(1 / 240)
