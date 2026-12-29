
import pybullet as p
import numpy as np

p.connect(p.DIRECT)

# Create a flat surface at Z = 0
shape = p.createVisualShape(
    p.GEOM_BOX,
    halfExtents=[2, 2, 0.01]
)

p.createMultiBody(
    baseMass=0,
    baseVisualShapeIndex=shape,
    basePosition=[0, 0, -0.01]
)

width = 640
height = 480
near = 0.01
far = 3.0

projection = p.computeProjectionMatrixFOV(
    fov=45,
    aspect=width / height,
    nearVal=near,
    farVal=far
)

# Test several known distances
for expected in [0.5, 1.0, 1.5, 2.0]:

    view = p.computeViewMatrix(
        cameraEyePosition=[0, 0, expected],
        cameraTargetPosition=[0, 0, 0],
        cameraUpVector=[0, 1, 0]
    )

    _, _, _, buffer, _ = p.getCameraImage(
        width,
        height,
        viewMatrix=view,
        projectionMatrix=projection,
        renderer=p.ER_TINY_RENDERER
    )

    buffer = np.asarray(buffer).reshape(height, width)

    depth = far * near / (
        far - (far - near) * buffer
    )

    measured = float(depth[height // 2, width // 2])
    error_mm = abs(measured - expected) * 1000

    print(
        f"Expected: {expected:.3f} m | "
        f"Measured: {measured:.6f} m | "
        f"Error: {error_mm:.4f} mm"
    )

p.disconnect()
