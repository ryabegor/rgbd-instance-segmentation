
import json
from pathlib import Path

import pybullet as p
import pybullet_data
import numpy as np
import matplotlib.pyplot as plt

from src.simulation.ycb_loader import load_ycb_object


# Initialize simulation
p.connect(p.DIRECT)
p.setAdditionalSearchPath(pybullet_data.getDataPath())
p.setGravity(0, 0, -9.81)
p.setTimeStep(1 / 240)

p.loadURDF("plane.urdf")
p.loadURDF("table/table.urdf", useFixedBase=True)

p.setAdditionalSearchPath(".")

# Load YCB objects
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
    object_ids[name] = load_ycb_object(
        object_name=name,
        position=position
    )

# Allow objects to settle
for _ in range(720):
    p.stepSimulation()

# Camera parameters
width = 640
height = 480
fov = 45
near = 0.01
far = 3.0

view_matrix = p.computeViewMatrix(
    cameraEyePosition=[0.35, -0.45, 1.65],
    cameraTargetPosition=[0, 0, 0.65],
    cameraUpVector=[0, 0, 1]
)

projection_matrix = p.computeProjectionMatrixFOV(
    fov=fov,
    aspect=width / height,
    nearVal=near,
    farVal=far
)

# Capture RGB-D frame
_, _, rgba, depth_buffer, segmentation = p.getCameraImage(
    width,
    height,
    viewMatrix=view_matrix,
    projectionMatrix=projection_matrix,
    renderer=p.ER_TINY_RENDERER,
    flags=p.ER_SEGMENTATION_MASK_OBJECT_AND_LINKINDEX
)

# RGB image
rgb = np.asarray(rgba, dtype=np.uint8)
rgb = rgb.reshape(height, width, 4)[:, :, :3]

# Metric depth
depth_buffer = np.asarray(depth_buffer).reshape(
    height, width
)

depth = far * near / (
    far - (far - near) * depth_buffer
)

# Ground truth instance masks
segmentation = np.asarray(segmentation).reshape(
    height, width
)

body_ids = segmentation & ((1 << 24) - 1)

instance_mask = np.zeros(
    (height, width),
    dtype=np.uint16
)

instance_mapping = {}

for label, (name, body_id) in enumerate(
    object_ids.items(), start=1
):
    mask = (
        (segmentation >= 0)
        & (body_ids == body_id)
    )

    instance_mask[mask] = label

    position, orientation = (
        p.getBasePositionAndOrientation(body_id)
    )

    instance_mapping[str(label)] = {
        "object_name": name,
        "body_id": body_id,
        "visible_pixels": int(np.count_nonzero(mask)),
        "position": list(position),
        "orientation_xyzw": list(orientation)
    }

# Camera calibration
fy = height / (
    2 * np.tan(np.deg2rad(fov) / 2)
)

camera_params = {
    "width": width,
    "height": height,
    "fov_y_deg": fov,
    "near_m": near,
    "far_m": far,
    "depth_unit": "meters",
    "depth_type": "optical_axis_z",
    "intrinsics": {
        "fx": float(fy),
        "fy": float(fy),
        "cx": (width - 1) / 2,
        "cy": (height - 1) / 2
    },
    "view_matrix": list(view_matrix),
    "projection_matrix": list(projection_matrix),
    "matrix_order": "column-major"
}

# Save results
output = Path("results/ycb_scene_01")
output.mkdir(parents=True, exist_ok=True)

plt.imsave(output / "rgb.png", rgb)

np.save(
    output / "depth.npy",
    depth.astype(np.float32)
)

np.save(
    output / "instance_mask.npy",
    instance_mask
)

with open(
    output / "camera_params.json", "w"
) as file:
    json.dump(camera_params, file, indent=4)

with open(
    output / "instances.json", "w"
) as file:
    json.dump(instance_mapping, file, indent=4)

# Generate preview
fig, axes = plt.subplots(
    1, 3, figsize=(15, 5)
)

axes[0].imshow(rgb)
axes[0].set_title("RGB")

depth_plot = axes[1].imshow(
    depth, cmap="viridis"
)

axes[1].set_title("Depth (m)")
fig.colorbar(depth_plot, ax=axes[1])

axes[2].imshow(
    instance_mask,
    cmap="tab10",
    vmin=0,
    vmax=9,
    interpolation="nearest"
)

axes[2].set_title("Ground Truth")

for ax in axes:
    ax.axis("off")

plt.tight_layout()
plt.savefig(output / "preview.png", dpi=150)
plt.close(fig)

p.disconnect()

# Print results
print("RGB shape:", rgb.shape)
print("Depth shape:", depth.shape)
print("Instance IDs:", np.unique(instance_mask))

print("\nVisible pixels per object:")

for label, info in instance_mapping.items():
    print(
        label,
        info["object_name"],
        info["visible_pixels"]
    )

print("\nResults saved to:", output.resolve())