
from pathlib import Path
import pybullet as p


YCB_ROOT = Path("data/ycb")


def load_ycb_object(
    object_name,
    position,
    orientation=(0, 0, 0),
    mass=0.1
):
    model_dir = YCB_ROOT / object_name / "google_16k"

    visual_path = model_dir / "textured.obj"
    collision_path = model_dir / "nontextured.stl"
    texture_path = model_dir / "texture_map.png"

    for path in (visual_path, collision_path, texture_path):
        if not path.is_file():
            raise FileNotFoundError(path)

    visual_id = p.createVisualShape(
        shapeType=p.GEOM_MESH,
        fileName=visual_path.as_posix(),
        meshScale=[1, 1, 1]
    )

    collision_id = p.createCollisionShape(
        shapeType=p.GEOM_MESH,
        fileName=collision_path.as_posix(),
        meshScale=[1, 1, 1]
    )

    object_id = p.createMultiBody(
        baseMass=mass,
        baseCollisionShapeIndex=collision_id,
        baseVisualShapeIndex=visual_id,
        basePosition=position,
        baseOrientation=p.getQuaternionFromEuler(
            orientation
        )
    )

    texture_id = p.loadTexture(
        texture_path.as_posix()
    )

    p.changeVisualShape(
        object_id,
        -1,
        textureUniqueId=texture_id,
        rgbaColor=[1, 1, 1, 1]
    )

    return object_id
