
import tarfile
import urllib.request
from pathlib import Path


OBJECTS = [
    "003_cracker_box",
    "004_sugar_box",
    "006_mustard_bottle",
    "011_banana",
    "025_mug",
    "056_tennis_ball"
]

BASE_URL = (
    "https://ycb-benchmarks.s3.amazonaws.com/data/google"
)

OUTPUT = Path("data/ycb")

REQUIRED_FILES = [
    "textured.obj",
    "textured.mtl",
    "nontextured.stl",
    "texture_map.png"
]

OUTPUT.mkdir(parents=True, exist_ok=True)

for name in OBJECTS:
    model_dir = OUTPUT / name / "google_16k"

    if all(
        (model_dir / file).is_file()
        for file in REQUIRED_FILES
    ):
        print(f"Already available: {name}")
        continue

    archive = OUTPUT / f"{name}.tgz"
    url = f"{BASE_URL}/{name}_google_16k.tgz"

    print(f"Downloading: {name}")

    urllib.request.urlretrieve(url, archive)

    print(f"Extracting: {name}")

    with tarfile.open(archive, "r:gz") as file:
        file.extractall(OUTPUT, filter="data")

    if not all(
        (model_dir / file).is_file()
        for file in REQUIRED_FILES
    ):
        raise RuntimeError(
            f"Incomplete model: {name}"
        )

    archive.unlink()

    print(f"Ready: {name}")

print("\nAll YCB models are available.")
