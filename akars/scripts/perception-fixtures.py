"""Prepare repeatable full-range I422 inputs for the on-board sync/async comparison."""
from pathlib import Path

from PIL import Image


ROOT = Path(__file__).resolve().parents[2]
out = ROOT / "akars/target/perception/fixtures"
out.mkdir(exist_ok=True, parents=True)
paths = [ROOT / f"docs/image-1/{name}.jpg" for name in ("K90", "K60", "K30", "Kmin", "B60-0", "B120-0")]
paths += sorted((ROOT / "akars/calibration/field-data/p01-20261216-160727").glob("*/scene-*-acquire.jpg"))[:3]
for path in paths:
    with Image.open(path) as source:
        luma, blue, red = source.convert("YCbCr").resize((640, 360)).split()
        chroma = [plane.resize((320, 360), Image.Resampling.BOX).tobytes() for plane in (blue, red)]
        (out / (path.stem + ".i422")).write_bytes(luma.tobytes() + b"".join(chroma))
