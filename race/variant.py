"""Keep P2 and P3 competition packages, kernels and test results separate."""
import os
from pathlib import Path

HERE = Path(__file__).resolve().parent
VARIANT = os.environ.get("AKA_RACE_MODE", "p2")
if VARIANT not in ("p2", "p3"):
    raise ValueError("AKA_RACE_MODE must be p2 or p3")
P3 = VARIANT == "p3"
MODE = VARIANT.upper() + "-race"
MARKER = "root/aka00-race-" + VARIANT
PROFILE = "09-p3.toml" if P3 else "08-p2.toml"
BUILD = HERE / ("build/p3" if P3 else "build")
RELEASE = HERE / ("release-p3" if P3 else "release")


def script(name):
    text = (HERE / name).read_text()
    if "aka00-race-p2" not in text or (name == "init.sh" and "P2-race" not in text):
        raise ValueError(f"Missing race marker in {name}")
    return text.replace("aka00-race-p2", MARKER.split("/")[-1]).replace("P2-race", MODE)
