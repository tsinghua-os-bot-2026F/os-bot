#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
source scripts/round2-mlir-env.sh
repo=$PWD
model="$repo/target/round2/original/tennis.onnx"
output="$repo/target/round2/model/cv181x-512x288"
mkdir -p "$output"
cd "$output"
run_tool(){
  python - "$@" <<'PY'
import os, runpy, sys
native = os.environ['LD_LIBRARY_PATH']
import tpu_mlir
os.environ['LD_LIBRARY_PATH'] = native
script = os.path.join(os.environ['TPUC_ROOT'], 'python', 'tools', sys.argv[1])
sys.argv = [script] + sys.argv[2:]
runpy.run_path(script, run_name='__main__')
PY
}
if [[ "${1:-}" != --reuse-calibration ]]; then
run_tool model_transform.py --model_name tennis512 --model_def "$model" --input_shapes '[[1,3,288,512]]' --mean 0,0,0 --scale 0.0039215686,0.0039215686,0.0039215686 --keep_aspect_ratio --pixel_format rgb --mlir tennis512.mlir
run_tool run_calibration.py tennis512.mlir --dataset "$repo/target/race-samples" --input_num 6 -o smoke-calibration.table
fi
python - <<'PY'
import re
from pathlib import Path
text=Path("tennis512.mlir").read_text()
locations=dict(re.findall(r'^#(loc\d+) = loc\("([^"\n]+)"\)', text, re.M))
ops=set()
for line in text.splitlines():
    label=re.search(r'loc\(#(loc\d+)\)',line)
    if label and '"top.' in line and '"top.Weight"' not in line:
        name=locations.get(label.group(1),"")
        if (name.startswith("/model.22/") and not name.startswith(("/model.22/cv2.","/model.22/cv3."))) or name.startswith("output0"):
            ops.add(name)
if not ops:
    raise ValueError("no output-head operators found")
Path("head-bf16.table").write_text("".join(f"{name} BF16\n" for name in sorted(ops)))
PY
run_tool model_deploy.py --mlir tennis512.mlir --quantize INT8 --calibration_table smoke-calibration.table --quantize_table head-bf16.table --chip cv181x --fuse_preprocess --customization_format YUV420_PLANAR --model tennis512-mixed.cvimodel
sha256sum tennis512-mixed.cvimodel
