#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
source "${VIRTUAL_ENV:-$HOME/.cache/akars-tpu-venv}/bin/activate"
source scripts/round2-mlir-env.sh
repo=$PWD
model="$repo/target/round2/model/tennis-raw.onnx"
output="$repo/target/round3/model/cv181x-512x288"
[[ -f "$model" ]] || { echo "missing $model" >&2; exit 1; }
mkdir -p "$output"
cd "$output"

run_tool() {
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
  run_tool model_transform.py \
    --model_name tennis512_raw \
    --model_def "$model" \
    --input_shapes '[[1,3,288,512]]' \
    --mean 0,0,0 \
    --scale 0.0039215686,0.0039215686,0.0039215686 \
    --keep_aspect_ratio \
    --pixel_format rgb \
    --mlir tennis512_raw.mlir

  run_tool run_calibration.py tennis512_raw.mlir \
    --dataset "$repo/target/race-samples" \
    --input_num 6 \
    -o raw-calibration.table
fi

# 1) Pure INT8 raw-head model with native INT8 outputs (--quant_output):
#    Smallest ION/SharedMem (1.33 MB shared + 0.59 MB private, 4.15 MB ION total),
#    zero BF16/FP32 dequant ops on TPU, decoded natively by Rust parse_yolov8_raw_heads_into.
run_tool model_deploy.py \
  --mlir tennis512_raw.mlir \
  --quantize INT8 \
  --calibration_table raw-calibration.table \
  --chip cv181x \
  --fuse_preprocess \
  --customization_format YUV420_PLANAR \
  --quant_output \
  --model tennis512-raw.cvimodel

# 2) Optional FP32-output INT8 variant for debugging/comparison
run_tool model_deploy.py \
  --mlir tennis512_raw.mlir \
  --quantize INT8 \
  --calibration_table raw-calibration.table \
  --chip cv181x \
  --fuse_preprocess \
  --customization_format YUV420_PLANAR \
  --model tennis512-raw-int8-fp32out.cvimodel

model_tool --info tennis512-raw.cvimodel > raw-info.txt
sha256sum tennis512-raw.cvimodel tennis512-raw-int8-fp32out.cvimodel
