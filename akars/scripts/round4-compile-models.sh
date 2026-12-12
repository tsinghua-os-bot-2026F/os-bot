#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
source "${VIRTUAL_ENV:-$HOME/.cache/akars-tpu-venv}/bin/activate"
source scripts/round2-mlir-env.sh
repo=$PWD
model="$repo/target/round2/model/tennis-raw.onnx"
[[ -f "$model" ]] || { echo "missing $model" >&2; exit 1; }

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

compile_one() {
  local tag=$1
  local w=$2
  local h=$3
  local out_dir="$repo/target/round4/model/cv181x-${w}x${h}"
  mkdir -p "$out_dir"
  cd "$out_dir"
  echo "=== Compiling ${tag} (${w}x${h}) ==="

  if [[ "${REUSE_CAL:-0}" != "1" || ! -f "${tag}-calibration.table" ]]; then
    run_tool model_transform.py \
      --model_name "${tag}" \
      --model_def "$model" \
      --input_shapes "[[1,3,${h},${w}]]" \
      --mean 0,0,0 \
      --scale 0.0039215686,0.0039215686,0.0039215686 \
      --keep_aspect_ratio \
      --pixel_format rgb \
      --mlir "${tag}.mlir"

    run_tool run_calibration.py "${tag}.mlir" \
      --dataset "$repo/target/race-samples" \
      --input_num 6 \
      -o "${tag}-calibration.table"
  fi

  run_tool model_deploy.py \
    --mlir "${tag}.mlir" \
    --quantize INT8 \
    --calibration_table "${tag}-calibration.table" \
    --chip cv181x \
    --fuse_preprocess \
    --customization_format YUV420_PLANAR \
    --quant_output \
    --model "${tag}.cvimodel"

  model_tool --info "${tag}.cvimodel" > "${tag}-info.txt"
  sha256sum "${tag}.cvimodel"
}

compile_one "tennis384-raw" 384 224
compile_one "tennis320-raw" 320 192
