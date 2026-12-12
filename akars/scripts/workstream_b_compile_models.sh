#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
repo=$PWD
: "${1:?usage: workstream_b_compile_models.sh PREPARED_DATASET}"
dataset=$(realpath "$1")
output="$repo/target/workstream-b/model"
count=$(find "$dataset/calib" -maxdepth 1 -type f \( -iname '*.jpg' -o -iname '*.jpeg' \) | wc -l)
(( count >= 100 )) || { echo "Expected at least 100 real calibration JPEGs, found $count" >&2; exit 1; }
source "${VIRTUAL_ENV:-$HOME/.cache/akars-tpu-venv}/bin/activate"
source scripts/round2-mlir-env.sh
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

for geometry in '384 224' '320 192'; do
  read -r width height <<< "$geometry"
  tag="arena$width-p345-2cls"
  mkdir -p "$output/$tag-build"
  cd "$output/$tag-build"
  run_tool model_transform.py --model_name "$tag" --model_def "$output/$tag.onnx" --input_shapes "[[1,3,$height,$width]]" --mean 0,0,0 --scale 0.0039215686,0.0039215686,0.0039215686 --keep_aspect_ratio --pixel_format rgb --mlir "$tag.mlir"
  run_tool run_calibration.py "$tag.mlir" --dataset "$dataset/calib" --input_num "$((count < 120 ? count : 120))" -o calibration.table
  deploy=(model_deploy.py --mlir "$tag.mlir" --quantize INT8 --calibration_table calibration.table --chip cv181x --fuse_preprocess --customization_format YUV420_PLANAR --quant_output)
  run_tool "${deploy[@]}" --model candidate.cvimodel
  smoke=(python "$repo/scripts/workstream_b_smoke.py" "$dataset" candidate.cvimodel "$output/$tag-full.onnx")
  status=0; "${smoke[@]}" int8.json || status=$?
  if ((status==2)); then
    python "$repo/scripts/workstream_b_qtable.py" "$tag.mlir" "$output/$tag.onnx" > outputs.qtable
    run_tool "${deploy[@]}" --quantize_table outputs.qtable --model mixed.cvimodel
    python "$repo/scripts/workstream_b_smoke.py" "$dataset" mixed.cvimodel "$output/$tag-full.onnx" mixed.json --final
    cp mixed.cvimodel "$output/$tag.cvimodel"
  elif ((status==0)); then cp candidate.cvimodel "$output/$tag.cvimodel"
  else exit "$status"; fi
  model_tool --info "$output/$tag.cvimodel" > model-info.txt
  sha256sum "$output/$tag.cvimodel"
done
