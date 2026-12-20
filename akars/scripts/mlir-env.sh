#!/usr/bin/env bash
: "${VIRTUAL_ENV:?activate the tpu-mlir Python 3.10 environment first}"
export TPUC_ROOT="$VIRTUAL_ENV/lib/python3.10/site-packages/tpu_mlir"
compat="$VIRTUAL_ENV/akars-native-libs"
mkdir -p "$compat"
for lib in "$TPUC_ROOT"/lib/third_party/*; do
  case "${lib##*/}" in libc.so*|libm.so*|libpthread.so*|libstdc++*|libgcc_s*|libpython*) continue ;; esac
  ln -snf "$lib" "$compat/"
done
export LD_LIBRARY_PATH="$TPUC_ROOT/lib:$TPUC_ROOT/lib/capi:$compat"
export PYTHONPATH="$TPUC_ROOT/python:$TPUC_ROOT:$TPUC_ROOT/regression"
export PATH="$TPUC_ROOT/bin:$TPUC_ROOT/python/tools:$PATH"
if [[ -r /usr/lib/x86_64-linux-gnu/libc.so.6 ]]; then
  export LD_PRELOAD=/usr/lib/x86_64-linux-gnu/libc.so.6:/usr/lib/x86_64-linux-gnu/libm.so.6
fi
export OMP_NUM_THREADS=2
