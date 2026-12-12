"""Resolve only the six terminal convolution names from the actual ONNX and MLIR graphs."""

import re
import sys
from pathlib import Path
import onnx


def names(mlir_path, onnx_path):
    graph = onnx.load(onnx_path).graph
    producers = {output: node for node in graph.node for output in node.output}
    mlir = Path(mlir_path).read_text()
    locations = dict(re.findall(r'(#loc\d+) = loc\("([^"\n]+)"\)', mlir))
    conv_values = {}
    for line in mlir.splitlines():
        conv = re.search(r'(%[\w.]+) = "top.Conv".* loc\((#loc\d+)\)', line)
        if conv:
            conv_values[conv[1]] = locations.get(conv[2])
    returned = re.search(r"^\s*return (.*?) :", mlir, re.MULTILINE)
    if not returned:
        raise ValueError("cannot locate MLIR return values")
    values = returned[1].split(", ")
    if len(values) != len(graph.output):
        raise ValueError("MLIR/ONNX output count mismatch")
    result = []
    for output, value in zip(graph.output, values):
        node = producers[output.name]
        while node.op_type == "Identity":
            node = producers[node.input[0]]
        if node.op_type != "Conv" or not conv_values.get(value):
            raise ValueError(
                f"{output.name} must return a terminal Conv in both graphs"
            )
        result.append(conv_values[value])
    if len(set(result)) != 6:
        raise ValueError("expected six distinct final convolutions")
    return result


if __name__ == "__main__":
    for name in names(*sys.argv[1:]):
        print(name, "BF16")
