"""Make an exported ONNX model parseable by older TensorRT versions, without changing what it computes.

    python src_py/fix_onnx_for_trt.py weights/lightglue_640x480_k512.onnx          # fixes in place
    python src_py/fix_onnx_for_trt.py in.onnx --output out.onnx

Fixes:
  * ScatterND / ScatterElements with reduction="none": that is the default, but the
    PyTorch dynamo exporter writes it out and TensorRT 10.3 (JetPack 6.1) rejects any
    "reduction" attribute on ScatterND ("Attribute reduction is not supported").
    Removing it gives the identical operation.

Needs only the onnx package. export_lightglue_static.py runs this automatically.
"""
import argparse
from pathlib import Path

import onnx


def _walk_graphs(graph):
    yield graph
    for node in graph.node:
        for attr in node.attribute:
            if attr.type == onnx.AttributeProto.GRAPH:
                yield from _walk_graphs(attr.g)
            elif attr.type == onnx.AttributeProto.GRAPHS:
                for g in attr.graphs:
                    yield from _walk_graphs(g)


def fix_model(model: onnx.ModelProto) -> int:
    """Fix model in place, returns the number of changed nodes."""
    changed = 0
    for graph in _walk_graphs(model.graph):
        for node in graph.node:
            if node.op_type not in ("ScatterND", "ScatterElements"):
                continue
            keep = [a for a in node.attribute
                    if not (a.name == "reduction" and onnx.helper.get_attribute_value(a) in (b"none", "none"))]
            if len(keep) != len(node.attribute):
                del node.attribute[:]
                node.attribute.extend(keep)
                changed += 1
    return changed


def fix_file(path: Path, output: Path | None = None) -> int:
    model = onnx.load(str(path))
    changed = fix_model(model)
    onnx.checker.check_model(model)
    onnx.save(model, str(output or path))
    return changed


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("model", type=Path)
    p.add_argument("--output", type=Path, default=None, help="default: overwrite the input")
    args = p.parse_args()
    n = fix_file(args.model, args.output)
    print(f"{args.output or args.model}: removed reduction=\"none\" from {n} scatter node(s)")


if __name__ == "__main__":
    main()
