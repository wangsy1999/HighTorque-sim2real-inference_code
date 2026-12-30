#!/usr/bin/env python3
# Copyright (c) 2026 Siyuan Wang
# SPDX-License-Identifier: LicenseRef-MITNC-1.1
# Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

"""Convert an Isaac Lab / RSL-RL ONNX (or raw model_*.pt) MLP policy to RK3588 RKNN.

Automatically downgrades high ONNX opset versions (e.g. opset 18 from PyTorch 2.x)
to opset 12 (IR v7) for broad rknn-toolkit2 compatibility, exports FP16/FP32 RKNN
(do_quantization=False), and optionally verifies numerical parity against ONNXRuntime.

Usage:
    uv run --offline --python 3.10 --with rknn-toolkit2 --with "setuptools<81" \\
        python src/hightorque_rl_inference/scripts/export_rknn.py \\
        --input /home/wsy/rl/lab3/logs/rsl_rl/mini_pi_locomotion/2026-12-26_09-15-36/exported/policy.onnx \\
        --output src/hightorque_rl_inference/policy/mini_pi_locomotion_20261226_rk3588.rknn
"""
from __future__ import annotations

import argparse
from pathlib import Path
import sys
import tempfile

import numpy as np


def downgrade_onnx_to_opset12(src_path: Path, dst_path: Path) -> tuple[str, list[int]]:
    """Convert opset > 12 pure MLP ONNX to opset 12 / IR v7 for RKNN-Toolkit2."""
    import onnx
    from onnx import version_converter

    model = onnx.load(str(src_path))
    inp = model.graph.input[0]
    input_name = inp.name
    input_shape = [d.dim_value if d.dim_value > 0 else 1 for d in inp.type.tensor_type.shape.dim]

    current_opset = model.opset_import[0].version if model.opset_import else 12
    if current_opset > 12:
        try:
            model = version_converter.convert_version(model, 12)
        except Exception:
            # Pure Gemm+Elu MLP graphs are opset-12 compatible by setting opset/ir directly.
            model.opset_import[0].version = 12
    model.ir_version = min(model.ir_version, 7)
    onnx.checker.check_model(model)
    dst_path.parent.mkdir(parents=True, exist_ok=True)
    onnx.save(model, str(dst_path))
    return input_name, input_shape


def export_rsl_rl_ckpt_to_onnx(ckpt_path: Path, dst_onnx: Path) -> tuple[str, list[int]]:
    """Export a raw RSL-RL PPO checkpoint (model_*.pt) directly to opset-12 ONNX."""
    import re
    import torch
    import torch.nn as nn

    checkpoint = torch.load(str(ckpt_path), map_location="cpu", weights_only=False)
    state_dict = checkpoint.get("actor_state_dict") or checkpoint.get("model_state_dict")
    if state_dict is None:
        raise ValueError(f"Unsupported checkpoint keys in {ckpt_path}: {list(checkpoint.keys())}")

    layer_indices = sorted(
        {
            int(match.group(1))
            for key in state_dict
            if (match := re.match(r"^(?:actor\.)?mlp\.(\d+)\.weight$", key))
        }
    )
    prefix = "actor." if any(k.startswith("actor.mlp.") for k in state_dict) else ""
    key_fmt = f"{prefix}mlp.{{idx}}.{{param}}"
    if not layer_indices:
        layer_indices = sorted(
            {int(match.group(1)) for key in state_dict if (match := re.match(r"^actor\.(\d+)\.weight$", key))}
        )
        key_fmt = "actor.{idx}.{param}"
    if not layer_indices:
        raise ValueError(f"Cannot find actor MLP weights in {ckpt_path}")

    layers: list[nn.Module] = []
    obs_dim = int(state_dict[key_fmt.format(idx=layer_indices[0], param="weight")].shape[1])
    for pos, idx in enumerate(layer_indices):
        w = state_dict[key_fmt.format(idx=idx, param="weight")].float()
        b = state_dict[key_fmt.format(idx=idx, param="bias")].float()
        linear = nn.Linear(w.shape[1], w.shape[0])
        with torch.no_grad():
            linear.weight.copy_(w)
            linear.bias.copy_(b)
        layers.append(linear)
        if pos < len(layer_indices) - 1:
            layers.append(nn.ELU())

    net = nn.Sequential(*layers).eval()
    dummy = torch.zeros(1, obs_dim, dtype=torch.float32)
    dst_onnx.parent.mkdir(parents=True, exist_ok=True)
    torch.onnx.export(
        net,
        dummy,
        str(dst_onnx),
        input_names=["obs"],
        output_names=["actions"],
        opset_version=12,
        do_constant_folding=True,
    )
    return "obs", [1, obs_dim]


def main() -> int:
    parser = argparse.ArgumentParser(description="Convert Mini Pi ONNX / RSL-RL checkpoint to RK3588 RKNN.")
    parser.add_argument("--input", type=Path, required=True, help="Path to exported/policy.onnx or model_*.pt")
    parser.add_argument("--output", type=Path, required=True, help="Output .rknn path")
    parser.add_argument("--save-onnx", type=Path, default=None, help="Optional path to save opset-12 .onnx")
    parser.add_argument("--target", default="rk3588", help="RKNN target platform (default: rk3588)")
    parser.add_argument("--skip-sim-check", action="store_true", help="Skip RKNN simulator numerical parity check")
    args = parser.parse_args()

    src = args.input.resolve()
    if not src.is_file():
        print(f"ERROR: Input file not found: {src}", file=sys.stderr)
        return 1

    with tempfile.TemporaryDirectory() as tmpdir:
        onnx_path = args.save_onnx.resolve() if args.save_onnx else (Path(tmpdir) / "policy_opset12.onnx")
        if src.suffix.lower() == ".onnx":
            input_name, input_shape = downgrade_onnx_to_opset12(src, onnx_path)
        else:
            input_name, input_shape = export_rsl_rl_ckpt_to_onnx(src, onnx_path)
        print(f"Prepared opset-12 ONNX: {onnx_path} (input={input_name}, shape={input_shape})")

        from rknn.api import RKNN

        rknn = RKNN(verbose=False)
        try:
            ret = rknn.config(target_platform=args.target)
            if ret != 0:
                raise RuntimeError(f"rknn.config failed: {ret}")

            ret = rknn.load_onnx(
                model=str(onnx_path),
                inputs=[input_name],
                input_size_list=[input_shape],
            )
            if ret != 0:
                raise RuntimeError(f"rknn.load_onnx failed: {ret}")

            ret = rknn.build(do_quantization=False)
            if ret != 0:
                raise RuntimeError(f"rknn.build failed: {ret}")

            args.output.parent.mkdir(parents=True, exist_ok=True)
            ret = rknn.export_rknn(str(args.output))
            if ret != 0:
                raise RuntimeError(f"rknn.export_rknn failed: {ret}")
            print(f"Exported RKNN model: {args.output} ({args.output.stat().st_size} bytes)")

            if not args.skip_sim_check:
                ret = rknn.init_runtime()
                if ret == 0:
                    rng = np.random.default_rng(42)
                    sample = rng.normal(0.0, 0.5, size=input_shape).astype(np.float32)
                    rknn_out = np.asarray(rknn.inference(inputs=[sample])[0], dtype=np.float32).reshape(-1)
                    try:
                        import onnxruntime as ort

                        sess = ort.InferenceSession(str(onnx_path), providers=["CPUExecutionProvider"])
                        ort_out = np.asarray(
                            sess.run(None, {sess.get_inputs()[0].name: sample})[0], dtype=np.float32
                        ).reshape(-1)
                        max_diff = float(np.max(np.abs(rknn_out - ort_out)))
                        print(f"Parity check (RKNN sim vs ONNXRuntime): max_abs_diff = {max_diff:.6f}")
                    except ImportError:
                        print(f"RKNN sim output sample[:4] = {rknn_out[:4]} (onnxruntime not installed for diff)")
        finally:
            rknn.release()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
