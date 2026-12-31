#!/usr/bin/env python3
"""Convert a BeyondMimic `.npz` motion archive to the zero-dependency `.bmotion` binary format.

Layout (little-endian):
  magic[8]                = b"BMOTION1"
  uint32 version          = 1
  uint32 num_frames
  uint32 num_joints
  float32 fps
  float32 joint_pos[num_frames * num_joints]
  float32 joint_vel[num_frames * num_joints]
  float32 anchor_quat_wxyz[num_frames * 4]
  float32 anchor_pos_w[num_frames * 3]
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import struct

import numpy as np


def _full_joint_name(name: str) -> str:
    return name if name.endswith("_joint") else f"{name}_joint"


def convert(npz_path: Path, out_path: Path, joint_names: list[str], anchor_body: str = "base_link") -> None:
    d = np.load(npz_path, allow_pickle=True)
    fps = float(d["fps"].item())
    m_joints = d["joint_names"].tolist()
    j_idx = [m_joints.index(_full_joint_name(n)) for n in joint_names]
    m_bodies = d["body_names"].tolist()
    b_idx = m_bodies.index(anchor_body)

    joint_pos = np.asarray(d["joint_pos"][:, j_idx], dtype=np.float32)
    joint_vel = np.asarray(d["joint_vel"][:, j_idx], dtype=np.float32)
    anchor_pos = np.asarray(d["body_pos_w"][:, b_idx], dtype=np.float32)
    anchor_quat = np.asarray(d["body_quat_w"][:, b_idx], dtype=np.float32)
    q_order = str(d["quaternion_order"].item()) if "quaternion_order" in d else "wxyz"
    if q_order == "xyzw":
        anchor_quat = anchor_quat[:, [3, 0, 1, 2]]
    elif q_order != "wxyz":
        raise ValueError(f"Unsupported quaternion_order: {q_order!r}")

    num_frames, num_joints = joint_pos.shape
    out_path.parent.mkdir(parents=True, exist_ok=True)
    with out_path.open("wb") as f:
        f.write(b"BMOTION1")
        f.write(struct.pack("<IIIf", 1, num_frames, num_joints, fps))
        f.write(np.ascontiguousarray(joint_pos, dtype="<f4").tobytes())
        f.write(np.ascontiguousarray(joint_vel, dtype="<f4").tobytes())
        f.write(np.ascontiguousarray(anchor_quat, dtype="<f4").tobytes())
        f.write(np.ascontiguousarray(anchor_pos, dtype="<f4").tobytes())

    print(
        f"Wrote {out_path} ({out_path.stat().st_size} bytes): "
        f"frames={num_frames}, joints={num_joints}, fps={fps:.2f}, anchor={anchor_body}"
    )


def main() -> None:
    parser = argparse.ArgumentParser(description="Convert BeyondMimic .npz motion to .bmotion binary")
    parser.add_argument("--input", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--config", type=Path, default=None, help="JSON config providing joint_names order")
    parser.add_argument("--anchor", default="base_link")
    args = parser.parse_args()

    if args.config is not None:
        cfg = json.loads(args.config.read_text(encoding="utf-8"))
        joint_names = cfg["joint_names"]
    else:
        d = np.load(args.input, allow_pickle=True)
        joint_names = d["joint_names"].tolist()
    convert(args.input, args.output, joint_names, args.anchor)


if __name__ == "__main__":
    main()
