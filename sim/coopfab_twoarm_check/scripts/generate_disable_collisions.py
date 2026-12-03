#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Record same-arm disable_collisions pairs for so101_dual.srdf.

Adjacent pairs are the revolute parent/child links. They are always
written. Always-colliding (non-adjacent) pairs are optional and come from
a contact tally produced in the Jazzy image:

1. Launch the headless stack with the current SRDF.
2. Sample joint positions inside the URDF limits (a few hundred draws).
3. Call /check_state_validity for each sample.
4. Count contacts whose two links share a prefix (left_ or right_).
5. A pair seen in at least 95% of samples is always-colliding.

Pass that tally as ``--always path.json`` mapping ``"link_a|link_b"`` to a
fraction. Pairs with one left_ link and one right_ link are ignored, so
arm-versus-arm collisions stay enabled.

The script rewrites only the disable_collisions block. Run it from the
package root and review the diff before keeping the SRDF.

Example:
  python3 scripts/generate_disable_collisions.py --always /tmp/acm.json
"""

import argparse
import json
from pathlib import Path
from xml.sax.saxutils import escape

PREFIXES = ("left", "right")
# Parent link, child link, without the side prefix. Revolute joints only.
ADJACENT = (
    ("base_link", "shoulder_link"),
    ("shoulder_link", "upper_arm_link"),
    ("upper_arm_link", "lower_arm_link"),
    ("lower_arm_link", "wrist_link"),
    ("wrist_link", "gripper_link"),
    ("gripper_link", "jaw_link"),
)


def _side(link):
    for prefix in PREFIXES:
        token = prefix + "_"
        if link.startswith(token):
            return prefix
    return ""


def _pairs(always):
    rows = []
    for prefix in PREFIXES:
        for parent, child in ADJACENT:
            rows.append((f"{prefix}_{parent}", f"{prefix}_{child}", "Adjacent"))
    for key, fraction in sorted(always.items()):
        if fraction < 0.95:
            continue
        link_a, link_b = key.split("|", 1)
        side_a, side_b = _side(link_a), _side(link_b)
        if not side_a or side_a != side_b:
            continue
        pair = tuple(sorted((link_a, link_b)))
        if any(tuple(sorted((a, b))) == pair for a, b, _reason in rows):
            continue
        rows.append((link_a, link_b, "Default"))
    return rows


def _block(rows):
    lines = []
    for link_a, link_b, reason in rows:
        lines.append(
            f'  <disable_collisions link1="{escape(link_a)}" link2="{escape(link_b)}" reason="{escape(reason)}"/>'
        )
    return "\n".join(lines)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--srdf", type=Path, default=Path("config/so101_dual.srdf"))
    parser.add_argument("--always", type=Path, default=None, help="JSON object of link_a|link_b -> fraction")
    args = parser.parse_args()
    always = {}
    if args.always is not None:
        always = json.loads(args.always.read_text(encoding="utf-8"))
    text = args.srdf.read_text(encoding="utf-8")
    start = text.find("  <disable_collisions ")
    end = text.rfind("</robot>")
    if start < 0 or end < 0:
        raise SystemExit(f"no disable_collisions block in {args.srdf}")
    updated = text[:start] + _block(_pairs(always)) + "\n" + text[end:]
    args.srdf.write_text(updated, encoding="utf-8")
    print(f"wrote {len(_pairs(always))} disable_collisions entries to {args.srdf}")


if __name__ == "__main__":
    main()
