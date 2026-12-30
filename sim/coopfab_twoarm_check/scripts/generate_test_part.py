#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Write the committed test STLs. Both are generated here; neither is scanned."""

import os

from coopfab_twoarm_check.loop import (
    REACHABLE_SIZE_MM,
    UNREACHABLE_SIZE_MM,
    write_box_stl,
)

HERE = os.path.dirname(os.path.abspath(__file__))
PARTS = os.path.join(HERE, "..", "parts")


def main():
    os.makedirs(PARTS, exist_ok=True)
    write_box_stl(
        os.path.join(PARTS, "test_plate.stl"),
        REACHABLE_SIZE_MM,
        "coopfab_test_plate",
    )
    write_box_stl(
        os.path.join(PARTS, "unreachable_plate.stl"),
        UNREACHABLE_SIZE_MM,
        "coopfab_unreachable_plate",
    )


if __name__ == "__main__":
    main()
