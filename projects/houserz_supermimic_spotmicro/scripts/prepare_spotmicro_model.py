#!/usr/bin/env python3
"""Derive Houserz's SpotMicro training MJCF from the validated Cometyang model.

The source model remains untouched.  The training copy keeps its geometry,
2.72 kg mass distribution, inertias and corrected 130 mm lower legs, but removes
the scene floor and embedded position actuators because mjlab supplies both.
"""

from __future__ import annotations

import argparse
import xml.etree.ElementTree as ET
from pathlib import Path


LEGS = {
    "front_left": "FL",
    "front_right": "FR",
    "rear_left": "RL",
    "rear_right": "RR",
}


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("source", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()

    tree = ET.parse(args.source)
    root = tree.getroot()
    root.set("model", "spotmicro_supermimic_training")

    # Houserz's scene/preview code supplies its own floor, lights and materials.
    # The calibrated robot uses explicit RGBA values, so no scene assets are needed.
    asset = root.find("asset")
    if asset is not None:
        root.remove(asset)

    world = root.find("worldbody")
    if world is None:
        raise RuntimeError("source has no worldbody")
    for child in list(world):
        if child.tag in {"light", "geom"}:
            world.remove(child)

    base = world.find("body[@name='base_link']")
    if base is None:
        raise RuntimeError("source has no base_link")
    # A floating entity's placement is supplied by EntityCfg / reference clips.
    base.set("pos", "0 0 0")

    # The component boxes remain visual-only.  Houserz needs one named box for
    # its trunk-ground test and collision configuration.
    for geom in base.findall("geom"):
        geom.set("contype", "0")
        geom.set("conaffinity", "0")
    ET.SubElement(
        base,
        "geom",
        {
            "name": "trunk_collision",
            "type": "box",
            "size": "0.1645 0.055 0.0525",
            "pos": "-0.0095 0 0.0175",
            "mass": "0",
            "rgba": "0.2 0.2 0.2 0.15",
            "contype": "1",
            "conaffinity": "1",
            "friction": "0.45 0.005 0.0001",
        },
    )

    for prefix, site_name in LEGS.items():
        lower = base.find(f".//body[@name='{prefix}_foot_link']")
        if lower is None:
            raise RuntimeError(f"source has no {prefix}_foot_link")
        toe = lower.find(f"geom[@name='{prefix}_toe']")
        if toe is None or toe.get("type") != "sphere":
            raise RuntimeError(f"source has no spherical {prefix}_toe")
        if toe.get("pos") != "0 0 -0.130":
            raise RuntimeError(f"{prefix} toe does not preserve the corrected 130 mm lower leg")
        ET.SubElement(
            lower,
            "site",
            {
                "name": site_name,
                "pos": "0 0 -0.130",
                "size": "0.004",
                "rgba": "0.1 0.7 1 1",
            },
        )

    actuator = root.find("actuator")
    if actuator is not None:
        root.remove(actuator)

    args.output.parent.mkdir(parents=True, exist_ok=True)
    ET.indent(tree, space="  ")
    tree.write(args.output, encoding="unicode")
    print(args.output)


if __name__ == "__main__":
    main()
