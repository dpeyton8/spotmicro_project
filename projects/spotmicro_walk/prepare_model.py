#!/usr/bin/env python3
"""Build a project-local full-robot MJCF from the repository model.

The source MJCF is retained for traceability.  This builder replaces decorative
box collisions with capsules matching the verified one-leg test rigs, corrects
the 130 mm lower-link endpoint, and applies conservative servo/contact dynamics.
Values that still require physical measurements are documented in README.md.
"""

from __future__ import annotations

import argparse
import xml.etree.ElementTree as ET
from pathlib import Path


LEG_PREFIXES = ("front_left", "front_right", "rear_left", "rear_right")
# User measurements: approximately 6 lb complete and 1 lb per assembled leg.
# Four modeled legs are 4 * (0.12 + 0.18 + 0.16) = 1.84 kg, leaving 0.88 kg
# for the centered trunk, electronics, and battery.
TRUNK_MASS_KG = 0.88


def add_capsule(body: ET.Element, name: str, endpoint: str, radius: float) -> None:
    ET.SubElement(
        body,
        "geom",
        {
            "name": name,
            "type": "capsule",
            "fromto": f"0 0 0 {endpoint}",
            "size": str(radius),
            "mass": "0",
            "rgba": "0.1 0.1 0.1 0.22",
            "contype": "2",
            "conaffinity": "1",
            "friction": "0.45 0.005 0.0001",
            "condim": "4",
        },
    )


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("source", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()

    tree = ET.parse(args.source)
    root = tree.getroot()
    root.set("model", "spot_micro_walk_calibrated")

    option = root.find("option")
    if option is not None:
        option.set("timestep", "0.001")
        option.set("integrator", "implicitfast")
        option.set("cone", "elliptic")
        option.set("iterations", "80")

    default = ET.Element("default")
    ET.SubElement(default, "joint", {"damping": "0.10", "frictionloss": "0.03", "armature": "0.002"})
    ET.SubElement(
        default,
        "geom",
        {"solref": "0.015 1", "solimp": "0.90 0.95 0.001", "margin": "0.001"},
    )
    root.insert(2, default)

    floor = root.find("./worldbody/geom[@name='floor']")
    if floor is not None:
        floor.set("friction", "0.8 0.01 0.0001")
        floor.set("condim", "4")
        floor.set("contype", "1")
        floor.set("conaffinity", "2")

    base = root.find("./worldbody/body[@name='base_link']")
    if base is None:
        raise RuntimeError("base_link not found")
    base_inertial = base.find("inertial")
    if base_inertial is None:
        raise RuntimeError("base_link inertial not found")
    base_inertial.set("mass", str(TRUNK_MASS_KG))
    # Centered battery/electronics; conservative rectangular-trunk inertia.
    base_inertial.set("pos", "0 0 0")
    base_inertial.set("diaginertia", "0.0025 0.0075 0.0085")
    for geom in base.findall("geom"):
        geom.set("mass", "0")
        geom.set("contype", "2")
        geom.set("conaffinity", "1")
        geom.set("friction", "0.45 0.005 0.0001")

    for prefix in LEG_PREFIXES:
        shoulder = root.find(f".//body[@name='{prefix}_shoulder_link']")
        upper = root.find(f".//body[@name='{prefix}_leg_link']")
        lower = root.find(f".//body[@name='{prefix}_foot_link']")
        if shoulder is None or upper is None or lower is None:
            raise RuntimeError(f"missing bodies for {prefix}")

        # Preserve visual boxes, but do not let approximated corners catch the floor.
        for body in (shoulder, upper, lower):
            for geom in body.findall("geom"):
                geom.set("contype", "0")
                geom.set("conaffinity", "0")
                geom.set("mass", "0")

        shoulder_inertial = shoulder.find("inertial")
        upper_inertial = upper.find("inertial")
        lower_inertial = lower.find("inertial")
        shoulder_inertial.set("mass", "0.12")
        shoulder_inertial.set("diaginertia", "0.00012 0.00012 0.00008")
        upper_inertial.set("pos", "0 0 -0.05375")
        upper_inertial.set("mass", "0.18")
        upper_inertial.set("diaginertia", "0.00018 0.00018 0.00004")
        lower_inertial.set("pos", "0 0 -0.065")
        lower_inertial.set("mass", "0.16")
        lower_inertial.set("diaginertia", "0.00023 0.00023 0.00003")

        shoulder_y = "0.055" if "left" in prefix else "-0.055"
        add_capsule(shoulder, f"{prefix}_shoulder_collision", f"0 {shoulder_y} 0", 0.016)
        add_capsule(upper, f"{prefix}_upper_collision", "0 0 -0.1075", 0.014)
        # Stop short of the spherical toe so the collision shapes do not overlap.
        add_capsule(lower, f"{prefix}_lower_collision", "0 0 -0.118", 0.011)

        toe = lower.find(f"geom[@name='{prefix}_toe']")
        toe.set("type", "sphere")
        toe.set("pos", "0 0 -0.130")
        toe.set("size", "0.015")
        toe.set("mass", "0.035")
        toe.set("contype", "2")
        toe.set("conaffinity", "1")
        toe.set("friction", "0.8 0.01 0.0001")
        toe.set("condim", "4")
        toe.set("priority", "1")

        for body in (shoulder, upper, lower):
            joint = body.find("joint")
            joint.set("actuatorfrcrange", "-4 4")
            joint.set("damping", "0.10")
            joint.set("frictionloss", "0.03")
            joint.set("armature", "0.002")

    actuator_root = root.find("actuator")
    for actuator in actuator_root.findall("position"):
        is_shoulder = "shoulder" in actuator.get("name", "")
        actuator.set("kp", "35" if is_shoulder else "55")
        actuator.set("kv", "2.5" if is_shoulder else "4.0")
        actuator.set("forcerange", "-3 3" if is_shoulder else "-4 4")

    args.output.parent.mkdir(parents=True, exist_ok=True)
    ET.indent(tree, space="  ")
    tree.write(args.output, encoding="unicode")
    print(args.output)


if __name__ == "__main__":
    main()
