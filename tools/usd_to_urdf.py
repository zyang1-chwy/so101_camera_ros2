#!/usr/bin/env python3
"""Convert an articulated USD robot into a visual URDF for RViz.

Run this with Isaac Sim's ``python.sh`` because it supplies the ``pxr`` USD
Python modules.  The generated URDF contains one visual STL per rigid body and
the revolute, prismatic, and fixed joints found in the USD articulation.

Example (Isaac Sim 5):
  $ISAACSIM_PATH/python.sh tools/usd_to_urdf.py \
    --usd "$ISAACSIM_ASSETS_PATH/Isaac/5.0/Isaac/Robots/RobotStudio/so101_new_calib/so101_new_calib.usd" \
    --output-dir /tmp/so101-usd-urdf

Then pass ``model:=/tmp/so101-usd-urdf/so101.urdf`` to
``so101_description/display.launch.py``.  USD uses its stage's meters-per-unit
setting; this script converts coordinates to metres before writing URDF/STL.
"""

import argparse
import math
import re
import sys
from collections import defaultdict
from pathlib import Path
from typing import Iterable
from xml.etree import ElementTree as ET

try:
    from pxr import Gf, Usd, UsdGeom, UsdPhysics
except ImportError as error:  # Make invoking it with normal Python actionable.
    raise SystemExit(
        "The USD Python modules are unavailable. Run this with Isaac Sim's python.sh."
    ) from error


def _safe_name(value: str) -> str:
    name = re.sub(r"[^A-Za-z0-9_]", "_", value.strip("/").replace("/", "_"))
    return name or "unnamed"


def _vec3(value: object) -> tuple[float, float, float]:
    return (float(value[0]), float(value[1]), float(value[2]))  # type: ignore[index]


def _rpy(quaternion: object) -> tuple[float, float, float]:
    """Return a URDF roll/pitch/yaw triple from a USD Gf quaternion."""
    x, y, z = _vec3(quaternion.GetImaginary())  # type: ignore[union-attr]
    w = float(quaternion.GetReal())  # type: ignore[union-attr]
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)
    sinp = 2.0 * (w * y - z * x)
    pitch = math.copysign(math.pi / 2.0, sinp) if abs(sinp) >= 1.0 else math.asin(sinp)
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return roll, pitch, yaw


def _format(values: Iterable[float]) -> str:
    return " ".join(f"{value:.10g}" for value in values)


def _triangles(points: list[object], counts: list[int], indices: list[int]):
    """Yield triangulated polygon faces from a USD mesh."""
    cursor = 0
    for count in counts:
        face = indices[cursor : cursor + count]
        cursor += count
        for index in range(1, len(face) - 1):
            yield points[face[0]], points[face[index]], points[face[index + 1]]


def _write_ascii_stl(
    output: Path,
    triangles: list[tuple[tuple[float, float, float], ...]],
) -> None:
    with output.open("w", encoding="utf-8") as stream:
        stream.write(f"solid {_safe_name(output.stem)}\n")
        for point0, point1, point2 in triangles:
            edge0 = Gf.Vec3d(*point1) - Gf.Vec3d(*point0)
            edge1 = Gf.Vec3d(*point2) - Gf.Vec3d(*point0)
            normal = edge0.Cross(edge1)
            if normal.GetLength() > 0.0:
                normal.Normalize()
            else:
                normal = Gf.Vec3d(0.0, 0.0, 0.0)
            stream.write(f"  facet normal {_format(normal)}\n")
            stream.write("    outer loop\n")
            for point in (point0, point1, point2):
                stream.write(f"      vertex {_format(point)}\n")
            stream.write("    endloop\n  endfacet\n")
        stream.write(f"endsolid {_safe_name(output.stem)}\n")


def _nearest_link(prim: Usd.Prim, links: dict[str, str]) -> str | None:
    current = prim
    while current and current.IsValid():
        name = links.get(str(current.GetPath()))
        if name:
            return name
        current = current.GetParent()
    return None


def _joint_links(joint: Usd.Prim, stage: Usd.Stage, links: dict[str, str]) -> tuple[str | None, str | None]:
    def resolve_targets(relation: Usd.Relationship) -> str | None:
        targets = relation.GetTargets()
        if not targets:
            return None
        return _nearest_link(stage.GetPrimAtPath(targets[0]), links)

    physics_joint = UsdPhysics.Joint(joint)
    return resolve_targets(physics_joint.GetBody0Rel()), resolve_targets(physics_joint.GetBody1Rel())


def _joint_type(prim: Usd.Prim) -> str | None:
    if prim.IsA(UsdPhysics.RevoluteJoint):
        return "revolute"
    if prim.IsA(UsdPhysics.PrismaticJoint):
        return "prismatic"
    if prim.IsA(UsdPhysics.FixedJoint):
        return "fixed"
    return None


def _joint_axis(value: str) -> tuple[float, float, float]:
    return {"X": (1.0, 0.0, 0.0), "Y": (0.0, 1.0, 0.0), "Z": (0.0, 0.0, 1.0)}.get(
        value.upper(), (1.0, 0.0, 0.0)
    )


def _convert(usd_path: Path, output_dir: Path, root_path: str | None) -> Path:
    stage = Usd.Stage.Open(str(usd_path))
    if stage is None:
        raise RuntimeError(f"Unable to open USD stage: {usd_path}")

    root = stage.GetPrimAtPath(root_path) if root_path else stage.GetPseudoRoot()
    if not root or not root.IsValid():
        raise RuntimeError(f"USD root prim does not exist: {root_path}")

    output_dir.mkdir(parents=True, exist_ok=True)
    meshes_dir = output_dir / "meshes"
    meshes_dir.mkdir(exist_ok=True)
    meters_per_unit = UsdGeom.GetStageMetersPerUnit(stage)
    xform_cache = UsdGeom.XformCache()

    link_names: dict[str, str] = {}
    rigid_bodies: list[Usd.Prim] = []
    for prim in Usd.PrimRange(root):
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            path = str(prim.GetPath())
            link_names[path] = _safe_name(path)
            rigid_bodies.append(prim)
    if not rigid_bodies:
        raise RuntimeError(
            "No UsdPhysics.RigidBodyAPI prims were found. Select the articulated "
            "robot root with --root, or verify the USD contains a physics articulation."
        )

    link_triangles: dict[str, list[tuple[tuple[float, float, float], ...]]] = defaultdict(list)
    link_world_transforms = {
        link_names[str(prim.GetPath())]: xform_cache.GetLocalToWorldTransform(prim)
        for prim in rigid_bodies
    }
    for prim in Usd.PrimRange(root):
        if not prim.IsA(UsdGeom.Mesh):
            continue
        owner = _nearest_link(prim, link_names)
        if owner is None:
            continue
        mesh = UsdGeom.Mesh(prim)
        points = mesh.GetPointsAttr().Get() or []
        counts = mesh.GetFaceVertexCountsAttr().Get() or []
        indices = mesh.GetFaceVertexIndicesAttr().Get() or []
        if not points or not counts or not indices:
            continue
        mesh_to_link = xform_cache.GetLocalToWorldTransform(prim) * link_world_transforms[owner].GetInverse()
        local_points = [
            tuple(float(axis) * meters_per_unit for axis in mesh_to_link.Transform(Gf.Vec3d(point)))
            for point in points
        ]
        link_triangles[owner].extend(list(_triangles(local_points, counts, indices)))

    robot = ET.Element("robot", {"name": _safe_name(usd_path.stem)})
    mesh_files: dict[str, Path] = {}
    for link in sorted(link_names.values()):
        link_element = ET.SubElement(robot, "link", {"name": link})
        triangles = link_triangles[link]
        if not triangles:
            continue
        mesh_path = meshes_dir / f"{link}.stl"
        _write_ascii_stl(mesh_path, triangles)
        mesh_files[link] = mesh_path
        visual = ET.SubElement(link_element, "visual")
        geometry = ET.SubElement(visual, "geometry")
        ET.SubElement(geometry, "mesh", {"filename": mesh_path.resolve().as_uri()})

    # A fixed world link handles articulations whose body0 is the USD world.
    world_needed = False
    joints: list[tuple[Usd.Prim, str, str | None, str]] = []
    for prim in Usd.PrimRange(root):
        joint_type = _joint_type(prim)
        if joint_type is None:
            continue
        parent, child = _joint_links(prim, stage, link_names)
        if child is None:
            continue
        if parent is None:
            parent = "world"
            world_needed = True
        joints.append((prim, joint_type, parent, child))
    if world_needed:
        ET.SubElement(robot, "link", {"name": "world"})

    for prim, joint_type, parent, child in joints:
        joint = UsdPhysics.Joint(prim)
        name = _safe_name(str(prim.GetPath()))
        joint_element = ET.SubElement(robot, "joint", {"name": name, "type": joint_type})
        ET.SubElement(joint_element, "parent", {"link": parent})
        ET.SubElement(joint_element, "child", {"link": child})

        local_position = joint.GetLocalPos0Attr().Get() or Gf.Vec3f(0.0)
        local_rotation = joint.GetLocalRot0Attr().Get() or Gf.Quatf(1.0)
        ET.SubElement(
            joint_element,
            "origin",
            {
                "xyz": _format(value * meters_per_unit for value in _vec3(local_position)),
                "rpy": _format(_rpy(local_rotation)),
            },
        )
        if joint_type == "fixed":
            continue

        axis_value = joint.GetAxisAttr().Get() or "X"
        ET.SubElement(joint_element, "axis", {"xyz": _format(_joint_axis(str(axis_value)))})
        lower = prim.GetAttribute("physics:lowerLimit").Get()
        upper = prim.GetAttribute("physics:upperLimit").Get()
        if lower is None or not math.isfinite(float(lower)):
            lower = -180.0 if joint_type == "revolute" else -1.0
        if upper is None or not math.isfinite(float(upper)):
            upper = 180.0 if joint_type == "revolute" else 1.0
        if joint_type == "revolute":
            lower, upper = math.radians(float(lower)), math.radians(float(upper))
        ET.SubElement(
            joint_element,
            "limit",
            {
                "lower": f"{float(lower):.10g}",
                "upper": f"{float(upper):.10g}",
                "effort": "10",
                "velocity": "10",
            },
        )

    if hasattr(ET, "indent"):
        ET.indent(robot, space="  ")
    urdf_path = output_dir / "so101.urdf"
    ET.ElementTree(robot).write(urdf_path, encoding="utf-8", xml_declaration=True)
    print(f"Wrote {urdf_path} with {len(link_names)} links and {len(joints)} joints.")
    print(f"Wrote {len(mesh_files)} STL mesh files to {meshes_dir}.")
    return urdf_path


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--usd", type=Path, required=True, help="Input USD/USDZ file")
    parser.add_argument("--output-dir", type=Path, required=True, help="Directory for URDF and STL meshes")
    parser.add_argument(
        "--root",
        help="Articulation root prim, for example /World/so101. Defaults to the stage root.",
    )
    arguments = parser.parse_args()
    if not arguments.usd.is_file():
        parser.error(f"USD file does not exist: {arguments.usd}")
    _convert(arguments.usd.resolve(), arguments.output_dir.expanduser(), arguments.root)


if __name__ == "__main__":
    main()
