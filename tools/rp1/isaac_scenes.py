"""Author the shared RP1 obstacle courses as native Isaac USD geometry."""

import math
from pathlib import Path
from xml.etree import ElementTree

from pxr import Gf, UsdGeom, UsdLux, UsdPhysics, UsdShade

COURSES = ("room", "cylinders", "terrain")


def numbers(text):
    return tuple(map(float, text.split()))


def author_course(stage, name):
    path = Path(__file__).with_name("scenes") / f"{name}.xml"
    course = ElementTree.parse(path).getroot()
    meshes = {mesh.attrib["name"]: mesh for mesh in course.findall("./asset/mesh")}
    root = "/RP1Course"
    UsdGeom.Xform.Define(stage, root)
    materials = {}
    for geom in course.findall("./worldbody//geom"):
        attributes = geom.attrib
        prim_path = f'{root}/{attributes["name"]}'
        kind = attributes.get("type", "sphere")
        size = numbers(attributes.get("size", ""))
        if kind == "box":
            shape = UsdGeom.Cube.Define(stage, prim_path)
            shape.CreateSizeAttr(2.0)
        elif kind == "cylinder":
            shape = UsdGeom.Cylinder.Define(stage, prim_path)
            shape.CreateRadiusAttr(size[0])
            shape.CreateHeightAttr(2 * size[1])
        elif kind == "sphere":
            shape = UsdGeom.Sphere.Define(stage, prim_path)
            shape.CreateRadiusAttr(size[0])
        elif kind == "mesh":
            mesh = meshes[attributes["mesh"]]
            vertices = numbers(mesh.attrib["vertex"])
            faces = list(map(int, mesh.attrib["face"].split()))
            shape = UsdGeom.Mesh.Define(stage, prim_path)
            shape.CreatePointsAttr([Gf.Vec3f(*vertices[i:i + 3]) for i in range(0, len(vertices), 3)])
            shape.CreateFaceVertexCountsAttr([3] * (len(faces) // 3))
            shape.CreateFaceVertexIndicesAttr(faces)
            shape.CreateSubdivisionSchemeAttr("none")
        else:
            raise ValueError(f"Unsupported RP1 course geometry: {kind}")

        shape.AddTranslateOp().Set(Gf.Vec3d(*numbers(attributes.get("pos", "0 0 0"))))
        if "quat" in attributes:
            w, x, y, z = numbers(attributes["quat"])
            shape.AddOrientOp().Set(Gf.Quatf(w, Gf.Vec3f(x, y, z)).GetNormalized())
        elif "euler" in attributes:
            yaw, pitch, roll = map(math.degrees, numbers(attributes["euler"]))
            shape.AddRotateXYZOp().Set(Gf.Vec3f(roll, pitch, yaw))
        if kind == "box":
            shape.AddScaleOp().Set(Gf.Vec3f(*size))
        rgba = numbers(attributes.get("rgba", "0.6 0.6 0.6 1"))
        shape.CreateDisplayColorAttr([Gf.Vec3f(*rgba[:3])])
        if attributes.get("contype") == "0" and attributes.get("conaffinity") == "0":
            continue
        prim = shape.GetPrim()
        UsdPhysics.CollisionAPI.Apply(prim)
        if kind == "mesh":
            UsdPhysics.MeshCollisionAPI.Apply(prim).CreateApproximationAttr("none")
        friction = numbers(attributes.get("friction", "0.9"))[0]
        if friction not in materials:
            material = UsdShade.Material.Define(stage, f"{root}/Contact{len(materials)}")
            physics = UsdPhysics.MaterialAPI.Apply(material.GetPrim())
            physics.CreateStaticFrictionAttr(friction)
            physics.CreateDynamicFrictionAttr(friction)
            materials[friction] = material
        UsdShade.MaterialBindingAPI.Apply(prim).Bind(materials[friction], materialPurpose="physics")

    light = UsdLux.DistantLight.Define(stage, f"{root}/Sun")
    light.CreateIntensityAttr(2200)
    light.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(
        Gf.Rotation(Gf.Vec3d(0, 0, -1), Gf.Vec3d(-.2, .3, -1)).GetQuat())
    fill = UsdLux.DomeLight.Define(stage, f"{root}/Fill")
    fill.CreateIntensityAttr(240)
