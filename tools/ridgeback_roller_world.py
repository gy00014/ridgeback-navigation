"""Author the isolated test world and passive roller joints."""

import math
import xml.etree.ElementTree as ET

import numpy as np
from pxr import Gf, PhysxSchema, Usd, UsdGeom, UsdPhysics, UsdShade


ROBOT = "/ridgeback_ur10e_2f140"
CHASSIS = ROBOT + "/chassis_link"
WHEELS = {
    "front_left_wheel": 1,
    "front_right_wheel": -1,
    "rear_left_wheel": -1,
    "rear_right_wheel": 1,
}
# Test model parameters. The source asset contains no passive roller geometry.
ROLLER_COUNT = 12
ROLLER_ANGLE = math.pi / 4
ROLLER_AXIAL_RADIUS = 0.024
ROLLER_RADIAL_RADIUS = 0.019
ROLLER_MASS = 0.07
FRICTION = 0.9
WHEEL_DAMPING = 40.0
WHEEL_MAX_TORQUE = 65.0


def make_roller(stage, path, position, rotation, material):
    body = UsdGeom.Xform.Define(stage, path)
    body.SetResetXformStack(True)
    body.AddTranslateOp().Set(position)
    body.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(rotation.GetQuat())
    UsdPhysics.RigidBodyAPI.Apply(body.GetPrim())
    mass = UsdPhysics.MassAPI.Apply(body.GetPrim())
    mass.CreateMassAttr(ROLLER_MASS)
    a = ROLLER_AXIAL_RADIUS
    b = c = ROLLER_RADIAL_RADIUS
    mass.CreateDiagonalInertiaAttr(
        Gf.Vec3f(b*b + c*c, a*a + c*c, a*a + b*b) * (ROLLER_MASS / 5)
    )

    # A convex ellipsoid, with the roller axle along the body's local X axis.
    points = [Gf.Vec3f(a, 0, 0), Gf.Vec3f(-a, 0, 0)]
    rings, segments = 9, 16
    for ring in range(1, rings + 1):
        theta = math.pi * ring / (rings + 1)
        for segment in range(segments):
            phi = math.tau * segment / segments
            points.append(Gf.Vec3f(a * math.cos(theta),
                                   b * math.sin(theta) * math.cos(phi),
                                   c * math.sin(theta) * math.sin(phi)))
    faces = []
    for segment in range(segments):
        nxt = (segment + 1) % segments
        faces.append((0, 2 + segment, 2 + nxt))
        for ring in range(rings - 1):
            start = 2 + ring * segments
            faces.append((start + segment, start + segments + segment,
                          start + segments + nxt, start + nxt))
        start = 2 + (rings - 1) * segments
        faces.append((1, start + nxt, start + segment))
    mesh = UsdGeom.Mesh.Define(stage, path + "/Collider")
    mesh.CreatePointsAttr(points)
    mesh.CreateFaceVertexCountsAttr([len(face) for face in faces])
    mesh.CreateFaceVertexIndicesAttr([index for face in faces for index in face])
    mesh.CreateSubdivisionSchemeAttr("none")
    mesh.CreateVisibilityAttr("invisible")
    UsdPhysics.CollisionAPI.Apply(mesh.GetPrim())
    contact = PhysxSchema.PhysxCollisionAPI.Apply(mesh.GetPrim())
    contact.CreateContactOffsetAttr(0.002)
    contact.CreateRestOffsetAttr(0)
    UsdPhysics.MeshCollisionAPI.Apply(mesh.GetPrim()).CreateApproximationAttr("convexHull")
    UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(material, materialPurpose="physics")


def setup_wheel(stage, joint, handedness, radius, material, cache, chassis_inverse):
    hub = stage.GetPrimAtPath(joint.GetBody1Rel().GetTargets()[0])
    chassis_frame = cache.GetLocalToWorldTransform(hub) * chassis_inverse
    parent = stage.GetPrimAtPath(joint.GetBody0Rel().GetTargets()[0])
    axis = joint.GetLocalRot0Attr().Get().Transform(Gf.Vec3f(0, 1, 0))
    parent_frame = cache.GetLocalToWorldTransform(parent) * chassis_inverse
    if (joint.GetAxisAttr().Get() != "Y"
            or not np.allclose(parent_frame.TransformDir(Gf.Vec3d(axis)), (0, 1, 0))
            or not np.allclose(np.array(chassis_frame)[:3, :3], np.eye(3))):
        raise ValueError(f"Unexpected wheel frame at {joint.GetPath()}")

    collisions = hub.GetChild("collisions")
    if not collisions:
        raise ValueError(f"Missing source wheel collisions at {hub.GetPath()}")
    cylinders = [UsdGeom.Cylinder(p)
                 for p in Usd.PrimRange(collisions, Usd.TraverseInstanceProxies())
                 if p.IsA(UsdGeom.Cylinder) and p.HasAPI(UsdPhysics.CollisionAPI)]
    if len(cylinders) != 1 or not math.isclose(cylinders[0].GetRadiusAttr().Get(), radius,
                                              rel_tol=1e-6):
        raise ValueError(f"USD and URDF wheel radius mismatch at {hub.GetPath()}")
    collisions.SetActive(False)

    drive = UsdPhysics.DriveAPI.Get(joint.GetPrim(), "angular")
    drive.CreateTypeAttr("force")
    drive.CreateStiffnessAttr(0)
    drive.CreateDampingAttr(WHEEL_DAMPING)
    drive.CreateMaxForceAttr(WHEEL_MAX_TORQUE)
    drive.CreateTargetVelocityAttr(0)

    hub_world = cache.GetLocalToWorldTransform(hub)
    axle = Gf.Vec3d(0, 1, 0)
    for index in range(ROLLER_COUNT):
        theta = math.tau * index / ROLLER_COUNT
        radial = Gf.Vec3d(math.sin(theta), 0, -math.cos(theta))
        tangent = Gf.Cross(radial, axle)
        # A free roller relieves slip perpendicular to its axle. Traction acts along it.
        roller_axis = math.cos(ROLLER_ANGLE) * tangent - handedness * math.sin(ROLLER_ANGLE) * axle
        across = Gf.Cross(radial, roller_axis)
        rotation = Gf.Matrix3d(*roller_axis, *across, *radial).ExtractRotation()
        offset = radial * (radius - ROLLER_RADIAL_RADIUS)
        path = f"{ROBOT}/Rollers/{joint.GetPrim().GetName()}_{index:02d}"
        make_roller(stage, path, hub_world.Transform(offset),
                    rotation * hub_world.ExtractRotation(), material)
        pivot = UsdPhysics.RevoluteJoint.Define(stage, path + "_Pivot")
        pivot.CreateAxisAttr("X")
        pivot.CreateBody0Rel().SetTargets([hub.GetPath()])
        pivot.CreateBody1Rel().SetTargets([path])
        pivot.CreateLocalPos0Attr(Gf.Vec3f(offset))
        pivot.CreateLocalRot0Attr(Gf.Quatf(rotation.GetQuat()))
        pivot.CreateCollisionEnabledAttr(False)

    x, y, _ = chassis_frame.ExtractTranslation()
    coefficient = -handedness * math.tan(ROLLER_ANGLE)
    return np.array((1.0, coefficient, -y + coefficient * x)) / radius


def setup_world(stage, source, urdf, floor=None, spawn=(0, 0, 0)):
    model = Usd.Stage.Open(str(source))
    if (model.GetDefaultPrim().GetPath().pathString != ROBOT
            or UsdGeom.GetStageMetersPerUnit(model) != 1
            or UsdGeom.GetStageUpAxis(model) != "Z"):
        raise ValueError("Unexpected source root, units or up-axis")
    asset = UsdGeom.Xform.Define(stage, ROBOT)
    asset.GetPrim().GetReferences().AddReference(str(source))
    stage.SetDefaultPrim(asset.GetPrim())
    source_prims = list(Usd.PrimRange(asset.GetPrim()))
    for prim in source_prims:
        if prim.IsA(UsdPhysics.Scene) or prim.GetName() == "GroundPlane":
            prim.SetActive(False)
        if prim.GetTypeName() in ("OmniGraph", "OmniGraphNode"):
            raise ValueError(f"Inspect the imported Action Graph before driving: {prim.GetPath()}")

    chassis = stage.GetPrimAtPath(CHASSIS)
    if not chassis.HasAPI(UsdPhysics.ArticulationRootAPI):
        raise ValueError(f"Articulation root missing at {CHASSIS}")
    if chassis.GetAttribute("physxArticulation:enabledSelfCollisions"):
        chassis.GetAttribute("physxArticulation:enabledSelfCollisions").Set(False)

    description = ET.parse(urdf)
    radii = {}
    for name in WHEELS:
        cylinder = description.find(f"./link[@name='{name}_link']/collision/geometry/cylinder")
        if cylinder is None:
            raise ValueError(f"Missing wheel cylinder in {urdf}: {name}")
        radii[name] = float(cylinder.attrib["radius"])

    material = UsdShade.Material.Define(stage, "/TestSurfaceMaterial")
    physics = UsdPhysics.MaterialAPI.Apply(material.GetPrim())
    physics.CreateStaticFrictionAttr(FRICTION)
    physics.CreateDynamicFrictionAttr(FRICTION)
    physics.CreateRestitutionAttr(0)
    if floor is None:
        ground = UsdGeom.Cube.Define(stage, "/Ground")
        ground.AddTranslateOp().Set(Gf.Vec3d(0, 0, -0.1))
        ground.AddScaleOp().Set(Gf.Vec3f(25, 25, 0.1))
        floor = ground.GetPrim()
        UsdPhysics.CollisionAPI.Apply(floor)
    binding, _ = UsdShade.MaterialBindingAPI(floor).ComputeBoundMaterial("physics")
    if not binding:
        UsdShade.MaterialBindingAPI.Apply(floor).Bind(material, materialPurpose="physics")

    joints = {p.GetName(): UsdPhysics.RevoluteJoint(p) for p in Usd.PrimRange(asset.GetPrim())
              if p.IsA(UsdPhysics.RevoluteJoint) and p.GetName() in WHEELS}
    if joints.keys() != WHEELS.keys():
        raise ValueError(f"Required wheel joints missing: {WHEELS.keys() - joints.keys()}")
    cache = UsdGeom.XformCache()
    clearance = min(cache.GetLocalToWorldTransform(stage.GetPrimAtPath(
        joints[name].GetBody1Rel().GetTargets()[0])).ExtractTranslation()[2] - radii[name]
        for name in WHEELS)
    x, y, yaw = spawn
    asset.AddTranslateOp(opSuffix="testGroundClearance").Set(Gf.Vec3d(x, y, 0.003 - clearance))
    asset.AddRotateZOp(opSuffix="testSpawnHeading").Set(math.degrees(yaw))
    cache.Clear()
    chassis_inverse = cache.GetLocalToWorldTransform(chassis).GetInverse()
    return np.stack([setup_wheel(stage, joints[name], handedness, radii[name], material,
                                 cache, chassis_inverse) for name, handedness in WHEELS.items()])
