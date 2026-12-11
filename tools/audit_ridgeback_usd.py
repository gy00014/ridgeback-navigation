"""Inspect the composed Ridgeback asset with Isaac Sim's USD runtime."""

import argparse

from isaacsim import SimulationApp


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("asset")
    args = parser.parse_args()
    app = SimulationApp({"headless": True})
    try:
        from pxr import Usd, UsdGeom, UsdPhysics, UsdShade

        stage = Usd.Stage.Open(args.asset)
        print("METADATA", UsdGeom.GetStageMetersPerUnit(stage), UsdGeom.GetStageUpAxis(stage))
        print("LAYERS", sorted(layer.identifier for layer in stage.GetUsedLayers()))
        transforms = UsdGeom.XformCache()
        chassis = next(p for p in stage.Traverse() if p.GetName() == "chassis_link")
        chassis_inverse = transforms.GetLocalToWorldTransform(chassis).GetInverse()
        for prim in Usd.PrimRange.Stage(stage, Usd.TraverseInstanceProxies()):
            path = str(prim.GetPath())
            name = prim.GetName().lower()
            kind = prim.GetTypeName()
            if prim.HasAPI(UsdPhysics.ArticulationRootAPI):
                print("ARTICULATION", path)
            if "/front_left_wheel_link" in path or kind == "PhysicsScene":
                print("PRIM", path, kind, prim.GetAppliedSchemas(), prim.IsInstance())
            if prim == chassis:
                mass = UsdPhysics.MassAPI(prim)
                print("CHASSIS", path, mass.GetMassAttr().Get(), mass.GetCenterOfMassAttr().Get())
            if prim.IsA(UsdPhysics.RevoluteJoint):
                joint = UsdPhysics.RevoluteJoint(prim)
                drive = UsdPhysics.DriveAPI.Get(prim, "angular")
                print("JOINT", path, joint.GetAxisAttr().Get(),
                      joint.GetBody0Rel().GetTargets(), joint.GetBody1Rel().GetTargets(),
                      joint.GetLocalRot0Attr().Get(), joint.GetLowerLimitAttr().Get(),
                      joint.GetUpperLimitAttr().Get(),
                      [(a.GetName(), a.Get()) for a in prim.GetAttributes()
                       if a.GetName().startswith("drive:")] if drive else [])
                if name.endswith("_wheel"):
                    body = stage.GetPrimAtPath(joint.GetBody1Rel().GetTargets()[0])
                    matrix = transforms.GetLocalToWorldTransform(body) * chassis_inverse
                    print("WHEEL_CENTER", path, matrix.ExtractTranslation())
            if prim.HasAPI(UsdPhysics.CollisionAPI):
                material, _ = UsdShade.MaterialBindingAPI(prim).ComputeBoundMaterial("physics")
                print("COLLIDER", path, kind, material.GetPath() if material else None,
                      [(a.GetName(), a.Get()) for a in prim.GetAuthoredAttributes()
                       if a.GetName() in ("radius", "height", "axis", "physics:approximation")])
            if (prim.HasAPI(UsdPhysics.MaterialAPI) or kind in ("Camera", "OmniGraph",
                                                                 "OmniGraphNode", "PhysicsScene")
                    or any(word in name for word in ("lidar", "laser", "imu", "d455",
                                                       "roller", "mecanum"))):
                print("DETAIL", path, kind, prim.GetAppliedSchemas(),
                      [(a.GetName(), a.Get()) for a in prim.GetAuthoredAttributes()
                       if any(key in a.GetName().lower()
                              for key in ("friction", "restitution", "nodetype"))])
    finally:
        app.close()


if __name__ == "__main__":
    main()
