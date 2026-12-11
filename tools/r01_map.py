"""Export the static garage collision cross-section in the ROS map frame."""

import numpy as np
from pxr import Gf, Usd, UsdGeom, UsdPhysics


def add_validation_box(stage, xy):
    """Add a static collision fixture to the anonymous validation stage."""
    box = UsdGeom.Cube.Define(stage, "/World/R01ValidationObstacle")
    box.AddTranslateOp().Set(Gf.Vec3d(*xy, 0.45))
    box.AddScaleOp().Set(Gf.Vec3f(0.18, 0.50, 0.45))
    UsdPhysics.CollisionAPI.Apply(box.GetPrim())


def export_map(stage, filename, resolution=0.05):
    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_])
    floor = stage.GetPrimAtPath("/World/Floor")
    box = cache.ComputeWorldBound(floor).ComputeAlignedBox()
    origin = np.floor(np.array(box.GetMin())[:2] / resolution) * resolution - 1
    limit = np.ceil(np.array(box.GetMax())[:2] / resolution) * resolution + 1
    w, h = np.rint((limit-origin) / resolution).astype(int)
    x, y = np.meshgrid(origin[0] + resolution*(np.arange(w)+.5),
                       origin[1] + resolution*(np.arange(h)+.5))
    image = np.full((h, w), 0, dtype=np.uint8)
    inside = ((x > box.GetMin()[0]) & (x < box.GetMax()[0])
              & (y > box.GetMin()[1]) & (y < box.GetMax()[1]))
    image[inside] = 254
    transforms = UsdGeom.XformCache()
    for prim in Usd.PrimRange(stage.GetPrimAtPath("/World"), Usd.TraverseInstanceProxies()):
        api = UsdPhysics.CollisionAPI(prim)
        if not api or not api.GetCollisionEnabledAttr().Get():
            continue
        bounds = cache.ComputeWorldBound(prim).ComputeAlignedBox()
        if bounds.IsEmpty() or bounds.GetMax()[2] <= .035 or bounds.GetMin()[2] > 1.5:
            continue
        a, b = bounds.GetMin(), bounds.GetMax()
        mask = (x >= a[0]) & (x <= b[0]) & (y >= a[1]) & (y <= b[1])
        if prim.IsA(UsdGeom.Cube):
            inverse = np.asarray(transforms.GetLocalToWorldTransform(prim).GetInverse())
            # Garage fixtures are upright; keep the AABB for tilted geometry.
            if np.allclose(inverse[:2, 2], 0) and np.allclose(inverse[2, :2], 0):
                inds = np.where(mask)
                xy = np.stack((x[inds], y[inds]), axis=1) @ inverse[:2, :2] + inverse[3, :2]
                half = UsdGeom.Cube(prim).GetSizeAttr().Get() / 2
                image[inds[0][np.all(abs(xy) <= half, axis=1)],
                      inds[1][np.all(abs(xy) <= half, axis=1)]] = 0
                continue
        image[mask] = 0
    filename.parent.mkdir(parents=True, exist_ok=True)
    pgm = filename.with_suffix(".pgm")
    pgm.write_bytes(f"P5\n{w} {h}\n255\n".encode() + image[::-1].tobytes())
    filename.write_text(f"image: {pgm.name}\nresolution: {resolution}\n"
                        f"origin: [{origin[0]}, {origin[1]}, 0.0]\n"
                        "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\nmode: trinary\n")
