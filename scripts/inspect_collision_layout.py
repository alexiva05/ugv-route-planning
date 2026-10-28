"""Print world-space collider bounds from the UGV USD without changing the stage.

Run inside the existing container:

    /isaac-sim/python.sh /workspace/ugv-route-planning/scripts/inspect_collision_layout.py
"""

import argparse
from pathlib import Path

from pxr import Gf, Usd, UsdGeom, UsdPhysics


DEFAULT_SCENE = Path(
    "/workspace/research-data/assets/ugv/working/ugv_tracks_stage3_mass50_2026-10-09.usd"
)


def bounds(cache, prim):
    try:
        box = cache.ComputeWorldBound(prim).ComputeAlignedRange()
        if box.IsEmpty():
            return "empty"
        minimum, maximum = box.GetMin(), box.GetMax()
        center = [(minimum[i] + maximum[i]) / 2 for i in range(3)]
        size = [maximum[i] - minimum[i] for i in range(3)]
        return "center=({:.3f},{:.3f},{:.3f}) m size=({:.3f},{:.3f},{:.3f}) m".format(
            *center, *size
        )
    except Exception as exc:
        return f"unavailable ({type(exc).__name__}: {exc})"


def main():
    parser = argparse.ArgumentParser(description="Read-only UGV collider layout inspection")
    parser.add_argument("--scene", type=Path, default=DEFAULT_SCENE)
    args = parser.parse_args()

    scene = args.scene.resolve(strict=True)
    stage = Usd.Stage.Open(str(scene))
    if stage is None:
        raise RuntimeError(f"Cannot open USD stage: {scene}")
    cache = UsdGeom.BBoxCache(
        Usd.TimeCode.Default(),
        ["default", "proxy", "render"],
    )
    print(f"Scene: {scene}")
    print("Bounds include descendants of an Xform; inspect leaf shapes for exact collider size.")

    collision_count = 0
    for prim in stage.Traverse():
        path = str(prim.GetPath())
        if not path.startswith("/World/"):
            continue
        collision = prim.HasAPI(UsdPhysics.CollisionAPI)
        rigid = prim.HasAPI(UsdPhysics.RigidBodyAPI)
        circular = prim.GetTypeName() in {"Sphere", "Cylinder", "Capsule", "Cone", "Disk"}
        if not (collision or rigid or circular or path.startswith("/World/GroundPlane")):
            continue
        if collision:
            collision_count += 1
        enabled = UsdPhysics.CollisionAPI(prim).GetCollisionEnabledAttr().Get() if collision else None
        radius_attr = prim.GetAttribute("radius")
        radius = radius_attr.Get() if radius_attr.IsValid() else None
        print(
            f"{path} type={prim.GetTypeName()} collision={enabled} rigid={rigid}"
            f" radius={radius} {bounds(cache, prim)}"
        )

    print(f"Prims with CollisionAPI: {collision_count}")

    print("\nMass properties (values may be schema defaults; authored flags are printed below):")
    for path in (
        "/World/UGV",
        "/World/UGV/Colliders/TrackCollider_PosX",
        "/World/UGV/Colliders/TrackCollider_NegX",
    ):
        prim = stage.GetPrimAtPath(path)
        if not prim.IsValid():
            print(f"{path}: missing")
            continue
        mass = UsdPhysics.MassAPI(prim)
        print(
            f"{path}: mass={mass.GetMassAttr().Get()} kg"
            f" center_of_mass={mass.GetCenterOfMassAttr().Get()}"
            f" diagonal_inertia={mass.GetDiagonalInertiaAttr().Get()}"
            f" principal_axes={mass.GetPrincipalAxesAttr().Get()}"
        )
        for attr in (mass.GetMassAttr(), mass.GetCenterOfMassAttr(),
                     mass.GetDiagonalInertiaAttr(), mass.GetPrincipalAxesAttr()):
            print(f"  {attr.GetName()}: authored={attr.HasAuthoredValueOpinion()}")
        xform = UsdGeom.Xformable(prim)
        world = xform.ComputeLocalToWorldTransform(Usd.TimeCode.Default())
        print(f"  resetXformStack={xform.GetResetXformStack()} world_scale={Gf.Transform(world).GetScale()}")
        for name in ("physxSurfaceVelocity:surfaceVelocityLocalSpace",
                     "physxSurfaceVelocity:surfaceVelocityEnabled",
                     "physxSurfaceVelocity:surfaceVelocity",
                     "physxSurfaceVelocity:surfaceAngularVelocity",
                     "physxRigidBody:solverPositionIterationCount",
                     "physxRigidBody:solverVelocityIterationCount"):
            attr = prim.GetAttribute(name)
            print(f"  {name}={attr.Get() if attr.IsValid() else '<not available>'}")
        parent = prim.GetParent()
        while parent.IsValid() and not parent.IsPseudoRoot():
            if parent.HasAPI(UsdPhysics.RigidBodyAPI):
                print(f"  rigid ancestor={parent.GetPath()}")
            if parent.IsA(UsdGeom.Xformable) and UsdGeom.Xformable(parent).GetResetXformStack():
                print(f"  transform reset at ancestor={parent.GetPath()}")
            parent = parent.GetParent()

    print("\nFixed joints:")
    for prim in stage.Traverse():
        if prim.GetTypeName() != "PhysicsFixedJoint":
            continue
        joint = UsdPhysics.Joint(prim)
        print(
            f"{prim.GetPath()}: body0={list(joint.GetBody0Rel().GetTargets())}"
            f" body1={list(joint.GetBody1Rel().GetTargets())}"
        )
        print(f"  localRot0={joint.GetLocalRot0Attr().Get()} localRot1={joint.GetLocalRot1Attr().Get()}")
        anchors = []
        for index, rel, attr in (
            (0, joint.GetBody0Rel(), joint.GetLocalPos0Attr()),
            (1, joint.GetBody1Rel(), joint.GetLocalPos1Attr()),
        ):
            targets = rel.GetTargets()
            local = attr.Get()
            if len(targets) != 1 or local is None:
                print(f"  anchor{index}: unavailable")
                continue
            body = stage.GetPrimAtPath(targets[0])
            transform = UsdGeom.Xformable(body).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
            world_anchor = transform.Transform(Gf.Vec3d(*local))
            anchors.append(world_anchor)
            print(f"  anchor{index}: local={local} world={world_anchor}")
        if len(anchors) == 2:
            print(f"  initial_anchor_gap_m={(anchors[0] - anchors[1]).GetLength():.9f}")


if __name__ == "__main__":
    main()
