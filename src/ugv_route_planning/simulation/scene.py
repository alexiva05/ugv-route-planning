"""USD composition helpers. Import only with Isaac/OpenUSD available."""
from __future__ import annotations

import math
import shutil
from pathlib import Path

from pxr import Gf, PhysxSchema, Usd, UsdGeom, UsdPhysics

from ..filesystem import sha256

SCENE_SHA = "45f80a229b406570b31eca00e4ce6b2f394957ec05db890b537455ae3df8173a"
ROBOT = "/World/UGV"
FIELD = "/World/AgroField"
TRACKS = {side: f"{ROBOT}/Colliders/TrackCollider_{side}" for side in ("PosX", "NegX")}
GROUND = "/World/GroundPlane"
DT = 1.0 / 60.0


def copy_inputs(source, field, scenario_path, run_dir):
    """Retain relative robot references plus immutable exact field inputs."""
    source = source.resolve(strict=True)
    if sha256(source) != SCENE_SHA:
        raise RuntimeError(f"Unverified original scene: {source}")
    if not (source.parent / "props").is_dir():
        raise RuntimeError("Missing original USD props/ directory")
    folder = run_dir / "scene_copy"
    folder.mkdir()
    target = folder / source.name
    shutil.copy2(source, target)
    # The source was historically read-only. Only the copy needs to be writable.
    target.chmod(target.stat().st_mode | 0o200)
    (folder / "props").symlink_to(source.parent / "props", target_is_directory=True)
    shutil.copyfile(field, folder / "field.usda")
    shutil.copyfile(scenario_path, folder / "scenario.json")
    if sha256(target) != SCENE_SHA:
        raise RuntimeError("Scene copy differs from original")
    return target


def world_matrix(prim):
    return UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())


def required(stage, path):
    prim = stage.GetPrimAtPath(path)
    if not prim.IsValid() or not prim.IsActive():
        raise RuntimeError(f"Missing active prim: {path}")
    return prim


def bbox(cache, prim):
    bounds = cache.ComputeWorldBound(prim).ComputeAlignedRange()
    if bounds.IsEmpty():
        raise RuntimeError(f"Empty bounding box: {prim.GetPath()}")
    return bounds.GetMin(), bounds.GetMax()


def near(actual, expected, tolerance=1e-4):
    if any(abs(float(a) - float(b)) > tolerance for a, b in zip(actual, expected)):
        raise RuntimeError(f"Geometry mismatch: {actual} != {expected}")


def compose(stage, scenario, fixture=None):
    """Modify only the opened copy; preserve the calibrated plane and drive.

    The two rigid tracks have resetXformStack=True. Relocate them with the same
    world-space rigid transform as the chassis; moving only its parent would
    break the fixed joint anchors.
    """
    if UsdGeom.GetStageUpAxis(stage) != UsdGeom.Tokens.z:
        raise RuntimeError("Expected Z-up working stage")
    if not math.isclose(UsdGeom.GetStageMetersPerUnit(stage), 1.0):
        raise RuntimeError("Expected one metre per stage unit")
    root = required(stage, ROBOT)
    tracks = {side: required(stage, path) for side, path in TRACKS.items()}
    for prim in (root, *tracks.values()):
        if not prim.HasAPI(UsdPhysics.RigidBodyAPI):
            raise RuntimeError(f"Not a rigid body: {prim.GetPath()}")
    for prim in tracks.values():
        if not UsdGeom.Xformable(prim).GetResetXformStack():
            raise RuntimeError(f"Expected independent track transform: {prim.GetPath()}")
    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ["default", "proxy", "render"])
    ground_lo, ground_hi = bbox(cache, required(stage, GROUND + "/CollisionMesh"))
    near((ground_lo[2], ground_hi[2]), (0, 0))
    if not required(stage, GROUND + "/CollisionPlane").HasAPI(UsdPhysics.CollisionAPI):
        raise RuntimeError("Original calibrated plane has no CollisionAPI")
    if stage.GetPrimAtPath(FIELD).IsValid():
        raise RuntimeError("Unexpected pre-existing field")
    field_prim = UsdGeom.Xform.Define(stage, FIELD).GetPrim()
    if not field_prim.GetReferences().AddReference("./field.usda", "/AgroField"):
        raise RuntimeError("Failed to reference agro-field-v0")
    # Keep the original dark calibrated plane and its contact material. Only
    # obstacles/crowns of the referenced field are active; no second floor.
    field_ground = required(stage, FIELD + "/Ground")
    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ["default", "proxy", "render"])
    low, high = bbox(cache, field_ground)
    near((low[0], low[1], high[0], high[1], high[2]),
         (*scenario.low, *scenario.high, 0))
    field_ground.SetActive(False)
    if fixture is not None:
        path = FIELD + "/" + fixture.prim
        if stage.GetPrimAtPath(path).IsValid():
            raise RuntimeError(f"Fixture name already used: {path}")
        barrel = UsdGeom.Cylinder.Define(stage, path)
        barrel.CreateAxisAttr("Z")
        barrel.CreateHeightAttr(0.7)
        barrel.CreateRadiusAttr(fixture.radius)
        barrel.AddTranslateOp().Set(Gf.Vec3d(*fixture.center, 0.35))
        barrel.CreateDisplayColorAttr([Gf.Vec3f(1, 0.18, 0.02)])
        UsdPhysics.CollisionAPI.Apply(barrel.GetPrim())
        cache.Clear()
    expected_colliders = {GROUND + "/CollisionPlane"}
    for obstacle in scenario.obstacles:
        path = FIELD + "/" + obstacle.prim
        prim = required(stage, path)
        collision = UsdPhysics.CollisionAPI(prim)
        if not prim.HasAPI(UsdPhysics.CollisionAPI) or not collision.GetCollisionEnabledAttr().Get():
            raise RuntimeError(f"Missing enabled field collider: {path}")
        lo, hi = bbox(cache, prim)
        near(((lo[0]+hi[0])/2, (lo[1]+hi[1])/2), obstacle.center)
        expected_size = obstacle.size if obstacle.kind == "box" else (2*obstacle.radius,)*2
        near((hi[0]-lo[0], hi[1]-lo[1]), expected_size)
        if obstacle.kind == "circle" and not prim.IsA(UsdGeom.Cylinder):
            raise RuntimeError(f"Expected cylindrical trunk at {path}")
        if obstacle.kind == "box" and not prim.IsA(UsdGeom.Cube):
            raise RuntimeError(f"Expected cube bed at {path}")
        near((lo[2],), (0,))
        expected_colliders.add(path)
    external_colliders = {str(p.GetPath()) for p in stage.Traverse()
                          if p.HasAPI(UsdPhysics.CollisionAPI)
                          and UsdPhysics.CollisionAPI(p).GetCollisionEnabledAttr().Get()
                          and not p.GetPath().HasPrefix(root.GetPath())}
    if external_colliders != expected_colliders:
        raise RuntimeError(f"Unexpected external colliders: {external_colliders ^ expected_colliders}")
    scenes = [str(p.GetPath()) for p in stage.Traverse() if p.IsA(UsdPhysics.Scene)]
    if len(scenes) != 1:
        raise RuntimeError(f"Expected a single PhysicsScene, got {scenes}")

    # Gf uses row vectors: old_world * world_delta. Preserve scale and relative
    # orientation, including the chassis's slight calibrated initial rotation.
    initial = world_matrix(root)
    origin = initial.ExtractTranslation()
    front = initial.TransformDir(Gf.Vec3d(0, 1, 0))
    yaw = scenario.yaw - math.atan2(front[1], front[0])
    shift_to_origin = Gf.Matrix4d(1)
    shift_to_origin.SetTranslate(Gf.Vec3d(-origin[0], -origin[1], 0))
    rotation = Gf.Matrix4d(1)
    rotation.SetRotate(Gf.Rotation(Gf.Vec3d(0, 0, 1), math.degrees(yaw)))
    shift_to_spawn = Gf.Matrix4d(1)
    shift_to_spawn.SetTranslate(Gf.Vec3d(*scenario.start, 0))
    delta = shift_to_origin * rotation * shift_to_spawn
    bodies = (root, *tracks.values())
    targets = [world_matrix(prim) * delta for prim in bodies]
    for prim, target in zip(bodies, targets):
        xform = UsdGeom.Xformable(prim)
        reset = xform.GetResetXformStack()
        local = target if reset else target * world_matrix(prim.GetParent()).GetInverse()
        op = xform.AddTransformOp(opSuffix="agroSpawn")
        op.Set(local)
        xform.SetXformOpOrder([op], resetXformStack=reset)
    for prim, target in zip(bodies, targets):
        actual = world_matrix(prim)
        for i in range(4):
            near(actual[i], target[i], 1e-7)
        PhysxSchema.PhysxRigidBodyAPI.Apply(prim).CreateSleepThresholdAttr(0.0)

    # Check that all of the model fits the PDF disk centered on root, even if
    # its actual USD bounding box differs from the real robot specification.
    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ["default", "proxy", "render"])
    body = world_matrix(root)
    translation = body.ExtractTranslation()
    near((translation[0], translation[1]), scenario.start)
    front = body.TransformDir(Gf.Vec3d(0, 1, 0))
    if abs(math.remainder(math.atan2(front[1], front[0]) - scenario.yaw, 2*math.pi)) > 1e-5:
        raise RuntimeError("Incorrect spawn yaw")
    lo, hi = bbox(cache, root)
    radius = max(math.hypot(x-translation[0], y-translation[1])
                 for x in (lo[0], hi[0]) for y in (lo[1], hi[1]))
    if radius > scenario.body_radius + 1e-4:
        raise RuntimeError("USD robot exceeds the conservative PDF footprint")
    frames, gaps, attrs = {}, {}, {}
    for side, track in tracks.items():
        attr = track.GetAttribute("physxSurfaceVelocity:surfaceVelocity")
        local = track.GetAttribute("physxSurfaceVelocity:surfaceVelocityLocalSpace")
        enabled = track.GetAttribute("physxSurfaceVelocity:surfaceVelocityEnabled")
        if not (attr.IsValid() and local.IsValid() and enabled.IsValid() and enabled.Get()):
            raise RuntimeError(f"Missing active surface drive: {side}")
        attr.Set(Gf.Vec3f(0, 0, 0))
        local.Set(True)
        attrs[side] = attr
        joint = UsdPhysics.Joint(required(stage, f"{ROBOT}/Joints/Track_{side}_Fixed"))
        anchors, scaled = [], []
        for rel, pos in ((joint.GetBody0Rel(), joint.GetLocalPos0Attr()),
                         (joint.GetBody1Rel(), joint.GetLocalPos1Attr())):
            targets_ = rel.GetTargets()
            expected = ROBOT if not anchors else TRACKS[side]
            if list(map(str, targets_)) != [expected]:
                raise RuntimeError(f"Unexpected fixed joint bodies: {targets_}")
            transform = world_matrix(required(stage, expected))
            local_pos = pos.Get()
            anchors.append(transform.Transform(Gf.Vec3d(*local_pos)))
            scale = Gf.Transform(transform).GetScale()
            scaled.append(tuple(float(local_pos[i]*scale[i]) for i in range(3)))
        gap = (anchors[0]-anchors[1]).GetLength()
        if gap > 1e-4:
            raise RuntimeError(f"Spawn broke fixed joint {side}: {gap} m")
        gaps[side] = gap
        frames[side] = scaled
    stage.GetRootLayer().Save()
    info = {"field_reference": "./field.usda:/AgroField",
            "floor": GROUND+"/CollisionPlane", "inactive_duplicate_floor": FIELD+"/Ground",
            "physics_scene": scenes[0], "external_colliders": sorted(external_colliders),
            "root_spawn_xyz_m": list(translation), "root_spawn_front_yaw_rad": scenario.yaw,
            "usd_robot_bbox_radius_m": radius, "initial_fixed_joint_anchor_gap_m": gaps}
    return attrs, frames, info


def kinematic_cylinder(stage, fixture):
    barrel = required(stage, FIELD+"/"+fixture.prim)
    body = UsdPhysics.RigidBodyAPI.Apply(barrel)
    body.CreateKinematicEnabledAttr().Set(True)
    stage.GetRootLayer().Save()


def enable_contacts(stage, probe=False):
    """Enable reports on the three rigid bodies in the run copy only."""
    bodies = [ROBOT, *TRACKS.values()]
    for path in bodies:
        api = PhysxSchema.PhysxContactReportAPI.Apply(required(stage, path))
        api.CreateThresholdAttr().Set(0.0)
    config = dict(bodies=bodies, threshold=0.0, probe=probe)
    if probe:
        # A low plate under one track provides a known non-floor pair at rest.
        cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ["default", "proxy", "render"])
        lo, hi = bbox(cache, required(stage, TRACKS["PosX"]))
        center = (lo+hi)*0.5
        pad = UsdGeom.Cube.Define(stage, FIELD + "/ContactPad")
        pad.CreateSizeAttr(1.0)
        pad.AddTranslateOp().Set(Gf.Vec3d(center[0], center[1], 0.0005))
        pad.AddScaleOp().Set(Gf.Vec3f(0.4, 0.18, 0.001))
        UsdPhysics.CollisionAPI.Apply(pad.GetPrim())
        config["pad"] = str(pad.GetPath())
    stage.GetRootLayer().Save()
    return config
