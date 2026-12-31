"""Read-only scene queries after sim.step(). No changes to the USD or drive."""


def scene_raycast(robot_path, query, float3, on_surface=None):
    prefix = robot_path + "/"

    def cast(origin, direction, limit):
        closest = None
        surface = None

        def visit(hit):
            nonlocal closest, surface
            # raycast_all hits are unordered. A nearer track must not hide a bed.
            path = str(hit.collision)
            if path != robot_path and not path.startswith(prefix):
                distance = float(hit.distance)
                if closest is None or distance < closest:
                    closest = distance
                    surface = path
            return True

        query.raycast_all(float3(*origin), float3(*direction), limit, visit)
        if on_surface is not None:
            on_surface(surface)
        return closest

    return cast


def live_raycast(robot_path, on_surface=None):
    import carb
    from omni.physx import get_physx_scene_query_interface

    return scene_raycast(robot_path, get_physx_scene_query_interface(), carb.Float3, on_surface)
