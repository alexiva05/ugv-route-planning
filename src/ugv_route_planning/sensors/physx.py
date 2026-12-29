"""Read-only scene queries after sim.step(). No changes to the USD or drive."""


def scene_raycast(robot_path, query, float3):
    prefix = robot_path + "/"

    def cast(origin, direction, limit):
        closest = None

        def visit(hit):
            nonlocal closest
            # raycast_all hits are unordered. A nearer track must not hide a bed.
            path = str(hit.collision)
            if path != robot_path and not path.startswith(prefix):
                distance = float(hit.distance)
                if closest is None or distance < closest:
                    closest = distance
            return True

        query.raycast_all(float3(*origin), float3(*direction), limit, visit)
        return closest

    return cast


def live_raycast(robot_path):
    import carb
    from omni.physx import get_physx_scene_query_interface

    return scene_raycast(robot_path, get_physx_scene_query_interface(), carb.Float3)
