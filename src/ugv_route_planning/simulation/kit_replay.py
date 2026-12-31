"""Playback-only USD session. Import after launching Kit."""
import math
import time

import omni.ui as ui
import omni.usd
from omni.kit.viewport.utility import get_active_viewport
from omni.kit.viewport.utility.camera_state import ViewportCameraState
from pxr import Gf, UsdGeom, UsdLux

from ..experiments.kit_replay import Recording, body_quaternion, navigation_at
from ..sensors.lidar import RATE_HZ
from .navigation_overlay import NavigationOverlay, kit_draw
from .scene import FIELD, ROBOT, TRACKS, required, world_matrix


class ReplayScene:
    def __init__(self, recording):
        # A new anonymous stage references the saved geometry. No writes to the run.
        context = omni.usd.get_context()
        context.new_stage()
        self.stage = stage = context.get_stage()
        UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
        UsdGeom.SetStageMetersPerUnit(stage, 1.)
        stage.GetRootLayer().subLayerPaths.append(str(recording.scene))
        stage.SetEditTarget(stage.GetSessionLayer())
        sky = UsdLux.DomeLight.Define(stage, "/World/ReplaySky")
        sky.CreateIntensityAttr(520.)
        sky.CreateColorAttr(Gf.Vec3f(.83, .91, 1.))
        sun = UsdLux.DistantLight.Define(stage, "/World/ReplaySun")
        sun.CreateIntensityAttr(2200.)
        sun.CreateAngleAttr(2.)
        sun.CreateColorAttr(Gf.Vec3f(1., .91, .78))
        UsdGeom.Xformable(sun).AddRotateXYZOp().Set(Gf.Vec3f(32., -24., 0.))
        self.inputs = recording.meta["source_sha256"], recording.meta["field_sha256"]
        self.draw = kit_draw()
        self.overlay = NavigationOverlay(self.draw, [], (0, 0), 5)
        root = world_matrix(required(stage, ROBOT)).RemoveScaleShear().GetInverse()
        self.bodies = []
        for path in (ROBOT, *TRACKS.values()):
            prim = required(stage, path)
            relative = world_matrix(prim)*root
            transform = UsdGeom.Xformable(prim)
            op = transform.AddTransformOp(opSuffix="recording")
            transform.SetXformOpOrder([op], resetXformStack=True)
            self.bodies.append((op, relative))
        original = stage.GetPrimAtPath(FIELD+"/TestBarrel")
        if original:
            original.SetActive(False)
        barrel = UsdGeom.Cylinder.Define(stage, "/World/ReplayCylinder")
        barrel.CreateHeightAttr(.7)
        barrel.CreateAxisAttr("Z")
        barrel.CreateDisplayColorAttr([Gf.Vec3f(1., .15, .02)])
        self.radius = barrel.CreateRadiusAttr()
        self.visibility = barrel.CreateVisibilityAttr()
        self.move = barrel.AddTranslateOp()

    def camera(self, lane):
        view = get_active_viewport()
        state = ViewportCameraState(view.get_active_camera(), view)
        eye, target = ((-3.4, -4.7, 5.8), (-3.4, -3., .15)) if lane else ((0., -3., 13.), (0., 0., 0.))
        state.set_position_world(Gf.Vec3d(*eye), False)
        state.set_target_world(Gf.Vec3d(*target), True)

    def display(self, rec, frame, laser):
        scan = rec.scans[frame]
        x, y, z, w = body_quaternion(scan.truth[3:])
        target = Gf.Matrix4d().SetRotate(Gf.Quatd(w, x, y, z))
        target.SetTranslateOnly(Gf.Vec3d(*scan.truth[:3]))
        for op, relative in self.bodies:
            op.Set(relative*target)
        center = rec.center(frame)
        self.visibility.Set("invisible" if center is None else "inherited")
        if center is not None:
            self.move.Set(Gf.Vec3d(*center, .35))
            self.radius.Set(rec.fixture["radius"])
        plan, disks, last = navigation_at(rec.plan, rec.events, scan.stamp_ns)
        self.overlay.set_plan(plan)
        self.overlay.trail = rec.trail[:frame+1]
        self.overlay.update(scan, show_laser=laser)
        for (cx, cy), radius in disks:
            ring = [(cx+radius*math.cos(i*math.pi/24), cy+radius*math.sin(i*math.pi/24), .08)
                    for i in range(49)]
            self.draw.draw_lines(ring[:-1], ring[1:], [(.85, .3, 1., 1.)]*48, [4.]*48)
        return last or "following"


class Player:
    def __init__(self, entries, index, rec, scene):
        self.entries, self.scene = entries, scene
        self.playing = self.laser = True
        self.speed = 1
        self.frame = -1
        self.clock = time.monotonic()
        self.window = ui.Window("UGV | Agro Field v1", width=355, height=370)
        stage_panel = ui.Workspace.get_window("Stage")
        if stage_panel:
            self.window.dock_in(stage_panel, ui.DockPosition.SAME)
            self.window.focus()
        else:
            self.window.position_x = 18
            self.window.position_y = 60
        with self.window.frame:
            with ui.VStack(spacing=5, height=0):
                ui.Label("  PHYSX RECORDING     /     10 Hz", height=22, style={"color": 0xff9eeeb7})
                names = [e.suite+"  /  "+e.name for e in entries]
                self.selector = ui.ComboBox(index, *names, height=26)
                self.identifier = ui.Label("", height=18)
                self.event = ui.Label("", height=21)
                self.slider = ui.FloatSlider(min=0., max=1., height=20)
                with ui.HStack(spacing=4, height=26):
                    self.play = ui.Button("Pause", clicked_fn=self.toggle)
                    ui.Button("Restart", clicked_fn=self.restart)
                    self.rate = ui.Button("1x", clicked_fn=self.faster)
                with ui.HStack(spacing=4, height=25):
                    ui.Button("< Event", clicked_fn=lambda: self.jump(-1))
                    ui.Button("Event >", clicked_fn=lambda: self.jump(1))
                    ui.Button("End", clicked_fn=lambda: self.seek(len(self.rec.scans)-1))
                with ui.HStack(spacing=4, height=25):
                    ui.Button("Focus", clicked_fn=self.focus)
                    ui.Button("Field", clicked_fn=lambda: scene.camera(False))
                    ui.Button("LiDAR", clicked_fn=self.toggle_laser)
                self.outcome = ui.Label("", height=19)
                self.metrics = ui.Label("", height=19)
                self.calibration = ui.Label("", height=19)
                ui.Label("  Green: A*    Yellow: trail    Purple: map", height=18)
        self.load(index, rec)

    def load(self, index, rec=None):
        self.rec = rec or Recording(self.entries[index])
        if self.scene.inputs != (self.rec.meta["source_sha256"], self.rec.meta["field_sha256"]):
            raise ValueError("Incompatible field or robot")
        self.index = index
        self.identifier.text = "  "+self.rec.entry.run.name
        r = self.rec.result
        self.outcome.text = f"  {r['status']}    {r['elapsed_sim_s']:.2f} s    {r['travelled_m']:.2f} m"
        self.metrics.text = (f"  Path RMSE {100*self.rec.errors['path_rmse_m']:.2f} cm"
                             f"   /   Field contact steps {r['contacts']['field_steps']}")
        self.calibration.text = f"  LiDAR first second   /   {self.rec.stability['state']}"
        self.focus()
        self.restart()
        print("KIT REPLAY", self.rec.entry.name, self.rec.entry.run.name, len(self.rec.scans), flush=True)

    def focus(self):
        self.scene.camera(self.rec.entry.in_lane)

    def toggle(self):
        self.playing = not self.playing
        self.play.text = "Pause" if self.playing else "Play"
        self.clock = time.monotonic()

    def restart(self):
        if not self.playing:
            self.toggle()
        self.show(0)

    def faster(self):
        self.speed = {1: 2, 2: 5, 5: 10, 10: 1}[self.speed]
        self.rate.text = f"{self.speed}x"

    def toggle_laser(self):
        self.laser = not self.laser
        self.show(self.frame)

    def jump(self, direction):
        frames = self.rec.event_frames()
        if direction < 0:
            self.seek(max((i for i in frames if i < self.frame), default=0))
        else:
            self.seek(min((i for i in frames if i > self.frame), default=len(self.rec.scans)-1))

    def seek(self, frame):
        if self.playing:
            self.toggle()
        self.show(frame)

    def show(self, frame):
        self.frame = frame
        self.slider.model.set_value(frame/max(1, len(self.rec.scans)-1))
        state = self.scene.display(self.rec, frame, self.laser)
        if self.rec.motion and abs(self.rec.center(frame)[1]-self.rec.plan[0][1]) < 1e-5:
            state = "crossing path"
        if self.rec.removal is not None and frame == self.rec.removal//self.rec.stride:
            state = "first clear scan"
        self.event.text = f"  {(frame+1)/RATE_HZ:.1f} s   /   {len(self.rec.scans)/RATE_HZ:.1f} s      {state}"
        self.clock = time.monotonic()

    def update(self):
        index = self.selector.model.get_item_value_model().as_int
        if index != self.index:
            self.load(index)
            return
        n = len(self.rec.scans)
        requested = round(self.slider.model.as_float*(n-1))
        if requested != self.frame:
            self.seek(requested)
        elif self.playing:
            elapsed = time.monotonic()-self.clock
            if self.frame == n-1:
                if elapsed >= 1.5:
                    self.restart()
            elif elapsed*RATE_HZ*self.speed >= 1:
                ticks = int(elapsed*RATE_HZ*self.speed)
                next_clock = self.clock + ticks/(RATE_HZ*self.speed)
                self.show(min(n-1, self.frame+ticks))
                self.clock = next_clock
