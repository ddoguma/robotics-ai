"""Part B-1: SO-101 in Isaac Sim 4.5 with a ROS 2 joint interface.

Builds the scene (SO-101 from the official URDF, red cube at a fixed position,
open bin standing in for the Duckiebot cargo bed) and bridges the arm to ROS 2:

  /so101/joint_states     sensor_msgs/JointState  pub  measured position [rad], velocity [rad/s], effort
  /so101/joint_command    sensor_msgs/JointState  sub  position targets [rad] by joint name (partial OK)
  /so101/sim/cube_pose    geometry_msgs/PoseStamped pub ground-truth cube pose, for evaluation/logging ONLY
  /so101/sim/reset        std_srvs/Trigger        srv  between trials: arm -> home, cube -> start pose

Run through isaac/run_sim.sh (it sets up Isaac Sim's bundled ROS 2 Humble libraries).
"""
import argparse
import math
import os
import sys
import time
from pathlib import Path

import numpy as np
import yaml
from isaacsim import SimulationApp

REPO = Path(__file__).resolve().parent.parent
parser = argparse.ArgumentParser()
parser.add_argument("--headless", action="store_true")
parser.add_argument("--config", default=str(REPO / "ros2_ws/src/so101_b1/config/b1_scene.yaml"))
parser.add_argument("--urdf", default=str(REPO / "assets/so101/so101_new_calib.urdf"))
parser.add_argument("--save-usd", default="", help="write the built scene to this .usd and keep running")
parser.add_argument("--duration", type=float, default=0.0, help="quit after N sim seconds (0 = run until closed)")
parser.add_argument("--record", default="", help="write an mp4 of the scene camera (30 fps sim time) to this path")
parser.add_argument("--record-size", default="1280x720")
parser.add_argument("--no-realtime", action="store_true", help="do not pace sim time to wall time")
parser.add_argument("--probe", action="store_true", help="print joint/link info and FK check, then exit")
args, _ = parser.parse_known_args()
cfg = yaml.safe_load(open(args.config))

simulation_app = SimulationApp({"headless": args.headless, "width": 1280, "height": 720})

from isaacsim.core.utils.extensions import enable_extension  # noqa: E402

enable_extension("isaacsim.ros2.bridge")
enable_extension("isaacsim.asset.importer.urdf")
simulation_app.update()

import omni.kit.commands  # noqa: E402
import omni.usd  # noqa: E402
from isaacsim.asset.importer.urdf import _urdf  # noqa: E402
from isaacsim.core.api import World  # noqa: E402
from isaacsim.core.api.objects import DynamicCuboid, FixedCuboid  # noqa: E402
from isaacsim.core.prims import SingleArticulation, SingleRigidPrim  # noqa: E402
from isaacsim.core.utils.types import ArticulationAction  # noqa: E402
from pxr import Gf, PhysxSchema, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics, UsdShade  # noqa: E402

import rclpy  # noqa: E402  (Isaac Sim's bundled Humble rclpy)
from geometry_msgs.msg import PoseStamped  # noqa: E402
from rclpy.node import Node  # noqa: E402
from sensor_msgs.msg import JointState  # noqa: E402
from std_srvs.srv import Trigger  # noqa: E402
from rosgraph_msgs.msg import Clock  # noqa: E402

JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
# Home pose [rad]: TCP ~0.17 m in front of the base, 0.15 m high, jaw open a little.
HOME = np.radians([0.0, -40.0, 30.0, 70.0, 0.0, 5.0])


# ---------------------------------------------------------------- scene
def make_physics_material(stage, path, static_f, dynamic_f):
    mat = UsdShade.Material.Define(stage, path)
    api = UsdPhysics.MaterialAPI.Apply(mat.GetPrim())
    api.CreateStaticFrictionAttr(static_f)
    api.CreateDynamicFrictionAttr(dynamic_f)
    api.CreateRestitutionAttr(0.0)
    px = PhysxSchema.PhysxMaterialAPI.Apply(mat.GetPrim())
    px.CreateFrictionCombineModeAttr("max")
    return mat


def bind_physics_material(prim, mat):
    UsdShade.MaterialBindingAPI.Apply(prim).Bind(
        mat, UsdShade.Tokens.weakerThanDescendants, "physics"
    )


def import_so101(stage):
    status, ic = omni.kit.commands.execute("URDFCreateImportConfig")
    ic.merge_fixed_joints = False
    ic.fix_base = True
    ic.make_default_prim = False
    ic.create_physics_scene = False
    ic.import_inertia_tensor = True
    ic.self_collision = False
    ic.convex_decomp = True  # jaws need a concave-aware collider, a single hull fills the gap
    ic.distance_scale = 1.0
    ic.default_drive_type = _urdf.UrdfJointTargetType.JOINT_DRIVE_POSITION
    status, path = omni.kit.commands.execute(
        "URDFParseAndImportFile", urdf_path=args.urdf, import_config=ic, get_articulation_root=False
    )
    if not status or not path:
        raise RuntimeError(f"URDF import failed: {args.urdf}")
    return path


def find_articulation_root(stage, under):
    for prim in Usd.PrimRange(stage.GetPrimAtPath(under)):
        if prim.HasAPI(UsdPhysics.ArticulationRootAPI):
            return prim.GetPath().pathString
    return under


def build_bin(world, c):
    cx, cy = c["center_xy"]
    fz, (ix, iy), h, t = c["floor_z"], c["inner_size"], c["wall_height"], c["wall_thickness"]
    color = np.array([0.15, 0.35, 0.85])
    # support block + floor (top surface at floor_z)
    world.scene.add(FixedCuboid("/World/Bin/support", name="bin_support",
                                position=np.array([cx, cy, fz / 2]),
                                scale=np.array([ix + 2 * t, iy + 2 * t, fz]), color=color * 0.6))
    walls = {
        "wall_px": ([cx + ix / 2 + t / 2, cy, fz + h / 2], [t, iy + 2 * t, h]),
        "wall_nx": ([cx - ix / 2 - t / 2, cy, fz + h / 2], [t, iy + 2 * t, h]),
        "wall_py": ([cx, cy + iy / 2 + t / 2, fz + h / 2], [ix, t, h]),
        "wall_ny": ([cx, cy - iy / 2 - t / 2, fz + h / 2], [ix, t, h]),
    }
    for n, (p, s) in walls.items():
        world.scene.add(FixedCuboid(f"/World/Bin/{n}", name=f"bin_{n}", position=np.array(p),
                                    scale=np.array(s), color=color))


def build_scene(world):
    stage = omni.usd.get_context().get_stage()
    world.scene.add_default_ground_plane(static_friction=0.8, dynamic_friction=0.6, restitution=0.0)
    UsdLux.DomeLight.Define(stage, "/World/DomeLight").CreateIntensityAttr(1000)

    robot_path = import_so101(stage)
    UsdGeom.XformCommonAPI(stage.GetPrimAtPath(robot_path)).SetTranslate(Gf.Vec3d(*cfg["robot"]["base_pos"]))
    root = find_articulation_root(stage, robot_path)
    art_api = PhysxSchema.PhysxArticulationAPI.Apply(stage.GetPrimAtPath(root))
    art_api.CreateSolverPositionIterationCountAttr(cfg["physics"]["solver_position_iterations"])
    art_api.CreateSolverVelocityIterationCountAttr(cfg["physics"]["solver_velocity_iterations"])

    # The URDF importer creates "acceleration" drives: the gains get multiplied by the (tiny) link
    # inertia, so the arm barely resists gravity. A servo behaves like a torque-limited PD -> "force".
    for prim in Usd.PrimRange(stage.GetPrimAtPath(robot_path)):
        if prim.IsA(UsdPhysics.RevoluteJoint) and prim.HasAPI(UsdPhysics.DriveAPI, "angular"):
            UsdPhysics.DriveAPI.Get(prim, "angular").GetTypeAttr().Set("force")

    # friction on the jaws
    gm = cfg["gripper_material"]
    gmat = make_physics_material(stage, "/World/Materials/gripper", gm["static_friction"], gm["dynamic_friction"])
    # Jaw colliders: the fixed jaw is one mesh with the motor mount, so a single convex hull would
    # fill the space between the jaws. Force a convex decomposition with enough hulls.
    # The importer makes <link>/collisions an instanceable reference to /colliders/<link>; edit the
    # prototype source there (instance proxies are read-only).
    for link in ("gripper_link", "moving_jaw_so101_v1_link"):
        # the link's collisions Xform carries a mesh-merge collider (all meshes merged, default
        # decomposition); drop it so each mesh below gets its own decomposition.
        for prim in Usd.PrimRange(stage.GetPrimAtPath(robot_path)):
            if prim.GetName() == "collisions" and prim.GetParent().GetName() == link:
                prim.RemoveAPI(PhysxSchema.PhysxMeshMergeCollisionAPI)
                prim.RemoveAPI(UsdPhysics.MeshCollisionAPI)
                prim.RemoveAPI(UsdPhysics.CollisionAPI)
                print(f"[B1] removed mesh-merge collider on {prim.GetPath()}", flush=True)
        for prim in Usd.PrimRange(stage.GetPrimAtPath(f"/colliders/{link}")):
            path = prim.GetPath().pathString
            if not prim.IsA(UsdGeom.Gprim) and not prim.HasAPI(UsdPhysics.CollisionAPI):
                continue
            bind_physics_material(prim, gmat)
            pc = PhysxSchema.PhysxCollisionAPI.Apply(prim)
            pc.CreateContactOffsetAttr(0.002)
            pc.CreateRestOffsetAttr(0.0)
            before = prim.GetAttribute("physics:approximation").Get() if prim.HasAttribute("physics:approximation") else None
            UsdPhysics.CollisionAPI.Apply(prim)
            UsdPhysics.MeshCollisionAPI.Apply(prim).CreateApproximationAttr().Set("convexDecomposition")
            cd = PhysxSchema.PhysxConvexDecompositionCollisionAPI.Apply(prim)
            cd.CreateMaxConvexHullsAttr().Set(64)
            cd.CreateHullVertexLimitAttr().Set(64)
            cd.CreateVoxelResolutionAttr().Set(800000)
            cd.CreateErrorPercentageAttr().Set(2.0)
            cd.CreateShrinkWrapAttr().Set(True)
            print(f"[B1] jaw collider {path} ({prim.GetTypeName()}): {before} -> convexDecomposition", flush=True)

    c = cfg["cube"]
    cube = world.scene.add(DynamicCuboid("/World/Cube", name="cube", position=np.array(c["pos"]),
                                         scale=np.array([c["size"]] * 3), mass=c["mass"],
                                         color=np.array([0.9, 0.05, 0.05])))
    cmat = make_physics_material(stage, "/World/Materials/cube", c["static_friction"], c["dynamic_friction"])
    bind_physics_material(cube.prim, cmat)
    pc = PhysxSchema.PhysxCollisionAPI.Apply(cube.prim)
    pc.CreateContactOffsetAttr(0.002)
    pc.CreateRestOffsetAttr(0.0)
    build_bin(world, cfg["bin"])

    robot = world.scene.add(SingleArticulation(root, name="so101"))
    return robot, cube, robot_path


# ---------------------------------------------------------------- ROS 2
class SimBridge(Node):
    def __init__(self):
        super().__init__("so101_isaac_bridge")
        self.pub_js = self.create_publisher(JointState, "/so101/joint_states", 10)
        self.pub_cube = self.create_publisher(PoseStamped, "/so101/sim/cube_pose", 10)
        self.pub_clock = self.create_publisher(Clock, "/clock", 10)  # nodes run with use_sim_time
        self.create_subscription(JointState, "/so101/joint_command", self.on_cmd, 10)
        self.create_service(Trigger, "/so101/sim/reset", self.on_reset)
        self.target = None  # dict name -> rad
        self.reset_requested = False
        self.n_cmd = 0

    def on_cmd(self, msg):
        if len(msg.name) != len(msg.position):
            self.get_logger().warn("joint_command: name/position length mismatch, ignored")
            return
        t = dict(self.target or {})
        for n, p in zip(msg.name, msg.position):
            if n in JOINTS and math.isfinite(p):
                t[n] = float(p)
        self.target = t
        self.n_cmd += 1

    def on_reset(self, req, res):
        self.reset_requested = True
        res.success = True
        res.message = "reset scheduled"
        return res


class Recorder:
    """Scene camera -> ffmpeg (H.264). Works headless through a Replicator render product."""

    def __init__(self, path, size):
        import subprocess
        import omni.replicator.core as rep
        w, h = (int(v) for v in size.split("x"))
        stage = omni.usd.get_context().get_stage()
        cam = UsdGeom.Camera.Define(stage, "/World/RecordCam")
        cam.CreateFocalLengthAttr(24.0)
        cam.CreateClippingRangeAttr(Gf.Vec2f(0.01, 100.0))
        eye, target = Gf.Vec3d(0.62, 0.42, 0.50), Gf.Vec3d(0.08, -0.04, 0.07)
        m = Gf.Matrix4d().SetLookAt(eye, target, Gf.Vec3d(0, 0, 1)).GetInverse()
        x = UsdGeom.Xformable(cam.GetPrim())
        x.ClearXformOpOrder()
        x.AddTransformOp().Set(m)
        self.rp = rep.create.render_product("/World/RecordCam", (w, h))
        self.ann = rep.AnnotatorRegistry.get_annotator("rgb")
        self.ann.attach([self.rp])
        self.w, self.h, self.n = w, h, 0
        self.proc = subprocess.Popen(
            ["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{w}x{h}",
             "-r", "30", "-i", "-", "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "20", path],
            stdin=subprocess.PIPE)
        print(f"[B1] recording to {path}", flush=True)

    def grab(self):
        d = self.ann.get_data()
        if d is None or getattr(d, "size", 0) == 0:
            return
        self.proc.stdin.write(np.ascontiguousarray(d[:, :, :3]).tobytes())
        self.n += 1

    def close(self):
        self.proc.stdin.close()
        self.proc.wait()
        print(f"[B1] recorded {self.n} frames", flush=True)


def main():
    world = World(stage_units_in_meters=1.0, physics_dt=cfg["physics"]["dt"], rendering_dt=1.0 / 60.0)
    robot, cube, robot_path = build_scene(world)
    world.reset()
    if not args.headless:  # demo view: whole arm, cube and bin in frame
        from isaacsim.core.utils.viewports import set_camera_view
        set_camera_view(eye=np.array([0.62, 0.42, 0.50]), target=np.array([0.08, -0.04, 0.07]))

    names = list(robot.dof_names)
    idx = {n: names.index(n) for n in JOINTS}
    order = np.array([idx[n] for n in JOINTS])
    lower = robot.dof_properties["lower"][order]
    upper = robot.dof_properties["upper"][order]
    print(f"[B1] articulation root={robot.prim_path} dofs={names}", flush=True)

    d = cfg["drives"]
    kps = np.zeros(robot.num_dof)
    kds = np.zeros(robot.num_dof)
    eff = np.zeros(robot.num_dof)
    for n in JOINTS:
        g = d["gripper"] if n == "gripper" else d["arm"]
        kps[idx[n]], kds[idx[n]], eff[idx[n]] = g["kp"], g["kd"], g["max_effort"]
    ctrl = robot.get_articulation_controller()
    ctrl.set_gains(kps, kds)
    ctrl.set_max_efforts(eff)

    def to_full(vec6):
        full = np.zeros(robot.num_dof)
        full[order] = vec6
        return full

    def do_reset():
        robot.set_joint_positions(to_full(HOME))
        robot.set_joint_velocities(np.zeros(robot.num_dof))
        robot.apply_action(ArticulationAction(joint_positions=to_full(HOME)))
        cube.set_world_pose(np.array(cfg["cube"]["pos"]), np.array([1.0, 0, 0, 0]))
        cube.set_linear_velocity(np.zeros(3))
        cube.set_angular_velocity(np.zeros(3))

    do_reset()

    if args.probe:
        stage = omni.usd.get_context().get_stage()
        from isaacsim.core.utils.xforms import get_world_pose
        for i in range(240):
            world.step(render=False)
        print("[B1] limits(deg):", {n: (round(math.degrees(lo), 1), round(math.degrees(hi), 1)) for n, lo, hi in zip(JOINTS, lower, upper)})
        sys.path.insert(0, str(REPO / "tools"))
        from so101_kinematics import SO101
        kin = SO101(args.urdf)
        kp_r, kd_r = ctrl.get_gains()
        print("[B1] gains readback kp:", np.round(kp_r[order], 3), "kd:", np.round(kd_r[order], 3),
              "max_effort:", np.round(ctrl.get_max_efforts()[order], 3), flush=True)
        tip = [p for p in (str(x.GetPath()) for x in Usd.PrimRange(stage.GetPrimAtPath(robot_path))) if p.endswith("/gripper_frame_link")]
        tests = [HOME, np.radians([0, 0, 0, 0, 0, 0]), np.radians([-26.4, 3.4, 23.2, 63.5, -23.5, 60.0]),
                 np.radians([-26.4, 3.4, 23.2, 63.5, -23.5, -10.0])]
        for q6 in tests:
            # tracking test: command only (no teleport), 2 s
            for _ in range(480):
                robot.apply_action(ArticulationAction(joint_positions=to_full(q6)))
                world.step(render=False)
            st = robot.get_joint_positions()[order]
            pos, _ = get_world_pose(tip[0])
            print(f"[B1] cmd={np.round(np.degrees(q6),1)} state={np.round(np.degrees(st),1)} "
                  f"effort={np.round(robot.get_measured_joint_efforts()[order],2)} tip={np.round(pos,4)} "
                  f"fk={np.round(kin.fk(q6[:5])[:3,3],4)} cube={np.round(cube.get_world_pose()[0],4)}", flush=True)
        if args.save_usd:
            omni.usd.get_context().save_as_stage(args.save_usd)
        simulation_app.close()
        return

    if args.save_usd:
        omni.usd.get_context().save_as_stage(args.save_usd)
        print(f"[B1] scene saved to {args.save_usd}", flush=True)

    recorder = Recorder(args.record, args.record_size) if args.record else None
    rclpy.init()
    node = SimBridge()
    target = HOME.copy()
    step = 0
    t0 = time.time()
    sim_t = 0.0
    dt = cfg["physics"]["dt"]
    print("[B1] running. topics: /so101/joint_states /so101/joint_command /so101/sim/cube_pose, srv /so101/sim/reset", flush=True)
    while simulation_app.is_running():
        rclpy.spin_once(node, timeout_sec=0.0)
        if node.reset_requested:
            node.reset_requested = False
            node.target = None
            target = HOME.copy()
            do_reset()
            node.get_logger().info("scene reset")
        if node.target:
            for n, v in node.target.items():
                target[JOINTS.index(n)] = v
            target = np.clip(target, lower, upper)
        robot.apply_action(ArticulationAction(joint_positions=to_full(target)))
        render = ((not args.headless) and step % 4 == 0) or (recorder is not None and step % 8 == 0)
        world.step(render=render)
        if recorder is not None and step % 8 == 0:  # 30 fps in sim time
            recorder.grab()
        if step % 2 == 0:  # 120 Hz sim clock
            c = Clock()
            c.clock.sec = int(sim_t)
            c.clock.nanosec = int((sim_t - int(sim_t)) * 1e9)
            node.pub_clock.publish(c)
        step += 1
        sim_t += dt
        if step % 4 == 0:  # 60 Hz
            now = Clock().clock
            now.sec, now.nanosec = int(sim_t), int((sim_t - int(sim_t)) * 1e9)
            js = JointState()
            js.header.stamp = now
            js.name = JOINTS
            js.position = robot.get_joint_positions()[order].tolist()
            js.velocity = robot.get_joint_velocities()[order].tolist()
            js.effort = robot.get_measured_joint_efforts()[order].tolist()
            node.pub_js.publish(js)
            p, q = cube.get_world_pose()
            ps = PoseStamped()
            ps.header.stamp = now
            ps.header.frame_id = "world"
            ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = map(float, p)
            ps.pose.orientation.w, ps.pose.orientation.x, ps.pose.orientation.y, ps.pose.orientation.z = map(float, q)
            node.pub_cube.publish(ps)
        if step % 2400 == 0:
            print(f"[B1] sim {sim_t:.1f}s wall {time.time()-t0:.1f}s cmds {node.n_cmd}", flush=True)
        if not args.no_realtime:  # ROS nodes interpolate on wall time, keep sim time in step
            lag = sim_t - (time.time() - t0)
            if lag > 0:
                time.sleep(lag)
        if args.duration and sim_t >= args.duration:
            break
    if recorder is not None:
        recorder.close()
    node.destroy_node()
    rclpy.shutdown()
    simulation_app.close()


if __name__ == "__main__":
    main()
