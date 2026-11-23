"""Native wheel and air drives for a shared scene_002 workcell."""

import math
from pathlib import Path

import numpy as np

from .controllers import DifferentialController, FlightController, WheelRateLimiter
from .geometry import yaw_from_quaternion


ROOT = Path('/home/dataset-assist-0/assets')
CARTER = ROOT / 'derived_robot_models/carter/carter_v1.usd'
CRAZYFLIE = ROOT / 'isaac_robots/crazyflie/cf2x.usd'

GROUND_STARTS = {
    'G1': (-2.25, -1.25, .18),
    'G2': (2.45, 1.55, -math.pi / 2),
    'G3': (-.65, -2.37, 0.),
    'G4': (-2.25, 1.25, 0.),
    'G5': (-.45, 2.3, -.3),
}
AIR_STARTS = {
    'U1': (-2.4, -1.36, 2.55),
    'U2': (-2.1, 1.0, 3.2),
    'U3': (-.8, -1.9, 3.45),
    'U4': (.75, 1.8, 3.15),
    'U5': (2.2, .6, 3.85),
}
SUPPORT_GOALS = {
    'G4': (-1.4, 1.25), 'G5': (1.0, 2.0),
    'U2': (-1.0, 1.3, 3.2), 'U3': (-.15, -1.73, 3.45),
    'U4': (1.5, 1.85, 3.15), 'U5': (2.5, 1.2, 3.85),
}


class JointMobileFleet:
    def __init__(self, stage, world):
        from isaacsim.core.prims import RigidPrim, SingleArticulation
        from isaacsim.core.utils.stage import add_reference_to_stage
        from isaacsim.core.utils.types import ArticulationAction
        from pxr import PhysxSchema, UsdPhysics

        self.robots, self.bodies, self.goals = {}, {}, {}
        self.wheels, self.drives, self.limiters = {}, {}, {}
        self.action = ArticulationAction
        for actor, start in (GROUND_STARTS | AIR_STARTS).items():
            ground = actor in GROUND_STARTS
            asset = CARTER if ground else CRAZYFLIE
            if ground and not asset.is_file():
                asset = ROOT / 'isaac_robots/carter/carter_v1.usd'
            path = '/World/JointFleet/' + actor
            prim = add_reference_to_stage(str(asset), path)
            yaw = start[2] if ground else 0.
            position = np.array([*start[:2], .294] if ground else start)
            self.robots[actor] = world.scene.add(SingleArticulation(
                path, name=actor, position=position,
                orientation=np.array([np.cos(yaw / 2), 0., 0., np.sin(yaw / 2)]),
            ))
            self.goals[actor] = position
            if ground:
                solver = PhysxSchema.PhysxArticulationAPI.Apply(prim)
                solver.CreateSolverPositionIterationCountAttr(32)
                solver.CreateSolverVelocityIterationCountAttr(8)
                self.drives[actor] = DifferentialController(
                    wheel_radius=.24, wheel_base=.6284, max_speed=.49, tolerance=.095,
                )
                self.limiters[actor] = WheelRateLimiter(4.)
            else:
                self.bodies[actor] = world.scene.add(
                    RigidPrim(prim_paths_expr=path + '/body', name=actor + '_body')
                )
                self.drives[actor] = FlightController(.0282, max_speed=1.1)
            for child in stage.Traverse():
                if not str(child.GetPath()).startswith(path + '/'):
                    continue
                if child.HasAPI(UsdPhysics.RigidBodyAPI):
                    body = PhysxSchema.PhysxRigidBodyAPI.Apply(child)
                    body.CreateLinearDampingAttr(.02)
                    body.CreateAngularDampingAttr(.02)
                if ground and child.IsA(UsdPhysics.RevoluteJoint) and child.GetName() in ('left_wheel', 'right_wheel'):
                    UsdPhysics.DriveAPI.Apply(child, 'angular').CreateMaxForceAttr(40.)

    def initialize(self):
        for actor in GROUND_STARTS:
            robot = self.robots[actor]
            indices = [robot.get_dof_index(name) for name in ('left_wheel', 'right_wheel')]
            self.wheels[actor] = np.array(indices)
            damping = np.zeros(robot.num_dof)
            damping[indices] = 120.
            robot.get_articulation_controller().set_gains(kps=np.zeros(robot.num_dof), kds=damping)

    def position(self, actor):
        return self.robots[actor].get_world_pose()[0]

    def set_goal(self, actor, point):
        self.goals[actor] = np.array(point, dtype=float)

    def reached(self, actor, tolerance=.16):
        dimensions = 2 if actor in GROUND_STARTS else 3
        return math.dist(self.position(actor)[:dimensions], self.goals[actor][:dimensions]) < tolerance

    def control(self, dt):
        for actor, robot in self.robots.items():
            position, orientation = robot.get_world_pose()
            point = self.goals[actor]
            if actor in GROUND_STARTS:
                rate = self.drives[actor].command(position, yaw_from_quaternion(orientation), point)
                rate = self.limiters[actor].command(rate, dt)
                robot.apply_action(self.action(
                    joint_velocities=np.array(rate), joint_indices=self.wheels[actor],
                ))
            else:
                force, torque = self.drives[actor].command(
                    position, orientation, robot.get_linear_velocity(), robot.get_angular_velocity(), point,
                )
                self.bodies[actor].apply_forces_and_torques_at_pos(
                    forces=force.astype('float32')[None], torques=torque.astype('float32')[None], is_global=False,
                )
