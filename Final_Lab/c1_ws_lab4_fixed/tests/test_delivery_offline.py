"""Run with python3 -m unittest discover -s tests -v. Requires numpy and PyYAML."""

import importlib
import math
from pathlib import Path
import sys
import unittest
import xml.etree.ElementTree as ET

import yaml

import fake_ros as ros


ROOT = Path(__file__).resolve().parents[1]
ros.install()
sys.path.insert(0, str(ROOT / 'src/rosbot_arm'))
sys.path.insert(0, str(ROOT / 'src/nav_manager'))
ik_module = importlib.import_module('rosbot_arm.ik_node')
control_module = importlib.import_module('rosbot_arm.arm_control')
manager_module = importlib.import_module('nav_manager.nav_manager')


class Robot:
    def __init__(self, world):
        self.world = world
        self.positions = {joint: 500 for joint in (1, 2, 3, 4, 5, 10)}
        self.epoch = 0
        self.stops = 0
        self.freeze_arm = False
        self.missing_joint = None
        self.reads = []
        world.subscribers['ros_robot_controller/bus_servo/set_state'] = [self.command]
        world.services['ros_robot_controller/bus_servo/get_state'] = (ros.GetBusServoState, self.read)

    def command(self, message):
        if any(state.stop for state in message.state):
            self.epoch += 1
            self.stops += 1
            return
        epoch = self.epoch
        targets = {state.present_id[1]: state.position[1] for state in message.state}

        def reached():
            if epoch != self.epoch:
                return
            for joint, target in targets.items():
                if joint == 10:
                    # The held block stops the gripper before its commanded pulse.
                    self.positions[joint] = max(target, 330)
                elif not self.freeze_arm:
                    self.positions[joint] = target
        self.world.later(message.duration, reached)

    def read(self, request, response):
        self.reads.append((self.world.now, dict(self.positions)))
        response.success = True
        for command in request.cmd:
            pulse = [] if command.id == self.missing_joint else [self.positions[command.id]]
            response.state.append(ros.BusServoState(position=pulse))
        return response


class DeliveryTest(unittest.TestCase):
    def setUp(self):
        self.world = ros.reset()
        ik_module.time = manager_module.time = self.world
        self.world.parameters['nav_manager'] = {'goal_position': [1., 2., 90.]}
        self.robot = Robot(self.world)
        self.controller = control_module.ArmControl()
        self.arm = ik_module.IKNode()
        self.nav_status = 4

        async def navigate(handle):
            await self.arm.pause(0.5)
            if handle.is_cancel_requested:
                handle.canceled()
            elif self.nav_status == 4:
                handle.succeed()
            else:
                handle.abort()
            return ros.NavigateToPose.Result()
        self.navigation = ros.ActionServer(None, ros.NavigateToPose, 'navigate_to_pose', navigate,
                                           cancel_callback=lambda handle: ros.CancelResponse.ACCEPT)

    def run_delivery(self):
        manager = manager_module.NavManager()
        self.world.run_until(lambda: manager.finished)
        return manager

    def direct_pick(self, target=None):
        client = ros.ActionClient(None, ros.Pick, 'pick')
        future = client.send_goal_async(ros.Pick.Goal(
            target=target or ros.Point(x=.2, y=0., z=.015)))
        self.world.run_until(future.done)
        return future.result()

    def arm_commands(self):
        return [msg for _, topic, msg in self.world.published if topic == 'forward_topic']

    def test_full_delivery_uses_actual_manager_arm_controller_and_solver(self):
        manager = self.run_delivery()
        self.assertEqual(manager.state, manager_module.State.DONE)
        self.assertEqual(len(self.navigation.requests), 1)
        pose = self.navigation.requests[0][1].pose
        self.assertEqual(pose.header.frame_id, 'map')
        self.assertEqual((pose.pose.position.x, pose.pose.position.y), (1., 2.))
        self.assertAlmostEqual(pose.pose.orientation.z, math.sqrt(.5))
        self.assertAlmostEqual(pose.pose.orientation.w, math.sqrt(.5))
        self.assertEqual([h.status for h in self.arm.pick_server.handles], [4])
        self.assertEqual([h.status for h in self.arm.place_server.handles], [4])
        nav_started = self.navigation.requests[0][0]
        stow = self.arm.arm_move(self.arm.params['stow_pose'])
        before_nav = [positions for stamp, positions in self.robot.reads if stamp <= nav_started][-1]
        self.assertEqual([before_nav[j] for j in stow.ids], stow.pulses)
        self.assertEqual([self.robot.positions[j] for j in stow.ids], stow.pulses)
        grip = [msg.pulse for _, topic, msg in self.world.published if topic == 'gripper_topic']
        self.assertEqual(grip, [600, 300, 600])

    def test_invalid_pick_is_rejected_before_movement(self):
        self.world.parameters['nav_manager']['block_position'] = [20., 0., 0.]
        manager = self.run_delivery()
        self.assertEqual(manager.state, manager_module.State.FAILED)
        self.assertFalse(self.navigation.requests)
        self.assertFalse(self.arm_commands())

    def test_invalid_stow_prevents_all_movement_and_navigation(self):
        self.arm.params['stow_pose'] = [.1, 0., .24, 0., -45.]
        manager = self.run_delivery()
        self.assertEqual(manager.state, manager_module.State.FAILED)
        self.assertFalse(self.arm_commands())
        self.assertFalse(self.navigation.requests)

    def test_joint_stall_aborts_and_sends_stop(self):
        self.robot.freeze_arm = True
        manager = self.run_delivery()
        self.assertEqual(manager.state, manager_module.State.FAILED)
        self.assertGreater(self.robot.stops, 0)
        self.assertFalse(self.navigation.requests)

    def test_missing_joint_read_aborts_before_first_command(self):
        self.robot.missing_joint = 3
        manager = self.run_delivery()
        self.assertEqual(manager.state, manager_module.State.FAILED)
        self.assertFalse(self.arm_commands())

    def test_navigation_failure_holds_block_and_skips_place(self):
        self.nav_status = 6
        manager = self.run_delivery()
        self.assertEqual(manager.state, manager_module.State.FAILED)
        self.assertFalse(self.arm.place_server.requests)
        self.assertEqual(self.robot.positions[10], 330)

    def test_missing_goal_fails_without_motion(self):
        self.world.parameters['nav_manager'] = {}
        manager = self.run_delivery()
        self.assertEqual(manager.state, manager_module.State.FAILED)
        self.assertFalse(self.arm.pick_server.requests)

    def test_nan_and_wrong_length_goal_fail_without_motion(self):
        for goal in ([1., 2.], [math.nan, 2., 90.]):
            self.world.parameters['nav_manager']['goal_position'] = goal
            manager = self.run_delivery()
            self.assertEqual(manager.state, manager_module.State.FAILED)
        self.assertFalse(self.arm.pick_server.requests)

    def test_missing_action_server_times_out_before_pick(self):
        del self.world.actions['navigate_to_pose']
        manager = self.run_delivery()
        self.assertEqual(manager.state, manager_module.State.FAILED)
        self.assertFalse(self.arm.pick_server.requests)

    def test_missing_controller_commands_times_out(self):
        self.world.subscribers['forward_topic'] = []
        manager = self.run_delivery()
        self.assertEqual(manager.state, manager_module.State.FAILED)
        self.assertFalse(self.navigation.requests)

    def test_simultaneous_pick_place_rejects_second_request(self):
        handle = self.direct_pick()
        client = ros.ActionClient(None, ros.Place, 'place')
        second = client.send_goal_async(ros.Place.Goal(target=ros.Point(x=.2, z=.05)))
        self.world.run_until(second.done)
        self.assertFalse(second.result().accepted)
        self.world.run_until(handle.completed.done)
        self.assertEqual(handle.completed.result().status, 4)
        self.assertFalse(self.arm.arm_busy)

    def test_cancel_stops_motion_and_releases_arm_reservation(self):
        handle = self.direct_pick()
        self.world.run_until(lambda: bool(self.arm_commands()))
        handle.cancel_goal_async()
        self.world.run_until(handle.completed.done)
        self.assertEqual(handle.completed.result().status, 5)
        self.assertFalse(handle.completed.result().result.success)
        self.assertGreater(self.robot.stops, 0)
        self.assertFalse(self.arm.arm_busy)

    def test_action_timeout_cancels_arm(self):
        self.world.parameters['nav_manager']['arm_timeout'] = .5
        manager = self.run_delivery()
        self.assertEqual(manager.state, manager_module.State.FAILED)
        self.assertFalse(self.navigation.requests)
        self.assertFalse(self.arm.arm_busy)
        self.assertEqual(self.arm.pick_server.handles[0].status, 5)

    def test_late_acceptance_after_timeout_is_canceled(self):
        self.world.parameters['nav_manager']['arm_timeout'] = .1
        manager = manager_module.NavManager()
        manager.pick_client.response_delay = .4
        self.world.run_until(lambda: manager.finished)
        self.assertEqual(manager.state, manager_module.State.FAILED)
        self.assertFalse(self.navigation.requests)
        self.assertEqual(self.arm.pick_server.handles[0].status, 5)

    def test_service_read_yields_and_has_a_timeout(self):
        async def never_replies(request, response):
            await ros.Future()
        self.world.services['ros_robot_controller/bus_servo/get_state'] = (
            ros.GetBusServoState, never_replies)
        client = ros.ServiceClient('get_angles')
        future = client.call_async(ros.GetAngles.Request())
        self.controller.forwardPose(ros.ForwardPos(ids=[1], pulses=[520], duration=.1))
        self.world.run_until(future.done, timeout=6)
        self.assertEqual(future.result().ids, [])
        self.assertEqual(self.robot.positions[1], 520)

    def test_failed_stow_never_starts_navigation(self):
        original = self.robot.command

        def freeze_only_stow(message):
            target = {state.present_id[1]: state.position[1]
                      for state in message.state if state.position}
            stow = self.arm.arm_move(self.arm.params['stow_pose'])
            if target == dict(zip(stow.ids, stow.pulses)):
                self.robot.freeze_arm = True
            original(message)

        self.world.subscribers['ros_robot_controller/bus_servo/set_state'] = [freeze_only_stow]
        manager = self.run_delivery()
        self.assertEqual(manager.state, manager_module.State.FAILED)
        self.assertFalse(self.navigation.requests)
        self.assertGreater(self.robot.stops, 0)

    def test_shutdown_during_action_aborts_and_stops(self):
        handle = self.direct_pick()
        self.world.run_until(lambda: bool(self.arm_commands()))
        self.arm.shutting_down = True
        self.world.run_until(handle.completed.done)
        self.assertEqual(handle.completed.result().status, 6)
        self.assertGreater(self.robot.stops, 0)
        self.assertFalse(self.arm.arm_busy)

    def test_stalled_navigation_is_canceled_by_manager_timeout(self):
        async def navigation_waits_for_cancel(handle):
            while not handle.is_cancel_requested:
                await self.arm.pause(.1)
            handle.canceled()
            return ros.NavigateToPose.Result()

        self.navigation.execute = navigation_waits_for_cancel
        self.world.parameters['nav_manager']['navigation_timeout'] = .4
        manager = self.run_delivery()
        self.assertEqual(manager.state, manager_module.State.FAILED)
        self.assertEqual(self.navigation.handles[0].status, 5)
        self.assertFalse(self.arm.place_server.requests)

    def test_operator_stop_during_navigation_cancels_goal(self):
        manager = manager_module.NavManager()
        self.world.run_until(lambda: bool(self.navigation.handles))
        manager.fail('Operator requested stop')
        self.world.run_until(lambda: manager.finished)
        self.assertEqual(self.navigation.handles[0].status, 5)
        self.assertFalse(self.arm.place_server.requests)

    def test_manual_ik_entry_point_remains_available(self):
        self.arm.inversePosCallback(ros.InversePos(x=.3, z=.2, pitch=-45., duration=1.))
        self.assertEqual(len(self.arm_commands()), 1)
        self.arm.arm_busy = True
        self.arm.inversePosCallback(ros.InversePos(x=.3, z=.2, pitch=-45., duration=1.))
        self.assertEqual(len(self.arm_commands()), 1)

    def test_side_handover_waits_before_releasing(self):
        self.arm.params.update(side_approach=.05, target_pitch=0.,
                               stow_pose=[.32, 0., .22, 0., 0.])
        for x, z, retracts in ((.36, .22, True), (.31, .12, True), (.31, .32, False),
                               (.37, .12, True), (.37, .32, True), (.33, .22, False)):
            stages = [stage for stage, _ in
                      self.arm.arm_commands(ros.Point(x=x, y=0., z=z), ik_module.Place)]
            expected = ['target', 'hold', 'release', 'let_go']
            self.assertEqual(stages, expected + (['retract'] if retracts else []) + ['stow'])
        client = ros.ActionClient(None, ros.Place, 'place')
        started = self.world.now
        future = client.send_goal_async(ros.Place.Goal(target=ros.Point(x=.36, y=0., z=.22)))
        self.world.run_until(future.done)
        self.world.run_until(future.result().completed.done)
        self.assertEqual(future.result().completed.result().status, 4)
        opened = [stamp for stamp, topic, _ in self.world.published if topic == 'gripper_topic']
        self.assertEqual(len(opened), 1)
        # 2 s move to the glove, then the 3 s hold
        self.assertGreaterEqual(opened[0] - started, 5.0)

    def test_arm_limit_and_bad_message_handling(self):
        self.controller.forwardPose(ros.ForwardPos(ids=[2], pulses=[1000], duration=1.))
        msg = self.world.published[-1][2]
        self.assertEqual(msg.state[0].position, [1, 775])
        count = len(self.world.published)
        self.controller.forwardPose(ros.ForwardPos(ids=[1, 2], pulses=[500], duration=1.))
        self.assertEqual(count, len(self.world.published))


class PackagingTest(unittest.TestCase):
    def test_action_definitions_match_the_client_fields(self):
        for action in ('Pick', 'Place'):
            sections = (ROOT / f'src/tutorial_interfaces/action/{action}.action').read_text().split('---')
            self.assertEqual(len(sections), 3)
            self.assertIn('geometry_msgs/Point target', sections[0])
            self.assertIn('bool success', sections[1])
            self.assertIn('string stage', sections[2])
            self.assertIn(f'"action/{action}.action"', (ROOT / 'src/tutorial_interfaces/CMakeLists.txt').read_text())

    def test_yaml_bt_and_package_names(self):
        config = yaml.safe_load((ROOT / 'src/rosbot_nav/params/nav2_params.yaml').read_text())
        controller = config['controller_server']['ros__parameters']['FollowPath']
        self.assertFalse(controller['use_rotate_to_heading'])
        self.assertTrue(controller['allow_reversing'])
        self.assertEqual(controller['desired_linear_vel'], .2)
        self.assertIn('/SmacPlannerHybrid', config['planner_server']['ros__parameters']['GridBased']['plugin'])
        self.assertEqual(config['local_costmap']['local_costmap']['ros__parameters']['robot_radius'],
                         config['global_costmap']['global_costmap']['ros__parameters']['robot_radius'])
        tree = ET.parse(ROOT / 'src/nav_manager/config/ackermann_nav.xml')
        self.assertFalse(list(tree.iter('Spin')))
        self.assertTrue(list(tree.iter('BackUp')))
        names = [ET.parse(p).getroot().findtext('name') for p in (ROOT / 'src').glob('*/package.xml')]
        self.assertEqual(len(names), len(set(names)))


if __name__ == '__main__':
    unittest.main()
