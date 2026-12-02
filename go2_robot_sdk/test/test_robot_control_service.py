import unittest

from go2_robot_sdk.application.services.robot_control_service import (
    RobotControlService,
)


class FakeController:
    def __init__(self):
        self.moves = []
        self.stops = []

    def send_movement_command(self, robot_id, x, y, z):
        self.moves.append((robot_id, x, y, z))

    def send_stop_command(self, robot_id):
        self.stops.append(robot_id)


class RobotControlServiceTest(unittest.TestCase):
    def setUp(self):
        self.controller = FakeController()
        self.service = RobotControlService(self.controller)

    def test_first_zero_does_not_send_repeated_stop(self):
        self.service.handle_cmd_vel(0.0, 0.0, 0.0, "0")
        self.service.handle_cmd_vel(0.0, 0.0, 0.0, "0")

        self.assertEqual([], self.controller.moves)
        self.assertEqual([], self.controller.stops)

    def test_motion_to_zero_sends_one_explicit_stop(self):
        self.service.handle_cmd_vel(0.3, 0.0, 0.2, "0")
        self.service.handle_cmd_vel(0.0, 0.0, 0.0, "0")
        self.service.handle_cmd_vel(0.0, 0.0, 0.0, "0")

        self.assertEqual([("0", 0.3, 0.0, 0.2)], self.controller.moves)
        self.assertEqual(["0"], self.controller.stops)

    def test_each_new_motion_period_can_be_stopped(self):
        for _ in range(2):
            self.service.handle_cmd_vel(0.2, 0.0, 0.0, "0")
            self.service.handle_cmd_vel(0.0, 0.0, 0.0, "0")

        self.assertEqual(2, len(self.controller.moves))
        self.assertEqual(["0", "0"], self.controller.stops)


if __name__ == "__main__":
    unittest.main()
