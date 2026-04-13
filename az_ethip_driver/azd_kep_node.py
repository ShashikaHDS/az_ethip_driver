#!/usr/bin/env python3
"""
AZD-KEP EtherNet/IP ROS2 Driver Node
======================================
Topics:
  ~/joint_state  (sensor_msgs/JointState)  – position (rad), velocity (rad/s)
  ~/position     (std_msgs/Float64)        – feedback position in steps
  ~/velocity     (std_msgs/Float64)        – feedback speed in Hz
  ~/alarm        (std_msgs/Float64)        – alarm code (0=OK)
  ~/cmd_vel      (std_msgs/Float64) [sub]  – velocity command in Hz

Services:
  ~/move_absolute, ~/move_incremental, ~/move_velocity
  ~/home, ~/stop, ~/reset_alarm, ~/get_status, ~/set_excitation
"""
import math
import rclpy
from rclpy.node import Node
from rclpy.callback_groups import ReentrantCallbackGroup
from std_msgs.msg import Float64
from std_srvs.srv import Trigger, SetBool
from sensor_msgs.msg import JointState

from az_ethip_driver.azd_kep_ethip import AZDKEPDriver, OperationType
from az_ethip_driver.srv import MoveAbsolute, MoveIncremental, MoveVelocity, GetStatus


class AZDKEPNode(Node):
    def __init__(self):
        super().__init__("azd_kep_node")

        self.declare_parameter("ip_address", "192.168.1.242")
        self.declare_parameter("status_rate", 20.0)
        self.declare_parameter("joint_name", "az_motor_joint")
        self.declare_parameter("steps_per_revolution", 10000)
        self.declare_parameter("default_speed", 1000)
        self.declare_parameter("default_accel", 1000000)
        self.declare_parameter("default_decel", 1000000)
        self.declare_parameter("cmd_vel_mode", True)

        ip = self.get_parameter("ip_address").value
        self.steps_per_rev = self.get_parameter("steps_per_revolution").value
        self.default_speed = self.get_parameter("default_speed").value
        self.default_accel = self.get_parameter("default_accel").value
        self.default_decel = self.get_parameter("default_decel").value

        self.driver = AZDKEPDriver(ip_address=ip)
        try:
            self.driver.connect()
            self.get_logger().info(f"Connected to AZD-KEP at {ip}")
        except Exception as e:
            self.get_logger().error(f"Connection failed: {e}")
            raise

        cb = ReentrantCallbackGroup()

        # Publishers
        self.joint_pub = self.create_publisher(JointState, "~/joint_state", 10)
        self.pos_pub = self.create_publisher(Float64, "~/position", 10)
        self.vel_pub = self.create_publisher(Float64, "~/velocity", 10)
        self.alm_pub = self.create_publisher(Float64, "~/alarm", 10)

        # Timer
        rate = self.get_parameter("status_rate").value
        if rate > 0:
            self.create_timer(1.0 / rate, self._status_cb)

        # Subscriber
        if self.get_parameter("cmd_vel_mode").value:
            self.create_subscription(Float64, "~/cmd_vel", self._cmd_vel_cb, 10)

        # Services
        self.create_service(MoveAbsolute, "~/move_absolute", self._srv_move_abs, callback_group=cb)
        self.create_service(MoveIncremental, "~/move_incremental", self._srv_move_inc, callback_group=cb)
        self.create_service(MoveVelocity, "~/move_velocity", self._srv_move_vel, callback_group=cb)
        self.create_service(Trigger, "~/home", self._srv_home, callback_group=cb)
        self.create_service(Trigger, "~/stop", self._srv_stop, callback_group=cb)
        self.create_service(Trigger, "~/reset_alarm", self._srv_alarm, callback_group=cb)
        self.create_service(GetStatus, "~/get_status", self._srv_status, callback_group=cb)
        self.create_service(SetBool, "~/set_excitation", self._srv_excite, callback_group=cb)

        self.get_logger().info("AZD-KEP EtherNet/IP node ready")

    def _status_cb(self):
        try:
            s = self.driver.read_status()
            self.pos_pub.publish(Float64(data=float(s.feedback_position)))
            self.vel_pub.publish(Float64(data=float(s.feedback_speed_hz)))
            self.alm_pub.publish(Float64(data=float(s.present_alarm)))

            js = JointState()
            js.header.stamp = self.get_clock().now().to_msg()
            js.name = [self.get_parameter("joint_name").value]
            js.position = [(s.feedback_position / self.steps_per_rev) * 2.0 * math.pi]
            js.velocity = [(s.feedback_speed_hz / self.steps_per_rev) * 2.0 * math.pi]
            self.joint_pub.publish(js)
        except Exception as e:
            self.get_logger().warn(f"Status error: {e}", throttle_duration_sec=5.0)

    def _cmd_vel_cb(self, msg: Float64):
        try:
            speed = int(msg.data)
            if speed == 0:
                self.driver.stop()
            else:
                self.driver.move_velocity(speed, self.default_accel)
        except Exception as e:
            self.get_logger().warn(f"cmd_vel error: {e}")

    def _srv_move_abs(self, req, res):
        try:
            self.driver.move_absolute(
                req.position,
                req.speed if req.speed > 0 else self.default_speed,
                req.accel if req.accel > 0 else self.default_accel,
                req.decel if req.decel > 0 else self.default_decel,
                req.blocking,
                req.timeout if req.timeout > 0 else 30.0)
            res.success = True
            res.message = f"Absolute move to {req.position}"
        except Exception as e:
            res.success, res.message = False, str(e)
        return res

    def _srv_move_inc(self, req, res):
        try:
            self.driver.move_incremental(
                req.distance,
                req.speed if req.speed > 0 else self.default_speed,
                req.accel if req.accel > 0 else self.default_accel,
                req.decel if req.decel > 0 else self.default_decel,
                req.blocking,
                req.timeout if req.timeout > 0 else 30.0)
            res.success = True
            res.message = f"Incremental move {req.distance}"
        except Exception as e:
            res.success, res.message = False, str(e)
        return res

    def _srv_move_vel(self, req, res):
        try:
            self.driver.move_velocity(req.speed, req.accel if req.accel > 0 else self.default_accel)
            res.success, res.message = True, f"Velocity: {req.speed} Hz"
        except Exception as e:
            res.success, res.message = False, str(e)
        return res

    def _srv_home(self, req, res):
        try:
            ok = self.driver.execute_home(blocking=True, timeout=30.0)
            res.success, res.message = ok, "Homing complete" if ok else "Timeout"
        except Exception as e:
            res.success, res.message = False, str(e)
        return res

    def _srv_stop(self, req, res):
        try:
            self.driver.stop()
            res.success, res.message = True, "Stopped"
        except Exception as e:
            res.success, res.message = False, str(e)
        return res

    def _srv_alarm(self, req, res):
        try:
            self.driver.reset_alarm()
            res.success, res.message = True, "Alarm reset"
        except Exception as e:
            res.success, res.message = False, str(e)
        return res

    def _srv_status(self, req, res):
        try:
            s = self.driver.read_status()
            res.success = True
            res.ready = s.ready
            res.moving = s.moving
            res.in_position = s.in_position
            res.alarm_active = s.alarm_active
            res.home_complete = s.home_complete
            res.torque_limit = s.torque_limit
            res.command_position = s.command_position
            res.feedback_position = s.feedback_position
            res.command_speed_hz = s.feedback_speed_hz
            res.alarm_code = s.present_alarm
            res.driver_temp = float(s.monitor_0) * 0.1
            res.motor_temp = float(s.monitor_1) * 0.1
        except Exception as e:
            res.success = False
        return res

    def _srv_excite(self, req, res):
        try:
            if req.data:
                self.driver.set_excitation_on()
                res.message = "Excitation ON"
            else:
                self.driver.set_motor_free()
                res.message = "Motor FREE"
            res.success = True
        except Exception as e:
            res.success, res.message = False, str(e)
        return res

    def destroy_node(self):
        try:
            self.driver.stop()
            self.driver.disconnect()
        except Exception:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = AZDKEPNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()
