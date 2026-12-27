import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.executors import ExternalShutdownException
from px4_msgs.msg import VehicleOdometry, BatteryStatus, VehicleStatus

def ned_to_enu(vector):
    return [vector[1], vector[0], -vector[2]]

class TelemetryNode(Node):
    def __init__(self):
        super().__init__("telemetry")
        self.first_timestamp = None
        self.battery_voltage = float("nan")
        self.battery_remaining = float("nan")
        self.arming_state = float("nan")
        self.nav_state = float("nan")
        self.message_count = 0
        self.data_file = open("telemetry.csv", 'w')
        self.data_file.write(f"time,east,north,up,v_east,v_north,v_up,battery_voltage,battery_remaining,arming_state,nav_state\n")
        self.create_subscription(VehicleOdometry, '/fmu/out/vehicle_odometry', self.odometry_callback, qos_profile_sensor_data)
        self.create_subscription(BatteryStatus, '/fmu/out/battery_status_v1', self.battery_callback, qos_profile_sensor_data)
        self.create_subscription(VehicleStatus, '/fmu/out/vehicle_status_v4', self.status_callback, qos_profile_sensor_data)
        print("Telemetry node is running")

    def odometry_callback(self, msg):
        if self.first_timestamp == None:
            self.first_timestamp = msg.timestamp
        elapsed_time = (msg.timestamp - self.first_timestamp) / 1000000
        position_enu = ned_to_enu(msg.position)
        velocity_enu = ned_to_enu(msg.velocity)
        self.data_file.write(f"{elapsed_time:.3f},{position_enu[0]:.2f},{position_enu[1]:.2f},{position_enu[2]:.2f},{velocity_enu[0]:.2f},{velocity_enu[1]:.2f},{velocity_enu[2]:.2f},{self.battery_voltage:.2f},{self.battery_remaining:.2f},{self.arming_state},{self.nav_state}\n")
        self.message_count = self.message_count + 1
        if self.message_count % 100 == 0:
            print(f"Position: East: {position_enu[0]:.2f}  North: {position_enu[1]:.2f}  Up: {position_enu[2]:.2f} m")
            print(f"Velocity: East: {velocity_enu[0]:.2f}  North: {velocity_enu[1]:.2f}  Up: {velocity_enu[2]:.2f} m/s")

    def battery_callback(self, msg):
        self.battery_voltage = msg.voltage_v
        self.battery_remaining = msg.remaining
        print(f"Battery: {msg.voltage_v:.2f} V, {msg.remaining*100:.0f}% remaining")

    def status_callback(self, msg):
        self.arming_state = msg.arming_state
        self.nav_state = msg.nav_state

def main():
    rclpy.init()
    node = TelemetryNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    node.data_file.close()
    rclpy.try_shutdown()
    print("Node stopped")