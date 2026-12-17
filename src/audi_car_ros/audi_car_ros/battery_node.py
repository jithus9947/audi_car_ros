from sensor_msgs.msg import BatteryState
from std_msgs.msg import Float32
from audi_car_ros.protocol import ArduinoId, SensorId, VOLTAGE_SENSOR_IDS, VOLTAGE_TOPIC_NAMES, decode_voltage
from audi_car_ros.sensor_base import SensorNodeBase, spin_node


# This car's 2S actuator pack goes straight to the ESC, not to the measurement board, so the
# board's actuator channels are floating inputs. Only the 6S system pack is published.
ACTUATOR_CHANNELS = (SensorId.VOLT_ACTUATOR, SensorId.VOLT_ACTUATOR_CELL1, SensorId.VOLT_ACTUATOR_CELL2)


class BatteryNode(SensorNodeBase):
    def __init__(self):
        super().__init__('battery_node', int(ArduinoId.CENTER_MEASUREMENT))
        self._voltage_publishers = {}
        self._battery = self.create_publisher(BatteryState, '/battery/state', 10)

    def handle_frame(self, frame):
        if frame.identifier not in VOLTAGE_SENSOR_IDS:
            return
        sensor = SensorId(frame.identifier)
        if sensor in ACTUATOR_CHANNELS:
            return
        volts = decode_voltage(frame.payload) / 1000.0
        topic = f'/battery/{VOLTAGE_TOPIC_NAMES[sensor]}_voltage'
        publisher = self._voltage_publishers.get(topic)
        if publisher is None:
            publisher = self.create_publisher(Float32, topic, 10)
            self._voltage_publishers[topic] = publisher
        publisher.publish(Float32(data=volts))
        # Voltage only: no fabricated current, percentage, or cell aggregation.
        if sensor == SensorId.VOLT_SENSORS:
            msg = BatteryState(); msg.header.stamp = self.get_clock().now().to_msg(); msg.voltage = volts
            self._battery.publish(msg)


def main(args=None):
    spin_node(BatteryNode, args)
