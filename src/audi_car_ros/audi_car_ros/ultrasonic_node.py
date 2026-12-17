from sensor_msgs.msg import Range
from audi_car_ros.protocol import ArduinoId, SensorId, US_SENSOR_IDS, US_TOPIC_NAMES, decode_us
from audi_car_ros.sensor_base import SensorNodeBase, spin_node


class UltrasonicNode(SensorNodeBase):
    def __init__(self):
        super().__init__('ultrasonic_node', int(ArduinoId.FRONT_US))
        self._range_publishers = {}
        self.declare_parameter('range_min_m', 0.02)
        self.declare_parameter('range_max_m', 4.0)
        self.declare_parameter('field_of_view_rad', 0.26)

    def handle_frame(self, frame):
        if frame.identifier not in US_SENSOR_IDS:
            return
        sensor = SensorId(frame.identifier)
        topic = f'/ultrasonic/{US_TOPIC_NAMES[sensor]}'
        publisher = self._range_publishers.get(topic)
        if publisher is None:
            publisher = self.create_publisher(Range, topic, 10)
            self._range_publishers[topic] = publisher
        msg = Range()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = f'{self.frame_id}_ultrasonic_{US_TOPIC_NAMES[sensor]}'
        msg.radiation_type = Range.ULTRASOUND
        msg.field_of_view = float(self.get_parameter('field_of_view_rad').value)
        msg.min_range = float(self.get_parameter('range_min_m').value)
        msg.max_range = float(self.get_parameter('range_max_m').value)
        msg.range = decode_us(frame.payload) / 100.0
        publisher.publish(msg)


def main(args=None):
    spin_node(UltrasonicNode, args)
