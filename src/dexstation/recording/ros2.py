"""Optional ROS 2 subscribers using the controller's configured ROS environment."""
from threading import Thread

from dexstation.topics import TopicSample


class RosSubscriptions:
    def __init__(self, streams, topics, enqueue):
        import rclpy
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import qos_profile_sensor_data
        from rosidl_runtime_py.convert import message_to_ordereddict
        from rosidl_runtime_py.utilities import get_message

        self.context = Context()
        self.context.init(args=[])
        self.node = self.executor = None
        self.error = None
        try:
            self.node = rclpy.create_node('dexstation_task_recording', context=self.context,
                                          enable_rosout=False, start_parameter_services=False)
            self.executor = SingleThreadedExecutor(context=self.context)
            self.executor.add_node(self.node)

            def callback(index, topic):
                def receive(message):
                    enqueue(index, TopicSample(topic, message_to_ordereddict(message), topics.stamp()))
                return receive

            for index, spec in streams:
                self.node.create_subscription(get_message(spec.type), spec.topic,
                                              callback(index, spec.topic), qos_profile_sensor_data)
            self.thread = Thread(target=self.spin, name='task-ros2', daemon=True)
            self.thread.start()
        except Exception:
            self.destroy()
            raise

    def spin(self):
        try:
            self.executor.spin()
        except Exception as exc:
            self.error = exc

    def destroy(self):
        if self.executor is not None:
            self.executor.shutdown()
        if self.node is not None:
            self.node.destroy_node()
        self.context.try_shutdown()

    def close(self):
        self.executor.shutdown()
        self.thread.join()
        self.destroy()
        if self.error is not None:
            raise self.error
