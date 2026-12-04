#!/usr/bin/env python3
"""Run the installed robot detector on /image, with per-frame diagnostics.

Inference and label publication are delegated to asl_tb3_driver/detector.py.
There is no geometric detection or synthetic-label fallback.
"""
import importlib.util
import json
from pathlib import Path
import time

from ament_index_python.packages import get_package_prefix
import rclpy
from std_msgs.msg import String
import torch


def main():
    driver = Path(get_package_prefix('asl_tb3_driver'))/'lib/asl_tb3_driver/detector.py'
    spec = importlib.util.spec_from_file_location('robot_camera_detector', driver)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)

    class InstrumentedDetector(module.MobileNetDetector):
        def __init__(self):
            super().__init__()
            self.declare_parameter('torch_threads', 2)
            torch.set_num_threads(max(1, int(self.get_parameter('torch_threads').value)))
            self.metrics = self.create_publisher(String, '/detector_metrics', 10)
            self.output = None
            self.hook = self.model.register_forward_hook(self.capture)
            self.get_logger().info(f'Real camera inference via {driver}; device={self.device}; no synthetic labels')

        def capture(self, _model, _inputs, output):
            self.output = output[0]

        def image_callback(self, msg):
            started = time.perf_counter()
            self.output = None
            super().image_callback(msg)
            result = self.output
            if result is None:
                return
            targets = self.get_parameter_or('target_classes').value or [self.target_class]
            predictions = []
            scores = {label: 0. for label in targets}
            for label, score, box in zip(result['labels'].tolist(), result['scores'].tolist(), result['boxes'].tolist()):
                name = module.COCO_LABELS[label]
                if name in scores:
                    scores[name] = max(scores[name], score)
                    if score > .05:
                        predictions.append({'label': name, 'score': score, 'box': box})
            data = {'backend': 'mobilenet', 'driver': str(driver),
                    'image_stamp_ns': msg.header.stamp.sec*10**9 + msg.header.stamp.nanosec,
                    'processed_sim_ns': self.get_clock().now().nanoseconds,
                    'inference_and_publish_seconds': time.perf_counter()-started,
                    'threshold': self.threshold, 'scores': scores,
                    'accepted_labels': [label for label, score in scores.items() if score > self.threshold],
                    'predictions': predictions[:20]}
            self.metrics.publish(String(data=json.dumps(data)))
            self.output = None

    rclpy.init()
    node = InstrumentedDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.hook.remove()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
