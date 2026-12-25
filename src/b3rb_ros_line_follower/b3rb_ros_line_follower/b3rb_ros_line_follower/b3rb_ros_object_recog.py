# Copyright 2024-2026 NXP
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String
import cv2
import numpy as np
import os
from ament_index_python.packages import get_package_share_directory
from ultralytics import YOLO

class ObjectRecognizer(Node):
    def __init__(self):
        super().__init__('object_recognizer')

        # Subscriptions and Publishers
        self.subscription_camera = self.create_subscription(
            CompressedImage, '/camera/image_raw/compressed', self.camera_image_callback, 10)
        self.publisher_sign = self.create_publisher(String, '/sign_board_detection', 10)

        self.letter_classes = {"A", "B", "C", "X", "Y", "Z"}
        self.arrow_classes = {"Left", "Right", "Straight"}

        # Locate the best.pt file installed via setup.py
        try:
            package_share_directory = get_package_share_directory('b3rb_ros_line_follower')
            model_path = os.path.join(package_share_directory, 'best.pt')
            
            self.get_logger().info(f"Loading YOLO model from: {model_path} on CPU...")
            
            # Load the model. task='obb' is specified for the new Oriented Bounding Box model.
            self.model = YOLO(model_path, task='obb')
        except Exception as e:
            self.get_logger().error(f"Failed to load model: {e}")
            self.model = None

    def camera_image_callback(self, message):
        if self.model is None:
            return

        np_arr = np.frombuffer(message.data, np.uint8)
        image = cv2.imdecode(np_arr, cv2.IMREAD_COLOR)
        if image is None:
            return

        # 1. Run detection
        detections = self.detect_signs(image)

        # 2. Pair letters and arrows
        matched_pairs = self.pair_letters_and_arrows(detections)

        # 3. Publish
        for match in matched_pairs:
            msg = String()
            msg.data = match
            self.publisher_sign.publish(msg)
            self.get_logger().info(f"Published Signboard Match: '{match}'")

    def detect_signs(self, image):
        detections = []
        
        try:
            # FORCE CPU INFERENCE to bypass the RTX 5050 CUDA crash
            results = self.model.predict(source=image, device='cpu', conf=0.15, verbose=False)
            
            for result in results:
                # Handle OBB (Oriented Bounding Boxes) format from new model
                if hasattr(result, 'obb') and result.obb is not None:
                    for obb in result.obb:
                        # Extract center X coordinate and label from xywhr format
                        x_center = float(obb.xywhr[0][0])
                        class_id = int(obb.cls[0])
                        label = self.model.names[class_id]
                        detections.append({'label': label, 'xc': x_center})
                
                # Handle Standard Bounding Boxes format (Fallback for old model)
                elif hasattr(result, 'boxes') and result.boxes is not None:
                    for box in result.boxes:
                        # Extract center X coordinate and label from xywh format
                        x_center = float(box.xywh[0][0])
                        class_id = int(box.cls[0])
                        label = self.model.names[class_id]
                        detections.append({'label': label, 'xc': x_center})

        except Exception as e:
            self.get_logger().error(f"Inference error: {e}")

        return detections

    def pair_letters_and_arrows(self, detections):
        letters = [d for d in detections if d['label'] in self.letter_classes]
        arrows = [d for d in detections if d['label'] in self.arrow_classes]

        matches = []
        for let in letters:
            best_arrow = None
            min_dist = float('inf')

            for arr in arrows:
                dist = abs(let['xc'] - arr['xc'])
                if dist < min_dist:
                    min_dist = dist
                    best_arrow = arr

            if best_arrow is not None:
                match_str = f"{let['label']}:{best_arrow['label']}"
                matches.append(match_str)

        return matches

def main(args=None):
    rclpy.init(args=args)
    node = ObjectRecognizer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
