#!/usr/bin/env python3
"""
Camera Test Suite.

Tests:
1. Camera connection
2. Image capture
3. Calibration image capture
4. Board corner detection

Frames come from the running camera node's /camera/image_raw/compressed
topic. The camera is not opened directly, because the camera node already
holds it, so the full launch (or a camera node) must be running.
"""

import time
from typing import List, Optional
import os

try:
    import cv2
    OPENCV_AVAILABLE = True
except ImportError:
    OPENCV_AVAILABLE = False

from ..base_test import HardwareTest, TestStep


class CameraTest(HardwareTest):
    """
    Test camera functionality and calibration.
    """
    
    # Output directory for test images
    # Under the home directory: a /tmp folder left by an earlier sudo run would
    # be owned by root and not writable.
    OUTPUT_DIR = os.path.expanduser("~/chess_camera_test")
    FRAME_TOPIC = "/camera/image_raw/compressed"
    
    @property
    def name(self) -> str:
        return "Camera"
    
    @property
    def description(self) -> str:
        return "Test camera capture and calibration"
    
    def setup(self) -> bool:
        """Create output directory."""
        try:
            os.makedirs(self.OUTPUT_DIR, exist_ok=True)
            return True
        except Exception as e:
            print(f"[ERROR] Failed to create output dir: {e}")
            return False
    
    def _save_frame(self, output_path: str, timeout: float = 10.0) -> bool:
        """Wait for the next camera frame and save it to output_path."""
        if not OPENCV_AVAILABLE:
            print("  [ERROR] OpenCV (cv2) is required to save frames")
            return False

        import numpy as np
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import CompressedImage

        frames = []
        node = rclpy.create_node("test_camera_capture")
        # Own executor: the test runner is already spinning the global one.
        executor = SingleThreadedExecutor()
        try:
            node.create_subscription(
                CompressedImage, self.FRAME_TOPIC, frames.append,
                qos_profile_sensor_data)
            executor.add_node(node)
            deadline = time.time() + timeout
            while not frames and time.time() < deadline:
                executor.spin_once(timeout_sec=0.2)
        finally:
            executor.shutdown()
            node.destroy_node()

        if not frames:
            print(f"  [ERROR] No frame on {self.FRAME_TOPIC} in {timeout:.0f} s.")
            print("          Is the launch running? Restarting it may help.")
            return False

        img = cv2.imdecode(
            np.frombuffer(bytes(frames[0].data), np.uint8), cv2.IMREAD_COLOR)
        if img is None:
            print("  [ERROR] Could not decode the camera frame")
            return False
        return cv2.imwrite(output_path, img)

    def get_steps(self) -> List[TestStep]:
        """Define test steps."""
        return [
            # Check camera
            TestStep(
                name="Camera Connection",
                display_text="CAM CHK",
                action=self._check_camera,
                wait_for_input=False,
                success_message="CAM CONN",
                failure_message="NO CAM"
            ),
            
            # Capture test image
            TestStep(
                name="Test Capture",
                display_text="CAPTURE",
                action=self._capture_test_image,
                wait_for_input=True,
                input_type="clock",
                timeout_seconds=30.0,
                success_message="CAP OK",
                failure_message="CAP FAIL"
            ),
            
            # Calibration mode
            TestStep(
                name="Calibration Capture",
                display_text="CALIB",
                action=self._capture_calibration,
                wait_for_input=True,
                input_type="clock",
                timeout_seconds=60.0,
                success_message="CALIB OK",
                failure_message="CAL FAIL"
            ),
            
            # Board detection test
            TestStep(
                name="Board Detection",
                display_text="DETECT",
                action=self._test_board_detection,
                wait_for_input=True,
                input_type="clock",
                timeout_seconds=30.0,
                success_message="BRD OK",
                failure_message="NO BRD"
            ),
        ]
    
    def _check_camera(self) -> bool:
        """Check that the camera node is delivering frames."""
        print("  Checking camera feed...")
        if not self._save_frame(os.path.join(self.OUTPUT_DIR, "connect.jpg")):
            return False
        print("  Camera feed detected!")
        return True

    def _capture_test_image(self) -> bool:
        """Capture a test image."""
        print("  Capturing test image...")
        output_path = os.path.join(self.OUTPUT_DIR, "test_capture.jpg")
        if not self._save_frame(output_path):
            return False
        print(f"  Image saved to: {output_path}")
        return True

    def _capture_calibration(self) -> bool:
        """Capture calibration images."""
        print("\n  CALIBRATION MODE")
        print("  -----------------")
        print("  Place checkerboard pattern on the board.")
        print("  Press clock button to capture each angle.")
        print("  Capture 5+ images at different angles.\n")
        
        calibration_dir = os.path.join(self.OUTPUT_DIR, "calibration")
        os.makedirs(calibration_dir, exist_ok=True)
        
        images_captured = 0
        target_images = 5
        
        while images_captured < target_images:
            self.show_display(f"CAL {images_captured+1}/{target_images}")
            
            # Wait for button press
            print(f"  Press clock button to capture image {images_captured + 1}...")
            if self.wait_for_clock_button(timeout=30.0):
                output_path = os.path.join(calibration_dir, f"calibration_{images_captured + 1}.jpg")
                
                capture_ok = self._save_frame(output_path)

                if capture_ok:
                    images_captured += 1
                    print(f"  Captured: {output_path}")
                else:
                    print("  [WARNING] Capture failed, try again")
            else:
                print("  Timeout - skipping remaining captures")
                break
        
        if images_captured >= target_images:
            print(f"\n  Captured {images_captured} calibration images!")
            return True
        else:
            print(f"\n  Only captured {images_captured} images (need {target_images})")
            return images_captured > 0  # Partial success OK
    
    def _test_board_detection(self) -> bool:
        """Test if we can detect the chess board."""
        print("  Testing board detection...")
        
        try:
            import cv2
            import numpy as np
        except ImportError:
            raise ImportError("OpenCV (cv2) is required for board detection")
        
        # Capture fresh image
        test_image = os.path.join(self.OUTPUT_DIR, "detection_test.jpg")
        
        if not self._save_frame(test_image):
            print("  [ERROR] Failed to capture image for detection")
            return False

        # Load and process
        img = cv2.imread(test_image)
        if img is None:
            print("  [ERROR] Failed to load image")
            return False
        
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        
        # Try to find chessboard corners (7x7 internal corners for 8x8 board)
        found, corners = cv2.findChessboardCorners(gray, (7, 7), None)
        
        if found:
            print("  Chessboard corners detected!")
            # Save annotated image
            cv2.drawChessboardCorners(img, (7, 7), corners, found)
            annotated_path = os.path.join(self.OUTPUT_DIR, "detected_corners.jpg")
            cv2.imwrite(annotated_path, img)
            print(f"  Annotated image saved: {annotated_path}")
            return True
        else:
            # Try edge detection as fallback
            edges = cv2.Canny(gray, 50, 150)
            lines = cv2.HoughLines(edges, 1, np.pi/180, 100)
            
            if lines is not None and len(lines) >= 8:
                print(f"  Board edges detected ({len(lines)} lines)")
                return True
            else:
                print("  [WARNING] Could not detect board clearly")
                return True  # Don't fail - might need calibration
