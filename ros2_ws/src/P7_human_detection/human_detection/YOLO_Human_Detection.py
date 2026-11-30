import os
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.exceptions import ParameterUninitializedException
from ultralytics import YOLO
from cv_bridge import CvBridge
from sensor_msgs.msg import CompressedImage, Image
import numpy as np
from rclpy.qos import qos_profile_sensor_data
from ament_index_python.packages import get_package_share_directory
from vision_msgs.msg import Detection2DArray, Detection2D, ObjectHypothesisWithPose 
from std_srvs.srv import Trigger
from rclpy.clock import Clock, ClockType

try:  # optional: ros2top node monitor (pip package)
    import ros2top
except ImportError:
    ros2top = None




class YOLO_Human_Detection(Node):
    def __init__(self):
        super().__init__('yolo_human_detection')
        forestpersons_model = os.path.join(
            get_package_share_directory('P7_human_detection'), 'pre_trained_yolo_model', 'best.pt')

        self.declare_parameter('model_path', forestpersons_model)
        self.declare_parameter('input_topic', '/UAV/rgbd_camera/color/image_raw/compressed')
        self.declare_parameter('output_topic', '/yolo/image_annotated')
        self.declare_parameter('detections_topic', '/yolo/bounding_boxes')
        self.declare_parameter('conf', 0.45) #Confidence threshold
        self.declare_parameter('imgsz', 640) #Image size for inference
        self.declare_parameter('device', '0')   # '0' for GPU, 'cpu' for CPU #WE USE GPU
        self.declare_parameter('min_detections', 10) #Minimum number of consecutive detections to trigger an action
        self.detectionCount = 0  #Counter for consecutive detections
        self.stop_request_sent = False 


        
        #Store values of parameters in this node
        self.conf = self.get_parameter('conf').value
        self.imgsz = self.get_parameter('imgsz').value
        self.device = self.get_parameter('device').value
        self.min_detections = self.get_parameter('min_detections').value
        model_path = self.get_parameter('model_path').get_parameter_value().string_value
        
        self.bridge = CvBridge()
        self.model = YOLO(model_path)
        self.get_logger().info(f'Loaded {model_path}, classes: {self.model.names}')

        # Class ids YOLO may report (None = all classes), from the allowed_classes dictionary.
        self.classes = self._allowed_class_ids()

        # Create subscriber for realsense data. 
        self.sub = self.create_subscription(
            CompressedImage,
            self.get_parameter('input_topic').value,
            self._working_callback,
            qos_profile_sensor_data)

        #Create publisher for annotated images
        self.pub = self.create_publisher(Image, self.get_parameter('output_topic').value, 10)
        
        #Create publisher for bounding boxes
        self.det_pub = self.create_publisher(Detection2DArray, self.get_parameter('detections_topic').value, 10)

        #Create a service to stop the drone when a human is detected
        self.stop_client = self.create_client(Trigger, '/frontier_viewpoint_selection/finish')



    def _allowed_class_ids(self):
        """Reads the allowed_classes dictionary ({key: true/false}) into YOLO class ids.

        A ROS 2 parameter cannot hold a dictionary: the YAML map
            allowed_classes: {standing: true, sitting: false}
        arrives as the parameters allowed_classes.standing, allowed_classes.sitting, ...
        Keys are a posture (the class-name part before '_': standing, sitting, lying, unknown)
        or an exact class name (e.g. standing_20), which overrides its posture's value.
        No allowed_classes given: every class is detected.
        """
        names = {int(i): str(n) for i, n in self.model.names.items()}
        keys = set(names.values()) | {n.rsplit('_', 1)[0] for n in names.values()}
        values = {}
        for key in sorted(keys):
            param = f'allowed_classes.{key}'
            self.declare_parameter(param, Parameter.Type.BOOL)
            try:
                values[key] = bool(self.get_parameter(param).value)
            except ParameterUninitializedException:
                pass  # key not in the dictionary
        if not values:
            self.get_logger().info('No allowed_classes given: detecting all classes.')
            return None

        allowed = []
        for i, name in names.items():
            posture = name.rsplit('_', 1)[0]
            if values.get(name, values.get(posture, False)):
                allowed.append(i)
        if allowed:
            self.get_logger().info(f'Allowed classes: {[names[i] for i in allowed]}')
        else:
            self.get_logger().warn('allowed_classes allows no class of this model: nothing will be detected.')
        return allowed

    def _working_callback(self, msg: CompressedImage):
        frame = self.bridge.compressed_imgmsg_to_cv2(msg, desired_encoding='bgr8')
        frame = np.rot90(frame, 2).copy()
        result = self.model.predict(
            frame, conf=self.conf, imgsz=self.imgsz,
            device=self.device, classes=self.classes, verbose=False)[0]
        annotated_frame = result.plot()

        #Create a new image message
        out = self.bridge.cv2_to_imgmsg(annotated_frame, encoding='bgr8')
        out.header = msg.header

        #Publish the annotated image message
        self.pub.publish(out)

        # Create bounding box message
        det_array = Detection2DArray()
        det_array.header = msg.header
        for box in result.boxes:
            # xywh = center x, center y, width, height (in pixels)
            cx, cy, w, h = box.xywh[0].tolist()
            conf = float(box.conf[0])
            cls_id = int(box.cls[0])

            det = Detection2D()
            det.header = msg.header
            det.bbox.center.position.x = cx
            det.bbox.center.position.y = cy
            det.bbox.size_x = w
            det.bbox.size_y = h

            hyp = ObjectHypothesisWithPose()
            hyp.hypothesis.class_id = self.model.names[cls_id]
            hyp.hypothesis.score = conf
            det.results.append(hyp)

            det_array.detections.append(det)

        #Publish the bounding box message
        self.det_pub.publish(det_array)



        #Log the number of detections
        n = len(result.boxes)
        self.get_logger().info(f'{n} detection(s)', throttle_duration_sec=2.0)

        if n > 0:
            self.detectionCount += 1
        else:
            self.detectionCount = 0

        if (self.detectionCount >= self.min_detections) and (not self.stop_request_sent):
            self.get_logger().info('Human detected. Requesting drone stop.', throttle_duration_sec=2.0)
            self.send_stop_request()

    def send_stop_request(self):
        if not self.stop_client.wait_for_service(timeout_sec=2.0):
            self.get_logger().error('Frontier service is not running right now(MAGNUS START DET).')
            return

        future = self.stop_client.call_async(Trigger.Request()) 
        future.add_done_callback(self.magnus_response_callback)
        self.stop_request_sent = True #Stop sending requests after the first one went through
    
    def magnus_response_callback(self, future):
        response = future.result()
        self.get_logger().info(f'Frontier server reply: {response.message}')




def main(args=None):
    rclpy.init(args=args)
    node = YOLO_Human_Detection()
    # ros2top: register for CPU/RAM/GPU monitoring; wall-clock heartbeat every 3 s.
    top_name = node.get_fully_qualified_name()
    if ros2top is not None and ros2top.register_node(top_name, {'description': 'YOLO human detection on the RGB camera; finishes exploration on detection', 'node_type': 'perception'}):
        node.create_timer(3.0, lambda: ros2top.heartbeat(top_name), clock=Clock(clock_type=ClockType.STEADY_TIME))
    try:
        rclpy.spin(node)
    finally:
        if ros2top is not None:
            ros2top.unregister_node(top_name)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
