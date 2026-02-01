#!/usr/bin/env python3

import rospy
import cv2
import numpy as np
import os
import sensor_msgs.msg
from std_msgs.msg import Float32

# --- TENSORRT IMPORTS ---
try:
    import tensorrt as trt
    import pycuda.driver as cuda
    import pycuda.autoinit
except ImportError:
    print("⚠️ Warning: TensorRT or PyCUDA not installed. AI features will be disabled.")

# --- CONFIGURATION ---
WIDTH = 640
HEIGHT = 480
MODEL_SIZE = 320
CLASSES = {0:'Green Light', 1:'Red Light', 2:'10km/h', 3:'100km/h', 4:'110km/h', 
           5:'120km/h', 6:'20km/h', 7:'30km/h', 8:'40km/h', 9:'50km/h',
           10:'60km/h', 11:'70km/h', 12:'80km/h', 13:'90km/h', 14:'Stop',
           15:'Speed Bump'}

CONF_THRESHOLD_TRAFFIC = 0.8 
CONF_THRESHOLD_BUMP = 0.9 

# --- LANE DETECTOR LOGIC ---
class AdvancedRoadDetector:
    def __init__(self):
        self.prev_steering = 0.0
        self.kp = 0.8
        self.lower_white = np.array([0, 0, 140])
        self.upper_white = np.array([180, 90, 255])

    def process_frame(self, frame):
        h, w = frame.shape[:2]
        roi_y = int(h * 0.6)
        roi = frame[roi_y:h, 0:w]
        
        hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, self.lower_white, self.upper_white)
        
        kernel = np.ones((7, 7), np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
        
        # Robust contour finding for different OpenCV versions
        try:
            _, contours, _ = cv2.findContours(mask.copy(), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        except:
            contours, _ = cv2.findContours(mask.copy(), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        
        steering = 0.0
        if contours:
            largest = max(contours, key=cv2.contourArea)
            M = cv2.moments(largest)
            if M["m00"] > 0:
                cx = int(M["m10"] / M["m00"])
                error = float(cx - (w // 2)) / float(w // 2)
                steering = error * self.kp
                
                # Visuals for lane (Draw on the ROI)
                cv2.drawContours(roi, [largest], -1, (0, 255, 0), 2)
                cv2.circle(roi, (cx, roi.shape[0]//2), 5, (0, 0, 255), -1)

        self.prev_steering = 0.7 * steering + 0.3 * self.prev_steering
        return np.clip(self.prev_steering, -1.0, 1.0)

# --- ROS BRAIN NODE ---
class BrainNode:
    def __init__(self):
        rospy.init_node('brain_node', anonymous=False)
        
        # 1. Setup Subscribers & Publishers
        # Note: We removed CvBridge to fix the Python 3 error
        self.sub = rospy.Subscriber("/camera/raw", sensor_msgs.msg.Image, self.image_callback)
        self.steer_pub = rospy.Publisher("/robot/steering", Float32, queue_size=1)
        
        # 2. Initialize Logic
        self.det = AdvancedRoadDetector()
        self.history = []
        self.frame_count = 0
        self.last_dets = []
        
        # 3. Initialize TensorRT
        self.trt_available = False
        self.init_tensorrt()

        rospy.loginfo("🧠 Brain Node Started! Visualization Window opening soon...")

    def validate(self, cid, required=2):
        self.history.append(cid)
        self.history = self.history[-10:]
        return self.history.count(cid) >= required

    def init_tensorrt(self):
        self.cuda_ctx = None
        self.stream = None
        self.trt_context = None
        
        try:
            script_dir = os.path.dirname(os.path.realpath(__file__))
            engine_path = os.path.join(script_dir, 'best.engine')
            
            if not os.path.exists(engine_path):
                rospy.logwarn(f"⚠️ {engine_path} not found. Running in Lane-Only mode.")
                return

            rospy.loginfo(f"Loading TensorRT Engine: {engine_path}...")
            
            cuda.init()
            self.device = cuda.Device(0)
            self.cuda_ctx = self.device.make_context()
            
            TRT_LOGGER = trt.Logger(trt.Logger.WARNING)
            with open(engine_path, 'rb') as f:
                runtime = trt.Runtime(TRT_LOGGER)
                engine = runtime.deserialize_cuda_engine(f.read())
            
            if engine:
                self.trt_context = engine.create_execution_context()
                self.input_shape = engine.get_binding_shape(0)
                self.output_shape = engine.get_binding_shape(1)
                input_size = int(np.prod(self.input_shape))
                output_size = int(np.prod(self.output_shape))
                
                self.d_input = cuda.mem_alloc(input_size * 4)
                self.d_output = cuda.mem_alloc(output_size * 4)
                self.h_output = np.empty(output_size, dtype=np.float32)
                
                self.stream = cuda.Stream()
                self.trt_available = True
                rospy.loginfo("✅ TensorRT Ready!")
            
            self.cuda_ctx.pop()
            
        except Exception as e:
            rospy.logerr(f"TensorRT Init Failed: {e}")
            if self.cuda_ctx:
                self.cuda_ctx.pop()

    def image_callback(self, msg):
        try:
            # --- FIX: Manual Conversion instead of CvBridge ---
            # This takes the raw bytes from ROS and makes a numpy array
            frame = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, -1)
            
            # If the image looks blue/weird, uncomment the line below:
            # frame = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)

        except Exception as e:
            rospy.logerr(f"Frame conversion error: {e}")
            return

        # --- A. Lane Detection ---
        steer = self.det.process_frame(frame)
        self.steer_pub.publish(steer)

        # --- B. Object Detection (Every 3rd frame) ---
        if self.trt_available and self.frame_count % 3 == 0:
            try:
                self.cuda_ctx.push()
                
                img = cv2.resize(frame, (MODEL_SIZE, MODEL_SIZE))
                img = cv2.cvtColor(img, cv2.COLOR_BGR2RGB)
                img = img.astype(np.float32) / 255.0
                img = img.transpose(2, 0, 1)[np.newaxis, ...]
                img_flat = np.ascontiguousarray(img.ravel()).astype(np.float32)
                
                cuda.memcpy_htod_async(self.d_input, img_flat, self.stream)
                bindings = [int(self.d_input), int(self.d_output)]
                self.trt_context.execute_async_v2(bindings, self.stream.handle)
                cuda.memcpy_dtoh_async(self.h_output, self.d_output, self.stream)
                self.stream.synchronize()
                
                out = self.h_output.reshape(self.output_shape)
                if len(out.shape) == 3: out = out[0]
                if out.shape[0] < out.shape[1]: out = out.T
                
                new_dets = []
                for row in out:
                    cx, cy, bw, bh = row[:4]
                    class_scores = row[4:]
                    cid = int(np.argmax(class_scores))
                    conf = float(class_scores[cid])
                    
                    thresh = CONF_THRESHOLD_BUMP if cid == 15 else CONF_THRESHOLD_TRAFFIC
                    
                    if conf > thresh:
                        x1 = int((cx - bw/2) * WIDTH / MODEL_SIZE)
                        y1 = int((cy - bh/2) * HEIGHT / MODEL_SIZE)
                        x2 = int((cx + bw/2) * WIDTH / MODEL_SIZE)
                        y2 = int((cy + bh/2) * HEIGHT / MODEL_SIZE)
                        new_dets.append((x1, y1, x2, y2, conf, cid))
                
                self.last_dets = new_dets
                
            except Exception as e:
                rospy.logerr(f"AI Error: {e}")
            finally:
                self.cuda_ctx.pop()

        # --- C. Visualization ---
        # Draw detections
        for x1, y1, x2, y2, conf, cid in self.last_dets:
            req_valid = 3 if cid == 15 else 2
            if self.validate(cid, req_valid):
                color = (0, 0, 255) if cid == 15 else (0, 255, 0)
                cv2.rectangle(frame, (x1, y1), (x2, y2), color, 2)
                cv2.putText(frame, f"{CLASSES.get(cid, '?')} {int(conf*100)}%", 
                           (x1, y1-10), cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 2)
                if cid == 15:
                    cv2.rectangle(frame, (0, 0), (WIDTH, 80), (0, 0, 255), -1)
                    cv2.putText(frame, "SPEED BUMP!", (10, 50), 
                               cv2.FONT_HERSHEY_SIMPLEX, 1.0, (255, 255, 255), 2)

        # Draw Lane & Steering
        h, w = frame.shape[:2]
        cv2.line(frame, (w//2, h), (w//2, h//2), (0, 255, 255), 2)
        sx = int(w//2 + steer * (w//4))
        cv2.arrowedLine(frame, (w//2, h-30), (sx, h-30), (0, 255, 0), 3)

        # Draw Status Info
        cv2.putText(frame, f"AI: {'ON' if self.trt_available else 'OFF'}", (10, 30), 
                   cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)

        # THIS IS WHAT SHOWS THE WINDOW
        cv2.imshow("Brain Node View", frame)
        cv2.waitKey(1)
        self.frame_count += 1

if __name__ == "__main__":
    try:
        BrainNode()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
    finally:
        cv2.destroyAllWindows()
