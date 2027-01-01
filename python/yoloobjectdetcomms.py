import cv2
import socket
import json
import numpy as np
from ultralytics import YOLO

def main():
    # ---------------------------------------------------------
    # 1. Configuration & Networking
    # ---------------------------------------------------------
    model = YOLO('yolov8n.pt') 
    CONFIDENCE_THRESHOLD = 0.5 

    # --- NEW: Multi-Object Dictionary ---
    # Map COCO class IDs to physical profiles (w, h in meters)
    # 47: apple (light, delicate), 39: bottle (medium), 73: book (heavy, rigid)
    TARGET_CLASSES = {
        47: {"name": "apple",  "w": 0.08, "h": 0.08},
        39: {"name": "bottle", "w": 0.07, "h": 0.20},
        73: {"name": "book",   "w": 0.15, "h": 0.20},
        67: {"name": "cell_phone", "w": 0.08, "h": 0.15}
    }

    UDP_IP = "127.0.0.1" 
    UDP_PORT = 5005
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    cap = cv2.VideoCapture(0)
    if not cap.isOpened(): return

    frame_width = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    frame_height = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    frame_center_x = frame_width // 2
    frame_center_y = frame_height // 2
    
    # --- CAMERA CALIBRATION INTRINSICS ---
    focal_length = frame_width * 0.8 
    cam_matrix = np.array([
        [focal_length, 0, frame_center_x],
        [0, focal_length, frame_center_y],
        [0, 0, 1]
    ], dtype=np.float32)
    dist_coeffs = np.zeros((4, 1)) 

    print("Starting Calibrated UGV Vision System (PnP) - Object Type Tracking Enabled.")
    
    # ---------------------------------------------------------
    # 2. Main Detection & Tracking Loop
    # ---------------------------------------------------------
    while True:
        ret, frame = cap.read()
        if not ret: break

        results = model(frame, verbose=False) 
        target_found = False
        largest_area = 0
        best_target = None
        best_class_id = None

        for r in results:
            boxes = r.boxes
            for box in boxes:
                cls_id = int(box.cls[0])
                conf = float(box.conf[0])

                # Identify if detected object is in our tracked dictionary
                if cls_id in TARGET_CLASSES and conf > CONFIDENCE_THRESHOLD:
                    x1, y1, x2, y2 = map(int, box.xyxy[0])
                    area = (x2 - x1) * (y2 - y1)
                    if area > largest_area:
                        largest_area = area
                        best_target = (x1, y1, x2, y2, conf)
                        best_class_id = cls_id
                        target_found = True

        # ---------------------------------------------------------
        # 3. PnP 3D Space Projection & Telemetry
        # ---------------------------------------------------------
        if target_found:
            x1, y1, x2, y2, conf = best_target
            obj_data = TARGET_CLASSES[best_class_id]
            
            # 1. Real World Size from Dictionary
            obj_w_m = obj_data["w"]  
            obj_h_m = obj_data["h"]  
            obj_name = obj_data["name"]
            
            # 2. Define 3D coordinates
            obj_points = np.array([
                [-obj_w_m/2, -obj_h_m/2, 0], 
                [ obj_w_m/2, -obj_h_m/2, 0], 
                [ obj_w_m/2,  obj_h_m/2, 0], 
                [-obj_w_m/2,  obj_h_m/2, 0]  
            ], dtype=np.float32)
            
            # 3. Image points
            img_points = np.array([
                [x1, y1], [x2, y1], [x2, y2], [x1, y2]
            ], dtype=np.float32)
            
            # 4. SOLVE PnP!
            success, rvec, tvec = cv2.solvePnP(obj_points, img_points, cam_matrix, dist_coeffs)
            
            if success:
                target_x_m = float(tvec[0][0]) 
                target_y_m = float(tvec[1][0]) 
                target_z_m = float(tvec[2][0]) 
                
                # --- NEW: Appending "obj_type" to the telemetry JSON payload ---
                telemetry = {
                    "found": True,
                    "target_x_m": target_x_m,
                    "target_z_m": target_z_m,
                    "obj_type": obj_name
                }
                sock.sendto(json.dumps(telemetry).encode('utf-8'), (UDP_IP, UDP_PORT))
                
                # Visualizations
                cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 255, 0), 2)
                cv2.drawFrameAxes(frame, cam_matrix, dist_coeffs, rvec, tvec, 0.05)
                
                cv2.putText(frame, f"Type: {obj_name.upper()}", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
                cv2.putText(frame, f"X (Lat): {target_x_m:.2f} m", (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 200, 0), 2)
                cv2.putText(frame, f"Z (Fwd): {target_z_m:.2f} m", (10, 90), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 200, 0), 2)
        else:
            telemetry = {"found": False, "target_x_m": 0.0, "target_z_m": 0.0, "obj_type": "none"}
            sock.sendto(json.dumps(telemetry).encode('utf-8'), (UDP_IP, UDP_PORT))
            cv2.putText(frame, "Target Not Found - Searching...", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)

        cv2.circle(frame, (frame_center_x, frame_center_y), 5, (255, 255, 255), -1)
        cv2.imshow('Calibrated PnP Vision', frame)

        if cv2.waitKey(1) & 0xFF == ord('q'): break

    cap.release()
    cv2.destroyAllWindows()
    sock.close()

if __name__ == '__main__':
    main()