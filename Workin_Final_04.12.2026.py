#!/usr/bin/env python3
"""
Development of a Multi-Sensor Fusion Prototype 
  using Lidar and Camera for ADAS Application
Hardware:
    F710 RX -> steering, pwmchip3/pwm0 (physical pin 32)
    F710 LY -> throttle, pwmchip2/pwm0 (physical pin 33)
    Camera -> 1280x720, calibrated camera/LiDAR projection
    YOLO -> TensorRT engine yolov8n.engine, person class only (COCO class 0)
    LiDAR -> RPLIDAR A1M8, /dev/ttyUSB0, 115200 baud

Safety inputs:
    A) Person detection fused with projected LiDAR points inside the person box.
    B) LiDAR-only forward sector: 0..6.4 and 353.6..359.9 degrees.

"""
import threading
import time
import cv2
import numpy as np
import usb.core
import usb.util
from rplidar import RPLidar
from ultralytics import YOLO

class Config:
    """Central configuration for hardware, calibration, vision, and control."""
    USB_VID = 1133
    USB_PID = 49695
    USB_INTERFACE = 0
    USB_ENDPOINT = 129
    USB_REPORT_SIZE = 32
    USB_TIMEOUT_MS = 20
    PWM_PERIOD_NS = 20000000
    STEERING_PWM = '/sys/class/pwm/pwmchip3/pwm0'
    THROTTLE_PWM = '/sys/class/pwm/pwmchip2/pwm0'
    STEER_MIN_US = 1300
    STEER_CENTRE_US = 1600
    STEER_MAX_US = 1900
    STEER_DEADZONE = 1000
    THROTTLE_REVERSE_US = 1350
    THROTTLE_NEUTRAL_US = 1500
    THROTTLE_FORWARD_US = 1650
    THROTTLE_DEADZONE = 8000
    CAMERA_ID = 0
    CAMERA_WIDTH = 1280
    CAMERA_HEIGHT = 720
    MODEL_PATH = 'yolov8n.engine'
    YOLO_CONFIDENCE = 0.5
    YOLO_IMGSZ = 640
    LIDAR_PORT = '/dev/ttyUSB0'
    LIDAR_BAUD = 115200
    K = np.array([[963.03, 0.0, 635.82], [0.0, 963.29, 345.95], [0.0, 0.0, 1.0]], dtype=np.float64)
    D = np.zeros((5, 1), dtype=np.float64)
    LIDAR_X = 0.0120
    LIDAR_Y = -0.04
    LIDAR_Z = -0.0620
    CAMERA_TILT_DEG = 7.7
    SLOWDOWN_DISTANCE_M = 0.8
    EMERGENCY_DISTANCE_M = 0.4
    SECTOR_A_MIN = 0.0
    SECTOR_A_MAX = 6.4
    SECTOR_B_MIN = 353.6
    SECTOR_B_MAX = 359.9
    CONTROL_HZ = 50.0
    WINDOW_NAME = 'F710 + YOLO + LiDAR Safety'
    SHOW_LIDAR_POINTS = True

class SharedState:
    """Thread-safe shared data exchanged by the hardware and vision workers."""

    def __init__(self):
        self.lock = threading.Lock()
        self.data = {'rx': 0, 'ly': 0, 'scan': [], 'scan_time': 0.0, 'sector_min_m': None, 'person_min_m': None, 'camera_frame': None, 'camera_frame_id': 0, 'camera_error': None, 'running': True, 'lidar_error': None, 'usb_error': None}

    def is_running(self):
        """Return the current run flag under the shared-state lock."""
        with self.lock:
            return self.data['running']

    def stop(self):
        """Signal all worker threads to stop."""
        with self.lock:
            self.data['running'] = False

class PWMController:
    """Configure and write the Jetson's exported sysfs PWM channels."""

    @staticmethod
    def _write_text(path, value):
        """Write a value to a sysfs control file."""
        with open(path, 'w') as file:
            file.write(str(value))

    def setup(self, path, chip_name, initial_us):
        """Export, configure, and enable a PWM channel."""
        export_path = f'/sys/class/pwm/{chip_name}/export'
        try:
            self._write_text(export_path, 0)
            time.sleep(0.1)
        except OSError:
            pass
        enable_path = path + '/enable'
        period_path = path + '/period'
        duty_path = path + '/duty_cycle'
        try:
            with open(enable_path) as file:
                enabled = file.read().strip() == '1'
        except OSError:
            enabled = False
        if enabled:
            self._write_text(enable_path, 0)
        self._write_text(path + '/period', Config.PWM_PERIOD_NS)
        self._write_text(duty_path, int(initial_us) * 1000)
        self._write_text(enable_path, 1)

    def set_pulse_us(self, path, pulse_us):
        """Set a PWM pulse width expressed in microseconds."""
        pulse_us = int(round(pulse_us))
        self._write_text(path + '/duty_cycle', pulse_us * 1000)

    def initialize_outputs(self):
        """Initialize steering to centre and throttle to neutral."""
        self.setup(Config.STEERING_PWM, 'pwmchip3', Config.STEER_CENTRE_US)
        self.setup(Config.THROTTLE_PWM, 'pwmchip2', Config.THROTTLE_NEUTRAL_US)

    def command_neutral_and_centre(self):
        """Command neutral throttle and centred steering."""
        self.set_pulse_us(Config.THROTTLE_PWM, Config.THROTTLE_NEUTRAL_US)
        self.set_pulse_us(Config.STEERING_PWM, Config.STEER_CENTRE_US)

class JoystickController:
    """Read the Logitech F710 receiver and update joystick state."""

    def __init__(self, shared_state):
        self.shared = shared_state

    @staticmethod
    def rx_to_steering(rx):
        """Convert the RX axis to the configured inverted steering pulse."""
        if abs(rx) <= Config.STEER_DEADZONE:
            return Config.STEER_CENTRE_US
        if rx > 0:
            fraction = min(1.0, rx / 32767.0)
            pulse = Config.STEER_CENTRE_US - fraction * (Config.STEER_CENTRE_US - Config.STEER_MIN_US)
        else:
            fraction = min(1.0, abs(rx) / 32768.0)
            pulse = Config.STEER_CENTRE_US + fraction * (Config.STEER_MAX_US - Config.STEER_CENTRE_US)
        return int(round(max(Config.STEER_MIN_US, min(Config.STEER_MAX_US, pulse))))

    @staticmethod
    def ly_to_manual_throttle(ly):
        """Map the LY axis to the existing constant forward/reverse outputs."""
        if ly < -Config.THROTTLE_DEADZONE:
            return Config.THROTTLE_FORWARD_US
        if ly > Config.THROTTLE_DEADZONE:
            return Config.THROTTLE_REVERSE_US
        return Config.THROTTLE_NEUTRAL_US

    def run(self):
        """USB worker: claim the receiver and continuously read reports."""
        dev = None
        detached = False
        try:
            dev = usb.core.find(idVendor=Config.USB_VID, idProduct=Config.USB_PID)
            if dev is None:
                raise RuntimeError('F710 receiver not found (check USB and XInput mode).')
            if dev.is_kernel_driver_active(Config.USB_INTERFACE):
                dev.detach_kernel_driver(Config.USB_INTERFACE)
                detached = True
            dev.set_configuration()
            usb.util.claim_interface(dev, Config.USB_INTERFACE)
            print('[USB] F710 connected.')
            while self.shared.is_running():
                try:
                    report = dev.read(Config.USB_ENDPOINT, Config.USB_REPORT_SIZE, timeout=Config.USB_TIMEOUT_MS)
                except usb.core.USBTimeoutError:
                    continue
                if len(report) < 10:
                    continue
                rx = int.from_bytes(bytes(report[10:12]), 'little', signed=True)
                ly = int.from_bytes(bytes(report[8:10]), 'little', signed=True)
                with self.shared.lock:
                    self.shared.data['rx'] = rx
                    self.shared.data['ly'] = ly
        except Exception as exc:
            with self.shared.lock:
                self.shared.data['usb_error'] = str(exc)
            print('[USB ERROR]', exc)
        finally:
            if dev is not None:
                try:
                    usb.util.release_interface(dev, Config.USB_INTERFACE)
                except Exception:
                    pass
                usb.util.dispose_resources(dev)
                if detached:
                    try:
                        dev.attach_kernel_driver(Config.USB_INTERFACE)
                    except Exception:
                        pass

class SafetyController:
    """Map manual throttle and sensor distances to the final throttle command."""

    @staticmethod
    def calculate_throttle(manual_throttle_us, person_distance_m, lidar_distance_m):
        """
        Calculate the output pulse, operating mode, and nearest distance.


        """
        candidates = [distance for distance in (person_distance_m, lidar_distance_m) if distance is not None and distance > 0.0]
        if not candidates:
            return (manual_throttle_us, 'MANUAL', None)
        nearest = min(candidates)
        if nearest < Config.EMERGENCY_DISTANCE_M:
            if manual_throttle_us < Config.THROTTLE_NEUTRAL_US:
                return (Config.THROTTLE_NEUTRAL_US, 'EMERGENCY STOP', nearest)
            else:
                return (manual_throttle_us, 'REVERSE', nearest)
        if nearest < Config.SLOWDOWN_DISTANCE_M:
            factor = (nearest - Config.EMERGENCY_DISTANCE_M) / (Config.SLOWDOWN_DISTANCE_M - Config.EMERGENCY_DISTANCE_M)
            factor = max(0.0, min(1.0, factor))
            command = Config.THROTTLE_NEUTRAL_US + (manual_throttle_us - Config.THROTTLE_NEUTRAL_US) * factor
            return (int(round(command)), 'AUTOMATIC SLOWDOWN', nearest)
        return (manual_throttle_us, 'MANUAL', nearest)

class SensorController:
    """Acquire LiDAR scans, capture camera frames, and project LiDAR points."""

    def __init__(self, shared_state):
        self.shared = shared_state

    @staticmethod
    def is_in_safety_sector(angle_deg):
        """Check whether an angle lies inside either forward-sector interval."""
        angle = angle_deg % 360.0
        return Config.SECTOR_A_MIN <= angle <= Config.SECTOR_A_MAX or Config.SECTOR_B_MIN <= angle <= Config.SECTOR_B_MAX

    def run(self):
        """LiDAR worker: scan continuously and publish the latest scan."""
        lidar = None
        try:
            lidar = RPLidar(Config.LIDAR_PORT, baudrate=Config.LIDAR_BAUD)
            lidar.start_motor()
            print('[LiDAR] Scanning started.')
            for scan in lidar.iter_scans(max_buf_meas=500):
                if not self.shared.is_running():
                    break
                scan = list(scan)
                sector_distances = [distance_mm / 1000.0 for quality, angle_deg, distance_mm in scan if distance_mm > 50 and self.is_in_safety_sector(angle_deg)]
                sector_min = min(sector_distances) if sector_distances else None
                with self.shared.lock:
                    self.shared.data['scan'] = scan
                    self.shared.data['scan_time'] = time.time()
                    self.shared.data['sector_min_m'] = sector_min
        except Exception as exc:
            with self.shared.lock:
                self.shared.data['lidar_error'] = str(exc)
            print('[LiDAR ERROR]', exc)
        finally:
            if lidar is not None:
                try:
                    lidar.stop()
                    lidar.stop_motor()
                    lidar.disconnect()
                except Exception:
                    pass

    def capture_worker(self, camera):
        """Continuously capture frames, retaining only the newest frame."""
        while self.shared.is_running():
            ret, raw_frame = camera.read()
            if not ret:
                with self.shared.lock:
                    self.shared.data['camera_error'] = 'Camera frame read failed.'
                time.sleep(0.01)
                continue
            with self.shared.lock:
                self.shared.data['camera_frame'] = raw_frame
                self.shared.data['camera_frame_id'] += 1
                self.shared.data['camera_error'] = None

    @staticmethod
    def project_scan(scan):
        """

        Returns:
            List of (u, v, distance_m, angle_deg) tuples for visible points.
        """
        projected_points = []
        tilt = np.radians(Config.CAMERA_TILT_DEG)
        for quality, angle_deg, distance_mm in scan:
            distance = distance_mm / 1000.0
            if distance <= 0.05:
                continue
            theta = np.radians(angle_deg)
            x_lidar = distance * np.cos(theta)
            y_lidar = -distance * np.sin(theta)
            x_cam = Config.LIDAR_X - y_lidar
            y_cam = Config.LIDAR_Y - x_lidar * np.sin(tilt)
            z_cam = Config.LIDAR_Z + x_lidar * np.cos(tilt)
            if z_cam <= 0.05:
                continue
            u = Config.K[0, 0] * x_cam / z_cam + Config.K[0, 2]
            v = Config.K[1, 1] * y_cam / z_cam + Config.K[1, 2]

            ui, vi = (int(round(u)), int(round(v)))
            if 0 <= ui < Config.CAMERA_WIDTH and 0 <= vi < Config.CAMERA_HEIGHT:
                projected_points.append((ui, vi, distance, angle_deg))
        return projected_points

    @staticmethod
    def point_inside_box(u, v, box):
        """Return True when an image point lies inside a bounding box."""
        x1, y1, x2, y2 = box
        return x1 <= u <= x2 and y1 <= v <= y2

def pwm_control_worker(shared_state, pwm_controller, joystick_controller, safety_controller):
    """Read shared control/safety data and update the PWM outputs."""
    period = 1.0 / Config.CONTROL_HZ
    while shared_state.is_running():
        start = time.monotonic()
        with shared_state.lock:
            rx = shared_state.data['rx']
            ly = shared_state.data['ly']
            person_distance = shared_state.data['person_min_m']
            lidar_distance = shared_state.data['sector_min_m']
        steering_us = joystick_controller.rx_to_steering(rx)
        manual_throttle_us = joystick_controller.ly_to_manual_throttle(ly)
        throttle_us, mode, nearest = safety_controller.calculate_throttle(manual_throttle_us, person_distance, lidar_distance)
        try:
            pwm_controller.set_pulse_us(Config.STEERING_PWM, steering_us)
            pwm_controller.set_pulse_us(Config.THROTTLE_PWM, throttle_us)
        except OSError as exc:
            print('[PWM ERROR]', exc)
            shared_state.stop()
            break
        if mode != 'MANUAL':
            distance_text = f'{nearest:.2f} m' if nearest is not None else 'n/a'
            print(f'[{mode}] nearest={distance_text} | manual={manual_throttle_us} us -> output={throttle_us} us')
        elapsed = time.monotonic() - start
        time.sleep(max(0.0, period - elapsed))

def initialize_camera(app):
    """Open and configure the camera using the original settings."""
    app.camera = cv2.VideoCapture(Config.CAMERA_ID, cv2.CAP_V4L2)
    app.camera.set(cv2.CAP_PROP_FRAME_WIDTH, Config.CAMERA_WIDTH)
    app.camera.set(cv2.CAP_PROP_FRAME_HEIGHT, Config.CAMERA_HEIGHT)
    app.camera.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
    app.camera.set(cv2.CAP_PROP_FPS, 30)
    app.camera.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    print('[CAMERA] Buffer size:', app.camera.get(cv2.CAP_PROP_BUFFERSIZE))
    if not app.camera.isOpened():
        raise RuntimeError('Could not open USB camera.')

def initialize_model(app):
    """Load the configured YOLO TensorRT engine."""
    print('[YOLO] Loading TensorRT engine:', Config.MODEL_PATH)
    app.model = YOLO(Config.MODEL_PATH)

def start_workers(app):
    app.workers = [threading.Thread(target=app.joystick.run, daemon=True), threading.Thread(target=app.sensor.run, daemon=True), threading.Thread(target=pwm_control_worker, args=(app.shared, app.pwm, app.joystick, app.safety), daemon=True), threading.Thread(target=app.sensor.capture_worker, args=(app.camera,), daemon=True)]
    for worker in app.workers:
        worker.start()

def print_startup_information(app):
    """Print the original application startup information."""
    print('\nF710 + YOLO + LiDAR safety running')
    print('Q = quit')
    print('Person fusion: YOLO person + LiDAR point(s) inside person box')
    print('LiDAR-only safety sector: 0-6.4 deg and 353.6-359.9 deg')
    print('1.0 m = linear slowdown | <0.5 m = immediate neutral')
    print('Manual forward/reverse outputs: 1600 / 1400 us')

def get_latest_camera_frame(app):
    """Return a consistent snapshot of the latest captured frame."""
    with app.shared.lock:
        return (app.shared.data['camera_frame'], app.shared.data['camera_frame_id'], app.shared.data['camera_error'])

def get_lidar_snapshot(app):
    """Return the latest scan, timestamp, and forward-sector distance."""
    with app.shared.lock:
        return (list(app.shared.data['scan']), app.shared.data['scan_time'], app.shared.data['sector_min_m'])

def detect_and_measure_people(app, frame, points):
    """
        Run person-only YOLO detection and associate projected LiDAR points.

        Returns:
            person_boxes: detected person bounding boxes.
            person_ranges: nearest associated LiDAR range for each person.
        """
    result = app.model.predict(source=frame, classes=[0], conf=Config.YOLO_CONFIDENCE, imgsz=Config.YOLO_IMGSZ, verbose=False)[0]
    person_boxes = []
    person_ranges = []
    if result.boxes is not None:
        for detection in result.boxes:
            cls_id = int(detection.cls[0].item())
            if cls_id != 0:
                continue
            x1, y1, x2, y2 = detection.xyxy[0].cpu().numpy()
            box = (max(0, int(x1)), max(0, int(y1)), min(Config.CAMERA_WIDTH - 1, int(x2)), min(Config.CAMERA_HEIGHT - 1, int(y2)))
            person_boxes.append(box)
            distances = [distance for u, v, distance, angle_deg in points if app.sensor.point_inside_box(u, v, box)]
            person_range = min(distances) if distances else None
            person_ranges.append(person_range)
            if person_range is None:
                label = 'Person: LiDAR range unavailable'
                box_color = (0, 200, 255)
            else:
                label = f'Person: {person_range:.2f} m'
                box_color = (0, 255, 0) if person_range < Config.SLOWDOWN_DISTANCE_M else (255, 180, 0)
            cv2.rectangle(frame, (box[0], box[1]), (box[2], box[3]), box_color, 2)
            cv2.putText(frame, label, (box[0], max(25, box[1] - 8)), cv2.FONT_HERSHEY_SIMPLEX, 0.55, box_color, 2)
    return (person_boxes, person_ranges)

def calculate_nearest_person_distance(app, person_ranges):
    """Return the nearest valid LiDAR range associated with a person."""
    valid_person_ranges = [distance for distance in person_ranges if distance is not None and distance > 0.0]
    return min(valid_person_ranges) if valid_person_ranges else None

def draw_lidar_points(app, frame, points, person_boxes):
    """Draw projected LiDAR points using the colour rules."""
    if Config.SHOW_LIDAR_POINTS:
        for u, v, distance, angle_deg in points:
            on_person = any((app.sensor.point_inside_box(u, v, box) for box in person_boxes))
            if on_person and distance < Config.SLOWDOWN_DISTANCE_M:
                color = (0, 255, 0)
            elif distance < Config.SLOWDOWN_DISTANCE_M:
                color = (0, 0, 255)
            else:
                color = (255, 100, 0)
            cv2.circle(frame, (u, v), 3, color, -1)

def draw_status_overlay(app, frame, fps, person_min, lidar_sector_distance, scan_time):
    """Draw the original FPS, distance, mode, and LiDAR-age overlays."""
    person_text = f'{person_min:.2f} m' if person_min is not None else 'not matched'
    lidar_text = f'{lidar_sector_distance:.2f} m' if lidar_sector_distance is not None else 'clear/no return'
    with app.shared.lock:
        rx = app.shared.data['rx']
        ly = app.shared.data['ly']
    manual_throttle = app.joystick.ly_to_manual_throttle(ly)
    output_throttle, mode, nearest = app.safety.calculate_throttle(manual_throttle, person_min, lidar_sector_distance)
    cv2.putText(frame, f'FPS: {fps:.1f}', (20, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
    cv2.putText(frame, f'Person LiDAR: {person_text}', (20, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
    cv2.putText(frame, f'LiDAR safety sector: {lidar_text}', (20, 88), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
    cv2.putText(frame, f'Mode: {mode} | throttle: {output_throttle} us', (20, 116), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255) if mode == 'EMERGENCY STOP' else (0, 255, 255), 2)
    if scan_time > 0:
        scan_age_ms = (time.time() - scan_time) * 1000.0
        cv2.putText(frame, f'LiDAR scan age: {scan_age_ms:.0f} ms', (20, 144), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1)

def process_frames(app):
    """Run the main latest-frame, YOLO, LiDAR-fusion, and display loop."""
    previous_frame_time = time.time()
    fps = 0.0
    last_frame_id = -1
    while app.shared.is_running():
        raw_frame, frame_id, camera_error = get_latest_camera_frame(app)
        if raw_frame is None:
            if camera_error:
                print('[CAMERA]', camera_error)
            time.sleep(0.001)
            continue
        if frame_id == last_frame_id:
            time.sleep(0.001)
            continue
        last_frame_id = frame_id
        frame = raw_frame.copy()
        scan, scan_time, lidar_sector_distance = get_lidar_snapshot(app)
        points = app.sensor.project_scan(scan) if scan else []
        person_boxes, person_ranges = detect_and_measure_people(app, frame, points)
        person_min = calculate_nearest_person_distance(app, person_ranges)
        with app.shared.lock:
            app.shared.data['person_min_m'] = person_min
        draw_lidar_points(app, frame, points, person_boxes)
        now = time.time()
        dt = now - previous_frame_time
        if dt > 0:
            instantaneous_fps = 1.0 / dt
            fps = instantaneous_fps if fps == 0 else 0.8 * fps + 0.2 * instantaneous_fps
        previous_frame_time = now
        draw_status_overlay(app, frame, fps, person_min, lidar_sector_distance, scan_time)
        cv2.imshow(Config.WINDOW_NAME, frame)
        if cv2.waitKey(1) & 255 == ord('q'):
            break

def cleanup(app):
    """Stop workers, release camera resources, and command safe PWM values."""
    app.shared.stop()
    if app.camera is not None:
        app.camera.release()
    cv2.destroyAllWindows()
    for worker in app.workers:
        worker.join(timeout=2.0)
    try:
        app.pwm.command_neutral_and_centre()
    except OSError:
        pass
    with app.shared.lock:
        lidar_error = app.shared.data['lidar_error']
        usb_error = app.shared.data['usb_error']
    if lidar_error:
        print('[LiDAR ERROR]', lidar_error)
    if usb_error:
        print('[USB ERROR]', usb_error)
    print('Program stopped; throttle commanded to neutral.')

def main():
    """Initialize hardware, launch workers, process frames, and clean up."""
    from types import SimpleNamespace
    shared = SharedState()
    pwm = PWMController()
    joystick = JoystickController(shared)
    sensor = SensorController(shared)
    safety = SafetyController()
    app = SimpleNamespace(shared=shared, pwm=pwm, joystick=joystick, sensor=sensor, safety=safety, camera=None, model=None, workers=[])
    try:
        pwm.initialize_outputs()
        initialize_model(app)
        initialize_camera(app)
        start_workers(app)
        print_startup_information(app)
        process_frames(app)
    finally:
        cleanup(app)
if __name__ == '__main__':
    main()
