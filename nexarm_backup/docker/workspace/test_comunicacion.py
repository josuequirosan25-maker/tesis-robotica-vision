import glob
import sys
import time
import cv2
import numpy as np
import pyrealsense2 as rs
import serial
import torch

print(f"[1/4] PyTorch: {torch.__version__} | TF cargado: {'tensorflow' in sys.modules}")

print("\n[2/4] Iniciando Intel RealSense D415...")
pipeline = rs.pipeline()
config = rs.config()
config.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)
config.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 30)

profile = pipeline.start(config)
align = rs.align(rs.stream.color)
stream = profile.get_stream(rs.stream.color).as_video_stream_profile()
intrinsics = stream.get_intrinsics()

for _ in range(15):
    frames = pipeline.wait_for_frames()

aligned = align.process(frames)
depth_frame = aligned.get_depth_frame()

cx, cy = 320, 240
dist_m = depth_frame.get_distance(cx, cy)
p3d = rs.rs2_deproject_pixel_to_point(intrinsics, [cx, cy], dist_m)
print(f"      D415 OK -> Z: {dist_m*1000:.1f} mm | XYZ (m): {[round(v, 4) for v in p3d]}")
pipeline.stop()

print("\n[3/4] Buscando camara USB estandar del kit...")
cam_kit_ok = False
for idx in range(10):
    cap = cv2.VideoCapture(idx, cv2.CAP_V4L2)
    if cap.isOpened():
        ret, frame = cap.read()
        if ret and frame is not None:
            print(f"      Camara UVC en /dev/video{idx} -> {frame.shape[1]}x{frame.shape[0]}")
            cam_kit_ok = True
            cap.release()
            break
    cap.release()
if not cam_kit_ok:
    print("      Aviso: No se detecto camara UVC adicional activa.")

print("\n[4/4] Verificando puerto serial del Hiwonder NexArm...")
puertos = sorted(glob.glob("/dev/ttyUSB*") + glob.glob("/dev/ttyACM*"))
if not puertos:
    print("      ERROR: No se encontro /dev/ttyUSB* ni /dev/ttyACM*.")
else:
    puerto = puertos[0]
    try:
        with serial.Serial(puerto, baudrate=115200, timeout=1.0) as ser:
            time.sleep(1.5)
            ser.reset_input_buffer()
            print(f"      NexArm conectado en {puerto} a 115200 bps.")
    except Exception as e:
        print(f"      ERROR abriendo {puerto}: {e}")
