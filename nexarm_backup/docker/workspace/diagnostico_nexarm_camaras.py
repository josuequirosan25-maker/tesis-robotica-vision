import subprocess
import time
import serial

print("=== 1. MAPEO DE DISPOSITIVOS DE VIDEO (V4L2) ===")
res = subprocess.run(["v4l2-ctl", "--list-devices"], capture_output=True, text=True)
print(res.stdout if res.stdout else res.stderr)

print("=== 2. LECTURA DE TELEMETRIA SERIAL NEXARM (/dev/ttyUSB0) ===")
for baud in [115200, 1000000]:
    try:
        with serial.Serial("/dev/ttyUSB0", baudrate=baud, timeout=1.0) as ser:
            time.sleep(1.5)
            bytes_disp = ser.in_waiting
            raw = ser.read(bytes_disp) if bytes_disp > 0 else b""
            print(f"[{baud} bps] Bytes recibidos al iniciar: {len(raw)} -> {raw[:120]}")
            # Consulta de estado estándar (no genera movimiento)
            ser.write(b'{"T":105}\n')
            time.sleep(0.3)
            resp = ser.read(ser.in_waiting)
            if resp:
                print(f"[{baud} bps] Respuesta JSON: {resp}")
    except Exception as e:
        print(f"[{baud} bps] Error: {e}")
