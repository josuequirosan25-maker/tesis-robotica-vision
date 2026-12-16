import importlib.util, time

spec = importlib.util.spec_from_file_location(
    "nexarm_driver", "/workspace/hiwonder_oficial/lerobot-nexarm/src/lerobot/motors/nexarm/nexarm.py"
)
drv = importlib.util.module_from_spec(spec)
spec.loader.exec_module(drv)

bus = drv.NexArmMotorsBus("/dev/ttyUSB0")
bus.connect()
try:
    bus.enter_lerobot_mode()
    bus.write_motion_params(acc=40, speed=350)
    bus.set_torque(True)
    p0 = bus.read_positions()
    print("Posición inicial (ticks):", p0)
    assert all(5 < p < 4090 for p in p0), f"Lectura inválida: {p0}"
    for delta in (57, -57, 0):
        cmd = list(p0)
        cmd[0] = max(200, min(3895, p0[0] + delta))
        print(f"Moviendo joint1 delta={delta:+d} ticks...")
        bus.write_positions(cmd)
        time.sleep(1.8)
    print("Posición final (ticks):", bus.read_positions())
finally:
    bus.exit_lerobot_mode()
    bus.disconnect()
