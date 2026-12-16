import struct, time, serial

with serial.Serial("/dev/ttyUSB0", baudrate=1000000, timeout=0.5) as ser:
    time.sleep(0.5)
    ser.reset_input_buffer()
    leidas = 0
    while leidas < 8:
        if ser.read(3) == b"\xff\xff\xff" and ser.read(1) == b"\x1a":
            p = ser.read(26)
            if len(p) == 26 and ((-sum(b"\x1a" + p[:25])) & 0xFF) == p[25]:
                ticks = struct.unpack("<6H", p[13:25])
                grados = [round((t - 2048) * 360.0 / 4096.0, 1) for t in ticks]
                print(f"Trama {leidas+1:02d} | Ticks: {ticks} | Grados: {grados}")
                leidas += 1
