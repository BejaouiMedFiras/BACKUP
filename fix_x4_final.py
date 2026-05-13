import serial
import time

ser = serial.Serial("/dev/ttyUSB0", 128000, timeout=1)

print("1. Enable DTR")
ser.setDTR(False)
time.sleep(2)

print("2. Start scan command")
ser.write(bytes([0xA5, 0x65]))  # stop first
time.sleep(0.5)

ser.write(bytes([0xA5, 0x60]))  # start scan

print("3. KEEP ALIVE LOOP (important)")
for i in range(50):
    ser.write(bytes([0xA5, 0x60]))  # keep scan alive
    data = ser.read(50)
    print(i, len(data))
    time.sleep(0.1)

ser.close()
