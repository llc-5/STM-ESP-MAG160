import serial, sys, time

PORT = 'COM9'
SECS = 25

ser = serial.Serial(PORT, 115200, timeout=0.2)
# 硬复位：EN 拉低再释放，DTR 保持高避免进下载模式
ser.setDTR(False)
ser.setRTS(True)
time.sleep(0.15)
ser.setRTS(False)
ser.setDTR(False)

out = open(r'C:\Users\18383\mag160_monitor.log', 'wb')
end = time.time() + SECS
try:
    while time.time() < end:
        d = ser.read(4096)
        if d:
            out.write(d)
            out.flush()
finally:
    out.close()
    ser.close()
