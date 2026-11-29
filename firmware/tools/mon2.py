"""Reset the classic ESP32 into run mode (DTR=GPIO0 high, pulse RTS=EN) and log COM5 for N seconds."""
import sys
import time

import serial

secs, out = float(sys.argv[1]), sys.argv[2]
s = serial.Serial()
s.port, s.baudrate, s.timeout = 'COM5', 115200, 0.2
s.open()
s.dtr = False          # GPIO0 high -> normal boot, not bootloader
s.rts = True           # EN low  -> hold in reset
time.sleep(0.15)
s.reset_input_buffer()
s.rts = False          # EN high -> run
end = time.time() + secs
with open(out, 'w', encoding='utf-8', errors='replace') as f:
    while time.time() < end:
        d = s.read(4096)
        if d:
            t = d.decode('utf-8', 'replace')
            f.write(t)
            f.flush()
            sys.stdout.write(t)
            sys.stdout.flush()
s.close()
