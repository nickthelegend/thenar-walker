"""Log COM5 to a file for N seconds without resetting the board on open."""
import sys
import time

import serial

port, secs, out = 'COM5', float(sys.argv[1]), sys.argv[2]
s = serial.Serial()
s.port, s.baudrate, s.timeout = port, 115200, 0.2
s.dtr = False
s.rts = False
s.open()
s.dtr = False
s.rts = False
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
