#!/usr/bin/env python3

import serial
import sys

ser = serial.Serial('/dev/ttyTHS0', 9600, timeout=1)

try:
    while True:
        line = ser.readline().decode(errors='ignore').strip()
        print(line)
        if line:
            i = 0
            cnt = 0
            longitude = 0
            latitude = 0
            while ( line[i] != ' '):
                if ( line[i] == ',' ):
                    cnt+=1
                    continue
                if ( cnt == 1 ):
                    longitude *= 10
                    longitude += int(line[i])
                elif( cnt == 2 ):
                    latitude *= 10
                    latitude += int(line[i])
                else:
                    break

            print( longitude, latitude, sep = ' ' )

except KeyboardInterrupt:
    # Catch your Ctrl‑C here:
    print("\nInterrupted by user, exiting…")
finally:
    ser.close()
    sys.exit(0)
