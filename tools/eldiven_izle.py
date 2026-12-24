"""Eldivenden gelen komutlari terminalde gosterir. Karta hicbir komut gondermez (motor/denge calistirmaz).

Calistirma:  ~/.platformio/penv/bin/python tools/eldiven_izle.py
Cikis:       Ctrl+C
Not: port acilinca kart yeniden baslar.
"""
import glob
import re
import sys
import time

import serial

ports = sys.argv[1:] or sorted(glob.glob("/dev/cu.usbserial*") + glob.glob("/dev/cu.SLAB*") + glob.glob("/dev/cu.wchusb*"))
if not ports:
    sys.exit("Kart bulunamadi: USB kablosunu kontrol et.")
s = serial.Serial()
s.port, s.baudrate, s.timeout, s.dtr, s.rts, s.exclusive = ports[0], 115200, 0.1, False, False, True
try:
    s.open()
except serial.SerialException as e:
    sys.exit(f"Port acilamadi (baska bir program kullaniyor olabilir): {e}")
s.rts = True
time.sleep(0.1)
s.rts = False
print(f"{ports[0]} dinleniyor. Eldiveni hareket ettir. Cikis: Ctrl+C\n", flush=True)

buf = b""
try:
    while True:
        buf += s.read(4096)
        while b"\n" in buf:
            raw, buf = buf.split(b"\n", 1)
            line = raw.decode("utf8", "replace").strip()
            saat = time.strftime("%H:%M:%S")
            if "ELDIVEN: " in line:
                print(f"{saat}  >>>  {line.split('ELDIVEN: ')[1]}", flush=True)
            elif "Eldiven" in line or "Brownout" in line:
                print(f"{saat}  {line.lstrip('> ')}", flush=True)
            elif "iletisim" in line:
                m = re.search(r"eldiven (.*?) \|", line)
                print(f"{saat}  (durum: {m.group(1) if m else line})", flush=True)
except KeyboardInterrupt:
    print("\nbitti")
except serial.SerialException as e:
    print(f"\nBaglanti koptu: {e}")
finally:
    s.close()
