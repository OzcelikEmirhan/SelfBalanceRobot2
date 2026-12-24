"""Robotun yazilimini USB kablosu olmadan, Wi-Fi uzerinden yukler.

Calistirma:  python3 tools/wifi_yukle.py            (--zorla: robotta ayni yazilim olsa da yukler)
1. Yazilimi derler (internet gerekmez).
2. Bilgisayar robotun Wi-Fi'ina gecene kadar bekler.
3. Yukler, robot yeniden baslayinca dogru yazilimin calistigini denetler.
Robot dengedeyken yuklenmez: once yatir, acil stopa bas. Yukleme yarida kalirsa eski yazilim calismaya devam eder.
"""
import http.client
import os
import re
import subprocess
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ENV = "adim7"
HOST = os.environ.get("ROBOT_HOST", "192.168.4.1")
WAIT_S = 300


def config(name):
    text = open(os.path.join(ROOT, "src", "config.h"), encoding="utf-8").read()
    return re.findall(name + r'\s*=\s*"([^"]*)"', text)[-1]


def running(timeout=2):
    """Calisan yazilim: (kimlik, bolum, durum); robota ulasilamiyorsa None, surum bilmiyorsa ()."""
    try:
        c = http.client.HTTPConnection(HOST, timeout=timeout)
        c.request("GET", "/surum")
        r = c.getresponse()
        body = r.read().decode("utf-8", "replace").split()
        c.close()
        return tuple(body) if r.status == 200 and len(body) == 3 else ()
    except (OSError, http.client.HTTPException):
        return None


def build():
    pio = os.path.expanduser("~/.platformio/penv/bin/pio")
    print("Derleniyor...")
    r = subprocess.run([pio if os.path.exists(pio) else "pio", "run", "-e", ENV], cwd=ROOT, capture_output=True, text=True)
    if r.returncode:
        sys.exit(r.stdout[-3000:] + r.stderr[-3000:] + "\nDerleme basarisiz, hicbir sey yuklenmedi.")
    image = open(os.path.join(ROOT, ".pio", "build", ENV, "firmware.bin"), "rb").read()
    if image[0] != 0xE9 or b"/guncelle" not in image:
        sys.exit("Bu yazilim kablosuz yuklemeyi icermiyor; yuklenirse bir daha kablo gerekir. Vazgecildi.")
    return image


def upload(image):
    c = http.client.HTTPConnection(HOST, timeout=30)
    c.putrequest("POST", "/guncelle")
    c.putheader("X-Sifre", config("OTA_PASS"))
    c.putheader("Content-Length", str(len(image)))
    c.endheaders()
    try:
        for i in range(0, len(image), 4096):
            c.send(image[i:i + 4096])
            print(f"\rYukleniyor... %{min(100, (i + 4096) * 100 // len(image))}", end="", flush=True)
    except OSError:
        pass  # robot reddedip kapattiysa nedeni yanitta
    print()
    try:
        r = c.getresponse()
        return r.status, r.read().decode("utf-8", "replace")
    except (OSError, http.client.HTTPException) as e:
        return 0, f"baglanti koptu ({e})"


def main():
    image = build()
    want = image[0xB0:0xB8].hex()  # esp_app_desc_t.app_elf_sha256
    ssid = config("WIFI_SSID")
    print(f"Hazir: {want}. Robotu yatir, acil stopa bas ve bilgisayari '{ssid}' agina bagla. Bekleniyor...")
    end = time.time() + WAIT_S
    now = running()
    while now is None and time.time() < end:
        time.sleep(1)
        now = running()
    if now is None:
        sys.exit(f"Robota ulasilamadi ({HOST}).")
    if now == ():
        sys.exit("Robottaki yazilim kablosuz yuklemeyi bilmiyor: bir kez USB ile yukle.")
    if now[0] == want and "--zorla" not in sys.argv:
        print("Robotta zaten bu yazilim var.")
        return
    status, text = upload(image)
    if status != 200:
        sys.exit(f"Yuklenmedi: {text}. Robotta eski yazilim duruyor.")
    print("Yazildi, robot yeniden basliyor. Robotun Wi-Fi'i kisa sure kapanir; bilgisayar kendisi baglanmazsa yeniden sec.")
    print("Bitti yazana kadar robotu kapatma.")
    time.sleep(3)
    end = time.time() + WAIT_S
    while time.time() < end:
        now = running()
        if now and now[0] != want:
            sys.exit("Yeni yazilim calismadi, robot eski yazilima dondu.")
        if now and now[2] == "kalici":
            print(f"Bitti: robotta {now[0]} calisiyor.")
            return
        time.sleep(1)
    sys.exit("Robot yeniden gorunmedi. Bilgisayarin robotun agina bagli oldugunu denetle ve komutu tekrarla.")


if __name__ == "__main__":
    main()
