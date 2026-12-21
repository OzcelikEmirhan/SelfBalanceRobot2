# Python simülasyon modeli (07.12.2026)

- `bal.py`: JGB37 motor, parça yerleşiminden kütle özellikleri, doğrusallaştırma, LQR, düz çıkış katsayıları, toplu (vektörel) doğrusal olmayan simülasyon (IMU gürültüsü/DLPF, enkoder kuantalaması, gecikme, pil iç direnci, sürtünme).
- `loop.py`: gecikme + filtreler dahil doğrusal kapalı çevrim, kazanç/gecikme payları.
- `evalr.py`: 8 koşul × senaryolar (toparlanma, statik, 1 m, 90°, maks. açı, itme).
- CSV'ler: tarama sonuçları.

Örnek:
```python
from bal import robot, design, flat_matrices
p = robot(D=0.065, H=0.11, batt="low", imu_h=0.07)
c = design(p, thw=6, wthw=90, uw=3); print(c["K"]); print(flat_matrices(p))
```
