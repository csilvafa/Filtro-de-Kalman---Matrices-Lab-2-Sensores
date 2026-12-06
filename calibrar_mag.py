import csv
import glob
import os

archivos = sorted(glob.glob("myoki_*.csv"), key=os.path.getmtime)
if not archivos:
    raise FileNotFoundError("No se encontró ningún archivo myoki_*.csv en esta carpeta.")

archivo_csv = archivos[-1]
print(f"Analizando grabación 3D: {archivo_csv}\n")

mxs, mys, mzs = [], [], []
with open(archivo_csv, mode="r", newline="", encoding="utf-8") as f:
    reader = csv.DictReader(f)
    for row in reader:
        mxs.append(float(row["mx_uT"]))
        mys.append(float(row["my_uT"]))
        mzs.append(float(row["mz_uT"]))

min_x, max_x = min(mxs), max(mxs)
min_y, max_y = min(mys), max(mys)
min_z, max_z = min(mzs), max(mzs)

off_x = (max_x + min_x) / 2.0
off_y = (max_y + min_y) / 2.0
off_z = (max_z + min_z) / 2.0

span_x = max_x - min_x
span_y = max_y - min_y
span_z = max_z - min_z

print(f"Rango X: [{min_x:.2f}, {max_x:.2f}] uT  (amplitud: {span_x:.2f} uT)")
print(f"Rango Y: [{min_y:.2f}, {max_y:.2f}] uT  (amplitud: {span_y:.2f} uT)")
print(f"Rango Z: [{min_z:.2f}, {max_z:.2f}] uT  (amplitud: {span_z:.2f} uT)\n")

if min(span_x, span_y, span_z) < 35.0:
    print("AVISO: Algún eje tuvo poca amplitud (< 35 uT). Conviene repetir el giro volteando más ese eje.\n")

print("=== PEGA ESTAS 3 LÍNEAS EN kalman_myoki.ino ===")
print(f"const float MAG_OFFSET_X = {off_x:.3f}f;")
print(f"const float MAG_OFFSET_Y = {off_y:.3f}f;")
print(f"const float MAG_OFFSET_Z = {off_z:.3f}f;")