import csv
import glob
import math
import os

# Busca el archivo CSV más reciente en la carpeta actual
archivos = sorted(glob.glob("myoki_*.csv"), key=os.path.getmtime)
if not archivos:
    raise FileNotFoundError("No se encontró ningún archivo myoki_*.csv en esta carpeta.")

archivo_csv = archivos[-1]
print(f"Analizando archivo: {archivo_csv}\n")

phis, thetas, psis = [], [], []
gxs, gys, gzs = [], [], []

with open(archivo_csv, mode="r", newline="", encoding="utf-8") as f:
    reader = csv.DictReader(f)
    for row in reader:
        ax = float(row["ax_g"])
        ay = float(row["ay_g"])
        az = float(row["az_g"])
        gx = float(row["gx_dps"])
        gy = float(row["gy_dps"])
        gz = float(row["gz_dps"])
        mx = float(row["mx_uT"])
        my = float(row["my_uT"])
        mz = float(row["mz_uT"])

        # Ángulos observados en radianes
        phi = math.atan2(ay, az)
        theta = math.atan2(-ax, math.sqrt(ay * ay + az * az))

        mx_h = (
            mx * math.cos(theta)
            + my * math.sin(phi) * math.sin(theta)
            + mz * math.cos(phi) * math.sin(theta)
        )
        my_h = my * math.cos(phi) - mz * math.sin(phi)
        psi = math.atan2(-my_h, mx_h)

        phis.append(phi)
        thetas.append(theta)
        psis.append(psi)
        gxs.append(gx)
        gys.append(gy)
        gzs.append(gz)

# Desenvuelve (unwrap) yaw para evitar saltos artificiales cerca de +-180°
for i in range(1, len(psis)):
    diff = psis[i] - psis[i - 1]
    while diff > math.pi:
        diff -= 2.0 * math.pi
    while diff < -math.pi:
        diff += 2.0 * math.pi
    psis[i] = psis[i - 1] + diff

def varianza(datos):
    n = len(datos)
    media = sum(datos) / n
    return sum((x - media) ** 2 for x in datos) / (n - 1)

RAD2_A_DEG2 = (180.0 / math.pi) ** 2

var_phi_rad = varianza(phis)
var_theta_rad = varianza(thetas)
var_psi_rad = varianza(psis)

var_phi_deg = var_phi_rad * RAD2_A_DEG2
var_theta_deg = var_theta_rad * RAD2_A_DEG2
var_psi_deg = var_psi_rad * RAD2_A_DEG2

print(f"Muestras analizadas: {len(phis)}\n")
print("=== MATRIZ R EN GRADOS^2 (si tu filtro trabaja en ° y °/s) ===")
print(f"R = diag({var_phi_deg:.6f}, {var_theta_deg:.6f}, {var_psi_deg:.6f})  [deg^2]\n")

print("=== MATRIZ R EN RADIANES^2 (si tu filtro trabaja en rad y rad/s) ===")
print(f"R = diag({var_phi_rad:.8f}, {var_theta_rad:.8f}, {var_psi_rad:.8f})  [rad^2]\n")

print("=== REFERENCIA DE RUIDO DEL GIROSCOPIO (útil para matriz Q) ===")
print(f"Varianza gyro [deg^2/s^2]: gx={varianza(gxs):.6f}, gy={varianza(gys):.6f}, gz={varianza(gzs):.6f}")
