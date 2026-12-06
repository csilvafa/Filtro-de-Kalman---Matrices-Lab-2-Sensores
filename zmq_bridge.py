import csv
import json
import time
import serial
import zmq

SERIAL_PORT = "COM3"
BAUD_RATE = 115200
ZMQ_ENDPOINT = "tcp://*:5555"
TOPIC = "imu"
LOG_CSV = "kalman_sesion.csv"

# Configurar publicador ZeroMQ
context = zmq.Context()
pub_socket = context.socket(zmq.PUB)
pub_socket.bind(ZMQ_ENDPOINT)

# Abrir puerto serie
ser = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=1)
time.sleep(0.2)
ser.reset_input_buffer()

print(f"Puente ZeroMQ activo: {SERIAL_PORT} @ {BAUD_RATE} -> {ZMQ_ENDPOINT} (tópico: '{TOPIC}')")
print(f"Guardando respaldo de sesión en: {LOG_CSV}")
print("Si la ESP32 se reinició al abrir el puerto, espera 3 s sin moverla...\n")

count = 0
with open(LOG_CSV, mode="w", newline="", encoding="utf-8") as csv_file:
    writer = csv.writer(csv_file)
    writer.writerow(["t_s", "roll_obs", "pitch_obs", "yaw_obs", "roll_kf", "pitch_kf", "yaw_kf"])

    try:
        while True:
            raw_line = ser.readline().decode("utf-8", errors="ignore").strip()
            if not raw_line or raw_line.startswith("#") or raw_line.startswith("t_s"):
                if raw_line.startswith("#"):
                    print(raw_line)
                continue

            parts = raw_line.split(",")
            if len(parts) != 7:
                continue

            try:
                t_s, r_obs, p_obs, y_obs, r_kf, p_kf, y_kf = map(float, parts)
            except ValueError:
                continue

            payload = {
                "t_s": t_s,
                "obs": {"roll": r_obs, "pitch": p_obs, "yaw": y_obs},
                "kf": {"roll": r_kf, "pitch": p_kf, "yaw": y_kf},
            }

            # Publicar mensaje por ZeroMQ
            pub_socket.send_string(f"{TOPIC} {json.dumps(payload)}")

            # Guardar fila en CSV
            writer.writerow([t_s, r_obs, p_obs, y_obs, r_kf, p_kf, y_kf])

            count += 1
            if count % 50 == 0:
                print(f"[{count} muestras] KF -> Roll: {r_kf:6.2f}° | Pitch: {p_kf:6.2f}° | Yaw: {y_kf:6.2f}°")

    except KeyboardInterrupt:
        print("\nPuente detenido por el usuario.")
    finally:
        ser.close()
        pub_socket.close()
        context.term()