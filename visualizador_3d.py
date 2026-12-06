import json
import math
import numpy as np
import zmq
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

ZMQ_ENDPOINT = "tcp://127.0.0.1:5555"
TOPIC = "imu"

# Conexión ZeroMQ en modo suscriptor
context = zmq.Context()
sub_socket = context.socket(zmq.SUB)
sub_socket.connect(ZMQ_ENDPOINT)
sub_socket.setsockopt_string(zmq.SUBSCRIBE, TOPIC)

# Estado actual de orientación (grados)
estado = {"roll": 0.0, "pitch": 0.0, "yaw": 0.0, "yaw_offset": 0.0}

# --- 1. ALINEACIÓN CON EL MARCO DEL BMI160 ---  # <--- NUEVO
INTERCAMBIAR_XY = False  # Pon True si sostienes la protoboard con la 'Y' del BMI160 al frente
SIGNO_ROLL  =  1         # Cambia a -1 si la inclinación lateral va al revés
SIGNO_PITCH = 1         # Invierte convención aeronáutica para que subir la punta suba la flecha
SIGNO_YAW   = -1         # Sincroniza el giro horario/antihorario con la vista 3D

def matriz_rotacion(roll_deg, pitch_deg, yaw_deg):
    phi = math.radians(roll_deg)
    theta = math.radians(pitch_deg)
    psi = math.radians(yaw_deg)

    cp, sp = math.cos(phi), math.sin(phi)
    ct, st = math.cos(theta), math.sin(theta)
    cy, sy = math.cos(psi), math.sin(psi)

    Rz = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]])
    Ry = np.array([[ct, 0.0, st], [0.0, 1.0, 0.0], [-st, 0.0, ct]])
    Rx = np.array([[1.0, 0.0, 0.0], [0.0, cp, -sp], [0.0, sp, cp]])
    return Rz @ Ry @ Rx

# Geometría de la protoboard (largo X=1.6, ancho Y=1.0, alto Z=0.16)
L, W, H = 0.80, 0.50, 0.08
vertices_base = np.array([
    [-L, -W, -H], [ L, -W, -H], [ L,  W, -H], [-L,  W, -H],  # Cara inferior (0..3)
    [-L, -W,  H], [ L, -W,  H], [ L,  W,  H], [-L,  W,  H],  # Cara superior (4..7)
])

# Triángulo indicador del frente (+X) sobre la cara superior
frente_base = np.array([
    [L * 0.92,  0.0,      H + 0.005],
    [L * 0.45, -W * 0.35, H + 0.005],
    [L * 0.45,  W * 0.35, H + 0.005],
])

def construir_caras(v):
    return [
        [v[0], v[1], v[2], v[3]],  # Abajo
        [v[4], v[5], v[6], v[7]],  # Arriba
        [v[0], v[1], v[5], v[4]],  # Lateral -Y
        [v[2], v[3], v[7], v[6]],  # Lateral +Y
        [v[1], v[2], v[6], v[5]],  # Frente +X
        [v[4], v[7], v[3], v[0]],  # Atrás -X
    ]

# Configuración de la ventana 3D
fig = plt.figure(figsize=(8, 6.5))
ax = fig.add_subplot(111, projection="3d")
ax.set_xlim([-1.3, 1.3])
ax.set_ylim([-1.3, 1.3])
ax.set_zlim([-1.1, 1.1])
ax.set_box_aspect([1, 1, 0.85])
ax.set_xlabel("X")
ax.set_ylabel("Y")
ax.set_zlabel("Z")
ax.view_init(elev=25, azim=180)  # <--- NUEVO: Mira desde atrás (-X) hacia adelante (+X)

colores_caras = ["#1f2937", "#006699", "#94a3b8", "#94a3b8", "#e11d48", "#64748b"]
placa_3d = Poly3DCollection(construir_caras(vertices_base), facecolors=colores_caras,
                            edgecolors="#0f172a", linewidths=1.0, alpha=0.92)
ax.add_collection3d(placa_3d)

frente_3d = Poly3DCollection([frente_base], facecolors="#facc15", edgecolors="#0f172a", linewidths=0.8)
ax.add_collection3d(frente_3d)

# Ejes locales del sensor (X=Rojo, Y=Verde, Z=Azul)
eje_x, = ax.plot([0, 1.1], [0, 0], [0, 0], color="#dc2626", linewidth=2.2, label="X (Roll)")
eje_y, = ax.plot([0, 0], [0, 1.1], [0, 0], color="#16a34a", linewidth=2.2, label="Y (Pitch)")
eje_z, = ax.plot([0, 0], [0, 0], [0, 0.9], color="#2563eb", linewidth=2.2, label="Z (Yaw)")
ax.legend(loc="upper left", fontsize=8)

titulo = ax.set_title("Esperando datos ZeroMQ...", fontsize=11, fontweight="bold")
fig.text(0.5, 0.02, "Tecla [C]: Centrar frente (Yaw = 0°)   |   Tecla [R]: Restaurar rumbo magnético",
         ha="center", fontsize=9, color="#334155")

def on_key(event):
    if event.key in ("c", "C"):
        estado["yaw_offset"] = estado["yaw"]
    elif event.key in ("r", "R"):
        estado["yaw_offset"] = 0.0

fig.canvas.mpl_connect("key_press_event", on_key)

def actualizar(_frame):
    # Vaciar cola ZMQ para mostrar siempre el último paquete sin retraso
    ultimo_dato = None
    while True:
        try:
            msg = sub_socket.recv_string(flags=zmq.NOBLOCK)
            _, json_str = msg.split(" ", 1)
            ultimo_dato = json.loads(json_str)
        except zmq.Again:
            break

    if ultimo_dato is not None:
        kf = ultimo_dato["kf"]
        estado["roll"] = kf["roll"]
        estado["pitch"] = kf["pitch"]
        estado["yaw"] = kf["yaw"]

    # --- 2. APLICAR SIGNOS Y ALINEACIÓN ---  # <--- NUEVO
    r = estado["roll"] * SIGNO_ROLL
    p = estado["pitch"] * SIGNO_PITCH
    y = (estado["yaw"] - estado["yaw_offset"]) * SIGNO_YAW
    if INTERCAMBIAR_XY:
        r, p = p, r

    R = matriz_rotacion(r, p, y)

    # Rotar placa y triángulo frontal
    v_rot = vertices_base @ R.T
    placa_3d.set_verts(construir_caras(v_rot))
    frente_3d.set_verts([frente_base @ R.T])

    # Rotar ejes locales
    ux, uy, uz = R[:, 0] * 1.15, R[:, 1] * 1.15, R[:, 2] * 0.95
    eje_x.set_data([0, ux[0]], [0, ux[1]])
    eje_x.set_3d_properties([0, ux[2]])
    eje_y.set_data([0, uy[0]], [0, uy[1]])
    eje_y.set_3d_properties([0, uy[2]])
    eje_z.set_data([0, uz[0]], [0, uz[1]])
    eje_z.set_3d_properties([0, uz[2]])

    titulo.set_text(f"Kalman 3D (ZeroMQ)  |  Roll: {r:6.1f}°   Pitch: {p:6.1f}°   Yaw: {y:6.1f}°")
    return placa_3d, frente_3d, eje_x, eje_y, eje_z, titulo

anim = FuncAnimation(fig, actualizar, interval=30, blit=False, cache_frame_data=False)

try:
    plt.show()
finally:
    sub_socket.close()
    context.term()