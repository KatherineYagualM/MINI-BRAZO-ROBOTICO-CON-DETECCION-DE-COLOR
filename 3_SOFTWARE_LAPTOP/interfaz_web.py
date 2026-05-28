"""
interfaz_web.py — Interfaz web para el brazo robótico con IA embebida
Ejecutar: python3 interfaz_web.py
Abrir en: http://localhost:5000

Cámara:  USB local (auto-detecta por mayor saturación).
Serial:  Auto-detecta qué puerto es el BRAZO y cuál es el FOMO leyendo
         el mensaje de arranque de cada ESP32. No importa el orden de conexión.
Detección PRIMARIA:  Edge Impulse FOMO en ESP32 #2 (modelo 96×96, 4 clases).
Detección FALLBACK:  Python HSV en CPU si ESP32 #2 no está disponible.
"""
from flask import Flask, Response, jsonify, send_from_directory
import cv2, io, time, serial, base64, threading, collections, re, queue
import numpy as np
from PIL import Image

app = Flask(__name__)

BAUD       = 115200
STATIC_DIR = "/home/geo/Documentos/biomecanica ia edge/static"
CAM_INDEX  = 2                 # /dev/video2 — cámara USB externa (auto-detecta si falla)

# ── Auto-detección de puertos ESP32 ─────────────────────────────────
def _detectar_puertos():
    """
    Lee el mensaje de arranque de cada ttyUSB disponible (3 s por puerto)
    y clasifica cuál es el BRAZO y cuál es el FOMO.
    Devuelve (brazo_port, fomo_port). Cualquiera puede ser None si no se encontró.
    """
    import glob
    candidatos = sorted(glob.glob("/dev/ttyUSB*"))
    brazo, fomo = None, None
    print(f"[AUTO] Buscando ESP32 en: {candidatos}")
    for port in candidatos:
        try:
            s = serial.Serial()
            s.port = port; s.baudrate = BAUD
            s.timeout = 0.1; s.dsr_dtr = False; s.rts_cts = False
            s.dtr = False;   s.rts = False
            s.open()
            buf = b""
            t0 = time.time()
            while time.time() - t0 < 3.0:
                buf += s.read(512)
                if b"BRAZO ROBOTICO" in buf or b"FOMO v1" in buf:
                    break
            s.close()
            txt = buf.decode("utf-8", errors="replace")
            if "BRAZO ROBOTICO" in txt:
                brazo = port
                print(f"[AUTO] {port} → ESP32 #1 BRAZO (Xbox+servos)")
            elif "FOMO v1" in txt:
                fomo = port
                print(f"[AUTO] {port} → ESP32 #2 FOMO (IA)")
            else:
                print(f"[AUTO] {port} → no identificado")
        except Exception as e:
            print(f"[AUTO] {port} → error: {e}")
    if brazo is None and fomo is None:
        print("[AUTO] AVISO: no se encontró ningún ESP32 — usando defaults")
        brazo, fomo = "/dev/ttyUSB0", "/dev/ttyUSB1"
    elif brazo is None:
        print("[AUTO] AVISO: no se encontró BRAZO")
    elif fomo is None:
        print("[AUTO] AVISO: no se encontró FOMO (usará fallback HSV)")
    return brazo, fomo

BRAZO_PORT, FOMO_PORT = _detectar_puertos()
print(f"=== Interfaz Web Brazo Robótico ===")
print(f"Cámara: /dev/video{CAM_INDEX} (índice {CAM_INDEX})")
print(f"Brazo:  {BRAZO_PORT}")
print(f"FOMO:   {FOMO_PORT}")
print(f"Detección: {'Edge Impulse FOMO + fallback HSV' if FOMO_PORT else 'Python HSV (sin FOMO ESP32)'}")
print(f"Abre en: http://localhost:5000")

# ── Cámara local (hilo de captura continua) ──────────────────────
_frame_lock = threading.Lock()
_latest_bgr = None

def _camera_loop():
    global _latest_bgr
    cap = None
    idx = CAM_INDEX
    while True:
        try:
            if cap is None or not cap.isOpened():
                # Probar todos los índices; elegir el de mayor saturación
                # (la cámara externa sobre la mesa tiene colores más saturados
                #  que la integrada apuntando al techo/frente)
                best_cap = None; best_sat = -1; best_idx = -1
                for try_idx in range(8):
                    c = cv2.VideoCapture(try_idx)
                    if not c.isOpened():
                        c.release(); continue
                    c.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
                    c.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
                    for _ in range(3): c.read()
                    ret, f = c.read()
                    if ret and f is not None:
                        hsv_f = cv2.cvtColor(f, cv2.COLOR_BGR2HSV)
                        sat = float(hsv_f[:,:,1].mean())
                        brillo = float(f.mean())
                        print(f"[CAM] video{try_idx}: brillo={brillo:.0f} sat={sat:.0f}")
                        if brillo > 10 and sat > best_sat:
                            if best_cap: best_cap.release()
                            best_cap = c; best_sat = sat; best_idx = try_idx
                        else:
                            c.release()
                    else:
                        c.release()
                if best_cap:
                    cap = best_cap; idx = best_idx
                    print(f"[CAM] Usando cámara {idx} (sat={best_sat:.0f})")
                else:
                    time.sleep(2); continue
            ret, frame = cap.read()
            if ret and frame is not None:
                with _frame_lock:
                    _latest_bgr = frame
            else:
                cap.release(); cap = None
                time.sleep(0.5)
        except Exception as e:
            print(f"[CAM] Error: {e}")
            if cap: cap.release(); cap = None
            time.sleep(1)
        time.sleep(0.04)   # ~25 fps

threading.Thread(target=_camera_loop, daemon=True).start()

def get_latest_rgb() -> Image.Image | None:
    with _frame_lock:
        frame = _latest_bgr
    if frame is None:
        return None
    return Image.fromarray(cv2.cvtColor(frame, cv2.COLOR_BGR2RGB))

# ── Gestor serial compartido ─────────────────────────────────────
# Un solo hilo mantiene la conexión abierta; send_cmd() envía desde cualquier hilo.
_ser      = None
_ser_lock = threading.Lock()
_pick_done_event = threading.Event()   # señalado cuando ESP32 responde PICK_DONE

def send_cmd(cmd: str) -> bool:
    """Envía una línea al BRAZO ESP32 de forma thread-safe. Devuelve True si OK."""
    with _ser_lock:
        ser = _ser
    if ser is None:
        return False
    try:
        with _ser_lock:
            ser.write((cmd.rstrip("\n") + "\n").encode())
            ser.flush()
        return True
    except Exception as e:
        print(f"[SERIAL] Error al enviar: {e}")
        return False

# ── Estado global del brazo (leído por hilo de fondo) ───────────
estado = {
    "modo":         "DESCONOCIDO",
    "posicion":     {"B":"—","A1":"—","A2":"—","G":"—"},
    "ultimo_boton": "—",
    "log":          collections.deque(maxlen=30),
    "lock":         threading.Lock(),
}

def ts():
    return time.strftime("%H:%M:%S")

BOTONES_MAP = {
    "BASE":               "X → BASE seleccionado",
    "BRAZO1":             "Y → BRAZO 1 seleccionado",
    "BRAZO2":             "A → BRAZO 2 seleccionado",
    "PINZA":              "B → PINZA seleccionada",
    "HOME listo":         "DPad ↑ → HOME",
    "TRANSPORTE listo":   "DPad ↓ → TRANSPORTE",
    "PICK_DONE":          "Pick completado ✓",
    "MANDO CONECTADO":    "Mando conectado",
    "MANDO DESCONECTADO": "Mando desconectado",
}

def brazo_reader():
    global _ser
    while True:
        try:
            ser = serial.Serial()
            ser.port = BRAZO_PORT; ser.baudrate = BAUD
            ser.timeout = 1; ser.dtr = False; ser.rts = False
            ser.open()
            with _ser_lock:
                _ser = ser
            with estado["lock"]:
                estado["log"].append(f"[{ts()}] Puerto {BRAZO_PORT} abierto")
            while True:
                if ser.in_waiting:
                    raw = ser.readline().decode(errors="replace").strip()
                    if not raw or raw in ["0", ""]:
                        continue
                    with estado["lock"]:
                        estado["log"].append(f"[{ts()}] {raw}")
                        if "[MANUAL]" in raw:
                            estado["modo"] = "MANUAL"
                            for k, v in re.findall(r'\b([A-Z][A-Z0-9]*)=(\d+)', raw):
                                if k in estado["posicion"]:
                                    estado["posicion"][k] = v
                        elif "[IA]" in raw or "MODO IA" in raw:
                            estado["modo"] = "IA"
                        elif "MODO MANUAL" in raw:
                            estado["modo"] = "MANUAL"
                        elif "Sistema listo" in raw or "Servos listos" in raw:
                            estado["modo"] = "MANUAL"
                        raw_strip = raw.strip()
                        for k, v in BOTONES_MAP.items():
                            if raw_strip == k or raw_strip.startswith(k):
                                estado["ultimo_boton"] = v
                                break
                    # Señalar PICK_DONE para desbloquear escanear()
                    if "PICK_DONE" in raw:
                        _pick_done_event.set()
                time.sleep(0.01)
        except Exception as e:
            with _ser_lock:
                _ser = None
            with estado["lock"]:
                estado["modo"] = "DESCONECTADO"
                estado["log"].append(f"[{ts()}] Desconectado: {e}")
            time.sleep(3)

threading.Thread(target=brazo_reader, daemon=True).start()

# ── Conexión serial al ESP32 #2 (FOMO / Edge Impulse) ───────────
_fomo_ser  = None
_fomo_lock = threading.Lock()

def _fomo_reader():
    """Mantiene la conexión al ESP32 #2 (FOMO). Si se desconecta, reintenta."""
    global _fomo_ser
    while True:
        try:
            ser = serial.Serial()
            ser.port = FOMO_PORT; ser.baudrate = BAUD
            ser.timeout = 1; ser.dtr = False; ser.rts = False
            ser.open()
            with _fomo_lock:
                _fomo_ser = ser
            print(f"[FOMO] ESP32 #2 conectado en {FOMO_PORT}")
            while True:
                if ser.in_waiting:
                    ser.readline()   # vaciar buffer en espera
                time.sleep(0.1)
        except Exception as e:
            with _fomo_lock:
                _fomo_ser = None
            print(f"[FOMO] Sin ESP32 #2: {e} — reintentando en 5s")
            time.sleep(5)

threading.Thread(target=_fomo_reader, daemon=True).start()

def escanear_fomo(img_96: Image.Image, color: str):
    """
    Protocolo Edge Impulse FOMO con ESP32 #2:
      → "SCAN RED\\n"
      ← "READY\\n"
      → 27648 bytes RGB 96×96
      ← "FRAME_OK\\n"  (luego el ESP32 #2 corre inferencia ~700ms)
      ← "ZONE Z_FRONT\\n"  |  "NOTFOUND\\n"
    El ESP32 #2 también envía "TARGET Z_FRONT" al ESP32 #1 por cable GPIO25→26.
    Devuelve (zona_str | None, log[]).
    """
    log = []
    with _fomo_lock:
        ser = _fomo_ser
    if ser is None:
        log.append("← [FOMO] ESP32 #2 no disponible")
        return None, log

    try:
        arr96 = np.array(img_96.convert("RGB"))
        frame_bytes = arr96.tobytes()   # 27648 bytes exactos

        log.append(f"→ [FOMO] SCAN {color.upper()} (96×96, 27648 bytes)")
        with _fomo_lock:
            ser.reset_input_buffer()
            ser.write(f"SCAN {color.upper()}\n".encode())
            ser.flush()

        # Esperar READY (5 s)
        deadline = time.time() + 5
        ready = False
        while time.time() < deadline:
            with _fomo_lock:
                avail = ser.in_waiting
            if avail:
                with _fomo_lock:
                    line = ser.readline().decode(errors="replace").strip()
                if line == "READY":
                    ready = True
                    break
                elif line:
                    log.append(f"  [FOMO] {line}")
            time.sleep(0.02)

        if not ready:
            log.append("← [FOMO] Timeout esperando READY — ESP32 #2 sin respuesta")
            return None, log

        # Enviar imagen en chunks de 256 bytes
        with _fomo_lock:
            sent = 0
            while sent < len(frame_bytes):
                end = min(sent + 256, len(frame_bytes))
                ser.write(frame_bytes[sent:end])
                sent = end
            ser.flush()

        log.append("← [FOMO] Imagen enviada — esperando inferencia...")

        # Esperar ZONE o NOTFOUND (10 s — inferencia FOMO ~700 ms)
        deadline = time.time() + 10
        zona = None
        while time.time() < deadline:
            with _fomo_lock:
                avail = ser.in_waiting
            if avail:
                with _fomo_lock:
                    line = ser.readline().decode(errors="replace").strip()
                if not line:
                    continue
                log.append(f"  [FOMO] {line}")
                if line.startswith("ZONE ") and len(line.split()) == 2:
                    zona = line.split()[1]
                    break
                elif line == "NOTFOUND":
                    break
            time.sleep(0.05)

        if zona:
            log.append(f"← [FOMO] Detectado → {zona}")
        else:
            log.append("← [FOMO] No detectado")
        return zona, log

    except Exception as e:
        log.append(f"← [FOMO] Error: {e}")
        return None, log

# ── Capturar y procesar frame ────────────────────────────────────
def capturar_frame():
    img = get_latest_rgb()
    if img is None:
        raise RuntimeError("Cámara no disponible — revisa que esté conectada")
    arr  = np.array(img)
    cols = np.any(arr > 20, axis=(0, 2))
    l    = int(np.argmax(cols))
    r    = int(len(cols) - np.argmax(cols[::-1]))
    if r <= l:
        l, r = 0, img.width
    img_crop = img.crop((l, 0, r, img.height))
    img_48   = img_crop.resize((48, 48), Image.BICUBIC)
    img_96   = img_crop.resize((96, 96), Image.BICUBIC)   # para FOMO ESP32 #2
    return img_crop, img_48, img_96

def img_b64(img, fmt="JPEG", quality=80):
    buf = io.BytesIO()
    img.save(buf, format=fmt, quality=quality)
    return base64.b64encode(buf.getvalue()).decode()

# ── Preprocesado de imagen ────────────────────────────────────────
def preprocesar_frame(arr_rgb: np.ndarray) -> np.ndarray:
    """
    1. CLAHE en canal L  → quita sombras y normaliza brillo
    2. Gamma 0.55 en V   → levanta zonas MUY oscuras (azul oscuro V=23 → V=55)
                           sin quemar las claras (V=200 → V=225)
    3. Saturación ×1.3   → leve boost de color, no aplasta oscuros
    4. Unsharp mask suave → nitidez sin artefactos
    """
    # Quitar sombras: CLAHE sobre luminosidad
    lab = cv2.cvtColor(arr_rgb, cv2.COLOR_RGB2LAB)
    l, a, b = cv2.split(lab)
    tileH = max(1, arr_rgb.shape[0] // 4)
    tileW = max(1, arr_rgb.shape[1] // 4)
    clahe = cv2.createCLAHE(clipLimit=2.5, tileGridSize=(tileW, tileH))
    l = clahe.apply(l)
    arr = cv2.cvtColor(cv2.merge([l, a, b]), cv2.COLOR_LAB2RGB)

    # Gamma en V + saturación suave
    hsv = cv2.cvtColor(arr, cv2.COLOR_RGB2HSV).astype(np.float32)
    hsv[:, :, 2] = np.power(hsv[:, :, 2] / 255.0, 0.55) * 255   # levanta oscuros
    hsv[:, :, 1] = np.clip(hsv[:, :, 1] * 1.3, 0, 255)           # saturación suave
    arr = cv2.cvtColor(hsv.astype(np.uint8), cv2.COLOR_HSV2RGB)

    # Nitidez suave
    blur = cv2.GaussianBlur(arr, (0, 0), 1.0)
    arr = cv2.addWeighted(arr, 1.4, blur, -0.4, 0)

    return np.clip(arr, 0, 255).astype(np.uint8)

# ── Detección de color por Python (HSV sobre imagen preprocesada) ─
# Centros de zona en espacio 48×48 (deben coincidir con el firmware)
ZONE_CENTERS = [
    ("Z_LEFT_UP",   11, 15),
    ("Z_FRONT",     22, 12),
    ("Z_RIGHT_UP",  32, 15),
    ("Z_RIGHT_LOW", 37, 30),
]

def detectar_color_hsv(arr_proc: np.ndarray, color: str):
    """
    Detecta color en imagen RGB 48×48 ya preprocesada (saturación boosteada).
    Umbrales calibrados para imagen con CLAHE + saturación ×1.3.
    Devuelve (cx, cy, num_pixels). cx=-1 si no encontrado.
    """
    hsv = cv2.cvtColor(arr_proc, cv2.COLOR_RGB2HSV)
    h, s, v = hsv[:, :, 0], hsv[:, :, 1], hsv[:, :, 2]

    # Excluir borde 3px (artefactos de crop) y verde del robot
    interior = np.zeros((48, 48), bool)
    interior[3:45, 3:45] = True
    not_green = ~((h >= 50) & (h <= 92))   # excluir verde del robot/estructura

    color_up = color.upper()
    if color_up == "RED":
        # Rojo puro: H<14 o H>158 — excluye el rango naranja-amarillo (H=14-46)
        mask = (((h < 14) | (h > 158)) & (s > 80) & (v > 90)
                & interior & not_green)
    elif color_up == "BLUE":
        # Calibrado real: H=88-132, S>80, V>65
        mask = ((h >= 88) & (h <= 132)) & (s > 80) & (v > 65) & interior
    elif color_up == "YELLOW":
        # Crayón amarillo-naranja: H=14-50, S>70, V>100 — no solapa con rojo (H<14)
        mask = ((h >= 14) & (h <= 50)) & (s > 70) & (v > 100) & interior
    else:
        return -1, -1, 0

    cnt = int(np.sum(mask))
    if cnt < 4:
        return -1, -1, cnt

    ys_where, xs_where = np.where(mask)
    return int(np.mean(xs_where)), int(np.mean(ys_where)), cnt

def zona_mas_cercana(cx: int, cy: int) -> str:
    best_z, best_d = ZONE_CENTERS[0][0], float("inf")
    for name, zx, zy in ZONE_CENTERS:
        d = (cx - zx) ** 2 + (cy - zy) ** 2
        if d < best_d:
            best_d, best_z = d, name
    return best_z

# ── Escanear color — FOMO primero, HSV como fallback ────────────
def escanear(color):
    img_full, img_48, img_96 = capturar_frame()
    arr_48   = np.array(img_48)
    arr_proc = preprocesar_frame(arr_48)
    img_proc = Image.fromarray(arr_proc)

    res = {
        "color": color, "zona": None, "confianza": None, "centroide": None,
        "metodo": None, "log": [],
        "img_full": img_b64(img_full.resize((320, 240), Image.BICUBIC)),
        "img_48":   img_b64(img_48.resize((192, 192), Image.NEAREST)),
        "img_proc": img_b64(img_proc.resize((192, 192), Image.NEAREST)),
    }

    zona        = None
    fomo_dispone = (_fomo_ser is not None)

    # ── Método 1: Edge Impulse FOMO (ESP32 #2) ───────────────────
    if fomo_dispone:
        res["log"].append("→ [FOMO] Edge Impulse — enviando imagen al ESP32 #2...")
        zona, log_fomo = escanear_fomo(img_96, color)
        res["log"].extend(log_fomo)
        if zona:
            res["metodo"]    = "Edge Impulse FOMO"
            res["confianza"] = "FOMO ≥0.50"
    else:
        res["log"].append("→ [FOMO] ESP32 #2 no conectado — usando fallback HSV")

    # ── Método 2: Python HSV (fallback) ─────────────────────────
    if zona is None:
        res["log"].append("→ [HSV] Fallback: detección Python HSV...")
        res["log"].append("   Filtro: CLAHE + gamma + saturación ×1.3 + nitidez")
        cx, cy, cnt = detectar_color_hsv(arr_proc, color)
        if cx >= 0:
            zona             = zona_mas_cercana(cx, cy)
            res["metodo"]    = "Python HSV (fallback)"
            res["confianza"] = f"{cnt} px"
            res["centroide"] = f"({cx},{cy})"
            res["log"].append(f"← [HSV] Centroide=({cx},{cy})  píxeles={cnt}")
            res["log"].append(f"← [HSV] Zona: {zona}")
        else:
            res["log"].append(f"← [HSV] Sin detección (px={cnt}, mínimo=4)")

    if zona is None:
        res["zona"] = "NOTFOUND"
        return res

    res["zona"] = zona
    _pick_done_event.clear()

    # Si FOMO envió TARGET directamente al ESP32 #1 por cable UART2,
    # no hace falta reenviarlo. Solo lo enviamos si fue HSV (fallback).
    if res["metodo"] != "Edge Impulse FOMO":
        res["log"].append(f"→ TARGET {zona} (serial USB → ESP32 #1)")
        ok = send_cmd(f"TARGET {zona}")
        if not ok:
            res["log"].append("ERROR: Sin conexión serial al ESP32 #1")
            return res
    else:
        res["log"].append(f"→ TARGET {zona} ya enviado por cable GPIO25→26")

    # Esperar PICK_DONE del ESP32 #1 (timeout 18 s)
    res["log"].append("← Esperando PICK_DONE del ESP32 #1...")
    done = _pick_done_event.wait(timeout=18)
    if done:
        res["log"].append("← PICK_DONE ✓  Brazo completó el pick")
    else:
        res["log"].append("← Timeout — verifica firmware ESP32 #1")

    return res

# ── Rutas Flask ──────────────────────────────────────────────────
@app.route("/")
def index():
    return HTML

@app.route("/static/<path:filename>")
def static_files(filename):
    return send_from_directory(STATIC_DIR, filename)

@app.route("/stream")
def stream():
    def gen():
        while True:
            with _frame_lock:
                frame = _latest_bgr
            if frame is not None:
                ret, buf = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 72])
                if ret:
                    yield (b"--frame\r\nContent-Type: image/jpeg\r\n\r\n"
                           + buf.tobytes() + b"\r\n")
            time.sleep(0.05)
    return Response(gen(), mimetype="multipart/x-mixed-replace; boundary=frame")

@app.route("/camara")
def camara():
    try:
        img = get_latest_rgb()
        if img is None:
            return Response(b"", mimetype="image/jpeg")
        arr  = np.array(img)
        cols = np.any(arr > 20, axis=(0, 2))
        l, r = int(np.argmax(cols)), int(len(cols) - np.argmax(cols[::-1]))
        if r <= l:
            l, r = 0, img.width
        img  = img.crop((l, 0, r, img.height)).resize((320, 240), Image.BICUBIC)
        buf  = io.BytesIO(); img.save(buf, "JPEG", quality=70); buf.seek(0)
        return Response(buf.read(), mimetype="image/jpeg")
    except Exception:
        return Response(b"", mimetype="image/jpeg")

@app.route("/estado")
def get_estado():
    with estado["lock"]:
        return jsonify({
            "modo":         estado["modo"],
            "posicion":     dict(estado["posicion"]),
            "ultimo_boton": estado["ultimo_boton"],
            "log":          list(estado["log"])[-15:],
        })

@app.route("/modo/<modo>")
def set_modo(modo):
    if modo.upper() not in ["IA", "MANUAL"]:
        return jsonify({"error": "modo inválido"}), 400
    ok = send_cmd(f"MODO {modo.upper()}")
    if ok:
        return jsonify({"ok": True, "modo": modo.upper()})
    return jsonify({"error": "Sin conexión serial al ESP32"}), 500

@app.route("/detectar/<color>")
def detectar(color):
    if color.upper() not in ["YELLOW", "BLUE", "RED"]:
        return jsonify({"error": "Color no válido"}), 400
    return jsonify(escanear(color))

# ── HTML ─────────────────────────────────────────────────────────
HTML = """<!DOCTYPE html>
<html lang="es">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Brazo Robótico IA</title>
<style>
*{box-sizing:border-box;margin:0;padding:0}
body{font-family:'Segoe UI',sans-serif;background:#0f0f1a;color:#eee;min-height:100vh}
header{background:#1a1a2e;padding:14px 20px;display:flex;align-items:center;justify-content:space-between;border-bottom:2px solid #2a2a4a;flex-wrap:wrap;gap:10px}
header h1{font-size:1.2rem;color:#7eb8f7}
header p{color:#555;font-size:0.78rem}

.modo-badge{display:flex;align-items:center;gap:10px;background:#111;border-radius:20px;padding:8px 16px;border:2px solid #333;transition:border-color .4s}
.modo-dot{width:12px;height:12px;border-radius:50%;transition:all .3s}
.modo-dot.manual{background:#f5c518;box-shadow:0 0 10px #f5c518;animation:pulse 1.5s infinite}
.modo-dot.ia{background:#4dff91;box-shadow:0 0 10px #4dff91;animation:pulse 1.5s infinite}
.modo-dot.off{background:#444;animation:none}
.modo-texto{font-size:0.88rem;font-weight:bold}
.modo-texto.manual{color:#f5c518}
.modo-texto.ia{color:#4dff91}
.modo-texto.off{color:#555}
@keyframes pulse{0%,100%{opacity:1}50%{opacity:.5}}

.layout{display:grid;grid-template-columns:260px 1fr 260px;gap:16px;padding:16px;max-width:1300px;margin:auto}
.panel{display:flex;flex-direction:column;gap:12px}
.card{background:#1a1a2e;border-radius:12px;padding:14px;border:1px solid #2a2a4a}
.card h3{font-size:0.78rem;color:#7eb8f7;margin-bottom:10px;text-transform:uppercase;letter-spacing:1px}

.camara-live img{width:100%;border-radius:8px;display:block;background:#0a0a14}
.cam-label{font-size:0.7rem;color:#444;text-align:center;padding:4px}

.btn-color{width:100%;padding:14px;border:none;border-radius:12px;font-size:1rem;font-weight:bold;cursor:pointer;margin-bottom:8px;transition:all .2s;letter-spacing:1px;display:flex;align-items:center;justify-content:center;gap:8px}
.btn-color:hover{transform:scale(1.03);filter:brightness(1.15)}
.btn-color:disabled{opacity:.4;cursor:not-allowed;transform:none}
.btn-yellow{background:#f5c518;color:#111}
.btn-blue{background:#3a7bd5;color:#fff}
.btn-red{background:#e63946;color:#fff}
.btn-green{background:#2a8a3a;color:#fff}
.btn-guia{width:100%;padding:10px;border:2px solid #2a2a4a;border-radius:10px;background:#111;color:#666;cursor:pointer;font-size:0.82rem;transition:all .2s}
.btn-guia:hover{border-color:#7eb8f7;color:#7eb8f7}

.monitor{background:#060610;border-radius:8px;padding:10px;font-family:'Courier New',monospace;font-size:0.78rem;height:200px;overflow-y:auto;border:1px solid #7eb8f733;line-height:1.6}
.monitor:empty::after{content:"Esperando mensajes del ESP32...";color:#333;font-style:italic}
.mon-manual{color:#f5c518;font-weight:bold}
.mon-ia{color:#4dff91;font-weight:bold}
.mon-pick{color:#ff9800;font-weight:bold}
.mon-pos{color:#aaddff}
.mon-btn{color:#ff88ff}
.mon-warn{color:#ff6b6b}
.mon-default{color:#8899bb}

.pos-grid{display:grid;grid-template-columns:1fr 1fr;gap:8px}
.pos-item{background:#111;border-radius:8px;padding:8px;text-align:center}
.pos-label{font-size:0.7rem;color:#555;margin-bottom:2px}
.pos-value{font-size:1.2rem;font-weight:bold;color:#7eb8f7}
.ultimo-btn{background:#111;border-radius:8px;padding:8px 12px;font-size:0.82rem;color:#f5c518;text-align:center;margin-top:6px}

.imagenes{display:grid;grid-template-columns:1fr 1fr 1fr;gap:10px;margin-bottom:10px}
.img-box{text-align:center}
.img-box img{border-radius:8px;border:1px solid #2a2a4a;width:100%;image-rendering:pixelated;display:block;margin-bottom:4px}
.img-box span{font-size:0.7rem;color:#444}

.zona-badge{display:inline-block;padding:8px 18px;border-radius:20px;font-size:1.05rem;font-weight:bold;margin:8px 0;background:#1a3a1a;color:#4dff91;border:2px solid #4dff91}
.zona-badge.notfound{background:#3a1a1a;color:#ff6b6b;border-color:#ff6b6b}
.info-row{display:flex;gap:10px;flex-wrap:wrap;margin:6px 0}
.info-item{background:#111;border-radius:8px;padding:6px 10px;font-size:0.8rem}
.info-item span{color:#7eb8f7;font-weight:bold}
.log-box{background:#0a0a14;border-radius:8px;padding:10px;font-family:monospace;font-size:0.75rem;max-height:160px;overflow-y:auto;border:1px solid #1a1a2e}
.log-in{color:#4dff91}.log-out{color:#7eb8f7}.log-err{color:#ff6b6b}

.spinner{display:none;text-align:center;padding:20px}
.spinner.active{display:block}
.spinner-ring{display:inline-block;width:36px;height:36px;border:4px solid #333;border-top-color:#7eb8f7;border-radius:50%;animation:spin .8s linear infinite}
@keyframes spin{to{transform:rotate(360deg)}}

.modal-overlay{display:none;position:fixed;inset:0;background:rgba(0,0,0,.88);z-index:100;align-items:center;justify-content:center}
.modal-overlay.open{display:flex}
.modal{background:#1a1a2e;border-radius:16px;padding:20px;max-width:700px;width:95%;border:1px solid #2a2a4a;position:relative;max-height:92vh;overflow-y:auto}
.modal h2{color:#7eb8f7;margin-bottom:14px;font-size:1rem}
.btn-cerrar{position:absolute;top:12px;right:14px;background:none;border:none;color:#555;font-size:1.4rem;cursor:pointer}
.btn-cerrar:hover{color:#fff}
.mando-img{width:100%;border-radius:10px;margin-bottom:16px;border:1px solid #2a2a4a}
.ctrl-grid{display:grid;grid-template-columns:1fr 1fr;gap:8px}
.ctrl-item{background:#111;border-radius:10px;padding:10px 12px;display:flex;align-items:flex-start;gap:10px}
.ctrl-btn{min-width:32px;height:32px;border-radius:6px;display:flex;align-items:center;justify-content:center;font-weight:bold;font-size:0.82rem;flex-shrink:0;color:#fff}
.cx{background:#2a7a4a}.cy{background:#b89a00}.ca{background:#2a4a8a}.cb{background:#8a2a2a}
.cdpad{background:#333;border-radius:50%}.clb{background:#444;font-size:0.7rem}
.ctrl-info{font-size:0.8rem;line-height:1.5;color:#bbb}
.ctrl-info b{color:#7eb8f7}

.status-bar{background:#111;border-top:1px solid #1a1a2e;padding:7px 20px;font-size:0.78rem;color:#444;text-align:center}
.status-ok{color:#4dff91}.status-err{color:#ff6b6b}
</style>
</head>
<body>

<header>
  <div>
    <h1>Brazo Robótico con IA Embebida</h1>
    <p>Detección Python HSV · ESP32 · Cámara USB local</p>
  </div>
  <div class="modo-badge" id="modoBadge">
    <div class="modo-dot off" id="modoDot"></div>
    <span class="modo-texto off" id="modoTexto">Conectando...</span>
  </div>
</header>

<div class="layout">

  <!-- Columna izquierda -->
  <div class="panel">
    <div class="card">
      <h3>Cámara en vivo</h3>
      <div class="camara-live">
        <img id="camaraLive" src="/camara" alt="Cam">
      </div>
      <div class="cam-label" id="camLabel">Cámara USB · en vivo</div>
    </div>

    <div class="card">
      <h3>Selecciona el color</h3>
      <button class="btn-color btn-yellow" onclick="buscar('YELLOW')">AMARILLO</button>
      <button class="btn-color btn-blue"   onclick="buscar('BLUE')">AZUL</button>
      <button class="btn-color btn-red"    onclick="buscar('RED')">ROJO</button>
      <div style="display:flex;gap:8px;margin-bottom:8px">
        <button style="flex:1;padding:10px;border:2px solid #4dff91;border-radius:10px;background:#111;color:#4dff91;font-weight:bold;cursor:pointer;font-size:0.85rem" onclick="setModo('IA')">MODO IA</button>
        <button style="flex:1;padding:10px;border:2px solid #f5c518;border-radius:10px;background:#111;color:#f5c518;font-weight:bold;cursor:pointer;font-size:0.85rem" onclick="setModo('MANUAL')">MANUAL</button>
      </div>
      <button class="btn-guia" onclick="document.getElementById('modalGuia').classList.add('open')">
        Guia del mando Xbox
      </button>
    </div>
  </div>

  <!-- Columna central -->
  <div class="panel">
    <div class="spinner" id="spinner">
      <div class="spinner-ring"></div>
      <p style="margin-top:10px;color:#444;font-size:0.85rem">Analizando...</p>
    </div>

    <div class="card" id="cardImagenes" style="display:none">
      <h3>Imagenes procesadas</h3>
      <div class="imagenes">
        <div class="img-box"><img id="imgFull" src="" alt="Captura"><span>Captura completa</span></div>
        <div class="img-box"><img id="img48"   src="" alt="48x48"><span>Original 48×48</span></div>
        <div class="img-box"><img id="imgProc" src="" alt="proc"><span>Filtrado (lo que detecta la IA)</span></div>
      </div>
    </div>

    <div class="card" id="cardResultado" style="display:none">
      <h3>Detección Python HSV</h3>
      <div id="zonaBadge" class="zona-badge">—</div>
      <div class="info-row">
        <div class="info-item">Método: <span id="infoMetodo">—</span></div>
        <div class="info-item">Píxeles: <span id="infoConf">—</span></div>
        <div class="info-item">Centroide: <span id="infoCentroide">—</span></div>
      </div>
      <h3 style="margin-top:10px">Log</h3>
      <div class="log-box" id="logBox"></div>
    </div>

    <div class="card" id="cardInicial">
      <h3>Como usar</h3>
      <p style="color:#444;font-size:0.86rem;line-height:1.8">
        1. Conecta el mando Xbox → <b style="color:#f5c518">DPad ← (MANUAL)</b> para mover<br>
        2. Pon los crayones en la mesa frente a la cámara<br>
        3. Pulsa <b style="color:#4dff91">MODO IA</b> y selecciona el color<br>
        4. El brazo detecta y recoge automáticamente<br>
        5. <b style="color:#f5c518">DPad ← (MANUAL)</b> para ajuste fino con joystick
      </p>
    </div>
  </div>

  <!-- Columna derecha -->
  <div class="panel">
    <div class="card">
      <h3>Posicion actual del brazo</h3>
      <div class="pos-grid">
        <div class="pos-item"><div class="pos-label">BASE (B)</div><div class="pos-value" id="posB">—</div></div>
        <div class="pos-item"><div class="pos-label">BRAZO 1</div><div class="pos-value" id="posA1">—</div></div>
        <div class="pos-item"><div class="pos-label">BRAZO 2</div><div class="pos-value" id="posA2">—</div></div>
        <div class="pos-item"><div class="pos-label">PINZA (G)</div><div class="pos-value" id="posG">—</div></div>
      </div>
      <div class="ultimo-btn" id="ultimoBtn">Último: —</div>
    </div>

    <div class="card">
      <h3>Monitor Serial (ESP32)</h3>
      <div class="monitor" id="monitorBox"></div>
    </div>
  </div>

</div>

<div class="status-bar" id="statusBar">Sistema listo · selecciona un color para comenzar</div>

<!-- Modal Guía del Mando -->
<div class="modal-overlay" id="modalGuia" onclick="if(event.target===this)this.classList.remove('open')">
  <div class="modal">
    <button class="btn-cerrar" onclick="document.getElementById('modalGuia').classList.remove('open')">✕</button>
    <h2>Guia del mando Xbox Wireless</h2>
    <img src="/static/mando.webp" alt="Mando Xbox" class="mando-img">
    <div class="ctrl-grid">
      <div class="ctrl-item"><div class="ctrl-btn cdpad">←</div><div class="ctrl-info"><b>DPad IZQUIERDA</b><br>MODO MANUAL — joystick mueve servos</div></div>
      <div class="ctrl-item"><div class="ctrl-btn cdpad">→</div><div class="ctrl-info"><b>DPad DERECHA</b><br>MODO IA — espera detección de color</div></div>
      <div class="ctrl-item"><div class="ctrl-btn cdpad">↑</div><div class="ctrl-info"><b>DPad ARRIBA</b><br>HOME — posición inicial segura</div></div>
      <div class="ctrl-item"><div class="ctrl-btn cdpad">↓</div><div class="ctrl-info"><b>DPad ABAJO</b><br>TRANSPORTE — posición para mover</div></div>
      <div class="ctrl-item"><div class="ctrl-btn cx">X</div><div class="ctrl-info"><b>X → Selecciona BASE</b><br>Joystick ←→ rota izq/der</div></div>
      <div class="ctrl-item"><div class="ctrl-btn cy">Y</div><div class="ctrl-info"><b>Y → Selecciona BRAZO 1</b><br>Joystick ↑↓ sube/baja</div></div>
      <div class="ctrl-item"><div class="ctrl-btn ca">A</div><div class="ctrl-info"><b>A → Selecciona BRAZO 2</b><br>Joystick ↑↓ extiende/recoge</div></div>
      <div class="ctrl-item"><div class="ctrl-btn cb">B</div><div class="ctrl-info"><b>B → Selecciona PINZA</b><br>Joystick ↑↓ abre/cierra</div></div>
      <div class="ctrl-item"><div class="ctrl-btn clb">LB</div><div class="ctrl-info"><b>LB — Velocidad LENTA</b><br>Movimiento fino y preciso</div></div>
      <div class="ctrl-item"><div class="ctrl-btn clb">RB</div><div class="ctrl-info"><b>RB — Velocidad RAPIDA</b><br>Movimiento ágil</div></div>
    </div>
  </div>
</div>

<script>
// Cámara en vivo — JPEG periódico (más compatible que MJPEG en todos los navegadores)
const camImg = document.getElementById('camaraLive');
function refrescarCamara() {
  const nuevo = new Image();
  nuevo.onload = () => { camImg.src = nuevo.src; };
  nuevo.src = '/camara?' + Date.now();
}
setInterval(refrescarCamara, 100); // 10 fps

// ── Estado del brazo ───────────────────────────────────────────
function actualizarEstado(){
  fetch('/estado').then(r=>r.json()).then(d=>{
    const dot  = document.getElementById('modoDot');
    const txt  = document.getElementById('modoTexto');
    const badge= document.getElementById('modoBadge');
    if(d.modo==='MANUAL'){
      dot.className='modo-dot manual'; txt.className='modo-texto manual';
      txt.textContent='MODO MANUAL'; badge.style.borderColor='#f5c518';
    } else if(d.modo==='IA'){
      dot.className='modo-dot ia'; txt.className='modo-texto ia';
      txt.textContent='MODO IA'; badge.style.borderColor='#4dff91';
    } else if(d.modo==='DESCONECTADO'){
      dot.className='modo-dot off'; txt.className='modo-texto off';
      txt.textContent='Sin conexion ESP32'; badge.style.borderColor='#555';
    } else {
      dot.className='modo-dot off'; txt.className='modo-texto off';
      txt.textContent=d.modo; badge.style.borderColor='#444';
    }
    const p = d.posicion;
    document.getElementById('posB').textContent  = p.B  ||'—';
    document.getElementById('posA1').textContent = p.A1 ||'—';
    document.getElementById('posA2').textContent = p.A2 ||'—';
    document.getElementById('posG').textContent  = p.G  ||'—';
    document.getElementById('ultimoBtn').textContent = 'Último: '+(d.ultimo_boton||'—');
    const mon = document.getElementById('monitorBox');
    const lines = (d.log||[]);
    if(lines.length===0){
      mon.innerHTML='<span style="color:#333;font-style:italic">Esperando mensajes...</span>';
    } else {
      mon.innerHTML = lines.map(l=>{
        let c='mon-default';
        if(l.includes('[MANUAL]')||l.includes('MODO MANUAL')) c='mon-manual';
        else if(l.includes('[IA]')||l.includes('MODO IA'))    c='mon-ia';
        else if(l.includes('Pick:')||l.includes('PICK_DONE')||l.includes('TARGET')) c='mon-pick';
        else if(l.includes('B=')||l.includes('A1='))           c='mon-pos';
        else if(l.includes('BASE')||l.includes('BRAZO')||l.includes('PINZA')) c='mon-btn';
        else if(l.includes('Error')||l.includes('ERROR'))      c='mon-warn';
        return `<div class="${c}">${l}</div>`;
      }).join('');
      mon.scrollTop = mon.scrollHeight;
    }
  }).catch(()=>{});
}
setInterval(actualizarEstado, 1000);
actualizarEstado();

// ── Cambiar modo ───────────────────────────────────────────────
function setModo(modo){
  fetch('/modo/'+modo).then(r=>r.json()).then(d=>{
    if(d.ok) document.getElementById('statusBar').innerHTML='Modo cambiado a <b>'+modo+'</b>';
    else document.getElementById('statusBar').innerHTML='Error: '+d.error;
  }).catch(e=>{ document.getElementById('statusBar').innerHTML='Error: '+e; });
}

// ── Detectar color ─────────────────────────────────────────────
function buscar(color){
  document.querySelectorAll('.btn-color').forEach(b=>b.disabled=true);
  document.getElementById('spinner').classList.add('active');
  document.getElementById('cardImagenes').style.display='none';
  document.getElementById('cardResultado').style.display='none';
  document.getElementById('cardInicial').style.display='none';
  document.getElementById('statusBar').innerHTML=`Buscando <b>${color}</b>...`;
  document.getElementById('statusBar').className='status-bar';

  fetch('/detectar/'+color)
    .then(r=>r.json())
    .then(data=>{
      document.getElementById('imgFull').src='data:image/jpeg;base64,'+data.img_full;
      document.getElementById('img48').src='data:image/jpeg;base64,'+data.img_48;
      document.getElementById('imgProc').src='data:image/jpeg;base64,'+(data.img_proc||data.img_48);
      document.getElementById('cardImagenes').style.display='block';
      const zona=data.zona||'NOTFOUND';
      const badge=document.getElementById('zonaBadge');
      badge.textContent=zona==='NOTFOUND'?'No encontrado':'ZONA: '+zona;
      badge.className='zona-badge'+(zona==='NOTFOUND'?' notfound':'');
      document.getElementById('infoMetodo').textContent=data.metodo||'—';
      document.getElementById('infoConf').textContent=data.confianza||'—';
      document.getElementById('infoCentroide').textContent=data.centroide||'—';
      const log=document.getElementById('logBox');
      log.innerHTML=(data.log||[]).map(l=>{
        let c=l.startsWith('→')?'log-out':l.startsWith('ERROR')?'log-err':'log-in';
        return `<div class="${c}">${l}</div>`;
      }).join('');
      log.scrollTop=log.scrollHeight;
      document.getElementById('cardResultado').style.display='block';
      if(zona!=='NOTFOUND'){
        document.getElementById('statusBar').innerHTML=`<b>${color}</b> → <b>${zona}</b> — brazo moviéndose`;
        document.getElementById('statusBar').className='status-bar status-ok';
      } else {
        document.getElementById('statusBar').innerHTML=`<b>${color}</b> no detectado`;
        document.getElementById('statusBar').className='status-bar status-err';
      }
    })
    .catch(e=>{
      document.getElementById('statusBar').innerHTML='Error: '+e;
      document.getElementById('statusBar').className='status-bar status-err';
    })
    .finally(()=>{
      document.getElementById('spinner').classList.remove('active');
      document.querySelectorAll('.btn-color').forEach(b=>b.disabled=false);
    });
}
</script>
</body>
</html>"""

if __name__ == "__main__":
    app.run(host="0.0.0.0", port=5000, debug=False, threaded=True)
