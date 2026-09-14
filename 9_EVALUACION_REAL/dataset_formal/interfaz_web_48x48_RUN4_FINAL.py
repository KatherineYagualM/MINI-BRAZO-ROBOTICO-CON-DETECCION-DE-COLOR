"""
interfaz_web.py — Interfaz web para el brazo robótico con IA embebida
Ejecutar: python3 interfaz_web.py
Abrir en: http://localhost:5000

Cámara:  USB local directa (auto-detecta por mayor saturación; no requiere OBS).
Serial Windows: BRAZO=COM8, FOMO=COM7.
Detección PRIMARIA:  Edge Impulse FOMO en ESP32 #2 (modelo INT8 48×48).
Fallback 1: detección clásica RGB dentro del ESP32 #2 si FOMO no detecta.
Fallback 2: Python HSV en CPU si el ESP32 #2 no produce una zona.
"""
from flask import Flask, Response, jsonify, send_from_directory
import cv2, io, time, serial, base64, threading, collections, re, queue
from pathlib import Path
import csv, json
from datetime import datetime
import numpy as np
from PIL import Image

app = Flask(__name__)

BAUD       = 115200
BASE_DIR = Path(__file__).resolve().parent
STATIC_DIR = str(BASE_DIR / "static")
CAM_INDEX  = 1   # USB CAMERA verificada

# ── Puertos Windows verificados para esta reconstrucción ─────────
# ESP32 #1 / BRAZO = COM8
# ESP32 #2 / FOMO  = COM7
BRAZO_PORT = "COM5"
FOMO_PORT = "COM8"
print("=== Interfaz Web Brazo Robótico — 48×48 Windows ===")
print("Cámara: USB local directa (auto-detección 0..7)")
print(f"Brazo:  {BRAZO_PORT}")
print(f"FOMO:   {FOMO_PORT}")
print("Detección: Edge Impulse FOMO 48×48 + fallbacks registrados")
print("Abre en: http://localhost:5000")

# ── Cámara local (hilo de captura continua) ──────────────────────
_frame_lock = threading.Lock()
_latest_bgr = None

def _camera_loop():
    global _latest_bgr

    while True:
        cap = None
        try:
            cap = cv2.VideoCapture(CAM_INDEX, cv2.CAP_DSHOW)

            if not cap.isOpened():
                cap.release()
                cap = cv2.VideoCapture(CAM_INDEX)

            if not cap.isOpened():
                print(f"[CAM] No se pudo abrir c?mara {CAM_INDEX}")
                time.sleep(2)
                continue

            cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)

            print(f"[CAM] Usando USB CAMERA fija: ?ndice {CAM_INDEX}")

            while True:
                ret, frame = cap.read()

                if not ret or frame is None:
                    print("[CAM] Frame perdido ? reintentando...")
                    break

                with _frame_lock:
                    _latest_bgr = frame

                time.sleep(0.04)

        except Exception as e:
            print(f"[CAM] Error: {e}")

        finally:
            if cap is not None:
                cap.release()

        time.sleep(1)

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


def _cerrar_fomo_locked():
    """Cerrar el puerto FOMO. Debe llamarse con _fomo_lock adquirido."""
    global _fomo_ser
    if _fomo_ser is not None:
        try:
            _fomo_ser.close()
        except Exception:
            pass
    _fomo_ser = None


def conectar_fomo() -> bool:
    """
    Abre COM7 una sola vez y verifica el firmware mediante PING/PONG.
    No existe un hilo lector de fondo: nadie puede robar READY/FRAME_OK/ZONE.
    """
    global _fomo_ser
    with _fomo_lock:
        if _fomo_ser is not None and _fomo_ser.is_open:
            return True

        try:
            ser = serial.Serial()
            ser.port = FOMO_PORT
            ser.baudrate = BAUD
            ser.timeout = 0.20
            ser.dsrdtr = False
            ser.rtscts = False
            ser.dtr = False
            ser.rts = False
            ser.open()

            # Al abrir el CP210x el ESP32 puede reiniciarse. La prueba directa
            # recuperada mostró que ~2 s son suficientes para terminar el boot.
            time.sleep(2.0)
            ser.reset_input_buffer()
            ser.write(b"PING\n")
            ser.flush()

            deadline = time.time() + 2.0
            pong = False
            while time.time() < deadline:
                line = ser.readline().decode(errors="replace").strip()
                if line == "PONG":
                    pong = True
                    break

            if not pong:
                ser.close()
                print(f"[FOMO] {FOMO_PORT} abrió, pero no respondió PONG")
                return False

            _fomo_ser = ser
            print(f"[FOMO] ESP32 #2 verificado en {FOMO_PORT} (PONG)")
            return True

        except Exception as e:
            print(f"[FOMO] No se pudo abrir {FOMO_PORT}: {e}")
            _fomo_ser = None
            return False


def escanear_fomo(img_48: Image.Image, color: str):
    """
    Protocolo del firmware FOMO 48×48 recuperado:
      → "SCAN RED\\n"
      ← "READY\\n"
      → 6912 bytes RGB (48×48×3)
      ← "FRAME_OK\\n"
      ← logs de inferencia
      ← "ZONE Z_FRONT\\n" | "NOTFOUND\\n"

    Devuelve (zona | None, log[]). Los logs permiten distinguir FOMO de
    la detección clásica RGB interna del ESP32.
    """
    log = []

    if not conectar_fomo():
        log.append(f"← [FOMO] ESP32 #2 no disponible en {FOMO_PORT}")
        return None, log

    arr48 = np.array(img_48.convert("RGB"), dtype=np.uint8)
    frame_bytes = arr48.tobytes()
    if len(frame_bytes) != 6912:
        log.append(f"← [FOMO] ERROR: frame={len(frame_bytes)} bytes; esperado=6912")
        return None, log

    global _fomo_ser
    with _fomo_lock:
        ser = _fomo_ser
        if ser is None:
            log.append("← [FOMO] conexión perdida")
            return None, log

        try:
            ser.reset_input_buffer()
            log.append(f"→ [FOMO] SCAN {color.upper()} (48×48 RGB, 6912 bytes)")
            ser.write(f"SCAN {color.upper()}\n".encode())
            ser.flush()

            # Esperar READY
            deadline = time.time() + 5.0
            ready = False
            while time.time() < deadline:
                line = ser.readline().decode(errors="replace").strip()
                if not line:
                    continue
                log.append(f"  [FOMO] {line}")
                if line == "READY":
                    ready = True
                    break

            if not ready:
                log.append("← [FOMO] Timeout esperando READY")
                _cerrar_fomo_locked()
                return None, log

            # Enviar exactamente el frame que espera el firmware 48×48.
            sent = 0
            while sent < len(frame_bytes):
                end = min(sent + 256, len(frame_bytes))
                ser.write(frame_bytes[sent:end])
                sent = end
            ser.flush()
            log.append("→ [FOMO] Imagen enviada: 6912 bytes")

            # Esperar resultado y conservar TODOS los mensajes de diagnóstico.
            deadline = time.time() + 10.0
            zona = None
            while time.time() < deadline:
                line = ser.readline().decode(errors="replace").strip()
                if not line:
                    continue
                log.append(f"  [FOMO] {line}")
                if line.startswith("ZONE ") and len(line.split()) == 2:
                    zona = line.split()[1]
                    break
                if line == "NOTFOUND":
                    break

            if zona:
                log.append(f"← [FOMO] Zona devuelta por ESP32 #2: {zona}")
            else:
                log.append("← [FOMO] ESP32 #2 no devolvió zona")
            return zona, log

        except Exception as e:
            log.append(f"← [FOMO] Error serial: {e}")
            _cerrar_fomo_locked()
            return None, log


# Intentar conectar al iniciar. Si falla, escanear_fomo() reintentará.
threading.Thread(target=conectar_fomo, daemon=True).start()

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
    return img_crop, img_48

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
    img_full, img_48 = capturar_frame()
    arr_48   = np.array(img_48)
    arr_proc = preprocesar_frame(arr_48)
    img_proc = Image.fromarray(arr_proc)

    res = {
        "color": color, "zona": None, "confianza": None, "centroide": None,
        "metodo": None, "log": [],
        "img_full": img_b64(img_full.resize((320, 240), Image.BICUBIC)),
        "img_48":   img_b64(img_48.resize((192, 192), Image.NEAREST)),
        "img_proc": img_b64(img_proc.resize((192, 192), Image.NEAREST)),
        "_eval_full_exact": img_b64(img_full, fmt="JPEG", quality=95),
        "_eval_fomo48_exact": img_b64(img_48, fmt="PNG"),
    }

    zona = None
    zona_desde_esp32_fomo = False

    # ── Método 1: ESP32 #2 — FOMO 48×48; puede activar fallback RGB interno ──
    res["log"].append("→ [FOMO] Enviando entrada RGB 48×48 al ESP32 #2...")
    zona, log_fomo = escanear_fomo(img_48, color)
    res["log"].extend(log_fomo)

    if zona:
        zona_desde_esp32_fomo = True
        uso_rgb_interno = any("FOMO sin deteccion" in x for x in log_fomo)

        # Recuperar metadatos impresos por el firmware si están disponibles.
        for entry in log_fomo:
            m = re.search(r"conf=([0-9]*\.?[0-9]+)", entry)
            if m:
                res["confianza"] = m.group(1)
            m = re.search(r"centroide=\(([-0-9]+),\s*([-0-9]+)\)", entry)
            if m:
                res["centroide"] = f"({m.group(1)},{m.group(2)})"

        if uso_rgb_interno:
            res["metodo"] = "ESP32 RGB fallback (FOMO miss)"
            if res["confianza"] is None:
                res["confianza"] = "N/A"
        else:
            res["metodo"] = "Edge Impulse FOMO 48×48"
            if res["confianza"] is None:
                res["confianza"] = "umbral firmware ≥0.15"

    # ── Método 2: Python HSV, solo si el ESP32 #2 no produjo zona ─────────
    if zona is None:
        res["log"].append("→ [HSV] Fallback de laptop: detección Python HSV...")
        res["log"].append("   Filtro: CLAHE + gamma + saturación ×1.3 + nitidez")
        cx, cy, cnt = detectar_color_hsv(arr_proc, color)
        if cx >= 0:
            zona             = zona_mas_cercana(cx, cy)
            res["metodo"]    = "Python HSV fallback"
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

    # Si la zona vino del ESP32 #2, éste ya envió TARGET por GPIO25→GPIO26,
    # independientemente de si la obtuvo con FOMO o con su fallback RGB interno.
    if zona_desde_esp32_fomo:
        res["log"].append(f"→ TARGET {zona} ya enviado por GPIO25→26")
    else:
        res["log"].append(f"→ TARGET {zona} (USB → ESP32 #1)")
        ok = send_cmd(f"TARGET {zona}")
        if not ok:
            res["log"].append("ERROR: Sin conexión serial al ESP32 #1")
            return res

    # Esperar PICK_DONE del ESP32 #1 (timeout 18 s)
    res["log"].append("← Esperando PICK_DONE del ESP32 #1...")
    done = _pick_done_event.wait(timeout=18)
    if done:
        res["log"].append("← PICK_DONE ✓  Brazo completó el pick")
    else:
        res["log"].append("← Timeout PICK_DONE — la detección puede seguir siendo válida")

    return res

# ── Rutas Flask ──────────────────────────────────────────────────

# ============================================================
# REVIEW EVALUATION LOGGER ? 48 REAL-WORLD TRIALS
# SOLO REGISTRO: no cambia FOMO, thresholds, zonas ni fallbacks.
# ============================================================

EVAL_PLAN = BASE_DIR / "trial_protocol_48_FINAL.csv"
EVAL_RESULTS = BASE_DIR / "results_48.csv"
EVAL_DATA_DIR = BASE_DIR / "trial_data"
EVAL_DATA_DIR.mkdir(exist_ok=True)

_eval_lock = threading.Lock()

EVAL_FIELDS = [
    "trial_id",
    "timestamp",
    "scene_type",
    "requested_color",
    "gt_color",
    "gt_zone",
    "physical_placement",
    "expected",
    "predicted_zone",
    "method",
    "confidence",
    "centroid",
    "fomo_inference_us",
    "fomo_inference_ms",
    "fomo_detected",
    "fomo_predicted_class",
    "fomo_class_correct",
    "fomo_zone_correct",
    "internal_rgb_fallback",
    "python_hsv_fallback",
    "pick_done",
    "fomo_only_correct",
    "system_correct",
]


def _eval_load_plan():
    if not EVAL_PLAN.exists():
        raise RuntimeError(f"No existe protocolo EVAL: {EVAL_PLAN}")

    with EVAL_PLAN.open("r", encoding="utf-8", newline="") as f:
        return list(csv.DictReader(f))


def _eval_completed_count():
    if not EVAL_RESULTS.exists():
        return 0

    with EVAL_RESULTS.open("r", encoding="utf-8", newline="") as f:
        return sum(1 for _ in csv.DictReader(f))


def _eval_next_trial():
    plan = _eval_load_plan()
    n = _eval_completed_count()

    if n >= len(plan):
        return None

    return plan[n]


def _eval_instruction(trial):
    return (
        f'{trial["trial_id"]}: '
        f'PON={trial["shown_color"]} | '
        f'UBICACION={trial["physical_placement"]} | '
        f'PULSA={trial["button_to_press"]}'
    )


def _eval_parse_result(res):
    log = res.get("log", [])

    inference_us = None
    raw_class = ""

    for entry in log:
        m = re.search(r"FOMO_INFERENCE_US=(\d+)", entry)
        if m:
            inference_us = int(m.group(1))

        m = re.search(
            r"Deteccion:\s*([A-Za-z0-9_]+)\s+conf=",
            entry
        )
        if m:
            raw_class = m.group(1)

    method = res.get("metodo") or ""

    internal_rgb = (
        method == "ESP32 RGB fallback (FOMO miss)"
        or any("FOMO sin deteccion" in x for x in log)
    )

    python_hsv = method == "Python HSV fallback"

    fomo_detected = (
        "Edge Impulse FOMO" in method
        and not internal_rgb
        and not python_hsv
    )

    # PICK_DONE is true only when completion is explicitly confirmed.
    # Do not count "Waiting for PICK_DONE" or "Timeout PICK_DONE".
    pick_done = any(
        ("Brazo complet? el pick" in x)
        or ("PICK_DONE ?" in x)
        or ("robotic pick completed" in x)
        for x in log
    )

    return {
        "fomo_inference_us": inference_us,
        "fomo_inference_ms":
            round(inference_us / 1000.0, 3)
            if inference_us is not None else "",
        "fomo_detected": fomo_detected,
        "fomo_predicted_class":
            raw_class if fomo_detected else "",
        "internal_rgb_fallback": internal_rgb,
        "python_hsv_fallback": python_hsv,
        "pick_done": pick_done,
    }


def _eval_save_b64(path, payload):
    if payload:
        path.write_bytes(base64.b64decode(payload))


def _eval_record(trial, res):
    parsed = _eval_parse_result(res)

    predicted_zone = res.get("zona") or "NOTFOUND"
    scene = trial["scene_type"]

    expected_class = {
        "BLUE": "blue_object",
        "RED": "red_object",
        "YELLOW": "yellow_object",
    }.get(trial["requested_color"], "")

    if scene == "POSITIVE":
        fomo_class_correct = (
            parsed["fomo_detected"]
            and parsed["fomo_predicted_class"] == expected_class
        )

        fomo_zone_correct = (
            parsed["fomo_detected"]
            and predicted_zone == trial["gt_zone"]
        )

        fomo_only_correct = (
            fomo_class_correct and fomo_zone_correct
        )

        system_correct = (
            predicted_zone == trial["gt_zone"]
        )

    else:
        # EMPTY/DISTRACTOR:
        # el color solicitado NO est? presente.
        fomo_class_correct = ""
        fomo_zone_correct = ""
        fomo_only_correct = not parsed["fomo_detected"]
        system_correct = predicted_zone == "NOTFOUND"

    record = {
        "trial_id": trial["trial_id"],
        "timestamp": datetime.now().isoformat(timespec="seconds"),
        "scene_type": scene,
        "requested_color": trial["requested_color"],
        "gt_color": trial["gt_color"],
        "gt_zone": trial["gt_zone"],
        "physical_placement": trial["physical_placement"],
        "expected": trial["expected"],
        "predicted_zone": predicted_zone,
        "method": res.get("metodo") or "NONE",
        "confidence": res.get("confianza") or "",
        "centroid": res.get("centroide") or "",
        "fomo_inference_us": parsed["fomo_inference_us"] or "",
        "fomo_inference_ms": parsed["fomo_inference_ms"],
        "fomo_detected": int(parsed["fomo_detected"]),
        "fomo_predicted_class": parsed["fomo_predicted_class"],
        "fomo_class_correct":
            int(fomo_class_correct)
            if fomo_class_correct != "" else "",
        "fomo_zone_correct":
            int(fomo_zone_correct)
            if fomo_zone_correct != "" else "",
        "internal_rgb_fallback":
            int(parsed["internal_rgb_fallback"]),
        "python_hsv_fallback":
            int(parsed["python_hsv_fallback"]),
        "pick_done":
            int(parsed["pick_done"]),
        "fomo_only_correct":
            int(fomo_only_correct),
        "system_correct":
            int(system_correct),
    }

    trial_dir = EVAL_DATA_DIR / trial["trial_id"]
    trial_dir.mkdir(exist_ok=True)

    _eval_save_b64(
        trial_dir / f'{trial["trial_id"]}_full.jpg',
        res.get("_eval_full_exact")
    )

    _eval_save_b64(
        trial_dir / f'{trial["trial_id"]}_fomo48.png',
        res.get("_eval_fomo48_exact")
    )

    _eval_save_b64(
        trial_dir / f'{trial["trial_id"]}_processed.jpg',
        res.get("img_proc")
    )

    json_record = {
        "trial": trial,
        "result": record,
        "serial_log": res.get("log", []),
    }

    with (
        trial_dir / f'{trial["trial_id"]}_result.json'
    ).open("w", encoding="utf-8") as f:
        json.dump(
            json_record,
            f,
            indent=2,
            ensure_ascii=False
        )

    new_file = not EVAL_RESULTS.exists()

    with EVAL_RESULTS.open(
        "a",
        encoding="utf-8",
        newline=""
    ) as f:
        w = csv.DictWriter(
            f,
            fieldnames=EVAL_FIELDS
        )

        if new_file:
            w.writeheader()

        w.writerow(record)

    return record


try:
    _first_eval = _eval_next_trial()

    print("")
    print("=" * 65)

    if _first_eval:
        print("[EVAL] PROXIMO TRIAL")
        print("[EVAL]", _eval_instruction(_first_eval))
    else:
        print("[EVAL] EXPERIMENTO YA COMPLETO")

    print("=" * 65)
    print("")

except Exception as e:
    print("[EVAL] ERROR:", e)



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
    color = color.upper()

    if color not in ["YELLOW", "BLUE", "RED"]:
        return jsonify({"error": "Color no valido"}), 400

    with _eval_lock:
        trial = _eval_next_trial()

        if trial is None:
            return jsonify({
                "error": "Los 48 trials ya estan completos."
            }), 409

        expected_button = trial["button_to_press"].upper()

        if color != expected_button:
            return jsonify({
                "error":
                    f'{trial["trial_id"]}: debes pulsar '
                    f'{expected_button}, no {color}.',
                "trial_id": trial["trial_id"],
                "pon": trial["shown_color"],
                "ubicacion": trial["physical_placement"],
                "pulsa": expected_button,
            }), 409

        print("")
        print("=" * 65)
        print("[EVAL] EJECUTANDO:", _eval_instruction(trial))
        print("=" * 65)

        res = escanear(color)

        record = _eval_record(trial, res)

        res["eval_trial_id"] = trial["trial_id"]
        res["eval_recorded"] = True
        res["eval_fomo_inference_ms"] = (
            record["fomo_inference_ms"]
        )

        res.pop("_eval_full_exact", None)
        res.pop("_eval_fomo48_exact", None)

        next_trial = _eval_next_trial()

        if next_trial:
            res["eval_next"] = _eval_instruction(next_trial)

            print("[EVAL] GUARDADO:", trial["trial_id"])
            print(
                "[EVAL] SIGUIENTE:",
                _eval_instruction(next_trial)
            )

        else:
            res["eval_next"] = "COMPLETADO 48/48"

            print("[EVAL] GUARDADO:", trial["trial_id"])
            print(
                "[EVAL] ===== COMPLETADO 48/48 ====="
            )

        return jsonify(res)


HTML = """<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Embedded AI Robotic Arm</title>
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
    <h1>Embedded AI Robotic Arm</h1>
    <p>FOMO INT8 48x48 | Dual ESP32 | Direct USB Camera</p>
  </div>
  <div class="modo-badge" id="modoBadge">
    <div class="modo-dot off" id="modoDot"></div>
    <span class="modo-texto off" id="modoTexto">Connecting...</span>
  </div>
</header>

<div class="layout">

  <!-- Columna izquierda -->
  <div class="panel">
    <div class="card">
      <h3>Live Camera</h3>
      <div class="camara-live">
        <img id="camaraLive" src="/camara" alt="Cam">
      </div>
      <div class="cam-label" id="camLabel">USB Camera | Live</div>
    </div>

    <div class="card">
      <h3>Select Target Color</h3>
      <button class="btn-color btn-yellow" onclick="buscar('YELLOW')">YELLOW</button>
      <button class="btn-color btn-blue"   onclick="buscar('BLUE')">BLUE</button>
      <button class="btn-color btn-red"    onclick="buscar('RED')">RED</button>
      <div style="display:flex;gap:8px;margin-bottom:8px">
        <button style="flex:1;padding:10px;border:2px solid #4dff91;border-radius:10px;background:#111;color:#4dff91;font-weight:bold;cursor:pointer;font-size:0.85rem" onclick="setModo('IA')">AI MODE</button>
        <button style="flex:1;padding:10px;border:2px solid #f5c518;border-radius:10px;background:#111;color:#f5c518;font-weight:bold;cursor:pointer;font-size:0.85rem" onclick="setModo('MANUAL')">MANUAL MODE</button>
      </div>
      <button class="btn-guia" onclick="document.getElementById('modalGuia').classList.add('open')">
        Xbox Controller Guide
      </button>
    </div>
  </div>

  <!-- Columna central -->
  <div class="panel">
    <div class="spinner" id="spinner">
      <div class="spinner-ring"></div>
      <p style="margin-top:10px;color:#444;font-size:0.85rem">Processing...</p>
    </div>

    <div class="card" id="cardImagenes" style="display:none">
      <h3>Processed Images</h3>
      <div class="imagenes">
        <div class="img-box"><img id="imgFull" src="" alt="Captura"><span>Full Capture</span></div>
        <div class="img-box"><img id="img48"   src="" alt="48x48"><span>Entrada FOMO (48×48 RGB)</span></div>
        <div class="img-box"><img id="imgProc" src="" alt="proc"><span>HSV Processing (Laptop Fallback Only)</span></div>
      </div>
    </div>

    <div class="card" id="cardResultado" style="display:none">
      <h3>Resultado de detección</h3>
      <div id="zonaBadge" class="zona-badge">—</div>
      <div class="info-row">
        <div class="info-item">Método: <span id="infoMetodo">—</span></div>
        <div class="info-item">Confidence / Evidence: <span id="infoConf">—</span></div>
        <div class="info-item">Centroid: <span id="infoCentroide">—</span></div>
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
      <h3>Current Arm Position</h3>
      <div class="pos-grid">
        <div class="pos-item"><div class="pos-label">BASE (B)</div><div class="pos-value" id="posB">—</div></div>
        <div class="pos-item"><div class="pos-label">ARM 1</div><div class="pos-value" id="posA1">—</div></div>
        <div class="pos-item"><div class="pos-label">ARM 2</div><div class="pos-value" id="posA2">—</div></div>
        <div class="pos-item"><div class="pos-label">GRIPPER (G)</div><div class="pos-value" id="posG">—</div></div>
      </div>
      <div class="ultimo-btn" id="ultimoBtn">Último: —</div>
    </div>

    <div class="card">
      <h3>Raw ESP32 Serial Log</h3>
      <div class="monitor" id="monitorBox"></div>
    </div>
  </div>

</div>

<div class="status-bar" id="statusBar">System Ready | Select a Target Color</div>

<!-- Modal Guía del Mando -->
<div class="modal-overlay" id="modalGuia" onclick="if(event.target===this)this.classList.remove('open')">
  <div class="modal">
    <button class="btn-cerrar" onclick="document.getElementById('modalGuia').classList.remove('open')">✕</button>
    <h2>Xbox Controller Guide Wireless</h2>
    <img src="/static/mando.webp" alt="Mando Xbox" class="mando-img">
    <div class="ctrl-grid">
      <div class="ctrl-item"><div class="ctrl-btn cdpad">←</div><div class="ctrl-info"><b>DPad IZQUIERDA</b><br>MODO MANUAL — joystick mueve servos</div></div>
      <div class="ctrl-item"><div class="ctrl-btn cdpad">→</div><div class="ctrl-info"><b>DPad DERECHA</b><br>MODO IA — espera detección de color</div></div>
      <div class="ctrl-item"><div class="ctrl-btn cdpad">↑</div><div class="ctrl-info"><b>DPad ARRIBA</b><br>HOME — posición inicial segura</div></div>
      <div class="ctrl-item"><div class="ctrl-btn cdpad">↓</div><div class="ctrl-info"><b>DPad ABAJO</b><br>TRANSPORTE — posición para mover</div></div>
      <div class="ctrl-item"><div class="ctrl-btn cx">X</div><div class="ctrl-info"><b>X → Selecciona BASE</b><br>Joystick ←→ rota izq/der</div></div>
      <div class="ctrl-item"><div class="ctrl-btn cy">Y</div><div class="ctrl-info"><b>Y → Selecciona ARM 1</b><br>Joystick ↑↓ sube/baja</div></div>
      <div class="ctrl-item"><div class="ctrl-btn ca">A</div><div class="ctrl-info"><b>A → Selecciona ARM 2</b><br>Joystick ↑↓ extiende/recoge</div></div>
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
      txt.textContent='MANUAL MODE'; badge.style.borderColor='#f5c518';
    } else if(d.modo==='IA'){
      dot.className='modo-dot ia'; txt.className='modo-texto ia';
      txt.textContent='AI MODE'; badge.style.borderColor='#4dff91';
    } else if(d.modo==='DESCONECTADO'){
      dot.className='modo-dot off'; txt.className='modo-texto off';
      txt.textContent='ESP32 Disconnected'; badge.style.borderColor='#555';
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
      badge.textContent=zona==='NOTFOUND'?'Not Found':'ZONE: '+zona;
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
        document.getElementById('statusBar').innerHTML=`<b>${color}</b> not detected`;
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
