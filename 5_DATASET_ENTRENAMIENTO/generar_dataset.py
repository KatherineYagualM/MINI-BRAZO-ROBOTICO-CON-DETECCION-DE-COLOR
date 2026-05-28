"""
generar_dataset.py
==================
Genera dataset de crayones sintéticos sobre fondos reales para Edge Impulse FOMO.
Versión para Fedora local — sin Google Colab.

USO:
  python3 generar_dataset.py                    # genera dataset completo
  python3 generar_dataset.py --calibrar         # solo muestra zonas sobre fondos reales
  python3 generar_dataset.py --preview          # 16 muestras del training
  python3 generar_dataset.py --train 200 --test 40   # dataset pequeño de prueba rapida

RUTAS ESPERADAS (relativas al script):
  Scenario/            → 50 fotos .bmp del escenario real
  dataset_salida/      → se crea sola con training/ y testing/

FLUJO RECOMENDADO:
  1. python3 generar_dataset.py --calibrar   → guarda calibracion.png, verifica zonas
  2. Si zonas OK: python3 generar_dataset.py --train 2800 --test 560
  3. Sube dataset_salida.zip a Edge Impulse → Object Detection → FOMO
"""

import os, sys, json, random, zipfile, shutil, glob, argparse
import numpy as np
from PIL import Image, ImageDraw, ImageFilter, ImageEnhance
import matplotlib
matplotlib.use("Agg")          # sin pantalla, guarda a archivo
import matplotlib.pyplot as plt

# ── Rutas locales ──────────────────────────────────────────────────────────────
BASE_DIR    = os.path.dirname(os.path.abspath(__file__))
BG_DIR      = os.path.join(BASE_DIR, "Scenario")
OUT_DIR     = os.path.join(BASE_DIR, "dataset_salida")
ZIP_PATH    = os.path.join(BASE_DIR, "dataset_salida.zip")

IMG_SIZE    = 96
RANDOM_SEED = 2026

random.seed(RANDOM_SEED)
np.random.seed(RANDOM_SEED)

EMPTY_PROB  = 0.04
MULTI_PROB  = 0.30

# ── Fondos reales ──────────────────────────────────────────────────────────────
_bg_paths = []
for ext in ["*.bmp", "*.png", "*.jpg", "*.jpeg"]:
    _bg_paths += glob.glob(os.path.join(BG_DIR, ext))

background_paths = [
    p for p in _bg_paths
    if not any(x in os.path.basename(p) for x in ["training_", "testing_", "dataset_"])
]

if len(background_paths) == 0:
    print(f"ERROR: No se encontraron imágenes en {BG_DIR}")
    print("Asegúrate de que exista la carpeta Scenario/ con las fotos .bmp")
    sys.exit(1)

print(f"Fondos encontrados: {len(background_paths)}")

# ── Clases ─────────────────────────────────────────────────────────────────────
# Verde: brillante (>200 en G) para no confundirse con el robot verde oscuro (~40,80,50)
CLASSES = {
    "red_object":    [(215, 40, 45), (255, 60, 65), (195, 22, 35), (238, 52, 55)],
    "green_object":  [( 25,210, 65), ( 50,240, 90), ( 18,178, 55), ( 60,228, 95)],
    "blue_object":   [( 38, 88,222), ( 62,122,255), ( 22, 68,198), ( 52,106,218)],
    "yellow_object": [(235,192, 28), (255,228, 72), (222,170, 10), (245,212, 55)],
}
CLASS_NAMES = list(CLASSES.keys())

# ── Zonas en píxeles (espacio 96×96) ──────────────────────────────────────────
# Calibradas geométricamente usando:
#   - EJE (eje de rotación): CX=44, CY=51  (detectado por simetría de patas)
#   - 1 cuadro (2cm) ≈ 6px horizontal en 96×96  (Hough del grid real del BMP)
#   - 10cm = 5 cuadros = 30px desde el eje
#   - Las patas del robot están a ±2 cuadros (12px) del eje
#   - Todas las zonas están a ~30px del eje → sobre el círculo de 10cm
#
# Las zonas forman un POLÍGONO alrededor de la base del robot.
# ZONE_POLY = forma real de cada zona (4 esquinas, sentido horario).
# ZONE_RECTS = bounding box axis-aligned para labels FOMO.
# El crayón se coloca en el CENTRO del polígono con el ángulo correcto.

# Eje de rotación del robot en 96×96
_CX, _CY = 44, 51
_D10      = 30   # 10cm en pixels (5 cuadros × 6px/cuadro)
_DD       = 21   # componente diagonal de 10cm a 45° = D10/√2

ZONE_POLY = {
    # Diamantes para las zonas diagonales (rotadas ~45°)
    "Z_LEFT_UP":  [(_CX - _DD,     _CY - _DD - 9),   # punto superior
                   (_CX - _DD + 9, _CY - _DD    ),   # punto derecho
                   (_CX - _DD,     _CY - _DD + 9),   # punto inferior
                   (_CX - _DD - 9, _CY - _DD    )],  # punto izquierdo
    "Z_RIGHT_UP": [(_CX + _DD,     _CY - _DD - 9),
                   (_CX + _DD + 9, _CY - _DD    ),
                   (_CX + _DD,     _CY - _DD + 9),
                   (_CX + _DD - 9, _CY - _DD    )],
    # Rectángulos para las zonas cardinales
    "Z_FRONT":    [(_CX - 13, _CY - _D10 - 4),   # horizontal, ancho ±13px ≈ 2 cuadros
                   (_CX + 13, _CY - _D10 - 4),
                   (_CX + 13, _CY - _D10 + 4),
                   (_CX - 13, _CY - _D10 + 4)],
    "Z_LEFT_LOW": [(_CX - _D10 - 5, _CY + 5 - 18),   # vertical, estrecho
                   (_CX - _D10 + 5, _CY + 5 - 18),
                   (_CX - _D10 + 5, _CY + 5 + 18),
                   (_CX - _D10 - 5, _CY + 5 + 18)],
    "Z_RIGHT_LOW":[(_CX + _D10 - 5, _CY + 5 - 18),
                   (_CX + _D10 + 5, _CY + 5 - 18),
                   (_CX + _D10 + 5, _CY + 5 + 18),
                   (_CX + _D10 - 5, _CY + 5 + 18)],
}

def zone_center(zone_name):
    pts = ZONE_POLY[zone_name]
    return (sum(p[0] for p in pts) // 4,
            sum(p[1] for p in pts) // 4)

# Bounding boxes axis-aligned (para FOMO labels y draw_crayon)
ZONE_RECTS = {
    name: (
        min(p[0] for p in pts),
        min(p[1] for p in pts),
        max(p[0] for p in pts),
        max(p[1] for p in pts),
    )
    for name, pts in ZONE_POLY.items()
}

# Ángulo del crayón en cada zona (grados, antihorario).
# 0° = horizontal. Perpendicular a la dirección de llegada del brazo.
ZONE_ANGLES = {
    "Z_LEFT_UP":    35,
    "Z_LEFT_LOW":   65,
    "Z_FRONT":       0,
    "Z_RIGHT_UP":  -35,
    "Z_RIGHT_LOW": -65,
}

ZONE_NAMES = list(ZONE_RECTS.keys())

# Presets de servo por zona (valores de referencia — calibrar con mando)
ZONE_PARAMS = {
    "Z_LEFT_UP":    {"base": 155, "A1": 40, "A2":  80},
    "Z_LEFT_LOW":   {"base": 148, "A1": 55, "A2": 110},
    "Z_FRONT":      {"base": 118, "A1": 45, "A2":  90},
    "Z_RIGHT_UP":   {"base":  82, "A1": 40, "A2":  80},
    "Z_RIGHT_LOW":  {"base":  72, "A1": 55, "A2": 110},
}

# ── Helpers ────────────────────────────────────────────────────────────────────
def darken(c, a=45):  return tuple(max(0,   x - a) for x in c)
def lighten(c, a=25): return tuple(min(255, x + a) for x in c)

def random_real_bg():
    img = Image.open(random.choice(background_paths)).convert("RGB")
    img = img.resize((IMG_SIZE, IMG_SIZE), Image.BICUBIC)

    if random.random() < 0.75:
        img = ImageEnhance.Brightness(img).enhance(random.uniform(0.78, 1.25))
    if random.random() < 0.75:
        img = ImageEnhance.Contrast(img).enhance(random.uniform(0.80, 1.22))
    if random.random() < 0.28:
        img = ImageEnhance.Color(img).enhance(random.uniform(0.80, 1.22))
    if random.random() < 0.20:
        img = img.filter(ImageFilter.GaussianBlur(random.uniform(0.1, 0.55)))

    arr = np.array(img).astype(np.int16)
    arr = np.clip(arr + np.random.normal(0, random.uniform(0.5, 2.5), arr.shape),
                  0, 255).astype(np.uint8)
    return Image.fromarray(arr)

# ── Dibujar cilindro ───────────────────────────────────────────────────────────
# Cilindro acostado visto de costado = cápsula (rounded rectangle) con reflejo.
# Sin punta ni tapa especial — solo color y forma para que FOMO aprenda
# a reconocer color y posición, no la forma exacta del objeto.
def make_crayon_canvas(color, length, diam):
    pad = 2
    cw  = length + 2 * pad
    ch  = diam   + 2 * pad

    cvs  = Image.new("RGBA", (cw, ch), (0, 0, 0, 0))
    draw = ImageDraw.Draw(cvs)

    bx, by = pad, pad

    # Sombra difusa debajo del cilindro
    if random.random() < 0.65:
        sh = Image.new("RGBA", (cw, ch), (0, 0, 0, 0))
        sd = ImageDraw.Draw(sh)
        sd.rounded_rectangle(
            (bx + 1, by + 2, bx + length, by + diam + 1),
            radius=diam // 2,
            fill=(0, 0, 0, 40)
        )
        sh  = sh.filter(ImageFilter.GaussianBlur(0.9))
        cvs = Image.alpha_composite(cvs, sh)
        draw = ImageDraw.Draw(cvs)

    # Cuerpo cilíndrico — cápsula de color sólido
    draw.rounded_rectangle(
        (bx, by, bx + length, by + diam),
        radius=diam // 2,
        fill=color + (255,)
    )

    # Degradado cilíndrico: zona oscura en los bordes superiores/inferiores
    dark = darken(color, 40)
    for i in range(max(1, diam // 4)):
        alpha = int(60 * (1 - i / (diam // 4)))
        draw.line(
            (bx + diam // 2, by + i, bx + length - diam // 2, by + i),
            fill=dark + (alpha,), width=1
        )
        draw.line(
            (bx + diam // 2, by + diam - i, bx + length - diam // 2, by + diam - i),
            fill=dark + (alpha,), width=1
        )

    # Reflejo especular (línea brillante longitudinal, algo aleatoria)
    hl_y    = by + max(1, diam // 4) + random.randint(-1, 1)
    hl_x1   = bx + diam // 2 + 1
    hl_x2   = bx + length - diam // 2 - 1
    hl_alpha = random.randint(90, 130)
    if hl_x2 > hl_x1:
        draw.line((hl_x1, hl_y, hl_x2, hl_y), fill=(255, 255, 255, hl_alpha), width=1)

    return cvs


def draw_crayon(img, label, zone_name):
    angle = ZONE_ANGLES[zone_name]

    # Usar el centro del POLÍGONO real (no el bbox), especialmente importante
    # para las zonas diagonales Z_LEFT_UP y Z_RIGHT_UP.
    pcx, pcy = zone_center(zone_name)

    # Tamaño del crayón basado en el bbox de la zona
    x1, y1, x2, y2 = ZONE_RECTS[zone_name]
    zw, zh    = x2 - x1, y2 - y1
    zone_diag = int((zw ** 2 + zh ** 2) ** 0.5)
    cray_len  = random.randint(
        max(12, int(zone_diag * 0.55)),
        max(14, int(zone_diag * 0.78))
    )
    cray_len  = min(cray_len, 38)
    cray_diam = random.randint(4, 6)

    color   = random.choice(CLASSES[label])
    canvas  = make_crayon_canvas(color, cray_len, cray_diam)
    rotated = canvas.rotate(angle, expand=True, resample=Image.BICUBIC)

    # Jitter pequeño (±2px) alrededor del centro del polígono
    zcx = pcx + random.randint(-2, 2)
    zcy = pcy + random.randint(-2, 2)
    rx  = max(0, min(IMG_SIZE - rotated.width,  zcx - rotated.width  // 2))
    ry  = max(0, min(IMG_SIZE - rotated.height, zcy - rotated.height // 2))

    base = img.convert("RGBA")
    base.paste(rotated, (rx, ry), rotated)

    bbox = {
        "label":  label,
        "x":      int(rx),
        "y":      int(ry),
        "width":  int(rotated.width),
        "height": int(rotated.height),
    }
    return base.convert("RGB"), bbox


def generate_sample():
    img   = random_real_bg()
    boxes = []

    if random.random() < EMPTY_PROB:
        return img, boxes

    n      = random.choice([2, 2, 3]) if random.random() < MULTI_PROB else 1
    zones  = random.sample(ZONE_NAMES,  min(n, len(ZONE_NAMES)))
    labels = random.sample(CLASS_NAMES, min(n, len(CLASS_NAMES)))

    for zone, label in zip(zones, labels):
        img, bbox = draw_crayon(img, label, zone)
        boxes.append(bbox)

    return img, boxes


# ── Generar split ──────────────────────────────────────────────────────────────
def make_split(split, n):
    """
    Genera n imágenes en dataset_salida/{split}/ y escribe el
    bounding_boxes.labels en esa misma carpeta.
    Formato exacto que Edge Impulse espera: subcarpeta + labels SIN campo category.
    """
    folder = os.path.join(OUT_DIR, split)
    os.makedirs(folder, exist_ok=True)
    records = []
    for i in range(n):
        if i % 200 == 0:
            print(f"  {split}: {i}/{n}...")
        img, boxes = generate_sample()
        fname = f"{split}_{i:05d}.png"
        img.save(os.path.join(folder, fname))
        # SIN campo "category" — la subcarpeta ya indica el split a Edge Impulse
        records.append({
            "path":          fname,
            "boundingBoxes": boxes,
        })
    labels_path = os.path.join(folder, "bounding_boxes.labels")
    with open(labels_path, "w") as f:
        json.dump({"version": 1, "files": records}, f, indent=2)
    print(f"  {split}: {n} imágenes + labels OK")


# ── Calibrar zonas ─────────────────────────────────────────────────────────────
def calibrar_zonas(n=9, save_path=None):
    """Dibuja las zonas reales (polígonos/diamantes) sobre fondos reales."""
    DBG_COLORS = {
        "Z_LEFT_UP":   (255, 140,   0),   # naranja
        "Z_LEFT_LOW":  (255,   0, 200),   # rosa
        "Z_FRONT":     (255,   0,   0),   # rojo
        "Z_RIGHT_UP":  (  0, 100, 255),   # azul
        "Z_RIGHT_LOW": (200, 180,   0),   # amarillo
    }
    fig, axes = plt.subplots(3, 3, figsize=(12, 12))
    for i in range(n):
        img  = random_real_bg()
        # Escalar a 4× para que se vean bien los polígonos finos
        big  = img.resize((IMG_SIZE * 4, IMG_SIZE * 4), Image.NEAREST)
        draw = ImageDraw.Draw(big)
        for zn, pts in ZONE_POLY.items():
            c  = DBG_COLORS[zn]
            sc = [(x * 4, y * 4) for x, y in pts]  # escalar a 4×
            draw.polygon(sc, outline=c)
            cx, cy = zone_center(zn)
            draw.text((cx * 4 + 1, cy * 4 + 1), zn[-6:], fill=c)
        # Reducir de vuelta a IMG_SIZE para mostrar
        dbg = big.resize((IMG_SIZE, IMG_SIZE), Image.LANCZOS)
        ax  = axes[i // 3][i % 3]
        ax.imshow(dbg)
        ax.axis("off")

    plt.suptitle(
        "Calibración — formas reales de las zonas sobre fondos del escenario",
        fontsize=10
    )
    plt.tight_layout()

    if save_path is None:
        save_path = os.path.join(BASE_DIR, "calibracion_zonas.png")
    plt.savefig(save_path, dpi=150)
    plt.close()
    print(f"Imagen de calibración guardada: {save_path}")
    print("Abre calibracion_zonas.png y verifica que los rectángulos estén")
    print("sobre las zonas de agarre correctas, NO sobre el robot ni los cables.")


# ── Preview dataset ────────────────────────────────────────────────────────────
def preview_dataset(n=16, save_path=None):
    """Muestra 16 muestras aleatorias del set de training."""
    folder = os.path.join(OUT_DIR, "training")
    if not os.path.exists(folder):
        print("No existe dataset_salida/training/. Genera el dataset primero.")
        return
    imgs = [f for f in os.listdir(folder) if f.endswith(".png")]
    if len(imgs) == 0:
        print("No hay imágenes en training.")
        return

    fig, axes = plt.subplots(4, 4, figsize=(13, 13))
    for i in range(min(n, len(imgs))):
        im = Image.open(os.path.join(folder, random.choice(imgs)))
        axes[i // 4][i % 4].imshow(im)
        axes[i // 4][i % 4].axis("off")
    plt.suptitle("Preview crayones sintéticos (training)", fontsize=11)
    plt.tight_layout()

    if save_path is None:
        save_path = os.path.join(BASE_DIR, "preview_dataset.png")
    plt.savefig(save_path, dpi=150)
    plt.close()
    print(f"Preview guardado: {save_path}")


# ── Main ───────────────────────────────────────────────────────────────────────
def main():
    parser = argparse.ArgumentParser(description="Genera dataset de crayones para FOMO")
    parser.add_argument("--train",    type=int, default=2800, help="Imágenes de training (default: 2800)")
    parser.add_argument("--test",     type=int, default=560,  help="Imágenes de testing (default: 560)")
    parser.add_argument("--calibrar", action="store_true",    help="Solo calibrar zonas, no generar dataset")
    parser.add_argument("--preview",  action="store_true",    help="Solo preview del dataset ya generado")
    args = parser.parse_args()

    if args.calibrar:
        calibrar_zonas()
        return

    if args.preview:
        preview_dataset()
        return

    # Generar dataset — estructura de subcarpetas que Edge Impulse reconoce
    if os.path.exists(OUT_DIR):
        shutil.rmtree(OUT_DIR)

    print(f"Generando dataset ({args.train} train + {args.test} test)...")
    make_split("training", args.train)
    make_split("testing",  args.test)

    # ZIP: training/ y testing/ como subcarpetas, con bounding_boxes.labels dentro
    print(f"Comprimiendo → {ZIP_PATH}")
    with zipfile.ZipFile(ZIP_PATH, "w", zipfile.ZIP_DEFLATED) as z:
        for root, _, files in os.walk(OUT_DIR):
            for fname in files:
                fp      = os.path.join(root, fname)
                arcname = os.path.relpath(fp, OUT_DIR)   # training/img.png
                z.write(fp, arcname)

    total = args.train + args.test
    print(f"\nDataset listo: {ZIP_PATH}")
    print(f"  Clases : {CLASS_NAMES}")
    print(f"  Zonas  : {ZONE_NAMES}")
    print(f"  Fondos : {len(background_paths)}")
    print(f"  Total  : {total} imágenes")
    print(f"\nPróximo paso: sube {ZIP_PATH} a Edge Impulse")
    print("  → Create project → Object Detection → Upload data → FOMO → Train")

    # Guardar preview automático
    preview_dataset()
    calibrar_zonas()


if __name__ == "__main__":
    main()
