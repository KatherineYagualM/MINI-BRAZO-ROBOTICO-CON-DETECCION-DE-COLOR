/*
  esp32_fomo.ino  —  ESP32 #2 (DevKitC v4): solo inferencia FOMO
  ================================================================
  SIN Bluepad32, SIN servos → toda la RAM disponible para FOMO.

  CONEXIÓN FÍSICA:
    GPIO25 (TX) → GPIO26 (RX) del ESP32 #1 (NodeMCU)
    GND         → GND del ESP32 #1

  PROTOCOLO con la laptop (USB Serial, 115200):
    Laptop envía:  "SCAN RED\n"   (o GREEN, BLUE, YELLOW)
    ESP32 responde: "READY\n"
    Laptop envía:  27648 bytes RGB 96x96
    ESP32 responde: "FRAME_OK\n"
    ESP32 corre FOMO (~700ms)
    ESP32 envía a ESP32 #1 via UART2: "TARGET Z_FRONT\n"
    ESP32 responde a laptop:         "ZONE Z_FRONT\n"
*/

// EI_CLASSIFIER_ALLOCATION_STATIC reserva el arena TFLite (185KB) en BSS en
// tiempo de compilación. DEFINE_SECTION se anula para que el compilador use BSS
// estándar sin sección personalizada — evita el error "multiple DROM segments"
// que el bootloader del ESP32 rechaza cuando hay >1 segmento DROM en el ELF.
#define EI_CLASSIFIER_ALLOCATION_STATIC
#define DEFINE_SECTION(x)   /* no-op: arena en BSS estándar, sin sección custom */
#include <Biomecanica_inferencing.h>

// ── UART2 hacia ESP32 #1 ───────────────────────────────────────
#define UART2_TX_PIN 25   // ESP32 #2 TX → GPIO26 del ESP32 #1
#define UART2_RX_PIN 26   // no usado (solo enviamos)
#define UART2_BAUD   115200

// ── Imagen FOMO ────────────────────────────────────────────────
#define IMG_BYTES (EI_CLASSIFIER_INPUT_WIDTH * EI_CLASSIFIER_INPUT_HEIGHT * 3)
static uint8_t ei_frame[IMG_BYTES];

// ── Serial line buffer ─────────────────────────────────────────
#define SBUF_LEN 32
char sbuf[SBUF_LEN];
int  spos = 0;

enum State { IDLE, WAIT_FRAME };
State state        = IDLE;
int   framesRcv    = 0;
int   targetColor  = 0;   // 1=RED 2=GREEN 3=BLUE 4=YELLOW

const char* COLOR_LABELS[] = { "", "red_object", "green_object", "blue_object", "yellow_object" };

// ── Nombres de zona (deben coincidir con ESP32 #1) ─────────────
// Z_LEFT_LOW eliminada — el brazo no alcanza esa posición física
const char* ZONES[] = { "Z_LEFT_UP", "Z_FRONT", "Z_RIGHT_UP", "Z_RIGHT_LOW" };

// Centros de zona en espacio 96×96 (modelo FOMO usa 96×96)
// Derivados de los centros 48×48 × 2: (11→22, 15→30), (22→44, 12→24), etc.
struct ZoneCenter { uint8_t cx, cy; };
const ZoneCenter ZONE_CENTERS[] = {
    {22, 30},   // Z_LEFT_UP
    {44, 24},   // Z_FRONT
    {64, 30},   // Z_RIGHT_UP
    {74, 60},   // Z_RIGHT_LOW
};
const int NUM_ZONES = 4;

// ── Callback de imagen para Edge Impulse ──────────────────────
static int ei_get_data(size_t offset, size_t length, float *out) {
    for (size_t i = 0; i < length; i++) {
        size_t px = offset + i;
        uint32_t r = ei_frame[px * 3 + 0];
        uint32_t g = ei_frame[px * 3 + 1];
        uint32_t b = ei_frame[px * 3 + 2];
        out[i] = (float)((r << 16) | (g << 8) | b);
    }
    return 0;
}

// ── Inferencia FOMO ────────────────────────────────────────────
void runFOMO(int colorIdx) {
    const char* target_label = COLOR_LABELS[colorIdx];

    signal_t signal;
    signal.total_length = EI_CLASSIFIER_INPUT_WIDTH * EI_CLASSIFIER_INPUT_HEIGHT;
    signal.get_data     = &ei_get_data;

    ei_impulse_result_t result = {0};
    EI_IMPULSE_ERROR err = run_classifier(&signal, &result, false);

    if (err != EI_IMPULSE_OK) {
        Serial.print("FOMO error: "); Serial.println(err);
        Serial2.println("NOTFOUND");
        Serial.println("NOTFOUND");
        return;
    }

    // Debug: mostrar todas las detecciones para ver confianzas reales
    Serial.print("Detecciones totales: "); Serial.println(result.bounding_boxes_count);
    for (size_t i = 0; i < result.bounding_boxes_count; i++) {
        auto& bb = result.bounding_boxes[i];
        if (bb.value > 0.05f) {
            Serial.print("  "); Serial.print(bb.label);
            Serial.print(" conf="); Serial.print(bb.value, 2);
            Serial.print(" cx="); Serial.print((int)(bb.x + bb.width/2));
            Serial.print(" cy="); Serial.println((int)(bb.y + bb.height/2));
        }
    }

    float    best_conf = 0.15f;
    int      best_cx   = -1, best_cy = -1;

    for (size_t i = 0; i < result.bounding_boxes_count; i++) {
        auto& bb = result.bounding_boxes[i];
        if (bb.value < best_conf) continue;
        if (strcmp(bb.label, target_label) != 0) continue;
        best_conf = bb.value;
        best_cx   = (int)(bb.x + bb.width  / 2);
        best_cy   = (int)(bb.y + bb.height / 2);
    }

    // Si FOMO no lo detecta, usar detección clásica de color por umbrales RGB
    // (ajustados para crayones reales en jeringas transparentes)
    if (best_cx < 0) {
        Serial.println("FOMO sin deteccion — intentando clasico...");
        int sum_x=0, sum_y=0, cnt=0;
        for (int py=0; py<EI_CLASSIFIER_INPUT_HEIGHT; py++) {
            for (int px=0; px<EI_CLASSIFIER_INPUT_WIDTH; px++) {
                int idx = (py*EI_CLASSIFIER_INPUT_WIDTH+px)*3;
                int r=ei_frame[idx], g=ei_frame[idx+1], b=ei_frame[idx+2];
                bool match=false;
                // Umbrales para crayones reales (más permisivos)
                int tgt = colorIdx;
                if (tgt==1 && r>80 && r>(g+20) && r>(b+10) && r<180) match=true; // rojo oscuro
                // Verde: excluir zona central del robot (px 14-34, py 14-34)
                // El crayón verde está en la periferia, el robot en el centro
                bool not_robot = !(px>=14 && px<=34 && py>=14 && py<=34);
                if (tgt==2 && g>60 && g>r+10 && g>b+10 && r<160 && not_robot) match=true;
                if (tgt==3 && b>100 && b>r+20 && b>g+20) match=true;             // azul
                if (tgt==4 && r>150 && g>120 && b<100 && (r-b)>80) match=true;   // amarillo
                if (match) { sum_x+=px; sum_y+=py; cnt++; }
            }
        }
        if (cnt>=8) {
            best_cx = sum_x/cnt;
            best_cy = sum_y/cnt;
            Serial.print("Clasico: cx="); Serial.print(best_cx);
            Serial.print(" cy="); Serial.print(best_cy);
            Serial.print(" px="); Serial.println(cnt);
        }
    }

    if (best_cx < 0) {
        Serial.println("NOTFOUND");
        Serial2.println("NOTFOUND");
        return;
    }

    Serial.print("Deteccion: "); Serial.print(target_label);
    Serial.print(" conf="); Serial.print(best_conf, 2);
    Serial.print(" centroide=("); Serial.print(best_cx);
    Serial.print(","); Serial.print(best_cy); Serial.println(")");

    // Zona más cercana
    int   best_z  = 0;
    float best_d  = 1e9;
    for (int z = 0; z < NUM_ZONES; z++) {
        float dx = best_cx - ZONE_CENTERS[z].cx;
        float dy = best_cy - ZONE_CENTERS[z].cy;
        float d  = dx*dx + dy*dy;
        if (d < best_d) { best_d = d; best_z = z; }
    }

    // Enviar zona a ESP32 #1 y a la laptop
    String msg = String("TARGET ") + ZONES[best_z];
    Serial2.println(msg);
    Serial.print("ZONE "); Serial.println(ZONES[best_z]);
}

// ── Recepción Serial (laptop → FOMO ESP32) ────────────────────
void processSerial() {
    if (state == WAIT_FRAME) {
        while (Serial.available() && framesRcv < IMG_BYTES) {
            ei_frame[framesRcv++] = (uint8_t)Serial.read();
        }
        if (framesRcv >= IMG_BYTES) {
            Serial.println("FRAME_OK");
            Serial.println("Procesando FOMO...");
            runFOMO(targetColor);
            state      = IDLE;
            targetColor = 0;
        }
        return;
    }

    while (Serial.available()) {
        int c = Serial.read();
        if (c == '\n' || c == '\r') {
            if (spos > 0) {
                sbuf[spos] = '\0';
                // Parsear comando SCAN
                if (strncmp(sbuf, "SCAN ", 5) == 0) {
                    char* color = sbuf + 5;
                    if      (strcmp(color,"RED")   ==0) targetColor=1;
                    else if (strcmp(color,"GREEN") ==0) targetColor=2;
                    else if (strcmp(color,"BLUE")  ==0) targetColor=3;
                    else if (strcmp(color,"YELLOW")==0) targetColor=4;
                    else { Serial.println("ERROR color"); spos=0; return; }
                    state      = WAIT_FRAME;
                    framesRcv  = 0;
                    Serial.println("READY");
                }
                else if (strcmp(sbuf,"PING")==0) Serial.println("PONG");
                spos = 0;
            }
        } else if (spos < SBUF_LEN-1) {
            sbuf[spos++] = (char)c;
        }
    }
}

// ── Setup / Loop ───────────────────────────────────────────────
void setup() {
    Serial.setRxBufferSize(4096);
    Serial.begin(115200);
    delay(500);

    // UART2 hacia ESP32 #1 (solo TX necesario)
    Serial2.begin(UART2_BAUD, SERIAL_8N1, UART2_RX_PIN, UART2_TX_PIN);

    Serial.println("=== ESP32 FOMO v1 ===");
    Serial.print("RAM libre: "); Serial.println(ESP.getFreeHeap());
    Serial.print("Max alloc: "); Serial.println(ESP.getMaxAllocHeap());
    Serial.println("Esperando SCAN <color> desde laptop...");
}

void loop() {
    processSerial();
    delay(2);
}
