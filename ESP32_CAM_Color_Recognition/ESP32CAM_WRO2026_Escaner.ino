/*
 * ===============================================================================
 * SISTEMA DE ESCANEO DE COLORES - WRO ROBOMISSION 2026
 * ===============================================================================
 * Placa    : ESP32-CAM (AI-Thinker) con sensor OV2640 / OV3660
 * Versión  : 2.0 - Optimizado para competición
 *
 * FUNCIONES PRINCIPALES:
 *   1. Subrutina de Escaneo según diagrama de flujo oficial.
 *   2. Detección de 4 colores WRO: Blanco, Verde, Azul, Amarillo.
 *   3. Filtrado por tamaño y posición X (anti-falsos-positivos).
 *   4. Ordenamiento de objetos de Izquierda a Derecha.
 *   5. Transmisión del resultado al controlador principal por I2C.
 *   6. Modo de ahorro de energía al finalizar la subrutina.
 *   7. Servidor de streaming Wi-Fi (diagnóstico en tiempo real).
 *
 * PROTOCOLO I2C:
 *   - Dirección del Slave (ESP32-CAM): 0x42
 *   - Trama enviada: [HEADER=0xAB] [NUM_OBJETOS] [COLOR_1] [COLOR_2] ... [CHECKSUM]
 *   - Códigos de color: AZUL=1, AMARILLO=2, VERDE=3, BLANCO=4, NO_RECONOCIDO=0
 *
 * CONEXIÓN I2C:
 *   - SDA → GPIO 14
 *   - SCL → GPIO 15
 *   (Nota: GPIO 12/13 no usados para no afectar el modo de arranque del ESP32)
 * ===============================================================================
 */

#include "esp_camera.h"
#include <WiFi.h>
#include "esp_http_server.h"
#include "Wire.h"          // Librería I2C
#include "esp_sleep.h"     // Para modo de ahorro de energía

// ===============================================================================
// CREDENCIALES WI-FI (Solo para diagnóstico en competición)
// ===============================================================================
const char* ssid     = "Variquino2024";
const char* password = "WBE@er#net1";

// ===============================================================================
// CONFIGURACIÓN I2C
// ===============================================================================
#define I2C_SDA_PIN       14          // Pin SDA del ESP32-CAM
#define I2C_SCL_PIN       15          // Pin SCL del ESP32-CAM
#define I2C_SLAVE_ADDR    0x42        // Dirección I2C de este módulo (Slave)
#define I2C_HEADER        0xAB        // Byte de inicio de trama
#define I2C_MAX_OBJETOS   9           // Máximo de objetos en una matriz 3x3 WRO

// ===============================================================================
// DEFINICIÓN DE PINES - AI-THINKER
// ===============================================================================
#define PWDN_GPIO_NUM     32
#define RESET_GPIO_NUM    -1
#define XCLK_GPIO_NUM      0
#define SIOD_GPIO_NUM     26
#define SIOC_GPIO_NUM     27
#define Y9_GPIO_NUM       35
#define Y8_GPIO_NUM       34
#define Y7_GPIO_NUM       39
#define Y6_GPIO_NUM       36
#define Y5_GPIO_NUM       21
#define Y4_GPIO_NUM       19
#define Y3_GPIO_NUM       18
#define Y2_GPIO_NUM        5
#define VSYNC_GPIO_NUM    25
#define HREF_GPIO_NUM     23
#define PCLK_GPIO_NUM     22

// ===============================================================================
// PARÁMETROS DE RESOLUCIÓN (QVGA = 320x240)
// ===============================================================================
#define FRAME_WIDTH       320
#define FRAME_HEIGHT      240

// ===============================================================================
// CONFIGURACIÓN DE LA CUADRÍCULA WRO
// Los mosaicos WRO suelen ser matrices de 3 columnas.
// Dividimos el frame en 3 zonas horizontales para detectar cada columna.
// ===============================================================================
#define NUM_COLUMNAS      3           // Número de columnas del mosaico WRO
#define NUM_FILAS         3           // Número de filas del mosaico WRO

// Tamaño de cada celda de muestreo dentro de cada zona
#define CELDA_WIDTH       40          // Ancho de la zona de muestreo por celda
#define CELDA_HEIGHT      30          // Alto de la zona de muestreo por celda

// ===============================================================================
// UMBRALES DE COLOR (CALIBRADOS PARA LUZ DE COMPETICIÓN)
// IMPORTANTE: Recalibrar con set_brightness/contrast antes de cada partida.
// ===============================================================================
#define THR_WHITE_MIN     160         // Los 3 canales deben superar este valor
#define THR_WHITE_DIFF    45          // Máxima diferencia entre canales para ser blanco

#define THR_YELLOW_R_MIN  160         // Rojo alto para amarillo
#define THR_YELLOW_G_MIN  150         // Verde alto para amarillo
#define THR_YELLOW_B_MAX  90          // Azul BAJO para amarillo

#define THR_BLUE_MIN      120         // Azul mínimo dominante
#define THR_BLUE_MARGIN   50          // Azul debe superar a R y G en este margen

#define THR_GREEN_MIN     100         // Verde mínimo dominante
#define THR_GREEN_MARGIN  40          // Verde debe superar a R y B en este margen

// Filtro de tamaño: descarta detecciones con muy poca "masa" de color
// (evita que ruido puntual sea confundido con un mosaico real)
#define FILTRO_MIN_PIXELES_VALIDOS 50 // Mínimo de píxeles del color en la celda

// Filtro de posición X: zona válida del frame (descarta bordes con fondo)
#define FILTRO_X_MIN      20          // Columna de inicio válida
#define FILTRO_X_MAX      300         // Columna de fin válida

// ===============================================================================
// PARÁMETROS DEL BUCLE DE REINTENTO
// ===============================================================================
#define MAX_REINTENTOS    5           // Intentos antes de reportar fallo
#define DELAY_REINTENTO_MS 300        // Espera entre reintentos

// ===============================================================================
// ESTRUCTURAS DE DATOS
// ===============================================================================

// Representación RGB de un píxel o promedio
struct ColorRGB {
  uint16_t r;
  uint16_t g;
  uint16_t b;
};

// Códigos numéricos de color para I2C (protocolo definido con el maestro)
enum ColorID : uint8_t {
  COLOR_NO_RECONOCIDO = 0,
  COLOR_AZUL          = 1,
  COLOR_AMARILLO      = 2,
  COLOR_VERDE         = 3,
  COLOR_BLANCO        = 4
};

// Objeto detectado en el frame con su posición y color
struct ObjetoDetectado {
  int     centroX;          // Coordenada X del centro del objeto
  int     centroY;          // Coordenada Y del centro del objeto
  ColorID color;            // Color clasificado
  bool    valido;           // Si pasó el filtro de tamaño y posición
};

// ===============================================================================
// VARIABLES GLOBALES
// ===============================================================================
bool            isStreaming    = false;       // Flag de control streaming Wi-Fi
httpd_handle_t  stream_httpd   = NULL;        // Handle del servidor HTTP

// Buffer de resultados que se enviará por I2C
volatile uint8_t  i2c_buffer[I2C_MAX_OBJETOS + 3]; // Header + N + colores + checksum
volatile uint8_t  i2c_buffer_len = 0;
volatile bool     datos_listos   = false;     // True cuando hay datos nuevos para el maestro

// ===============================================================================
// INICIALIZACIÓN DE CÁMARA
// ===============================================================================
bool inicializarCamara() {
  camera_config_t config;
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer   = LEDC_TIMER_0;
  config.pin_d0       = Y2_GPIO_NUM;
  config.pin_d1       = Y3_GPIO_NUM;
  config.pin_d2       = Y4_GPIO_NUM;
  config.pin_d3       = Y5_GPIO_NUM;
  config.pin_d4       = Y6_GPIO_NUM;
  config.pin_d5       = Y7_GPIO_NUM;
  config.pin_d6       = Y8_GPIO_NUM;
  config.pin_d7       = Y9_GPIO_NUM;
  config.pin_xclk     = XCLK_GPIO_NUM;
  config.pin_pclk     = PCLK_GPIO_NUM;
  config.pin_vsync    = VSYNC_GPIO_NUM;
  config.pin_href     = HREF_GPIO_NUM;
  config.pin_sscb_sda = SIOD_GPIO_NUM;
  config.pin_sscb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn     = PWDN_GPIO_NUM;
  config.pin_reset    = RESET_GPIO_NUM;

  config.xclk_freq_hz = 10000000;           // 10 MHz para estabilidad con OV3660
  config.pixel_format = PIXFORMAT_RGB565;   // Formato RGB para análisis de color
  config.frame_size   = FRAMESIZE_QVGA;     // 320×240 – equilibrio velocidad/detalle
  config.jpeg_quality = 12;
  config.fb_count     = 1;
  config.grab_mode    = CAMERA_GRAB_LATEST; // Siempre captura el frame más reciente

  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    Serial.printf("❌ Error inicializando cámara: 0x%x\n", err);
    return false;
  }

  // Ajuste de sensor para condiciones de competición (luz artificial intensa)
  sensor_t* s = esp_camera_sensor_get();
  if (s != NULL) {
    s->set_whitebal(s, 0);        // Balance de blancos MANUAL para consistencia
    s->set_awb_gain(s, 1);        // Ganancia AWB habilitada como base
    s->set_exposure_ctrl(s, 0);   // Exposición MANUAL para control total
    s->set_aec_value(s, 400);     // Valor de exposición inicial (ajustar en cancha)
    s->set_aec2(s, 0);
    s->set_gain_ctrl(s, 0);       // Ganancia MANUAL
    s->set_agc_gain(s, 4);        // Ganancia moderada (0-30)
    s->set_bpc(s, 1);             // Corrección de píxeles defectuosos
    s->set_wpc(s, 1);
    s->set_lenc(s, 1);            // Corrección de distorsión de lente
    s->set_brightness(s, 0);      // Brillo neutro
    s->set_contrast(s, 1);        // Ligero contraste para distinguir colores
    s->set_saturation(s, 1);      // Saturación ligeramente alta para colores WRO
  }
  return true;
}

// ===============================================================================
// MÓDULO DE VISIÓN ARTIFICIAL
// ===============================================================================

/*
 * calcularPromedioZona()
 * ─────────────────────
 * Calcula el color promedio (R, G, B) de una zona rectangular del frame.
 * También cuenta cuántos píxeles "tienen color" para el filtro de tamaño.
 *
 * Parámetros:
 *   fb         → Frame capturado en formato RGB565
 *   x_inicio   → Columna de inicio de la zona
 *   y_inicio   → Fila de inicio de la zona
 *   ancho      → Ancho de la zona en píxeles
 *   alto       → Alto de la zona en píxeles
 *   pixValidos → [SALIDA] Número de píxeles que superan un umbral de saturación
 *
 * Retorna: ColorRGB con el promedio de los canales R, G, B.
 */
ColorRGB calcularPromedioZona(camera_fb_t* fb,
                               int x_inicio, int y_inicio,
                               int ancho, int alto,
                               int* pixValidos) {
  ColorRGB promedio = {0, 0, 0};
  *pixValidos = 0;

  if (!fb || !fb->buf) return promedio;  // Seguridad: frame vacío

  // Recortar zona para no salir de los límites del frame
  int x_fin = min(x_inicio + ancho, (int)fb->width);
  int y_fin = min(y_inicio + alto,  (int)fb->height);
  x_inicio  = max(x_inicio, 0);
  y_inicio  = max(y_inicio, 0);

  uint32_t suma_r = 0, suma_g = 0, suma_b = 0;
  uint32_t contador = 0;
  uint8_t* buf = fb->buf;

  for (int y = y_inicio; y < y_fin; y++) {
    for (int x = x_inicio; x < x_fin; x++) {
      // Cada píxel RGB565 ocupa 2 bytes (Little-Endian en el buffer)
      int     idx   = (y * fb->width + x) * 2;
      uint16_t pixel = (uint16_t)(buf[idx + 1] << 8) | buf[idx];

      // Desempaquetar RGB565 → RGB888
      uint8_t r = ((pixel >> 11) & 0x1F) * 255 / 31;
      uint8_t g = ((pixel >> 5)  & 0x3F) * 255 / 63;
      uint8_t b = (pixel         & 0x1F) * 255 / 31;

      suma_r += r;
      suma_g += g;
      suma_b += b;
      contador++;

      // Filtro de saturación: descarta píxeles "grises" (poco color)
      // Un píxel tiene "color" si la diferencia entre max y min es > 30
      int max_ch = max(max((int)r, (int)g), (int)b);
      int min_ch = min(min((int)r, (int)g), (int)b);
      if ((max_ch - min_ch) > 30 || max_ch > THR_WHITE_MIN) {
        (*pixValidos)++;  // Cuenta como píxel de interés
      }
    }
  }

  // Calcular promedio solo si se procesaron píxeles
  if (contador > 0) {
    promedio.r = (uint16_t)(suma_r / contador);
    promedio.g = (uint16_t)(suma_g / contador);
    promedio.b = (uint16_t)(suma_b / contador);
  }
  return promedio;
}

/*
 * clasificarColor()
 * ─────────────────
 * Clasifica un color promedio RGB en uno de los 4 colores WRO.
 * El orden de evaluación importa: BLANCO primero (evita confusión
 * con colores saturados bajo luz muy intensa), luego AMARILLO
 * (alta prioridad por su similitud con el verde bajo ciertas luces),
 * luego AZUL y VERDE.
 *
 * Retorna: ColorID (0-4)
 */
ColorID clasificarColor(ColorRGB rgb) {
  int r = rgb.r, g = rgb.g, b = rgb.b;

  // ─── 1. BLANCO ───────────────────────────────────────────────────
  // Los 3 canales deben ser altos Y estar muy cerca entre sí
  if (r > THR_WHITE_MIN && g > THR_WHITE_MIN && b > THR_WHITE_MIN) {
    int max_v = max(max(r, g), b);
    int min_v = min(min(r, g), b);
    if ((max_v - min_v) < THR_WHITE_DIFF) {
      return COLOR_BLANCO;
    }
  }

  // ─── 2. AMARILLO ─────────────────────────────────────────────────
  // R y G altos, B bajo. El amarillo es la mezcla de rojo + verde.
  if (r > THR_YELLOW_R_MIN && g > THR_YELLOW_G_MIN && b < THR_YELLOW_B_MAX) {
    if (r > b + 60 && g > b + 50) {  // Asegura que B sea verdaderamente bajo
      return COLOR_AMARILLO;
    }
  }

  // ─── 3. AZUL ─────────────────────────────────────────────────────
  // B debe ser dominante con margen claro sobre R y G
  if (b > THR_BLUE_MIN) {
    if (b > r + THR_BLUE_MARGIN && b > g + THR_BLUE_MARGIN) {
      return COLOR_AZUL;
    }
  }

  // ─── 4. VERDE ────────────────────────────────────────────────────
  // G debe ser dominante con margen claro sobre R y B
  if (g > THR_GREEN_MIN) {
    if (g > r + THR_GREEN_MARGIN && g > b + THR_GREEN_MARGIN) {
      return COLOR_VERDE;
    }
  }

  return COLOR_NO_RECONOCIDO;
}

// ===============================================================================
// SUBRUTINA PRINCIPAL DE ESCANEO (Diagrama de flujo WRO)
// ===============================================================================

/*
 * ejecutarSubrutinaEscaneo()
 * ──────────────────────────
 * Implementa el diagrama de flujo completo:
 *   Paso 3 → Activa visión artificial
 *   Paso 4 → Captura frame
 *   Paso 5 → Verifica detección (con reintentos)
 *   Paso 6 → Filtra por tamaño y posición X
 *   Paso 7 → Ordena de izquierda a derecha
 *   Paso 8 → Identifica colores del mosaico
 *   Paso 9 → Envía por I2C
 *   Paso 10→ Apaga cámara / ahorro de energía
 *
 * Retorna: true si el escaneo fue exitoso, false si agotó los reintentos.
 */
bool ejecutarSubrutinaEscaneo() {

  Serial.println("\n╔══════════════════════════════════════════════╗");
  Serial.println("║  [PASO 3] INICIANDO ALGORITMO DE VISIÓN      ║");
  Serial.println("╚══════════════════════════════════════════════╝");

  int intento = 0;
  bool deteccionExitosa = false;

  // Array de objetos detectados (una celda por posición de la cuadrícula)
  ObjetoDetectado objetos[NUM_FILAS * NUM_COLUMNAS];
  int numObjetosValidos = 0;

  // ═══════════════════════════════════════════════════════════════════
  // PASO 4 + PASO 5: Captura con bucle de reintento
  // ═══════════════════════════════════════════════════════════════════
  while (intento < MAX_REINTENTOS && !deteccionExitosa) {
    intento++;
    Serial.printf("\n[PASO 4] Capturando frame (intento %d/%d)...\n", intento, MAX_REINTENTOS);

    // Capturar frame de la cámara
    camera_fb_t* fb = esp_camera_fb_get();
    if (!fb) {
      Serial.println("  ⚠ Frame nulo. Reintentando...");
      delay(DELAY_REINTENTO_MS);
      continue;
    }

    Serial.printf("  ✅ Frame capturado: %dx%d, %d bytes\n", fb->width, fb->height, fb->len);

    // ─────────────────────────────────────────────────────────────────
    // PASO 5: ¿Se detectan colores válidos?
    // Analizamos todas las celdas de la cuadrícula WRO
    // ─────────────────────────────────────────────────────────────────
    numObjetosValidos = 0;
    int totalCeldas   = 0;

    // Definir zonas de análisis distribuidas en el frame
    // Las zonas se calculan dinámicamente para adaptarse a cualquier encuadre
    int zona_x_step = (FILTRO_X_MAX - FILTRO_X_MIN) / NUM_COLUMNAS;  // Ancho por columna
    int zona_y_step = fb->height / NUM_FILAS;                          // Alto por fila

    for (int fila = 0; fila < NUM_FILAS; fila++) {
      for (int col = 0; col < NUM_COLUMNAS; col++) {
        int idx = fila * NUM_COLUMNAS + col;

        // Centro de la celda en el frame
        int centro_x = FILTRO_X_MIN + (col * zona_x_step) + (zona_x_step / 2);
        int centro_y = (fila * zona_y_step) + (zona_y_step / 2);

        // Definir la zona de muestreo centrada en (centro_x, centro_y)
        int x_ini = centro_x - CELDA_WIDTH / 2;
        int y_ini = centro_y - CELDA_HEIGHT / 2;

        // ─── PASO 6: Filtro de Posición X ──────────────────────────
        // Descarta celdas fuera del rango válido (bordes con fondo)
        if (centro_x < FILTRO_X_MIN || centro_x > FILTRO_X_MAX) {
          Serial.printf("  [F6] Celda [%d,%d] descartada: X=%d fuera de rango\n",
                        fila, col, centro_x);
          objetos[idx] = {centro_x, centro_y, COLOR_NO_RECONOCIDO, false};
          continue;
        }

        // ─── Calcular promedio de color en la zona ──────────────────
        int pixValidos = 0;
        ColorRGB rgb = calcularPromedioZona(fb, x_ini, y_ini,
                                             CELDA_WIDTH, CELDA_HEIGHT,
                                             &pixValidos);

        // ─── PASO 6: Filtro de Tamaño (masa mínima de color) ────────
        // Si hay muy pocos píxeles de interés, es ruido o fondo vacío
        if (pixValidos < FILTRO_MIN_PIXELES_VALIDOS) {
          Serial.printf("  [F6] Celda [%d,%d] descartada: solo %d px válidos (min=%d)\n",
                        fila, col, pixValidos, FILTRO_MIN_PIXELES_VALIDOS);
          objetos[idx] = {centro_x, centro_y, COLOR_NO_RECONOCIDO, false};
          continue;
        }

        // ─── PASO 8: Clasificar color de la celda ───────────────────
        ColorID color = clasificarColor(rgb);
        bool    valido = (color != COLOR_NO_RECONOCIDO);

        objetos[idx] = {centro_x, centro_y, color, valido};

        Serial.printf("  Celda [%d,%d] X=%d: RGB(%d,%d,%d) px=%d → %s %s\n",
                      fila, col, centro_x,
                      rgb.r, rgb.g, rgb.b,
                      pixValidos,
                      valido ? "✅" : "❌",
                      color == COLOR_AZUL      ? "AZUL" :
                      color == COLOR_AMARILLO  ? "AMARILLO" :
                      color == COLOR_VERDE     ? "VERDE" :
                      color == COLOR_BLANCO    ? "BLANCO" : "NO_RECONOCIDO");

        if (valido) numObjetosValidos++;
        totalCeldas++;
      }
    }

    // Liberar frame SIEMPRE, incluso si el análisis falla
    esp_camera_fb_return(fb);

    // ─── Evaluación del PASO 5 ──────────────────────────────────────
    // Se considera exitoso si al menos 1 objeto fue identificado
    if (numObjetosValidos > 0) {
      deteccionExitosa = true;
      Serial.printf("\n  ✅ [PASO 5] Detección exitosa: %d/%d objetos válidos\n",
                    numObjetosValidos, totalCeldas);
    } else {
      Serial.println("\n  ❌ [PASO 5] Sin detecciones válidas. Ajustando exposición...");

      // Ajuste dinámico de exposición para el siguiente intento
      sensor_t* s = esp_camera_sensor_get();
      if (s != NULL) {
        // Incrementar exposición en cada reintento
        int nueva_exp = 400 + (intento * 150);
        nueva_exp = min(nueva_exp, 1200);  // Límite máximo
        s->set_aec_value(s, nueva_exp);
        Serial.printf("  🔧 Nueva exposición: %d\n", nueva_exp);
      }
      delay(DELAY_REINTENTO_MS);
    }
  }

  // Si agotó los reintentos sin éxito
  if (!deteccionExitosa) {
    Serial.println("\n🚨 ERROR: Escaneo fallido tras todos los intentos.");
    return false;
  }

  // ═══════════════════════════════════════════════════════════════════
  // PASO 7: Ordenar objetos de Izquierda a Derecha (por coordenada X)
  // Se usa Insertion Sort (eficiente para arrays pequeños)
  // ═══════════════════════════════════════════════════════════════════
  Serial.println("\n[PASO 7] Ordenando objetos de izquierda a derecha...");

  int totalObjetos = NUM_FILAS * NUM_COLUMNAS;

  // Recolectar solo objetos válidos en un array temporal
  ObjetoDetectado validosOrdenados[I2C_MAX_OBJETOS];
  int contValidos = 0;
  for (int i = 0; i < totalObjetos && contValidos < I2C_MAX_OBJETOS; i++) {
    if (objetos[i].valido) {
      validosOrdenados[contValidos++] = objetos[i];
    }
  }

  // Insertion Sort por coordenada X (ascendente = izquierda a derecha)
  for (int i = 1; i < contValidos; i++) {
    ObjetoDetectado key = validosOrdenados[i];
    int j = i - 1;
    while (j >= 0 && validosOrdenados[j].centroX > key.centroX) {
      validosOrdenados[j + 1] = validosOrdenados[j];
      j--;
    }
    validosOrdenados[j + 1] = key;
  }

  Serial.println("  Orden final (izq→der):");
  for (int i = 0; i < contValidos; i++) {
    Serial.printf("    %d. X=%d → Color ID=%d\n",
                  i + 1, validosOrdenados[i].centroX, validosOrdenados[i].color);
  }

  // ═══════════════════════════════════════════════════════════════════
  // PASO 9: Empaquetar trama I2C y enviar al maestro
  // Formato: [0xAB][N][C1][C2]...[CN][CHECKSUM]
  //   0xAB   = Header de sincronización
  //   N      = Número de objetos
  //   Cx     = Color ID de cada objeto (1=Azul, 2=Amarillo, 3=Verde, 4=Blanco)
  //   CHKSUM = XOR de todos los bytes anteriores (detección de errores)
  // ═══════════════════════════════════════════════════════════════════
  Serial.println("\n[PASO 9] Preparando trama I2C...");

  // Construir trama en el buffer volátil compartido con el ISR I2C
  noInterrupts();  // Sección crítica: protege el buffer compartido
  i2c_buffer[0] = I2C_HEADER;         // Byte de inicio
  i2c_buffer[1] = (uint8_t)contValidos; // Número de colores

  uint8_t checksum = I2C_HEADER ^ (uint8_t)contValidos;
  for (int i = 0; i < contValidos; i++) {
    i2c_buffer[2 + i] = (uint8_t)validosOrdenados[i].color;
    checksum ^= i2c_buffer[2 + i];  // XOR acumulado
  }
  i2c_buffer[2 + contValidos] = checksum;   // Byte de verificación
  i2c_buffer_len = 3 + contValidos;          // Header + N + datos + checksum
  datos_listos   = true;                      // Flag para el callback I2C
  interrupts();  // Fin de sección crítica

  // Imprimir trama para diagnóstico
  Serial.print("  Trama: ");
  for (int i = 0; i < i2c_buffer_len; i++) {
    Serial.printf("0x%02X ", i2c_buffer[i]);
  }
  Serial.println();

  // ─── Transmisión activa por I2C (Master Write si el ESP32 inicia) ─
  // En modo Slave, el maestro lee cuando quiera usando onRequest.
  // En modo Master, usamos Wire.beginTransmission():
  Wire.beginTransmission(I2C_SLAVE_ADDR);  // Si el ESP32-CAM es master temporal
  for (int i = 0; i < i2c_buffer_len; i++) {
    Wire.write((uint8_t)i2c_buffer[i]);
  }
  uint8_t i2c_status = Wire.endTransmission();

  if (i2c_status == 0) {
    Serial.println("  ✅ I2C: Datos enviados correctamente.");
  } else {
    // Códigos de error de Wire.endTransmission():
    // 1=datos demasiado largos, 2=NACK en dirección, 3=NACK en datos, 4=otro error
    Serial.printf("  ❌ I2C Error (código %d). Verificar conexión y dirección.\n", i2c_status);
    // No retornamos false: el stream Wi-Fi sigue siendo útil para diagnóstico
  }

  return true;
}

// ═══════════════════════════════════════════════════════════════════════════════
// CALLBACK I2C SLAVE: Se llama automáticamente cuando el maestro pide datos
// (Usa este bloque SI el ESP32-CAM opera como Slave I2C)
// ═══════════════════════════════════════════════════════════════════════════════
void onI2CRequest() {
  if (datos_listos) {
    Wire.write((uint8_t*)i2c_buffer, i2c_buffer_len);
    datos_listos = false;  // Limpiar flag tras envío
  } else {
    // Enviar byte de "sin datos" para no dejar al maestro colgado
    Wire.write(0xFF);
  }
}

// ===============================================================================
// MÓDULO DE STREAMING WI-FI (Diagnóstico visual en tiempo real)
// ===============================================================================
#define PART_BOUNDARY "123456789000000000000987654321"
static const char* _STREAM_CONTENT_TYPE =
    "multipart/x-mixed-replace;boundary=" PART_BOUNDARY;
static const char* _STREAM_BOUNDARY =
    "\r\n--" PART_BOUNDARY "\r\n";
static const char* _STREAM_PART =
    "Content-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n";

esp_err_t stream_handler(httpd_req_t* req) {
  camera_fb_t* fb = NULL;
  esp_err_t    res = ESP_OK;
  size_t       jpg_len = 0;
  uint8_t*     jpg_buf = NULL;
  char         part_buf[64];

  res = httpd_resp_set_type(req, _STREAM_CONTENT_TYPE);
  if (res != ESP_OK) return res;

  isStreaming = true;

  while (true) {
    fb = esp_camera_fb_get();
    if (!fb) { delay(50); continue; }

    bool ok = frame2jpg(fb, 80, &jpg_buf, &jpg_len);
    esp_camera_fb_return(fb);
    if (!ok) continue;

    size_t hlen = snprintf(part_buf, sizeof(part_buf), _STREAM_PART, jpg_len);
    res = httpd_resp_send_chunk(req, part_buf, hlen);
    if (res == ESP_OK) res = httpd_resp_send_chunk(req, (const char*)jpg_buf, jpg_len);
    if (res == ESP_OK) res = httpd_resp_send_chunk(req, _STREAM_BOUNDARY, strlen(_STREAM_BOUNDARY));

    free(jpg_buf);
    jpg_buf = NULL;
    if (res != ESP_OK) break;
  }

  isStreaming = false;
  return res;
}

void iniciarServidorVideo() {
  httpd_config_t config = HTTPD_DEFAULT_CONFIG();
  config.server_port    = 80;
  httpd_uri_t uri       = {"/", HTTP_GET, stream_handler, NULL};
  if (httpd_start(&stream_httpd, &config) == ESP_OK) {
    httpd_register_uri_handler(stream_httpd, &uri);
    Serial.printf("📹 Stream: http://%s\n", WiFi.localIP().toString().c_str());
  }
}

// ===============================================================================
// PASO 10: Modo de Ahorro de Energía
// ===============================================================================
void activarModoAhorro() {
  Serial.println("\n[PASO 10] Subrutina completada. Activando modo ahorro...");

  // Detener el servidor de streaming si está activo
  if (stream_httpd != NULL) {
    httpd_stop(stream_httpd);
    stream_httpd = NULL;
    Serial.println("  📹 Servidor de video detenido.");
  }

  // Desinicializar la cámara para liberar RAM (aprox. 200 KB en QVGA RGB565)
  esp_camera_deinit();
  Serial.println("  📷 Cámara apagada.");

  // Desconectar Wi-Fi para ahorrar energía
  WiFi.disconnect(true);
  WiFi.mode(WIFI_OFF);
  Serial.println("  📡 Wi-Fi desconectado.");

  // El ESP32 puede entrar en Light Sleep si el maestro lo permite vía GPIO
  // esp_light_sleep_start();  // Descomentar si se usa señal de wake-up externa

  Serial.println("  ✅ Modo ahorro activo. Esperando señal del maestro.\n");
}

// ===============================================================================
// SETUP
// ===============================================================================
void setup() {
  Serial.begin(115200);
  Serial.setDebugOutput(false);
  delay(1000);

  Serial.println("\n╔════════════════════════════════════════════════════════════╗");
  Serial.println("║  WRO ROBOMISSION 2026 - MÓDULO CÁMARA ESP32-CAM v2.0       ║");
  Serial.println("╚════════════════════════════════════════════════════════════╝\n");

  // ─── Inicializar I2C ────────────────────────────────────────────────
  // Configurar como Slave para que el maestro lea los datos
  Wire.begin(I2C_SLAVE_ADDR, I2C_SDA_PIN, I2C_SCL_PIN, 400000UL); // 400 kHz (Fast Mode)
  Wire.onRequest(onI2CRequest);  // Registrar callback de solicitud
  Serial.printf("📶 I2C Slave activo en 0x%02X (SDA=%d, SCL=%d)\n",
                I2C_SLAVE_ADDR, I2C_SDA_PIN, I2C_SCL_PIN);

  // ─── Inicializar Cámara ─────────────────────────────────────────────
  if (!inicializarCamara()) {
    Serial.println("❌ ERROR CRÍTICO: Cámara no disponible. Sistema detenido.");
    while (true) delay(1000);
  }
  Serial.println("✅ Cámara inicializada correctamente.");

  // ─── Conectar Wi-Fi (solo para diagnóstico) ─────────────────────────
  Serial.printf("📡 Conectando a Wi-Fi: %s ", ssid);
  WiFi.begin(ssid, password);
  int wifi_intentos = 0;
  while (WiFi.status() != WL_CONNECTED && wifi_intentos < 20) {
    delay(500);
    Serial.print(".");
    wifi_intentos++;
  }

  if (WiFi.status() == WL_CONNECTED) {
    Serial.printf("\n✅ Wi-Fi conectado. IP: %s\n", WiFi.localIP().toString().c_str());
    iniciarServidorVideo();
  } else {
    Serial.println("\n⚠ Wi-Fi no disponible. Continuando sin streaming.");
  }

  Serial.println("\n[PASO 2] Robot alineado. Listo para recibir comando de escaneo.");
  Serial.println("         El maestro enviará señal por I2C para iniciar...\n");
}

// ===============================================================================
// LOOP PRINCIPAL
// ===============================================================================
/*
 * En la integración real con el robot WRO:
 *   - El maestro (LEGO/Arduino) envía un byte de comando por I2C (ej: 0x01 = escanear).
 *   - El ESP32-CAM ejecuta la subrutina y responde con los colores.
 *   - Tras el escaneo, entra en modo ahorro hasta el próximo comando.
 *
 * Para pruebas autónomas, el escaneo se activa automáticamente al inicio.
 */

bool escaneoCompletado = false;

void loop() {
  // Si alguien está viendo el stream, el servidor gestiona todo
  if (isStreaming) {
    delay(100);
    return;
  }

  // ─── Ejecución única de la subrutina (modo prueba autónoma) ─────────
  if (!escaneoCompletado) {
    delay(3000);  // Pausa inicial para estabilizar la cámara

    // ─── PASO 1: Inicio de la Subrutina ─────────────────────────────
    Serial.println("\n══════════════════════════════════════════════════════");
    Serial.println("  [PASO 1] INICIANDO SUBRUTINA DE ESCANEO WRO");
    Serial.println("══════════════════════════════════════════════════════");

    // ─── PASO 2: Alinear Robot (ya asumido como completado) ─────────
    Serial.println("[PASO 2] Robot alineado frente a la muestra. ✅");

    // ─── PASOS 3-9: Ejecutar subrutina completa ──────────────────────
    bool exito = ejecutarSubrutinaEscaneo();

    if (exito) {
      Serial.println("\n🏆 SUBRUTINA COMPLETADA EXITOSAMENTE.");
    } else {
      Serial.println("\n🚨 SUBRUTINA FALLIDA. Reportar al maestro código de error.");
      // En competición: enviar código de error por I2C (ej: 0xEE)
      Wire.beginTransmission(I2C_SLAVE_ADDR);
      Wire.write(0xEE);  // Código de error
      Wire.endTransmission();
    }

    // ─── PASO 10: Modo ahorro ────────────────────────────────────────
    activarModoAhorro();

    escaneoCompletado = true;
  }

  // Mantener vivo para responder a I2C (el callback sigue activo)
  delay(1000);
}
