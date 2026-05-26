/*
 * ===============================================================================
 * SISTEMA INTEGRADO: RECONOCIMIENTO DE COLORES + CÁMARA WEB WI-FI
 * ===============================================================================
 * Placa: ESP32-CAM (AI-Thinker) con sensor OV2640
 * Descripción: Reconoce 4 colores (Calibrado) y transmite video por Wi-Fi.
 * Evita colisiones de memoria gestionando el FrameBuffer de manera dinámica.
 * ===============================================================================
 */

#include "esp_camera.h"
#include <WiFi.h>
#include "esp_http_server.h"

// ===============================================================================
// CREDENCIALES WI-FI (¡MODIFICA ESTO!)
// ===============================================================================
const char* ssid = "Variquino2024";
const char* password = "WBE@er#net1";

// Variable global para evitar que el servidor y el procesador choquen
bool isStreaming = false;
httpd_handle_t stream_httpd = NULL;

// ===============================================================================
// DEFINICIÓN DE PINES (AI-THINKER)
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
// CONFIGURACIÓN DE ROI Y UMBRALES (CALIBRADOS)
// ===============================================================================
#define ROI_WIDTH  30      
#define ROI_HEIGHT 30      

#define THRESHOLD_RED_MIN    100
#define THRESHOLD_RED_MAX    255
#define THRESHOLD_GREEN_MIN  80
#define THRESHOLD_BLUE_MIN   80
#define THRESHOLD_BLUE_MAX   255
#define THRESHOLD_WHITE_MIN  100    // Calibrado para facilitar detección
#define THRESHOLD_YELLOW_R_MIN  150
#define THRESHOLD_YELLOW_G_MIN  150
#define THRESHOLD_YELLOW_B_MAX  100
#define COLOR_TOLERANCE 55          // Calibrado para evitar confusiones

struct ColorRGB { uint16_t r; uint16_t g; uint16_t b; };

enum ColorDetectado {
  COLOR_AZUL, COLOR_AMARILLO, COLOR_VERDE, COLOR_BLANCO, COLOR_NO_RECONOCIDO
};

// ===============================================================================
// INICIALIZACIÓN DE CÁMARA (Luz ajustada)
// ===============================================================================
bool inicializarCamara() {
  camera_config_t config;
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer   = LEDC_TIMER_0;
  config.pin_d0 = Y2_GPIO_NUM; config.pin_d1 = Y3_GPIO_NUM;
  config.pin_d2 = Y4_GPIO_NUM; config.pin_d3 = Y5_GPIO_NUM;
  config.pin_d4 = Y6_GPIO_NUM; config.pin_d5 = Y7_GPIO_NUM;
  config.pin_d6 = Y8_GPIO_NUM; config.pin_d7 = Y9_GPIO_NUM;
  config.pin_xclk = XCLK_GPIO_NUM; config.pin_pclk = PCLK_GPIO_NUM;
  config.pin_vsync = VSYNC_GPIO_NUM; config.pin_href = HREF_GPIO_NUM;
  config.pin_sscb_sda = SIOD_GPIO_NUM; config.pin_sscb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn = PWDN_GPIO_NUM; config.pin_reset = RESET_GPIO_NUM;
  
  // -------------------------------------------------------------------
  // AJUSTES ESPECÍFICOS PARA SENSOR OV3660
  // -------------------------------------------------------------------
  config.xclk_freq_hz = 10000000;         // REDUCIDO A 10MHz PARA ESTABILIDAD
  config.pixel_format = PIXFORMAT_RGB565; // Formato requerido para detectar color
  config.frame_size   = FRAMESIZE_QVGA;   // 320x240
  config.jpeg_quality = 12;
  config.fb_count     = 1; 
  config.grab_mode    = CAMERA_GRAB_LATEST;

  // Inicializar
  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    Serial.printf("❌ Error de cámara: 0x%x\n", err);
    return false;
  }
  
  sensor_t* s = esp_camera_sensor_get();
  if (s != NULL) {
    // El OV3660 maneja los registros de forma distinta al OV2640
    // Estos ajustes son más seguros para este modelo:
    s->set_whitebal(s, 0);       
    s->set_awb_gain(s, 1);       
    s->set_exposure_ctrl(s, 1);  // En OV3660 es mejor dejar que el auto-AEC trabaje un poco
    s->set_aec2(s, 0);
    s->set_gain_ctrl(s, 1);      
    s->set_bpc(s, 1);            
    s->set_wpc(s, 1);            
    s->set_lenc(s, 1); 
    
    // Invertir imagen si la cámara está de cabeza (común en OV3660)
    // s->set_vflip(s, 1); 
  }
  return true;
}

// ===============================================================================
// LÓGICA DE VISIÓN ARTIFICIAL
// ===============================================================================
ColorRGB calcularPromedioROI(camera_fb_t* fb) {
  ColorRGB promedio = {0, 0, 0};
  if (!fb || !fb->buf) return promedio;
  
  int centro_x = fb->width / 2;
  int centro_y = fb->height / 2;
  
  // Aquí está la corrección: agregamos (int) antes de fb->width y fb->height
  int roi_x_inicio = max(0, centro_x - (ROI_WIDTH / 2));
  int roi_y_inicio = max(0, centro_y - (ROI_HEIGHT / 2));
  int roi_x_fin = min((int)fb->width, centro_x + (ROI_WIDTH / 2));
  int roi_y_fin = min((int)fb->height, centro_y + (ROI_HEIGHT / 2));
  
  uint32_t suma_r = 0, suma_g = 0, suma_b = 0, contador = 0;
  uint8_t* buffer = fb->buf;
  
  for (int y = roi_y_inicio; y < roi_y_fin; y++) {
    for (int x = roi_x_inicio; x < roi_x_fin; x++) {
      int indice = (y * fb->width + x) * 2;
      uint16_t pixel = (buffer[indice + 1] << 8) | buffer[indice];
      
      uint8_t r = (pixel >> 11) & 0x1F;
      uint8_t g = (pixel >> 5) & 0x3F;
      uint8_t b = pixel & 0x1F;
      
      suma_r += (r * 255) / 31;
      suma_g += (g * 255) / 63;
      suma_b += (b * 255) / 31;
      contador++;
    }
  }
  
  if (contador > 0) {
    promedio.r = suma_r / contador;
    promedio.g = suma_g / contador;
    promedio.b = suma_b / contador;
  }
  return promedio;
}

ColorDetectado clasificarColor(ColorRGB rgb) {
  if (rgb.r > THRESHOLD_WHITE_MIN && rgb.g > THRESHOLD_WHITE_MIN && rgb.b > THRESHOLD_WHITE_MIN) {
    int max_val = max(max(rgb.r, rgb.g), rgb.b);
    int min_val = min(min(rgb.r, rgb.g), rgb.b);
    if ((max_val - min_val) < COLOR_TOLERANCE) return COLOR_BLANCO;
  }
  if (rgb.r > THRESHOLD_YELLOW_R_MIN && rgb.g > THRESHOLD_YELLOW_G_MIN && rgb.b < THRESHOLD_YELLOW_B_MAX) {
    if ((rgb.r > rgb.b + COLOR_TOLERANCE) && (rgb.g > rgb.b + COLOR_TOLERANCE)) return COLOR_AMARILLO;
  }
  if (rgb.b > THRESHOLD_BLUE_MIN) {
    if ((rgb.b > rgb.r + COLOR_TOLERANCE) && (rgb.b > rgb.g + COLOR_TOLERANCE)) return COLOR_AZUL;
  }
  if (rgb.g > THRESHOLD_GREEN_MIN) {
    if ((rgb.g > rgb.r + COLOR_TOLERANCE) && (rgb.g > rgb.b + COLOR_TOLERANCE)) return COLOR_VERDE;
  }
  return COLOR_NO_RECONOCIDO;
}

const char* obtenerNombreColor(ColorDetectado color) {
  switch (color) {
    case COLOR_AZUL:          return "🔵 AZUL";
    case COLOR_AMARILLO:      return "🟡 AMARILLO";
    case COLOR_VERDE:         return "🟢 VERDE";
    case COLOR_BLANCO:        return "⚪ BLANCO";
    default:                  return "❓ No reconocido";
  }
}

// Ejecuta la lectura, el cálculo y la impresión de una vez
void procesarColorDeFrame(camera_fb_t* fb) {
  ColorRGB promedio = calcularPromedioROI(fb);
  ColorDetectado color = clasificarColor(promedio);
  Serial.printf("📊 RGB: R=%d, G=%d, B=%d | ", promedio.r, promedio.g, promedio.b);
  Serial.print("🎨 Detectado: ");
  Serial.println(obtenerNombreColor(color));
}

// ===============================================================================
// SERVIDOR WEB Y STREAMING
// ===============================================================================
#define PART_BOUNDARY "123456789000000000000987654321"
static const char* _STREAM_CONTENT_TYPE = "multipart/x-mixed-replace;boundary=" PART_BOUNDARY;
static const char* _STREAM_BOUNDARY = "\r\n--" PART_BOUNDARY "\r\n";
static const char* _STREAM_PART = "Content-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n";

esp_err_t stream_handler(httpd_req_t *req) {
  camera_fb_t * fb = NULL;
  esp_err_t res = ESP_OK;
  size_t _jpg_buf_len = 0;
  uint8_t * _jpg_buf = NULL;
  char * part_buf[64];

  res = httpd_resp_set_type(req, _STREAM_CONTENT_TYPE);
  if (res != ESP_OK) return res;
  
  isStreaming = true; // Avisa al loop() que el servidor toma el control
  
  while (true) {
    fb = esp_camera_fb_get();
    if (!fb) continue;
    
    // 1. Detección de color (así no se detiene mientras ves el video)
    procesarColorDeFrame(fb);

    // 2. Conversión a JPEG para el navegador
    bool jpeg_converted = frame2jpg(fb, 80, &_jpg_buf, &_jpg_buf_len);
    esp_camera_fb_return(fb); // Liberar memoria RAM
    
    if (!jpeg_converted) continue;

    size_t hlen = snprintf((char *)part_buf, 64, _STREAM_PART, _jpg_buf_len);
    res = httpd_resp_send_chunk(req, (const char *)part_buf, hlen);
    if (res == ESP_OK) res = httpd_resp_send_chunk(req, (const char *)_jpg_buf, _jpg_buf_len);
    if (res == ESP_OK) res = httpd_resp_send_chunk(req, _STREAM_BOUNDARY, strlen(_STREAM_BOUNDARY));
    
    if (_jpg_buf) {
      free(_jpg_buf);
      _jpg_buf = NULL;
    }
    if (res != ESP_OK) break;
  }
  
  isStreaming = false; // Devuelve el control al loop()
  return res;
}

void iniciarServidorVideo() {
  httpd_config_t config = HTTPD_DEFAULT_CONFIG();
  config.server_port = 80;
  httpd_uri_t index_uri = { .uri = "/", .method = HTTP_GET, .handler = stream_handler, .user_ctx = NULL };
  if (httpd_start(&stream_httpd, &config) == ESP_OK) {
    httpd_register_uri_handler(stream_httpd, &index_uri);
  }
}

// ===============================================================================
// SETUP
// ===============================================================================
void setup() {
  Serial.begin(115200);
  Serial.setDebugOutput(false);
  delay(1000);
  
  Serial.println("\n╔════════════════════════════════════════════════════════╗");
  Serial.println("║  SISTEMA DE RECONOCIMIENTO Y TRANSMISIÓN ESP32-CAM     ║");
  Serial.println("╚════════════════════════════════════════════════════════╝\n");
  
  if (!inicializarCamara()) {
    Serial.println("❌ ERROR: Falla de cámara. Reinicia.");
    while (true) delay(1000);
  }

  Serial.print("📡 Conectando a Wi-Fi: ");
  Serial.println(ssid);
  WiFi.begin(ssid, password);
  
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  
  Serial.println("\n✅ Wi-Fi conectado");
  Serial.print("🌐 ABRE ESTA IP EN TU NAVEGADOR: http://");
  Serial.println(WiFi.localIP());

  iniciarServidorVideo();
  Serial.println("▶️ Servidor de video iniciado y detección activa.\n");
}

// ===============================================================================
// LOOP PRINCIPAL
// ===============================================================================
void loop() {
  // Si alguien está viendo el video, el servidor se encarga de todo. 
  // Pausamos el loop principal para evitar desbordar la RAM.
  if (isStreaming) {
    delay(100);
    return;
  }

  // Si nadie está viendo el video por Wi-Fi, seguimos detectando colores localmente
  camera_fb_t* fb = esp_camera_fb_get();
  if (!fb) {
    delay(100);
    return;
  }
  
  procesarColorDeFrame(fb);
  esp_camera_fb_return(fb); // IMPORTANTE: Liberar siempre la memoria
  
  delay(500); // 2 detecciones por segundo cuando no hay streaming
}