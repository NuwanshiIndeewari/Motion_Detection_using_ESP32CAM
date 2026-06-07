#include "esp_camera.h"
#include <WiFi.h>
#include <WebServer.h>
#include <ArduinoJson.h>

#define CAMERA_MODEL_AI_THINKER
#include "camera_pins.h"

// 1. Network Setup
const char* ssid = "N_Indee23";
const char* password = "NNNNNNNN";
WebServer server(80);

// 2. Motion Tracking Variables
uint8_t* baseline_buffer = NULL; // Dedicated memory buffer to store actual baseline pixels
size_t buffer_size = 0;
const int MOTION_THRESHOLD = 40;   // Increased slightly for stability
const float CHANGED_PIXELS_RATIO = 0.15; 
int total_motion_events = 0;       
unsigned long lastMotionCheck = 0; 

// Function Declarations
void handleStatusEndpoint();
void checkMotion();

void setup() {
  Serial.begin(115200);

  // Connect to WiFi
  WiFi.begin(ssid, password);
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  Serial.println("\nWiFi Connected!");
  Serial.print("API Node IP Address: ");
  Serial.println(WiFi.localIP());

  // Initialize Camera Hardware
  camera_config_t config;
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer = LEDC_TIMER_0;
  config.pin_d0 = Y2_GPIO_NUM;
  config.pin_d1 = Y3_GPIO_NUM;
  config.pin_d2 = Y4_GPIO_NUM;
  config.pin_d3 = Y5_GPIO_NUM;
  config.pin_d4 = Y6_GPIO_NUM;
  config.pin_d5 = Y7_GPIO_NUM;
  config.pin_d6 = Y8_GPIO_NUM;
  config.pin_d7 = Y9_GPIO_NUM;
  config.pin_xclk = XCLK_GPIO_NUM;
  config.pin_pclk = PCLK_GPIO_NUM;
  config.pin_vsync = VSYNC_GPIO_NUM;
  config.pin_href = HREF_GPIO_NUM;
  config.pin_sccb_sda = SIOD_GPIO_NUM;
  config.pin_sccb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn = PWDN_GPIO_NUM;
  config.pin_reset = RESET_GPIO_NUM;
  config.xclk_freq_hz = 20000000;
  config.pixel_format = PIXFORMAT_GRAYSCALE; 
  config.frame_size = FRAMESIZE_QQVGA;       // 160x120 resolution
  config.fb_location = CAMERA_FB_IN_PSRAM;
  config.jpeg_quality = 12;
  config.fb_count = 1;

  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    Serial.printf("Camera init failed: 0x%x", err);
    return;
  }

  // Pre-allocate our dedicated baseline buffer in memory
  buffer_size = 160 * 120; // 19,200 bytes
  baseline_buffer = (uint8_t*)malloc(buffer_size);
  if (baseline_buffer == NULL) {
    Serial.println("Memory allocation failed!");
    return;
  }

  // Setup the API Route
  server.on("/status", handleStatusEndpoint);
  server.begin();
  Serial.println("Hardware, Buffer, & API initialized successfully.");
}

void loop() {
  server.handleClient();

  // Check camera every 500ms
  if (millis() - lastMotionCheck > 500) {
    checkMotion();
    lastMotionCheck = millis();
  }
}

void handleStatusEndpoint() {
  Serial.println("Serving API Request...");
  
  JsonDocument doc;
  doc["device"] = "ESP32_CAM_MB";
  doc["status"] = "monitoring_active";
  doc["total_motion_events"] = total_motion_events; 
  doc["sensor"] = "OV2640_Grayscale_Fixed";

  String jsonResponse;
  serializeJson(doc, jsonResponse);
  // ADD THIS EXACT LINE to allow the browser dashboard to read the data:
  server.sendHeader("Access-Control-Allow-Origin", "*");
  server.send(200, "application/json", jsonResponse);
}

void checkMotion() {
  camera_fb_t * frame = esp_camera_fb_get();
  if (!frame) return;

  static bool first_run = true;
  if (first_run) {
    // Copy the raw pixel data directly into our allocated memory space
    memcpy(baseline_buffer, frame->buf, buffer_size);
    esp_camera_fb_return(frame);
    first_run = false;
    return;
  }

  int changed_pixels = 0;

  // Compare incoming frame pixels against our safely isolated baseline_buffer array
  for (size_t i = 0; i < buffer_size; i += 5) { 
    int diff = abs(frame->buf[i] - baseline_buffer[i]);
    if (diff > MOTION_THRESHOLD) {
      changed_pixels++;
    }
  }

  // Save the current frame pixels as the baseline for the next cycle
  memcpy(baseline_buffer, frame->buf, buffer_size);
  
  // Return the hardware frame buffer back to the driver pool immediately
  esp_camera_fb_return(frame);

  float change_percentage = (float)changed_pixels / (buffer_size / 5);
  
  if (change_percentage > CHANGED_PIXELS_RATIO) {
    total_motion_events++; 
    Serial.print("REAL Motion Detected! Total count: ");
    Serial.println(total_motion_events);
  }
}