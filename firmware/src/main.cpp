#include <Arduino.h>
#include <TFT_eSPI.h>
#include <SPI.h>
#include "Adafruit_MAX31855.h"
#include <PID_v1.h>
#include "Free_Fonts.h"
#include "driver/gpio.h"
#include <ESP32Servo.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Update.h>

// WiFi credentials - change these to your network
const char* ssid = "ReflowOven";      // AP mode SSID
const char* password = "reflow1234";   // AP mode password (min 8 chars)

WebServer server(80);
bool wifiEnabled = false;

TFT_eSPI tft = TFT_eSPI();

// MAX31855 Thermocouple - software SPI on dedicated pins
#define MAXCS   13   // Chip Select
#define MAXCLK  14   // Clock
#define MAXDO   12   // Data Out (MISO)
Adafruit_MAX31855* thermocouple = nullptr;

// Buttons (active LOW with internal pullup)
#define BUTTON_START 17   // Start/Stop button (GPIO17)
#define BUTTON_PAGE 32    // Page switch button (GPIO32)
#define BUTTON_TEST 27    // Test mode button (profile select)
#define BUTTON_PAUSE 35   // Pause button (GPIO35) - input-only pin

// Output Control
#define SSR_PIN 22        // SSR control for heater
#define LED_SSR 26        // LED shows when SSR is on
#define LED_ACTIVE 25     // LED shows process is running
#define BUZZER_PIN 33     // Buzzer for completion alert
#define TFT_BACKLIGHT 21  // TFT backlight control pin
#define SERVO_PIN 16      // Servo for door control (orange=signal, red=5V, brown=GND)

// Servo control
Servo doorServo;
const int SERVO_CLOSED = 90;  // Door closed position (degrees)
const int SERVO_OPEN = 0;     // Door open position (degrees)
bool doorOpened = false;
bool wifiInfoShowing = false;  // Track if WiFi info screen is showing

// State
bool running = false;
bool paused = false;
unsigned long completionTime = 0;  // Time when process completed (for auto-close)
int currentPage = 0;  // 0=main, 1=graph
double currentTemp = 0;
unsigned long startTime = 0;
unsigned long pauseStartTime = 0;
unsigned long totalPausedTime = 0;
int elapsedSeconds = 0;
int profileMode = 0;  // 0=600s, 1=400s, 2=30s test

// Temperature history for graph trail
#define MAX_HISTORY 601
double tempHistory[MAX_HISTORY];
int historyCount = 0;

// PID variables
double targetTemp = 0;
double pidOutput = 0;
double Kp = 2.0, Ki = 0.5, Kd = 1.0;
PID myPID(&currentTemp, &pidOutput, &targetTemp, Kp, Ki, Kd, DIRECT);
unsigned long lastPIDTime = 0;

// SSR control (time proportioning)
unsigned long windowSize = 1000;
unsigned long windowStartTime;
bool ssrState = false;

// Reflow profiles
struct Point {
  int time;
  int temp;
};

Point profile600[] = {
  {0, 25}, {90, 100}, {180, 140}, {270, 170},
  {360, 185}, {450, 190}, {540, 150}, {600, 60}
};
int profile600Size = 8;

Point profile400[] = {
  {0, 25}, {60, 100}, {120, 140}, {180, 170},
  {240, 185}, {300, 190}, {360, 150}, {400, 60}
};
int profile400Size = 8;

Point testProfile[] = {
  {0, 25}, {5, 80}, {10, 120}, {15, 160},
  {20, 200}, {25, 180}, {30, 100}
};
int testProfileSize = 7;

double getTargetTemp(int seconds) {
  Point* currentProfile;
  int currentSize;
  
  if (profileMode == 2) {
    currentProfile = testProfile;
    currentSize = testProfileSize;
  } else if (profileMode == 1) {
    currentProfile = profile400;
    currentSize = profile400Size;
  } else {
    currentProfile = profile600;
    currentSize = profile600Size;
  }
  
  for (int i = 0; i < currentSize - 1; i++) {
    if (seconds >= currentProfile[i].time && seconds <= currentProfile[i+1].time) {
      int t1 = currentProfile[i].time;
      int t2 = currentProfile[i+1].time;
      double temp1 = currentProfile[i].temp;
      double temp2 = currentProfile[i+1].temp;
      double fraction = (double)(seconds - t1) / (double)(t2 - t1);
      return temp1 + (temp2 - temp1) * fraction;
    }
  }
  
  if (seconds >= currentProfile[currentSize-1].time) {
    return currentProfile[currentSize-1].temp;
  }
  return currentProfile[0].temp;
}

void drawMainPage() {
  tft.fillScreen(TFT_BLACK);
  
  // Status bar
  tft.fillRect(0, 0, 320, 40, running ? TFT_DARKGREEN : TFT_DARKGREY);
  tft.setFreeFont(&FreeSansBold12pt7b);
  tft.setTextColor(TFT_WHITE);
  tft.setCursor(10, 28);
  tft.print(running ? "RUNNING" : "STOPPED");
  
  if (running) {
    int maxTime = (profileMode == 2) ? 30 : (profileMode == 1) ? 400 : 600;
    int remaining = maxTime - elapsedSeconds;
    tft.setFreeFont(&FreeSans9pt7b);
    tft.setTextColor(TFT_WHITE);
    tft.setCursor(225, 28);
    tft.print(remaining);
    tft.print("s");
  }
  
  // Temperature
  tft.setFreeFont(&FreeSans12pt7b);
  tft.setTextColor(TFT_WHITE);
  tft.setCursor(10, 78);
  tft.println("Temperature:");
  
  tft.setFreeFont(&FreeSansBold24pt7b);
  tft.setTextColor(TFT_CYAN);
  tft.setCursor(20, 145);
  if (isnan(currentTemp)) {
    tft.setFreeFont(&FreeSansBold18pt7b);
    tft.setTextColor(TFT_YELLOW);
    tft.println("NO SENSOR");
  } else {
    tft.print(currentTemp, 1);
    tft.println("C");
  }
  
  // Button labels
  tft.setFreeFont(&FreeSans9pt7b);
  tft.setCursor(80, 232);
  if (profileMode == 2) {
    tft.setTextColor(TFT_ORANGE);
    tft.print("30s");
  } else if (profileMode == 1) {
    tft.setTextColor(TFT_YELLOW);
    tft.print("400s");
  } else {
    tft.setTextColor(TFT_WHITE);
    tft.print("600s");
  }
  tft.setTextColor(TFT_WHITE);
  tft.setCursor(145, 232);
  tft.print("START");
  tft.setCursor(220, 232);
  tft.print("PAGE");
}

void drawGraphPage() {
  tft.fillScreen(TFT_BLACK);
  
  // Title
  tft.setFreeFont(&FreeSansBold12pt7b);
  tft.setTextColor((profileMode == 2) ? TFT_ORANGE : (profileMode == 1) ? TFT_YELLOW : TFT_WHITE);
  tft.setCursor(10, 23);
  if (profileMode == 2) {
    tft.println("30s");
  } else if (profileMode == 1) {
    tft.println("400s");
  } else {
    tft.println("600s");
  }
  
  // Current temperature
  tft.setFreeFont(&FreeSansBold12pt7b);
  tft.setTextColor(TFT_CYAN);
  tft.setCursor(235, 23);
  if (!isnan(currentTemp)) {
    tft.print(currentTemp, 1);
    tft.print("C");
  } else {
    tft.print("--C");
  }
  
  // Time remaining
  if (running) {
    int maxTime = (profileMode == 2) ? 30 : (profileMode == 1) ? 400 : 600;
    int remaining = maxTime - elapsedSeconds;
    tft.setFreeFont(&FreeSansBold12pt7b);
    tft.setTextColor(TFT_YELLOW);
    tft.setCursor(130, 23);
    tft.print(remaining);
    tft.print("s");
  }
  
  // Graph area
  int graphX = 30;
  int graphY = 35;
  int graphW = 260;
  int graphH = 140;
  
  // Axes
  tft.drawLine(graphX, graphY + graphH, graphX + graphW, graphY + graphH, TFT_WHITE);
  tft.drawLine(graphX, graphY, graphX, graphY + graphH, TFT_WHITE);
  
  // Y axis labels
  tft.setFreeFont(NULL);
  tft.setTextSize(1);
  tft.setTextColor(TFT_CYAN);
  tft.setCursor(20, graphY + graphH - 6);
  tft.println("0");
  tft.setCursor(8, graphY + graphH/2);
  tft.println("130");
  tft.setCursor(8, graphY + 5);
  tft.println("260");
  
  // X axis labels
  tft.setCursor(graphX, graphY + graphH + 8);
  tft.println("0s");
  tft.setCursor(graphX + graphW - 18, graphY + graphH + 8);
  if (profileMode == 2) {
    tft.println("30s");
  } else if (profileMode == 1) {
    tft.println("400s");
  } else {
    tft.println("600s");
  }
  
  // Draw profile curve
  Point* currentProfile;
  int currentSize;
  int maxTime;
  
  if (profileMode == 2) {
    currentProfile = testProfile;
    currentSize = testProfileSize;
    maxTime = 30;
  } else if (profileMode == 1) {
    currentProfile = profile400;
    currentSize = profile400Size;
    maxTime = 400;
  } else {
    currentProfile = profile600;
    currentSize = profile600Size;
    maxTime = 600;
  }
  
  for (int i = 0; i < currentSize - 1; i++) {
    int x1 = graphX + (currentProfile[i].time * graphW) / maxTime;
    int y1 = graphY + graphH - (currentProfile[i].temp * graphH) / 260;
    int x2 = graphX + (currentProfile[i+1].time * graphW) / maxTime;
    int y2 = graphY + graphH - (currentProfile[i+1].temp * graphH) / 260;
    
    tft.drawLine(x1, y1, x2, y2, TFT_GREEN);
    tft.fillCircle(x1, y1, 2, TFT_WHITE);
  }
  
  int lastX = graphX + (currentProfile[currentSize-1].time * graphW) / maxTime;
  int lastY = graphY + graphH - (currentProfile[currentSize-1].temp * graphH) / 260;
  tft.fillCircle(lastX, lastY, 2, TFT_WHITE);
  
  // Draw current position if running
  int maxRunTime = (profileMode == 2) ? 30 : (profileMode == 1) ? 400 : 600;
  if (running && elapsedSeconds <= maxRunTime) {
    int currentX = graphX + (elapsedSeconds * graphW) / maxRunTime;
    tft.drawLine(currentX, graphY, currentX, graphY + graphH, TFT_ORANGE);
    
    if (!isnan(currentTemp)) {
      int tempY = graphY + graphH - (currentTemp * graphH) / 260;
      tft.fillCircle(currentX, tempY, 4, TFT_ORANGE);
    }
  }
  
  // Draw temperature history trail
  if (running && historyCount > 1) {
    for (int i = 0; i < historyCount - 1; i++) {
      if (!isnan(tempHistory[i]) && !isnan(tempHistory[i+1])) {
        int x1 = graphX + (i * graphW) / maxRunTime;
        int y1 = graphY + graphH - (tempHistory[i] * graphH) / 260;
        int x2 = graphX + ((i+1) * graphW) / maxRunTime;
        int y2 = graphY + graphH - (tempHistory[i+1] * graphH) / 260;
        tft.drawLine(x1, y1, x2, y2, TFT_ORANGE);
      }
    }
  }
  
  // Zone labels
  if (profileMode != 2) {
    tft.setFreeFont(NULL);
    tft.setTextSize(1);
    tft.setTextColor(TFT_YELLOW);
    tft.setCursor(graphX + 20, graphY + graphH + 10);
    tft.println("Preheat");
    tft.setCursor(graphX + 87, graphY + graphH + 10);
    tft.println("Soak");
    tft.setCursor(graphX + 133, graphY + graphH + 10);
    tft.println("Reflow");
    tft.setCursor(graphX + 212, graphY + graphH + 10);
    tft.println("Cool");
  }
  
  // Button labels
  tft.setFreeFont(&FreeSans9pt7b);
  tft.setCursor(80, 232);
  if (profileMode == 2) {
    tft.setTextColor(TFT_ORANGE);
    tft.print("30s");
  } else if (profileMode == 1) {
    tft.setTextColor(TFT_YELLOW);
    tft.print("400s");
  } else {
    tft.setTextColor(TFT_WHITE);
    tft.print("600s");
  }
  tft.setTextColor(TFT_WHITE);
  tft.setCursor(145, 232);
  tft.print("START");
  tft.setCursor(220, 232);
  tft.print("PAGE");
}

// Forward declaration
extern bool wifiInfoShowing;

void updateTempArea() {
  // Don't update if WiFi info screen is showing
  if (wifiInfoShowing) return;
  
  if (currentPage == 0) {
    tft.fillRect(0, 90, 320, 100, TFT_BLACK);
    
    tft.setFreeFont(&FreeSansBold24pt7b);
    tft.setTextColor(TFT_CYAN);
    tft.setCursor(20, 145);
    
    if (isnan(currentTemp)) {
      tft.setFreeFont(&FreeSansBold18pt7b);
      tft.setTextColor(TFT_YELLOW);
      tft.println("NO SENSOR");
    } else {
      tft.print(currentTemp, 1);
      tft.println("C");
    }
  }
}

// OTA Update Web Page
const char* otaPage = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
  <title>Reflow Oven OTA Update</title>
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <style>
    body { font-family: Arial, sans-serif; background: #1a1a2e; color: #eee; 
           display: flex; justify-content: center; align-items: center; 
           min-height: 100vh; margin: 0; }
    .container { background: #16213e; padding: 40px; border-radius: 15px; 
                 text-align: center; max-width: 400px; width: 90%; }
    h1 { color: #00d9ff; margin-bottom: 30px; }
    .upload-area { border: 2px dashed #00d9ff; border-radius: 10px; 
                   padding: 40px 20px; margin: 20px 0; }
    input[type="file"] { margin: 20px 0; }
    button { background: #00d9ff; color: #1a1a2e; border: none; 
             padding: 15px 40px; font-size: 18px; border-radius: 8px; 
             cursor: pointer; margin-top: 20px; }
    button:hover { background: #00b8d4; }
    .progress { width: 100%; height: 30px; background: #0f3460; 
                border-radius: 15px; margin-top: 20px; display: none; }
    .progress-bar { height: 100%; background: #00d9ff; border-radius: 15px; 
                    width: 0%; transition: width 0.3s; }
    .status { margin-top: 20px; font-size: 14px; color: #888; }
    .temp { font-size: 24px; color: #00d9ff; margin-bottom: 20px; }
  </style>
</head>
<body>
  <div class="container">
    <h1>Reflow Oven</h1>
    <div class="temp" id="temp">--°C</div>
    <div class="upload-area">
      <h3>Firmware Update</h3>
      <form method="POST" action="/update" enctype="multipart/form-data" id="uploadForm">
        <input type="file" name="update" accept=".bin" id="fileInput">
        <br>
        <button type="submit">Upload Firmware</button>
      </form>
      <div class="progress" id="progress">
        <div class="progress-bar" id="progressBar"></div>
      </div>
      <div class="status" id="status"></div>
    </div>
  </div>
  <script>
    // Update temperature every 2 seconds
    setInterval(function() {
      fetch('/temp').then(r => r.text()).then(t => {
        document.getElementById('temp').textContent = t + '°C';
      });
    }, 2000);
    
    // Handle upload with progress
    document.getElementById('uploadForm').addEventListener('submit', function(e) {
      e.preventDefault();
      var file = document.getElementById('fileInput').files[0];
      if (!file) { alert('Please select a file'); return; }
      
      var xhr = new XMLHttpRequest();
      var formData = new FormData();
      formData.append('update', file);
      
      document.getElementById('progress').style.display = 'block';
      document.getElementById('status').textContent = 'Uploading...';
      
      xhr.upload.addEventListener('progress', function(e) {
        var percent = Math.round((e.loaded / e.total) * 100);
        document.getElementById('progressBar').style.width = percent + '%';
        document.getElementById('status').textContent = 'Uploading: ' + percent + '%';
      });
      
      xhr.onreadystatechange = function() {
        if (xhr.readyState === 4) {
          if (xhr.status === 200) {
            document.getElementById('status').textContent = 'Success! Rebooting...';
            setTimeout(function() { location.reload(); }, 5000);
          } else {
            document.getElementById('status').textContent = 'Error: ' + xhr.responseText;
          }
        }
      };
      
      xhr.open('POST', '/update', true);
      xhr.send(formData);
    });
  </script>
</body>
</html>
)rawliteral";

void drawWiFiInfo() {
  tft.fillScreen(TFT_DARKGREY);
  
  tft.setFreeFont(&FreeSansBold18pt7b);
  tft.setTextColor(TFT_CYAN);
  tft.setCursor(50, 40);
  tft.println("WiFi Info");
  
  tft.setFreeFont(&FreeSans12pt7b);
  tft.setTextColor(TFT_WHITE);
  
  tft.setCursor(10, 85);
  tft.print("SSID: ");
  tft.setTextColor(TFT_YELLOW);
  tft.println(ssid);
  
  tft.setTextColor(TFT_WHITE);
  tft.setCursor(10, 115);
  tft.print("Password: ");
  tft.setTextColor(TFT_YELLOW);
  tft.println(password);
  
  tft.setTextColor(TFT_WHITE);
  tft.setCursor(10, 145);
  tft.print("IP: ");
  tft.setTextColor(TFT_GREEN);
  tft.println("192.168.4.1");
  
  tft.setTextColor(TFT_WHITE);
  tft.setCursor(10, 175);
  tft.print("URL: ");
  tft.setTextColor(TFT_GREEN);
  tft.println("http://192.168.4.1");
  
  tft.setFreeFont(&FreeSans9pt7b);
  tft.setTextColor(TFT_ORANGE);
  tft.setCursor(30, 220);
  tft.println("Press any button to exit");
}

void drawPauseBanner() {
  // Draw hazard tape style pause banner
  int bannerY = 80;
  int bannerH = 80;
  
  // Red background
  tft.fillRect(0, bannerY, 320, bannerH, TFT_RED);
  
  // Draw yellow/black hazard stripes at top and bottom
  for (int i = 0; i < 320; i += 20) {
    // Top stripe
    tft.fillTriangle(i, bannerY, i + 10, bannerY, i + 10, bannerY + 10, TFT_YELLOW);
    tft.fillTriangle(i + 10, bannerY, i + 20, bannerY, i + 10, bannerY + 10, TFT_BLACK);
    // Bottom stripe
    tft.fillTriangle(i, bannerY + bannerH, i + 10, bannerY + bannerH, i + 10, bannerY + bannerH - 10, TFT_YELLOW);
    tft.fillTriangle(i + 10, bannerY + bannerH, i + 20, bannerY + bannerH, i + 10, bannerY + bannerH - 10, TFT_BLACK);
  }
  
  // PAUSED text
  tft.setFreeFont(&FreeSansBold24pt7b);
  tft.setTextColor(TFT_YELLOW);
  tft.setCursor(70, 135);
  tft.print("PAUSED");
}

void setupOTA() {
  // Start WiFi in AP mode
  WiFi.softAP(ssid, password);
  IPAddress IP = WiFi.softAPIP();
  Serial.print("OTA Server: http://");
  Serial.println(IP);
  wifiEnabled = true;
  
  // Serve the main page
  server.on("/", HTTP_GET, []() {
    server.send(200, "text/html", otaPage);
  });
  
  // Serve current temperature
  server.on("/temp", HTTP_GET, []() {
    if (isnan(currentTemp)) {
      server.send(200, "text/plain", "--");
    } else {
      server.send(200, "text/plain", String(currentTemp, 1));
    }
  });
  
  // Handle firmware upload
  server.on("/update", HTTP_POST, []() {
    server.sendHeader("Connection", "close");
    if (Update.hasError()) {
      server.send(500, "text/plain", "Update Failed!");
    } else {
      server.send(200, "text/plain", "Update Success! Rebooting...");
      delay(500);
      ESP.restart();
    }
  }, []() {
    HTTPUpload& upload = server.upload();
    if (upload.status == UPLOAD_FILE_START) {
      Serial.printf("OTA Update: %s\n", upload.filename.c_str());
      if (!Update.begin(UPDATE_SIZE_UNKNOWN)) {
        Update.printError(Serial);
      }
    } else if (upload.status == UPLOAD_FILE_WRITE) {
      if (Update.write(upload.buf, upload.currentSize) != upload.currentSize) {
        Update.printError(Serial);
      }
    } else if (upload.status == UPLOAD_FILE_END) {
      if (Update.end(true)) {
        Serial.printf("OTA Success: %u bytes\n", upload.totalSize);
      } else {
        Update.printError(Serial);
      }
    }
  });
  
  server.begin();
  Serial.println("OTA Web Server started");
}

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("=== REFLOW OVEN ===");
  
  // Setup pins - read a few times to let them settle
  // Disable ALL capacitive touch functionality on ESP32 touch pins
  // Touch pins: GPIO0, 2, 4, 12, 13, 14, 15, 27, 32, 33
  const int touchPins[] = {0, 2, 4, 12, 13, 14, 15, 27, 32, 33};
  for (int i = 0; i < 10; i++) {
    gpio_pad_select_gpio(touchPins[i]);
    touchSetCycles(0, 0);  // Disable touch sensing
  }
  
  // Setup backlight pin (GPIO21) - turn on immediately to avoid flash
  pinMode(TFT_BACKLIGHT, OUTPUT);
  digitalWrite(TFT_BACKLIGHT, HIGH);
  
  // Setup button pins
  pinMode(BUTTON_START, INPUT_PULLUP);
  pinMode(BUTTON_PAGE, INPUT_PULLUP);
  pinMode(BUTTON_TEST, INPUT_PULLUP);
  pinMode(BUTTON_PAUSE, INPUT_PULLUP);
  
  // Check if both BUTTON_TEST (GP27) and BUTTON_PAGE (GP32) are held on startup
  // If so, reboot into bootloader/download mode for flashing
  delay(50);  // Small delay to let pins settle
  if (digitalRead(BUTTON_TEST) == LOW && digitalRead(BUTTON_PAGE) == LOW) {
    Serial.println("Bootloader mode requested - rebooting to download mode...");
    Serial.flush();
    delay(100);
    // Use USB Serial to trigger bootloader mode
    // Set magic bytes and restart into download mode
    *((volatile uint32_t*)0x3FF480A4) = 0x00001000;  // RTC_CNTL_OPTION1_REG
    esp_restart();
  }
  
  // Read buttons multiple times to settle them
  for (int i = 0; i < 10; i++) {
    digitalRead(BUTTON_START);
    digitalRead(BUTTON_PAGE);
    digitalRead(BUTTON_TEST);
    digitalRead(BUTTON_PAUSE);
    delay(10);
  }
  
  pinMode(SSR_PIN, OUTPUT);
  pinMode(LED_SSR, OUTPUT);
  pinMode(LED_ACTIVE, OUTPUT);
  pinMode(BUZZER_PIN, OUTPUT);
  
  digitalWrite(SSR_PIN, LOW);
  digitalWrite(LED_SSR, LOW);
  digitalWrite(LED_ACTIVE, LOW);
  digitalWrite(BUZZER_PIN, LOW);
  
  // Servo setup - attach to GPIO35 (orange wire)
  // Wiring: Brown=GND, Red=5V, Orange=GPIO35
  doorServo.attach(SERVO_PIN);
  doorServo.write(SERVO_CLOSED);  // Start with door closed
  doorOpened = false;
  
  pinMode(MAXCS, OUTPUT);
  digitalWrite(MAXCS, HIGH);
  
  // PID setup
  myPID.SetMode(AUTOMATIC);
  myPID.SetOutputLimits(0, 100);
  myPID.SetSampleTime(500);
  windowStartTime = millis();
  lastPIDTime = millis();
  
  // TFT reset and init
  pinMode(4, OUTPUT);
  digitalWrite(4, LOW);
  delay(100);
  digitalWrite(4, HIGH);
  delay(200);
  
  tft.init();
  tft.setRotation(1);
  tft.fillScreen(TFT_BLACK);
  
  // Show splash screen
  tft.setTextColor(TFT_GREEN);
  tft.setFreeFont(&FreeSansBold18pt7b);
  tft.setCursor(40, 120);
  tft.println("REFLOW OVEN");
  Serial.println("Splash shown");
  delay(1500);
  
  // Thermocouple init - use software SPI to avoid conflicts with display
  Serial.println("Init thermocouple...");
  thermocouple = new Adafruit_MAX31855(MAXCLK, MAXCS, MAXDO);
  delay(250);
  currentTemp = thermocouple->readCelsius();
  Serial.print("Temp: ");
  Serial.println(currentTemp);
  
  // Draw main page
  Serial.println("Drawing main page...");
  drawMainPage();
  
  // Start OTA web server
  setupOTA();
  
  Serial.println("Ready!");
}

void loop() {
  // Handle OTA web server requests
  if (wifiEnabled) {
    server.handleClient();
  }
  
  static bool lastStart = HIGH;
  static bool lastPage = HIGH;
  static bool lastTest = HIGH;
  static bool lastPause = HIGH;
  static unsigned long lastUpdate = 0;
  static unsigned long lastButtonTime = 0;
  static unsigned long startButtonPressTime = 0;  // For 2-second hold detection
  static bool startButtonHeld = false;  // Track if we already handled the hold
  static unsigned long testButtonPressTime = 0;  // For 3-second hold for WiFi info
  static bool testButtonHeld = false;  // Track if we already handled the hold
  
  // Debounce delay - ignore button presses within 250ms of last press
  unsigned long now = millis();
  bool debounceOk = (now - lastButtonTime) > 250;
  
  // Read buttons
  bool btnStart = digitalRead(BUTTON_START);
  bool btnPage = digitalRead(BUTTON_PAGE);
  bool btnTest = digitalRead(BUTTON_TEST);
  bool btnPause = digitalRead(BUTTON_PAUSE);
  
  // Start/Stop button - Start to begin, press again to pause, hold 2s to stop
  if (btnStart == LOW && lastStart == HIGH && debounceOk) {
    startButtonPressTime = now;
    startButtonHeld = false;
  }
  
  // Check for 2-second hold to stop (only when running or paused)
  if (btnStart == LOW && (running || paused) && !startButtonHeld) {
    if (now - startButtonPressTime >= 2000) {
      // 2-second hold detected - STOP
      startButtonHeld = true;
      lastButtonTime = now;
      tone(BUZZER_PIN, 2000, 300);  // Different tone for stop
      
      running = false;
      paused = false;
      digitalWrite(SSR_PIN, LOW);
      digitalWrite(LED_SSR, LOW);
      digitalWrite(LED_ACTIVE, LOW);
      Serial.println("STOP (held 2s)");
      
      if (currentPage == 0) {
        tft.fillRect(0, 0, 320, 40, TFT_DARKGREY);
        tft.setFreeFont(&FreeSansBold12pt7b);
        tft.setTextColor(TFT_WHITE);
        tft.setCursor(10, 28);
        tft.print("STOPPED");
      } else {
        drawGraphPage();
      }
    }
  }
  
  // On button release (short press)
  if (btnStart == HIGH && lastStart == LOW && debounceOk && !startButtonHeld) {
    lastButtonTime = now;
    tone(BUZZER_PIN, 3000, 50);
    
    if (!running && !paused) {
      // Not running - START the process
      running = true;
      startTime = millis();
      elapsedSeconds = 0;
      historyCount = 0;
      totalPausedTime = 0;
      paused = false;
      windowStartTime = millis();
      digitalWrite(LED_ACTIVE, HIGH);
      completionTime = 0;  // Reset completion time
      
      // Close door when starting reflow
      doorServo.write(SERVO_CLOSED);
      doorOpened = false;
      Serial.println("Door closed for reflow");
      Serial.println("START");
      
      if (currentPage == 0) {
        tft.fillRect(0, 0, 320, 40, TFT_DARKGREEN);
        tft.setFreeFont(&FreeSansBold12pt7b);
        tft.setTextColor(TFT_WHITE);
        tft.setCursor(10, 28);
        tft.print("RUNNING");
      } else {
        drawGraphPage();
      }
    } else if (running && !paused) {
      // Running - PAUSE the process
      paused = true;
      pauseStartTime = millis();
      Serial.println("PAUSED (start btn)");
      
      if (currentPage == 0) {
        // Red status bar
        tft.fillRect(0, 0, 320, 40, TFT_RED);
        tft.setFreeFont(&FreeSansBold12pt7b);
        tft.setTextColor(TFT_YELLOW);
        tft.setCursor(10, 28);
        tft.print("PAUSED");
        
        // Draw hazard tape pause banner
        drawPauseBanner();
      }
    } else if (paused) {
      // Paused - RESUME the process
      paused = false;
      totalPausedTime += (millis() - pauseStartTime);
      Serial.println("RESUMED (start btn)");
      
      if (currentPage == 0) {
        // Redraw the whole main page to clear the pause banner
        drawMainPage();
      }
    }
  }
  lastStart = btnStart;
  
  // Test button - multiple functions:
  // - When stopped on main page: cycle profile OR hold 3s for WiFi info
  // - When running: stop the reflow
  
  // Track button press start
  if (btnTest == LOW && lastTest == HIGH && debounceOk) {
    testButtonPressTime = now;
    testButtonHeld = false;
    
    // If WiFi info is showing, Test button press exits it
    if (wifiInfoShowing) {
      wifiInfoShowing = false;
      lastButtonTime = now;
      tone(BUZZER_PIN, 3000, 50);
      if (currentPage == 0) {
        drawMainPage();
      } else {
        drawGraphPage();
      }
      testButtonHeld = true;  // Prevent further processing of this press
    }
  }
  
  // Check for 3-second hold to show WiFi info (only when not running, on main page)
  if (btnTest == LOW && !running && !paused && currentPage == 0 && !testButtonHeld && !wifiInfoShowing) {
    if (now - testButtonPressTime >= 3000) {
      testButtonHeld = true;
      lastButtonTime = now;
      tone(BUZZER_PIN, 2500, 200);
      wifiInfoShowing = true;
      drawWiFiInfo();
      Serial.println("WiFi info displayed");
    }
  }
  
  // On button release (short press)
  if (btnTest == HIGH && lastTest == LOW && debounceOk && !testButtonHeld && !wifiInfoShowing) {
    lastButtonTime = now;
    tone(BUZZER_PIN, 3000, 50);
    
    if (running || paused) {
      // STOP the reflow when running or paused
      running = false;
      paused = false;
      digitalWrite(SSR_PIN, LOW);
      digitalWrite(LED_SSR, LOW);
      digitalWrite(LED_ACTIVE, LOW);
      Serial.println("STOP (test btn)");
      
      if (currentPage == 0) {
        drawMainPage();
      } else {
        drawGraphPage();
      }
    } else {
      // Cycle profile mode when not running
      profileMode = (profileMode + 1) % 3;
      
      if (currentPage == 0) {
        drawMainPage();
      } else {
        drawGraphPage();
      }
      
      Serial.print("Profile: ");
      Serial.println(profileMode == 2 ? "30s" : profileMode == 1 ? "400s" : "600s");
    }
  }
  lastTest = btnTest;
  
  // Page button
  if (btnPage == LOW && lastPage == HIGH && debounceOk) {
    lastButtonTime = now;
    tone(BUZZER_PIN, 3000, 50);
    currentPage = (currentPage == 0) ? 1 : 0;
    
    if (currentPage == 0) {
      drawMainPage();
    } else {
      drawGraphPage();
    }
    
    Serial.print("Page: ");
    Serial.println(currentPage);
  }
  lastPage = btnPage;
  
  // Pause button - pause when running, toggle door when stopped
  if (btnPause == LOW && lastPause == HIGH && debounceOk) {
    lastButtonTime = now;
    tone(BUZZER_PIN, 3000, 50);
    
    if (running) {
      // Pause/resume functionality when running
      paused = !paused;
      
      if (paused) {
        pauseStartTime = millis();
        Serial.println("PAUSED");
      } else {
        totalPausedTime += (millis() - pauseStartTime);
        Serial.println("RESUMED");
      }
    } else {
      // Toggle door servo when not running
      doorOpened = !doorOpened;
      
      if (doorOpened) {
        doorServo.write(SERVO_OPEN);
        Serial.println("Door opened manually");
      } else {
        doorServo.write(SERVO_CLOSED);
        Serial.println("Door closed manually");
      }
    }
  }
  lastPause = btnPause;
  
  // Update temperature every 500ms
  if (now - lastUpdate > 500) {
    currentTemp = thermocouple->readCelsius();
    
    if (isnan(currentTemp)) {
      uint8_t fault = thermocouple->readError();
      Serial.print("Sensor Error: 0x");
      Serial.println(fault, HEX);
    }
    
    if (running) {
      if (paused) {
        elapsedSeconds = (pauseStartTime - startTime - totalPausedTime) / 1000;
      } else {
        elapsedSeconds = (millis() - startTime - totalPausedTime) / 1000;
      }
      
      // Store temperature in history
      if (elapsedSeconds < MAX_HISTORY && elapsedSeconds >= historyCount) {
        if (!isnan(currentTemp)) {
          tempHistory[historyCount] = currentTemp;
          historyCount++;
        }
      }
      
      // Auto-stop at end of profile
      int maxTime = (profileMode == 2) ? 30 : (profileMode == 1) ? 400 : 600;
      if (elapsedSeconds > maxTime) {
        running = false;
        digitalWrite(SSR_PIN, LOW);
        digitalWrite(LED_SSR, LOW);
        digitalWrite(LED_ACTIVE, LOW);
        
        // Record completion time for auto-close
        completionTime = millis();
        
        for (int i = 0; i < 3; i++) {
          tone(BUZZER_PIN, 4000, 200);
          delay(400);
        }
        noTone(BUZZER_PIN);
        
        Serial.println("Profile complete");
      }
      
      // PID control with time-aware computation
      targetTemp = getTargetTemp(elapsedSeconds);
      
      if (!paused && !isnan(currentTemp)) {
        // Calculate delta time since last PID update
        unsigned long currentPIDTime = millis();
        double deltaTime = (currentPIDTime - lastPIDTime) / 1000.0;  // in seconds
        lastPIDTime = currentPIDTime;
        
        // Compute PID based on actual time elapsed
        if (myPID.Compute()) {
          // PID computed successfully - check if we're above target
          double tempError = targetTemp - currentTemp;
          
          // Only heat if below target with some hysteresis
          if (tempError < -2.0) {
            pidOutput = 0;  // Way above target, no heat
          } else if (tempError < 0) {
            pidOutput *= 0.5;  // Slightly above, reduce power
          }
          // else use full PID output when below target
        }
      } else {
        pidOutput = 0;
        lastPIDTime = millis();  // Reset timing when paused
      }
      
      // Turn off during cooling and open door
      int coolingStart = (profileMode == 2) ? 20 : (profileMode == 1) ? 300 : 450;
      if (elapsedSeconds >= coolingStart) {
        pidOutput = 0;
        // Open door at start of cooling phase
        if (!doorOpened) {
          doorServo.write(SERVO_OPEN);
          doorOpened = true;
          Serial.println("Door opened for cooling");
        }
      }
      
      // Time proportioning SSR control
      if (now - windowStartTime > windowSize) {
        windowStartTime += windowSize;
      }
      
      unsigned long onTime = (pidOutput / 100.0) * windowSize;
      
      if ((now - windowStartTime) < onTime) {
        if (!ssrState) {
          digitalWrite(SSR_PIN, HIGH);
          digitalWrite(LED_SSR, HIGH);
          ssrState = true;
        }
      } else {
        if (ssrState) {
          digitalWrite(SSR_PIN, LOW);
          digitalWrite(LED_SSR, LOW);
          ssrState = false;
        }
      }
    }
    
    updateTempArea();
    
    // Update graph page (skip if WiFi info is showing)
    if (currentPage == 1 && !wifiInfoShowing) {
      if (running) {
        drawGraphPage();
      } else {
        tft.fillRect(230, 0, 90, 30, TFT_BLACK);
        tft.setFreeFont(&FreeSansBold12pt7b);
        tft.setTextColor(TFT_CYAN);
        tft.setCursor(235, 23);
        if (!isnan(currentTemp)) {
          tft.print(currentTemp, 1);
          tft.print("C");
        } else {
          tft.print("--C");
        }
      }
    }
    
    if (!isnan(currentTemp)) {
      Serial.print("Temp: ");
      Serial.print(currentTemp);
      Serial.print("C");
      if (running) {
        Serial.print(" | Target: ");
        Serial.print(targetTemp, 1);
        Serial.print("C | Time: ");
        Serial.print(elapsedSeconds);
        Serial.print("s | Heat: ");
        Serial.print((int)pidOutput);
        Serial.print("%");
      }
      Serial.println();
    }
    
    lastUpdate = now;
  }
  
  // Auto-close door 5 minutes after process completion
  if (completionTime > 0 && doorOpened && !running) {
    if (now - completionTime >= 300000) {  // 5 minutes = 300000ms
      doorServo.write(SERVO_CLOSED);
      doorOpened = false;
      completionTime = 0;  // Reset so we don't keep trying
      Serial.println("Door auto-closed after 5 minutes");
    }
  }
}
