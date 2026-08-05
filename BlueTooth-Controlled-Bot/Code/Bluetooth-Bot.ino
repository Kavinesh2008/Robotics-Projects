#include <WiFi.h>
#include <ESPAsyncWebServer.h>

// Wi-Fi Access Point Credentials
const char* ssid = "ESP32_RC_Car";
const char* password = "password123";

// ==========================================
// 1. PIN DEFINITIONS
// ==========================================

// --- IR Sensor Pins ---
#define IR1_PIN 18
#define IR2_PIN 15
#define IR3_PIN 16
#define IR4_PIN 17
#define IR5_PIN 19

// --- Motor Pins (e.g., L298N / L293D) ---
// Left Motor
#define ENA_PIN 13  // Speed control (PWM)
#define IN1_PIN 14  // Direction Pin 1
#define IN2_PIN 27  // Direction Pin 2

// Right Motor
#define ENB_PIN 33  // Speed control (PWM)
#define IN3_PIN 25 // Direction Pin 1
#define IN4_PIN 26  // Direction Pin 2

// Global Variables
int currentSpeedPWM = 170; // Default Medium Speed (0 - 255)

AsyncWebServer server(80);
AsyncWebSocket ws("/ws");

// HTML Web Dashboard Code
const char index_html[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="en">
<head>
  <meta charset="UTF-8" />
  <meta name="viewport" content="width=device-width, initial-scale=1.0, user-scalable=no" />
  <title>ESP32 RC Dashboard</title>
  <style>
    * { box-sizing: border-box; user-select: none; -webkit-user-select: none; touch-action: manipulation; }
    body { margin: 0; padding: 15px; font-family: sans-serif; background-color: #121212; color: #fff; display: flex; flex-direction: column; align-items: center; min-height: 100vh; }
    h2 { margin: 5px 0 15px 0; color: #00e676; text-transform: uppercase; }
    .card { background: #1e1e1e; border-radius: 12px; padding: 15px; width: 100%; max-width: 400px; box-shadow: 0 4px 10px rgba(0,0,0,0.5); margin-bottom: 15px; }
    .card-title { font-size: 0.85rem; color: #aaa; margin-bottom: 10px; text-align: center; font-weight: bold; }
    .ir-grid { display: grid; grid-template-columns: repeat(5, 1fr); gap: 6px; }
    .ir-channel { display: flex; flex-direction: column; align-items: center; background: #2a2a2a; padding: 8px 4px; border-radius: 8px; }
    .ir-label { font-size: 0.75rem; color: #888; margin-bottom: 6px; }
    .ir-indicator { width: 22px; height: 22px; border-radius: 50%; background-color: #444; border: 2px solid #555; transition: background-color 0.1s; }
    .ir-indicator.active { background-color: #00e676; border-color: #b9f6ca; box-shadow: 0 0 10px #00e676; }
    .speed-slider { width: 100%; margin: 10px 0; accent-color: #00e676; }
    .speed-labels { display: flex; justify-content: space-between; width: 100%; font-size: 0.8rem; color: #bbb; }
    .controls-grid { display: grid; grid-template-columns: repeat(3, 1fr); gap: 10px; width: 100%; max-width: 300px; margin-top: 10px; }
    .btn { background: #29b6f6; color: #fff; border: none; border-radius: 12px; font-size: 1.5rem; font-weight: bold; height: 70px; display: flex; justify-content: center; align-items: center; box-shadow: 0 4px 6px rgba(0,0,0,0.3); }
    .btn:active { background: #0288d1; transform: scale(0.95); }
    .btn-empty { visibility: hidden; }
  </style>
</head>
<body>
  <h2>ESP32 Control</h2>
  <div class="card">
    <div class="card-title">LIVE IR TELEMETRY (5 CHANNELS)</div>
    <div class="ir-grid">
      <div class="ir-channel"><span class="ir-label">IR 1</span><div class="ir-indicator" id="ir1"></div></div>
      <div class="ir-channel"><span class="ir-label">IR 2</span><div class="ir-indicator" id="ir2"></div></div>
      <div class="ir-channel"><span class="ir-label">IR 3</span><div class="ir-indicator" id="ir3"></div></div>
      <div class="ir-channel"><span class="ir-label">IR 4</span><div class="ir-indicator" id="ir4"></div></div>
      <div class="ir-channel"><span class="ir-label">IR 5</span><div class="ir-indicator" id="ir5"></div></div>
    </div>
  </div>
  <div class="card">
    <div class="card-title">SPEED CONTROL</div>
    <div class="slider-container">
      <input type="range" min="1" max="3" value="2" class="speed-slider" id="speedSlider" onchange="updateSpeed(this.value)">
      <div class="speed-labels">
        <span>LOW</span>
        <span>MEDIUM</span>
        <span>HIGH</span>
      </div>
    </div>
  </div>
  <div class="controls-grid">
    <div class="btn-empty"></div>
    <button class="btn" id="btn-forward">▲</button>
    <div class="btn-empty"></div>
    <button class="btn" id="btn-left">◄</button>
    <div class="btn-empty"></div>
    <button class="btn" id="btn-right">►</button>
    <div class="btn-empty"></div>
    <button class="btn" id="btn-backward">▼</button>
    <div class="btn-empty"></div>
  </div>
  <script>
    let websocket;
    function initWebSocket() {
      websocket = new WebSocket(`ws://${window.location.host}/ws`);
      websocket.onmessage = function(event) {
        let data = JSON.parse(event.data);
        if (data.ir) {
          for (let i = 0; i < 5; i++) {
            let el = document.getElementById(`ir${i + 1}`);
            if (data.ir[i] === 1) { el.classList.add("active"); } 
            else { el.classList.remove("active"); }
          }
        }
      };
      websocket.onclose = function() { setTimeout(initWebSocket, 1000); };
    }
    function sendCommand(cmd) {
      if (websocket && websocket.readyState === WebSocket.OPEN) {
        websocket.send(JSON.stringify({ action: "drive", dir: cmd }));
      }
    }
    function updateSpeed(val) {
      if (websocket && websocket.readyState === WebSocket.OPEN) {
        websocket.send(JSON.stringify({ action: "speed", level: parseInt(val) }));
      }
    }
    function setupDriveButton(id, command) {
      const btn = document.getElementById(id);
      const start = (e) => { e.preventDefault(); sendCommand(command); };
      const stop = (e) => { e.preventDefault(); sendCommand("STOP"); };
      btn.addEventListener("touchstart", start);
      btn.addEventListener("touchend", stop);
      btn.addEventListener("touchcancel", stop);
      btn.addEventListener("mousedown", start);
      btn.addEventListener("mouseup", stop);
      btn.addEventListener("mouseleave", stop);
    }
    setupDriveButton("btn-forward", "FORWARD");
    setupDriveButton("btn-backward", "BACKWARD");
    setupDriveButton("btn-left", "LEFT");
    setupDriveButton("btn-right", "RIGHT");
    window.onload = initWebSocket;
  </script>
</body>
</html>
)rawliteral";

// ==========================================
// 2. MOTOR CONTROL LOGIC FUNCTIONS
// ==========================================

void setMotorSpeed(int speed) {
  analogWrite(ENA_PIN, speed);
  analogWrite(ENB_PIN, speed);
}

void stopCar() {
  digitalWrite(IN1_PIN, LOW);
  digitalWrite(IN2_PIN, LOW);
  digitalWrite(IN3_PIN, LOW);
  digitalWrite(IN4_PIN, LOW);
  setMotorSpeed(0);
}

void moveForward() {
  setMotorSpeed(currentSpeedPWM);
  digitalWrite(IN1_PIN, HIGH);
  digitalWrite(IN2_PIN, LOW);
  digitalWrite(IN3_PIN, HIGH);
  digitalWrite(IN4_PIN, LOW);
}

void moveBackward() {
  setMotorSpeed(currentSpeedPWM);
  digitalWrite(IN1_PIN, LOW);
  digitalWrite(IN2_PIN, HIGH);
  digitalWrite(IN3_PIN, LOW);
  digitalWrite(IN4_PIN, HIGH);
}

void turnLeft() {
  setMotorSpeed(currentSpeedPWM);
  digitalWrite(IN1_PIN, LOW);
  digitalWrite(IN2_PIN, HIGH);
  digitalWrite(IN3_PIN, HIGH);
  digitalWrite(IN4_PIN, LOW);
}

void turnRight() {
  setMotorSpeed(currentSpeedPWM);
  digitalWrite(IN1_PIN, HIGH);
  digitalWrite(IN2_PIN, LOW);
  digitalWrite(IN3_PIN, LOW);
  digitalWrite(IN4_PIN, HIGH);
}

// ==========================================
// 3. WEBSOCKET COMMAND PARSER
// ==========================================

void handleWebSocketMessage(void *arg, uint8_t *data, size_t len) {
  AwsFrameInfo *info = (AwsFrameInfo*)arg;
  if (info->final && info->index == 0 && info->len == len && info->opcode == WS_TEXT) {
    data[len] = 0;
    String msg = (char*)data;
    
    // Process Driving Actions
    if (msg.indexOf("\"action\":\"drive\"") > 0) {
      if (msg.indexOf("FORWARD") > 0) moveForward();
      else if (msg.indexOf("BACKWARD") > 0) moveBackward();
      else if (msg.indexOf("LEFT") > 0) turnLeft();
      else if (msg.indexOf("RIGHT") > 0) turnRight();
      else if (msg.indexOf("STOP") > 0) stopCar();
    }
    
    // Process Speed Slider Settings (Low/Medium/High)
    if (msg.indexOf("\"action\":\"speed\"") > 0) {
      if (msg.indexOf("\"level\":1") > 0) currentSpeedPWM = 100;     // LOW Speed
      else if (msg.indexOf("\"level\":2") > 0) currentSpeedPWM = 175; // MEDIUM Speed
      else if (msg.indexOf("\"level\":3") > 0) currentSpeedPWM = 255; // HIGH Speed
      
      setMotorSpeed(currentSpeedPWM);
    }
  }
}

void onEvent(AsyncWebSocket *server, AsyncWebSocketClient *client, AwsEventType type, void *arg, uint8_t *data, size_t len) {
  if (type == WS_EVT_DATA) {
    handleWebSocketMessage(arg, data, len);
  }
}

void setup() {
  Serial.begin(115200);

  // Configure Motor Pins
  pinMode(ENA_PIN, OUTPUT);
  pinMode(IN1_PIN, OUTPUT);
  pinMode(IN2_PIN, OUTPUT);
  pinMode(ENB_PIN, OUTPUT);
  pinMode(IN3_PIN, OUTPUT);
  pinMode(IN4_PIN, OUTPUT);

  // Stop motors on startup
  stopCar();

  // Configure IR Pins
  pinMode(IR1_PIN, INPUT);
  pinMode(IR2_PIN, INPUT);
  pinMode(IR3_PIN, INPUT);
  pinMode(IR4_PIN, INPUT);
  pinMode(IR5_PIN, INPUT);

  // Setup Wi-Fi Access Point
  WiFi.softAP(ssid, password);
  Serial.print("AP IP address: ");
  Serial.println(WiFi.softAPIP());

  // Start Server & WebSockets
  ws.onEvent(onEvent);
  server.addHandler(&ws);

  server.on("/", HTTP_GET, [](AsyncWebServerRequest *request){
    request->send(200, "text/html", index_html);
  });

  server.begin();
}

unsigned long lastSensorRead = 0;

void loop() {
  ws.cleanupClients();

  // Telemetry loop for 5 IR Sensors
  if (millis() - lastSensorRead > 100) {
    lastSensorRead = millis();

    int ir1 = digitalRead(IR1_PIN);
    int ir2 = digitalRead(IR2_PIN);
    int ir3 = digitalRead(IR3_PIN);
    int ir4 = digitalRead(IR4_PIN);
    int ir5 = digitalRead(IR5_PIN);

    String jsonStr = "{\"ir\":[" + String(ir1) + "," + String(ir2) + "," + String(ir3) + "," + String(ir4) + "," + String(ir5) + "]}";
    ws.textAll(jsonStr);
  }
}