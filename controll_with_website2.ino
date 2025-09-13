#include <Servo.h>
#include <ESP8266WiFi.h>
#include <ESP8266WebServer.h>

// Pin Motor (NodeMCU compatible)
const int IN1 = D1;  // GPIO5 - Kiri
const int IN2 = D2;  // GPIO4 - Kiri
const int ENA = D3;  // GPIO0 - PWM Kiri (CAUTION: boot mode pin)
const int IN3 = D4;  // GPIO2 - Kanan (CAUTION: boot mode pin)
const int IN4 = D5;  // GPIO14 - Kanan
const int ENB = D6;  // GPIO12 - PWM Kanan

// Ultrasonic
const int TRIG_PIN = D7;  // GPIO13
const int ECHO_PIN = D8;  // GPIO15 (CAUTION: must be LOW during boot)

// Servo
const int SERVO_PIN = D0;  // GPIO16
Servo steeringServo;

// WiFi Credentials
// const char* ssid = "Ronny";
// const char* password = "99999999";

// Web Server
ESP8266WebServer server(80);

// Variabel Global
volatile int carMode = 1; // 0 = Manual, 1 = Auto, 2 = Stop
volatile int manualSpeed = 800; // Kecepatan default
volatile int avoidDistance = 25; // Jarak minimal halangan (cm)

// State machine untuk obstacle avoidance
enum AvoidanceState { SCANNING, AVOIDING, TURNING };
AvoidanceState avoidanceState = SCANNING;
unsigned long lastObstacleTime = 0;
int avoidanceDirection = 0; // 0: left, 1: right

void handleRoot();
void handleControl();
void handleMode();
void handleSettings();
void handleStatus();

void setup() {
  // Inisialisasi Motor - AMAN untuk boot mode
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  pinMode(ENA, OUTPUT);
  pinMode(ENB, OUTPUT);
  
  // Pastikan motor mati saat startup
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
  analogWrite(ENA, 0);
  analogWrite(ENB, 0);

  // Inisialisasi Sensor
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  digitalWrite(TRIG_PIN, LOW);

  // Servo - GPIO16 aman untuk boot
  steeringServo.attach(SERVO_PIN);
  steeringServo.write(90);  // Posisi tengah

  Serial.begin(9600);
  delay(100);
  
  // Koneksi WiFi
  WiFi.begin(ssid, password);
  Serial.print("Connecting to WiFi");
  int wifiTimeout = 0;
  while (WiFi.status() != WL_CONNECTED && wifiTimeout < 20) {
    delay(500);
    Serial.print(".");
    wifiTimeout++;
  }
  
  if (WiFi.status() == WL_CONNECTED) {
    Serial.println("\nConnected! IP address: ");
    Serial.println(WiFi.localIP());
  } else {
    Serial.println("\nFailed to connect to WiFi!");
  }

  // Setup Web Server (DIPERBAIKI)
  server.on("/", handleRoot);
  server.on("/control", handleControl);  // Hapus HTTP_GET
  server.on("/mode", handleMode);        // Hapus HTTP_GET
  server.on("/settings", handleSettings); // Hapus HTTP_GET
  server.on("/status", handleStatus);     // Hapus HTTP_GET
  
  server.begin();
  Serial.println("HTTP server started");
}

void loop() {
  server.handleClient();
  
  // Jalankan mode berdasarkan pilihan
  if (carMode == 1) { // Auto
    autonomousMode();
  } else if (carMode == 2) { // Stop
    stopMotors();
  }
  // Mode manual tidak perlu aksi di loop
}

// ========== Fungsi Kontrol Motor ==========
void setMotorSpeed(int leftSpeed, int rightSpeed) {
  // Batasi kecepatan untuk mencegah overflow PWM
  leftSpeed = constrain(leftSpeed, -1023, 1023);
  rightSpeed = constrain(rightSpeed, -1023, 1023);
  
  // Kontrol motor kiri
  if (leftSpeed > 0) {
    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);
    analogWrite(ENA, abs(leftSpeed));
  } else if (leftSpeed < 0) {
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, HIGH);
    analogWrite(ENA, abs(leftSpeed));
  } else {
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, LOW);
    analogWrite(ENA, 0);
  }

  // Kontrol motor kanan
  if (rightSpeed > 0) {
    digitalWrite(IN3, HIGH);
    digitalWrite(IN4, LOW);
    analogWrite(ENB, abs(rightSpeed));
  } else if (rightSpeed < 0) {
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, HIGH);
    analogWrite(ENB, abs(rightSpeed));
  } else {
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, LOW);
    analogWrite(ENB, 0);
  }
}

void moveForward(int speed) {
  setMotorSpeed(speed, speed);
}

void moveBackward(int speed) {
  setMotorSpeed(-speed, -speed);
}

void turnLeft(int speed) {
  setMotorSpeed(-speed, speed);
}

void turnRight(int speed) {
  setMotorSpeed(speed, -speed);
}

void stopMotors() {
  setMotorSpeed(0, 0);
}

// ========== Fungsi Sensor Ultrasonik ==========
int getDistance() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  long duration = pulseIn(ECHO_PIN, HIGH, 30000); // Timeout 30ms (≈5m)
  
  if (duration <= 0) return 999; // Return large distance on timeout
  return duration * 0.034 / 2;
}

// ========== Mode Otonom ==========
void autonomousMode() {
  int currentDistance = getDistance();
  
  // State machine untuk obstacle avoidance
  switch (avoidanceState) {
    case SCANNING:
      if (currentDistance < avoidDistance) {
        stopMotors();
        avoidanceState = AVOIDING;
        lastObstacleTime = millis();
      } else {
        moveForward(manualSpeed);
      }
      break;
      
    case AVOIDING:
      if (millis() - lastObstacleTime > 300) {
        // Cari arah aman
        steeringServo.write(0);  // Lihat kiri
        delay(300);
        int leftDist = getDistance();
        
        steeringServo.write(180);  // Lihat kanan
        delay(300);
        int rightDist = getDistance();
        
        steeringServo.write(90);  // Kembali ke tengah
        delay(300);
        
        if (leftDist > rightDist && leftDist > avoidDistance + 10) {
          avoidanceDirection = 0; // Belok kiri
        } else if (rightDist > avoidDistance + 10) {
          avoidanceDirection = 1; // Belok kanan
        } else {
          avoidanceDirection = 2; // Mundur
        }
        
        avoidanceState = TURNING;
        lastObstacleTime = millis();
      }
      break;
      
    case TURNING:
      if (millis() - lastObstacleTime > 500) {
        if (avoidanceDirection == 0) { // Belok kiri
          turnLeft(manualSpeed);
        } else if (avoidanceDirection == 1) { // Belok kanan
          turnRight(manualSpeed);
        } else { // Mundur
          moveBackward(manualSpeed);
        }
        
        // Kembali ke scanning setelah manuver
        if (millis() - lastObstacleTime > 1000) {
          avoidanceState = SCANNING;
        }
      }
      break;
  }
}

// ========== Web Server Handlers ==========
void handleRoot() {
  String html = R"rawliteral(
  <!DOCTYPE html>
  <html>
  <head>
    <title>Smart Car Control</title>
    <meta name="viewport" content="width=device-width, initial-scale=1">
    <style>
      body { font-family: Arial, sans-serif; text-align: center; margin: 0; padding: 20px; background-color: #f5f5f5; }
      .container { max-width: 400px; margin: 0 auto; background: white; padding: 20px; border-radius: 15px; box-shadow: 0 4px 8px rgba(0,0,0,0.1); }
      .btn { 
        width: 80px; height: 80px; font-size: 20px; margin: 10px; 
        border-radius: 50%; border: none; background: #e0e0e0; 
        box-shadow: 0 4px 6px rgba(0,0,0,0.1); cursor: pointer;
        transition: all 0.2s;
      }
      .btn:active { transform: scale(0.95); background: #d0d0d0; }
      .active { background: #4CAF50; color: white; }
      .control-row { display: flex; justify-content: center; margin: 10px 0; }
      .status { margin: 20px 0; padding: 15px; background: #f0f8ff; border-radius: 10px; font-size: 16px; }
      .slider-container { margin: 15px 0; text-align: left; }
      input[type="range"] { width: 100%; margin: 10px 0; }
      h1 { color: #2c3e50; }
      .mode-btn { padding: 10px 15px; margin: 5px; border: none; border-radius: 5px; cursor: pointer; }
    </style>
    <script>
      function sendCommand(cmd) {
        fetch('/control?cmd=' + cmd)
          .then(response => response.text())
          .then(data => console.log(data));
      }
      
      function setMode(mode) {
        fetch('/mode?m=' + mode)
          .then(response => response.text())
          .then(data => {
            console.log(data);
            updateModeButtons(mode);
          });
      }
      
      function updateModeButtons(activeMode) {
        document.querySelectorAll('.mode-btn').forEach(btn => {
          btn.classList.remove('active');
        });
        document.getElementById('mode-' + activeMode).classList.add('active');
      }
      
      function updateSettings() {
        const speed = document.getElementById('speed').value;
        const distance = document.getElementById('distance').value;
        fetch('/settings?speed=' + speed + '&distance=' + distance)
          .then(response => response.text())
          .then(data => console.log(data));
      }
      
      function updateStatus() {
        fetch('/status')
          .then(response => response.json())
          .then(data => {
            document.getElementById('mode-display').innerText = 
              data.mode == 0 ? 'Manual' : data.mode == 1 ? 'Auto' : 'Stop';
            document.getElementById('distance-display').innerText = data.distance + ' cm';
            document.getElementById('ip-display').innerText = data.ip;
          });
      }
      
      // Update status setiap 2 detik
      setInterval(updateStatus, 2000);
      window.onload = function() {
        updateStatus();
        updateModeButtons()rawliteral" + String(carMode) + R"rawliteral();
      }
    </script>
  </head>
  <body>
    <div class="container">
      <h1>Smart Car Control</h1>
      
      <div class="status">
        <p><strong>Mode:</strong> <span id="mode-display">Auto</span></p>
        <p><strong>Jarak:</strong> <span id="distance-display">0 cm</span></p>
        <p><strong>IP:</strong> <span id="ip-display">)rawliteral" + WiFi.localIP().toString() + R"rawliteral(</span></p>
      </div>
      
      <div>
        <button id="mode-0" class="mode-btn" onclick="setMode(0)">Manual</button>
        <button id="mode-1" class="mode-btn active" onclick="setMode(1)">Auto</button>
        <button id="mode-2" class="mode-btn" onclick="setMode(2)">Stop</button>
      </div>
      
      <div class="slider-container">
        <label for="speed">Kecepatan: <span id="speed-value">)rawliteral" + String(manualSpeed) + R"rawliteral(</span></label>
        <input type="range" id="speed" min="400" max="1023" value=")rawliteral" + String(manualSpeed) + R"rawliteral(" 
               oninput="document.getElementById('speed-value').innerText = this.value; updateSettings()">
      </div>
      
      <div class="slider-container">
        <label for="distance">Jarak Hindar: <span id="distance-value">)rawliteral" + String(avoidDistance) + R"rawliteral(</span> cm</label> <!-- PERBAIKAN DI SINI -->
        <input type="range" id="distance" min="10" max="50" value=")rawliteral" + String(avoidDistance) + R"rawliteral(" <!-- PERBAIKAN DI SINI -->
               oninput="document.getElementById('distance-value').innerText = this.value; updateSettings()">
      </div>
      
      <div class="control-row">
        <button class="btn" onmousedown="sendCommand('forward')" ontouchstart="sendCommand('forward')" 
                onmouseup="sendCommand('stop')" ontouchend="sendCommand('stop')">⬆</button>
      </div>
      <div class="control-row">
        <button class="btn" onmousedown="sendCommand('left')" ontouchstart="sendCommand('left')"
                onmouseup="sendCommand('stop')" ontouchend="sendCommand('stop')">⬅</button>
        <button class="btn" onclick="sendCommand('stop')">⏹</button>
        <button class="btn" onmousedown="sendCommand('right')" ontouchstart="sendCommand('right')"
                onmouseup="sendCommand('stop')" ontouchend="sendCommand('stop')">➡</button>
      </div>
      <div class="control-row">
        <button class="btn" onmousedown="sendCommand('backward')" ontouchstart="sendCommand('backward')"
                onmouseup="sendCommand('stop')" ontouchend="sendCommand('stop')">⬇</button>
      </div>
    </div>
  </body>
  </html>
  )rawliteral";
  
  server.send(200, "text/html", html);
}

void handleControl() {
  if (server.hasArg("cmd")) {
    String command = server.arg("cmd");
    
    if (carMode == 0) { // Hanya respon jika mode manual
      if (command == "forward") moveForward(manualSpeed);
      else if (command == "backward") moveBackward(manualSpeed);
      else if (command == "left") turnLeft(manualSpeed);
      else if (command == "right") turnRight(manualSpeed);
      else if (command == "stop") stopMotors();
    }
    
    server.send(200, "text/plain", "OK: " + command);
  } else {
    server.send(400, "text/plain", "Missing command");
  }
}

void handleMode() {
  if (server.hasArg("m")) {
    carMode = server.arg("m").toInt();
    stopMotors(); // Berhenti saat ganti mode
    avoidanceState = SCANNING; // Reset state machine
    
    server.send(200, "text/plain", "Mode set to: " + String(carMode));
  } else {
    server.send(400, "text/plain", "Missing mode parameter");
  }
}

void handleSettings() {
  if (server.hasArg("speed")) {
    manualSpeed = server.arg("speed").toInt();
  }
  if (server.hasArg("distance")) {
    avoidDistance = server.arg("distance").toInt();
  }
  server.send(200, "text/plain", "Settings updated");
}

void handleStatus() {
  String json = "{";
  json += "\"mode\":\"" + String(carMode) + "\",";
  json += "\"distance\":\"" + String(getDistance()) + "\",";
  json += "\"ip\":\"" + WiFi.localIP().toString() + "\"";
  json += "}";
  
  server.send(200, "application/json", json);
}