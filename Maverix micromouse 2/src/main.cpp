// =============================================================================
//  src/main.cpp
//  MaveRix Micromouse 2  —  ESP32-S3
//
//  Orchestrates:
//    • Hardware init (motors, sensors, gyro)
//    • 50 Hz Core Kinematics Engine
//    • BLE Nordic UART Service  (commands: 'S' start, 'H' halt)
//    • Wi-Fi AP + HTTP dashboard  (PID tuning sliders & live graph)
// =============================================================================

#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <BLEDevice.h>
#include <BLEUtils.h>
#include <BLEServer.h>
#include <BLE2902.h>

#include "Motors.h"
#include "Mouse.h"
#include "FloodFill.h"

// =====================================================================
//  State machine
// =====================================================================
enum RobotState : uint8_t {
    STATE_IDLE,
    STATE_RUNNING,
    STATE_HALTED
};
static volatile RobotState robotState = STATE_IDLE;

// =====================================================================
//  BLE  — Nordic UART Service (NUS)
// =====================================================================
#define SERVICE_UUID        "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
#define CHAR_RX_UUID        "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"   // phone → ESP
#define CHAR_TX_UUID        "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"   // ESP → phone

static BLECharacteristic *pTxChar = nullptr;
static bool bleConnected = false;

class BLEServerCB : public BLEServerCallbacks {
    void onConnect(BLEServer *s)    override { bleConnected = true;  Serial.println("[BLE] Connected");    }
    void onDisconnect(BLEServer *s) override { bleConnected = false; Serial.println("[BLE] Disconnected"); s->startAdvertising(); }
};

class BLERxCB : public BLECharacteristicCallbacks {
    void onWrite(BLECharacteristic *pChar) override {
        String val = pChar->getValue();
        if (val.length() == 0) return;
        char cmd = val[0];
        Serial.printf("[BLE] Received command: '%c'\n", cmd);

        if (cmd == 'S' || cmd == 's') {
            robotState = STATE_RUNNING;
            bleSend("ACK: Start");
        } else if (cmd == 'H' || cmd == 'h') {
            robotState = STATE_HALTED;
            motorsStop();
            bleSend("ACK: Halt");
        }
    }

    // Helper to send string back over BLE TX characteristic
    static void bleSend(const char *msg) {
        if (pTxChar && bleConnected) {
            pTxChar->setValue((uint8_t *)msg, strlen(msg));
            pTxChar->notify();
        }
    }
};

static void initBLE() {
    BLEDevice::init("MaveRix_MM2");
    BLEServer *pServer = BLEDevice::createServer();
    pServer->setCallbacks(new BLEServerCB());

    BLEService *pService = pServer->createService(SERVICE_UUID);

    // TX characteristic (ESP → phone): notify
    pTxChar = pService->createCharacteristic(
        CHAR_TX_UUID,
        BLECharacteristic::PROPERTY_NOTIFY
    );
    pTxChar->addDescriptor(new BLE2902());

    // RX characteristic (phone → ESP): write
    BLECharacteristic *pRxChar = pService->createCharacteristic(
        CHAR_RX_UUID,
        BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR
    );
    pRxChar->setCallbacks(new BLERxCB());

    pService->start();
    BLEAdvertising *pAdv = BLEDevice::getAdvertising();
    pAdv->addServiceUUID(SERVICE_UUID);
    pAdv->setScanResponse(true);
    pAdv->start();
    Serial.println("[BLE] Nordic UART Service advertising");
}

/// Send a debug/state string over BLE (safe to call from anywhere)
static void bleSendState(const char *msg) {
    if (pTxChar && bleConnected) {
        pTxChar->setValue((uint8_t *)msg, strlen(msg));
        pTxChar->notify();
    }
}

// =====================================================================
//  Wi-Fi AP  +  HTTP Dashboard
// =====================================================================
static WebServer server(80);

// --- Live telemetry snapshot (updated by control loop) ---
static volatile float telTarget = 0, telVL = 0, telVR = 0, telGyroZ = 0;

// --- Dashboard HTML/JS (served from flash) ---
static const char DASHBOARD_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>MaveRix Micromouse Tuner</title>
<style>
*{box-sizing:border-box;margin:0;padding:0}
body{font-family:'Segoe UI',system-ui,sans-serif;background:#0f0f0f;color:#e0e0e0;padding:20px}
h1{text-align:center;font-size:1.4em;color:#00e5ff;margin-bottom:18px}
.card{background:#1a1a2e;border-radius:12px;padding:16px;margin-bottom:14px;
      box-shadow:0 2px 12px rgba(0,229,255,.08)}
label{display:block;font-size:.85em;color:#aaa;margin-bottom:4px}
input[type=range]{width:100%;accent-color:#00e5ff}
.val{font-weight:700;color:#00e5ff;float:right}
canvas{width:100%;height:200px;background:#111;border-radius:8px;margin-top:8px}
.row{display:flex;gap:12px;flex-wrap:wrap}
.row .card{flex:1;min-width:200px}
button{display:block;width:100%;padding:12px;margin-top:12px;border:none;
       border-radius:8px;font-size:1em;cursor:pointer;font-weight:600;
       background:linear-gradient(135deg,#00e5ff,#0091ea);color:#000;
       transition:opacity .2s}
button:hover{opacity:.85}
</style>
</head>
<body>
<h1>&#x1F5F2; MaveRix Micromouse Tuner</h1>

<div class="row">
 <div class="card">
  <label>Kp <span class="val" id="vKp">0.40</span></label>
  <input type="range" id="sKp" min="0" max="5" step="0.01" value="0.40"
         oninput="document.getElementById('vKp').textContent=this.value">
 </div>
 <div class="card">
  <label>Ki <span class="val" id="vKi">0.09</span></label>
  <input type="range" id="sKi" min="0" max="1" step="0.001" value="0.09"
         oninput="document.getElementById('vKi').textContent=this.value">
 </div>
 <div class="card">
  <label>Kd <span class="val" id="vKd">0.00</span></label>
  <input type="range" id="sKd" min="0" max="2" step="0.01" value="0.00"
         oninput="document.getElementById('vKd').textContent=this.value">
 </div>
 <div class="card">
  <label>Speed (mm/s) <span class="val" id="vSp">200</span></label>
  <input type="range" id="sSp" min="50" max="800" step="5" value="200"
         oninput="document.getElementById('vSp').textContent=this.value">
 </div>
</div>

<button onclick="sendParams()">&#x1F4E4; Apply Parameters</button>

<div class="card" style="margin-top:14px">
 <label>Live Telemetry</label>
 <canvas id="graph"></canvas>
</div>

<script>
function sendParams(){
  var url='/set?kp='+document.getElementById('sKp').value
         +'&ki='+document.getElementById('sKi').value
         +'&kd='+document.getElementById('sKd').value
         +'&sp='+document.getElementById('sSp').value;
  fetch(url).then(r=>r.text()).then(t=>console.log(t));
}

// --- Live graph ---
var canvas=document.getElementById('graph'),ctx=canvas.getContext('2d');
var W,H;
function resize(){W=canvas.width=canvas.offsetWidth;H=canvas.height=canvas.offsetHeight;}
resize(); window.addEventListener('resize',resize);

var bufLen=200;
var dTarget=new Float32Array(bufLen),
    dVL=new Float32Array(bufLen),
    dVR=new Float32Array(bufLen),
    dGz=new Float32Array(bufLen);

function shift(arr,v){for(var i=0;i<arr.length-1;i++)arr[i]=arr[i+1];arr[arr.length-1]=v;}

function drawLine(arr,color,maxV){
  ctx.beginPath(); ctx.strokeStyle=color; ctx.lineWidth=1.5;
  for(var i=0;i<arr.length;i++){
    var x=i/(arr.length-1)*W;
    var y=H-((arr[i]/maxV)*H*0.9+H*0.05);
    if(i===0)ctx.moveTo(x,y);else ctx.lineTo(x,y);
  }
  ctx.stroke();
}

function draw(){
  ctx.clearRect(0,0,W,H);
  var maxV=500;
  drawLine(dTarget,'#00e5ff',maxV);
  drawLine(dVL,'#76ff03',maxV);
  drawLine(dVR,'#ff9100',maxV);
  drawLine(dGz,'#e040fb',maxV);

  // Legend
  ctx.font='11px sans-serif';
  ctx.fillStyle='#00e5ff'; ctx.fillText('Target',8,14);
  ctx.fillStyle='#76ff03'; ctx.fillText('VL',70,14);
  ctx.fillStyle='#ff9100'; ctx.fillText('VR',100,14);
  ctx.fillStyle='#e040fb'; ctx.fillText('GyroZ',130,14);
}

function poll(){
  fetch('/data').then(r=>r.json()).then(j=>{
    shift(dTarget,j.target);
    shift(dVL,j.vl);
    shift(dVR,j.vr);
    shift(dGz,Math.abs(j.gz)*10);   // scale gyro for visibility
    draw();
  }).catch(()=>{});
}
setInterval(poll,200);
</script>
</body>
</html>
)rawliteral";

// --- HTTP handlers --------------------------------------------------------

static void handleRoot() {
    server.send(200, "text/html", DASHBOARD_HTML);
}

static void handleData() {
    char buf[128];
    snprintf(buf, sizeof(buf),
             "{\"target\":%.1f,\"vl\":%.1f,\"vr\":%.1f,\"gz\":%.2f}",
             telTarget, telVL, telVR, telGyroZ);
    server.send(200, "application/json", buf);
}

static void handleSet() {
    if (server.hasArg("kp")) Kp_motor    = server.arg("kp").toFloat();
    if (server.hasArg("ki")) Ki_motor    = server.arg("ki").toFloat();
    if (server.hasArg("kd")) Kd_motor    = server.arg("kd").toFloat();
    if (server.hasArg("sp")) targetSpeed = server.arg("sp").toFloat();

    char ack[96];
    snprintf(ack, sizeof(ack),
             "OK Kp=%.3f Ki=%.4f Kd=%.3f Speed=%.0f",
             Kp_motor, Ki_motor, Kd_motor, targetSpeed);
    server.send(200, "text/plain", ack);
    Serial.printf("[WiFi] %s\n", ack);
}

static void initWiFiAP() {
    WiFi.mode(WIFI_AP_STA);     // AP + STA so BLE co-exists
    WiFi.softAP("Micromouse_Tune", "12345678");
    Serial.printf("[WiFi] AP started — connect to 192.168.4.1\n");

    server.on("/",      handleRoot);
    server.on("/data",  handleData);
    server.on("/set",   handleSet);
    server.begin();
    Serial.println("[WiFi] HTTP server on port 80");
}

// =====================================================================
//  50 Hz Core Kinematics Engine  (telemetry update only while IDLE)
//  When STATE_RUNNING, the floodFill moves block but still yield().
// =====================================================================
static unsigned long prevLoopUs = 0;
static const unsigned long LOOP_PERIOD_US = 20000;   // 50 Hz

static void kinematicsUpdate() {
    unsigned long nowUs = micros();
    if (nowUs - prevLoopUs < LOOP_PERIOD_US) return;

    float dt = (nowUs - prevLoopUs) / 1e6f;
    prevLoopUs = nowUs;

    // Always update telemetry snapshot (read even if motors idle)
    telVL     = getLeftVelocity(dt);
    telVR     = getRightVelocity(dt);
    telGyroZ  = readGyroZ();
    telTarget = targetSpeed;
}

// =====================================================================
//  setup()
// =====================================================================
void setup() {
    Serial.begin(115200);
    delay(500);
    Serial.println("\n=========================================");
    Serial.println("   MaveRix Micromouse 2  —  ESP32-S3");
    Serial.println("=========================================");

    // 1. Motor & encoder hardware
    motorsInit();
    Serial.println("[OK] Motors & encoders");

    // 2. Sensors & gyroscope
    mouseInit();
    Serial.println("[OK] IR sensors & MPU6050 (clone)");

    // 3. Flood-fill algorithm
    floodFillInit();
    Serial.println("[OK] FloodFill initialised");

    // 4. BLE Nordic UART
    initBLE();

    // 5. Wi-Fi AP + HTTP dashboard
    initWiFiAP();

    prevLoopUs = micros();

    Serial.println("\n[READY] Send 'S' via BLE to start maze solving.");
    Serial.println("[READY] Open 192.168.4.1 for PID tuning dashboard.");
}

// =====================================================================
//  loop()  — non-blocking architecture
// =====================================================================
void loop() {
    // --- Service Wi-Fi clients (non-blocking) ---
    server.handleClient();

    // --- 50 Hz telemetry/kinematics tick ---
    kinematicsUpdate();

    // --- State machine ---
    switch (robotState) {
        case STATE_IDLE:
            // Waiting for BLE 'S' command
            break;

        case STATE_RUNNING: {
            Serial.println("[Main] >>> Maze solve starting ...");
            bleSendState("Solving...");

            floodFillSolve();          // blocking but calls yield() internally

            Serial.println("[Main] <<< Maze solve complete.");
            bleSendState("Done!");
            robotState = STATE_IDLE;
            break;
        }

        case STATE_HALTED:
            motorsStop();
            // Stay halted until next 'S' command
            break;
    }

    // --- BLE state heartbeat (throttled) ---
    static unsigned long lastBleHb = 0;
    if (bleConnected && millis() - lastBleHb > 500) {
        lastBleHb = millis();
        char hb[64];
        snprintf(hb, sizeof(hb), "S:%d V:%.0f/%.0f G:%.1f",
                 robotState, telVL, telVR, telGyroZ);
        bleSendState(hb);
    }
}
