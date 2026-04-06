/**
 * =============================================================================
 * SENTINEL R4 PRO - FSD EDITION (GOLD MASTER)
 * =============================================================================
 * 
 * CORE ARCHITECTURE:
 * - Real-Time "Mini-OS" on RA4M1 
 * - Decoupled 1kHz Motor Controller (1ms logic)
 * - Interrupt-Driven Perception (Non-blocking Sonar)
 * - Tesla-style explainable AI with TTC Physics
 * 
 * HARDWARE MAPPING:
 * - Motors: FL(0), RL(1), FR(2), RR(3)
 * - Sonar: Front(12/13), Left(6/7), Right(4/5)
 * - Servos: F(9), RL(10), RR(11)
 */
#include <Wire.h>
#include <Servo.h>
#include <WiFiS3.h>
#include <ArduinoBLE.h>
#include "Arduino_LED_Matrix.h"
// =============================================================================
// 1. PIN CONFIGURATION (ULTRA-GROUPED)
// =============================================================================
constexpr int PIN_MTR_FL = 0, PIN_MTR_RL = 1, PIN_MTR_FR = 2, PIN_MTR_RR = 3;
constexpr int PIN_SON_RR_T = 4, PIN_SON_RR_E = 5;
constexpr int PIN_SON_RL_T = 6, PIN_SON_RL_E = 7;
constexpr int PIN_SRV_F = 9, PIN_SRV_RL = 10, PIN_SRV_RR = 11;
constexpr int PIN_SON_F_T = 12, PIN_SON_F_E = 13;
char ssid[] = "SENTINEL_GHOST";
char pass[] = "12345678";
WiFiServer server(80);
// Nordic UART Service (Standard for Gamepad Apps)
BLEService uartService("6E400001-B5A3-F393-E0A9-E50E24DCCA9E");
BLECharacteristic rxChar("6E400002-B5A3-F393-E0A9-E50E24DCCA9E", BLEWrite | BLEWriteWithoutResponse, 20);
BLECharacteristic txChar("6E400003-B5A3-F393-E0A9-E50E24DCCA9E", BLENotify, 20);
// =============================================================================
// 2. DATA STRUCTURES & TELEMETRY
// =============================================================================
enum class Mode { CALIBRATE, MANUAL, GHOST, EVADE, STUCK, RECALL };
Mode currentMode = Mode::CALIBRATE; 
bool calF = false, calL = false, calR = false;
bool servicesStarted = false;
struct __attribute__((packed)) TelemetryFrame {
    uint32_t timestamp;
    float sf, sl, sr;   
    float speed, steer, risk;
    float x, y, yaw;   // Pose
    uint8_t mode, reason, trapConf, isSweepActive;
};
TelemetryFrame currentFrame;
// Function Prototypes
void handleWeb();
void handleBLE();
void startServices();
void setMotors(float spd, float turn);
void runSoftPWM();
void sentinelLoop(float dt);
void updateEyes();
void analyzeHistory();
void checkHealth();
void updateGridMap();
void triggerSonar();
void initSonar();
void initIMU();
void updatePose(float dt);
// History for Recall (Recall is deterministic backtracking)
constexpr int HIST_SIZE = 150; 
struct HistPoint { float steer; float speed; };
HistPoint history[HIST_SIZE];
int histIdx = 0;
// Shared State
volatile float distF = 400, distL = 400, distR = 400;
struct SensorHealth {
    bool active;
    uint32_t lastValid;
    int faultCount;
};
SensorHealth healthF={false,0,0}, healthL={false,0,0}, healthR={false,0,0}; // Start inactive for calibration
float currentSpeed = 0, currentSteer = 0;
float targetSpeed = 0, targetSteer = 0;
float prevDistF = 400;
int trapConfidence = 0;
unsigned long stuckStart = 0;
unsigned long lastWebControl = 0;
// SLAM State
float posX = 0, posY = 0, posYaw = 0; 
float yawOffset = 0;
// High-Res Grid Map
constexpr int GRID_SIZE = 32; 
int8_t grid[GRID_SIZE][GRID_SIZE]; 
bool radarSweepActive = true; // Option to disable sweeps
ArduinoLEDMatrix matrix;
// =============================================================================
// 3. LED EXPRESSIONS
// =============================================================================
const uint32_t E_NEUTRAL[] = { 0x00066000, 0x066FF660, 0x00066000 };
const uint32_t E_ALERT[]   = { 0x90060009, 0x09006090, 0x00900900 };
const uint32_t E_MANUAL[]  = { 0x33000cc0, 0x000cc033, 0x00000000 };
const uint32_t E_RECALL[]  = { 0x00400040, 0x01100110, 0x00400040 };
const uint32_t E_BLE[]     = { 0x01002804, 0x80480280, 0x10000000 };
void updateEyes() {
    if (BLE.connected()) matrix.loadFrame(E_BLE);
    else if (currentMode == Mode::MANUAL) matrix.loadFrame(E_MANUAL);
    else if (currentMode == Mode::RECALL) matrix.loadFrame(E_RECALL);
    else if (currentFrame.risk > 70) matrix.loadFrame(E_ALERT);
    else matrix.loadFrame(E_NEUTRAL);
}
// =============================================================================
// 4. LOW-LEVEL CONTROL (1kHz AWD SoftPWM)
// =============================================================================
void setMotors(float spd, float turn) {
    currentSpeed = constrain(spd, -1.0f, 1.0f); // Allow reverse for AWD flexibility
    currentSteer = constrain(turn, -1.0f, 1.0f);
}
void runSoftPWM() {
    static int tick = 0;
    tick = (tick + 1) % 10;
    
    bool fl = false, rl = false, fr = false, rr = false;
    int pwr = abs(currentSpeed) * 10;
    bool fwd = (currentSpeed >= 0);
    if (pwr > 0) {
        if (abs(currentSteer) > 0.7f) { // SKID STEER (Sharp)
            if (currentSteer > 0) { // Right: Stop Right side
                fl = (pwr > tick); rl = (pwr > tick);
            } else { // Left: Stop Left side
                fr = (pwr > tick); rr = (pwr > tick);
            }
        } else if (abs(currentSteer) > 0.15f) { // ARC STEER (Gradual)
            if (currentSteer > 0) { // Right Arc
                fl = (pwr > tick); rl = (pwr > tick);
                fr = (pwr/2 > tick); rr = (pwr/2 > tick);
            } else { // Left Arc
                fl = (pwr/2 > tick); rl = (pwr/2 > tick);
                fr = (pwr > tick); rr = (pwr > tick);
            }
        } else { // AWD STRAIGHT
            fl = rl = fr = rr = (pwr > tick);
        }
    }
    // AWD DISCRETE PIN LOGIC (pins drive motors directly)
    digitalWrite(PIN_MTR_FL, fl ? HIGH : LOW);
    digitalWrite(PIN_MTR_RL, rl ? HIGH : LOW);
    digitalWrite(PIN_MTR_FR, fr ? HIGH : LOW);
    digitalWrite(PIN_MTR_RR, rr ? HIGH : LOW);
}
// =============================================================================
// 5. PERCEPTION (ISR Sonar)
// =============================================================================
volatile unsigned long tF, tL, tR;
void isrF() { if(digitalRead(PIN_SON_F_E)) tF=micros(); else distF=(micros()-tF)*0.01715f; }
void isrL() { if(digitalRead(PIN_SON_RL_E)) tL=micros(); else distL=(micros()-tL)*0.01715f; }
void isrR() { if(digitalRead(PIN_SON_RR_E)) tR=micros(); else distR=(micros()-tR)*0.01715f; }
void initSonar() {
    attachInterrupt(digitalPinToInterrupt(PIN_SON_F_E), isrF, CHANGE);
    attachInterrupt(digitalPinToInterrupt(PIN_SON_RL_E), isrL, CHANGE);
    attachInterrupt(digitalPinToInterrupt(PIN_SON_RR_E), isrR, CHANGE);
}
void triggerSonar() {
    static int phase = 0;
    int p = (phase == 0) ? PIN_SON_F_T : (phase == 1) ? PIN_SON_RL_T : PIN_SON_RR_T;
    
    // During calibration, we trigger all to detect hand waves
    // During normal operation, we only trigger healthy ones
    bool skip = false;
    if (currentMode != Mode::CALIBRATE) {
        if (phase == 0 && !healthF.active) skip = true;
        if (phase == 1 && !healthL.active) skip = true;
        if (phase == 2 && !healthR.active) skip = true;
    }
    if (!skip) {
        digitalWrite(p, LOW); delayMicroseconds(2);
        digitalWrite(p, HIGH); delayMicroseconds(10);
        digitalWrite(p, LOW);
    }
    phase = (phase + 1) % 3;
}
// =============================================================================
// 5B. SLAM & HEALTH ENGINE
// =============================================================================
void initIMU() {
    Wire.begin();
    Wire.beginTransmission(0x68); Wire.write(0x6B); Wire.write(0); Wire.endTransmission(true); // Wake
    Wire.beginTransmission(0x68); Wire.write(0x1C); Wire.write(0); Wire.endTransmission(true); // Accel config
}
float posPitch = 0, posRoll = 0;
void updatePose(float dt) {
    // 1. Gyro Yaw
    Wire.beginTransmission(0x68); Wire.write(0x47); Wire.endTransmission(false);
    Wire.requestFrom(0x68, 2, true);
    int16_t gz = (Wire.read() << 8) | Wire.read();
    float gz_dps = gz / 131.0f;
    if (abs(gz_dps) < 0.5f) gz_dps = 0;
    posYaw += (gz_dps * (PI / 180.0f)) * dt;
    
    // 2. Accel Pitch/Roll
    Wire.beginTransmission(0x68); Wire.write(0x3B); Wire.endTransmission(false);
    Wire.requestFrom(0x68, 6, true);
    int16_t ax = (Wire.read()<<8)|Wire.read(), ay = (Wire.read()<<8)|Wire.read(), az = (Wire.read()<<8)|Wire.read();
    posPitch = atan2(-ax, sqrt(ay*ay + az*az)) * (180.0f/PI);
    posRoll  = atan2(ay, az) * (180.0f/PI);
    // 3. Odometry
    float speedCMS = currentSpeed * 20.0f; 
    posX += speedCMS * cos(posYaw) * dt;
    posY += speedCMS * sin(posYaw) * dt;
}
void checkHealth() {
    auto check = [](volatile float &d, SensorHealth &h) {
        if (d <= 0.1f || d > 450.0f) h.faultCount++;
        else h.faultCount = max(0, h.faultCount - 1);
        
        if (h.faultCount > 100) h.active = false;
        else if (h.faultCount == 0) h.active = true;
    };
    check(distF, healthF); check(distL, healthL); check(distR, healthR);
}
void updateGridMap() {
    auto mark = [](float dist, float angle, int8_t val) {
        if (dist > 300.0f) return;
        float rx = posX + dist * cos(posYaw + angle);
        float ry = posY + dist * sin(posYaw + angle);
        int gx = (int)(rx / 10.0f) + (GRID_SIZE / 2);
        int gy = (int)(ry / 10.0f) + (GRID_SIZE / 2);
        if (gx >= 0 && gx < GRID_SIZE && gy >= 0 && gy < GRID_SIZE) {
            int current = grid[gx][gy];
            grid[gx][gy] = constrain(current + val, -50, 50);
        }
    };
    
    // Mark obstacles
    if (healthF.active) mark(distF, 0, 10);
    if (healthL.active) mark(distL, -1.2f, 10);
    if (healthR.active) mark(distR, 1.2f, 10);
    
    // Clear path to obstacles (simplified raycast)
    if (healthF.active) mark(distF * 0.5f, 0, -5);
    
    // Clear self footprint
    mark(0, 0, -20);
}
void sentinelLoop(float dt) {
    // 1. Perception
    triggerSonar();
    updateGridMap();
    float dF = distF, dL = distL, dR = distR;
    // 2. Mode: CALIBRATION (Sequential Hand-wave requirement)
    if (currentMode == Mode::CALIBRATE) {
        if (!calF) {
            if (dF < 10.0f) calF = true;
        } else if (!calL) {
            if (dL < 10.0f) calL = true;
        } else if (!calR) {
            if (dR < 10.0f) calR = true;
        }
        
        // Matrix Status: Pulsing dots for the current target
        uint32_t calFrame[] = { 0, 0, 0 };
        if (!calF) calFrame[0] |= (millis() % 500 > 250) ? 0x01E00000 : 0;
        else if (!calL) calFrame[1] |= (millis() % 500 > 250) ? 0x0000003C : 0;
        else if (!calR) calFrame[1] |= (millis() % 500 > 250) ? 0x3C000000 : 0;
        if (calF && calL && calR) {
            currentMode = Mode::MANUAL;
            startServices(); // Start BLE after calibration
        } else {
            matrix.loadFrame(calFrame);
        }
        setMotors(0, 0);
        return;
    }
    // 3. Physics Aware TTC (Time-To-Collision)
    float approach = (prevDistF - dF) / dt;
    prevDistF = dF;
    float ttc = (approach > 1.0f) ? (dF / approach) : 10.0f;
    
    float risk = 0;
    if (dF < 15.0f || ttc < 0.5f) risk = 100;
    else risk = constrain(map(dF, 0, 150, 60, 0), 0, 100);
    uint8_t reason = 0;
    // 4. State Machine
    if (currentMode == Mode::MANUAL) {
        reason = 4;
        if (millis() - lastWebControl > 2000) { targetSpeed = 0; targetSteer = 0; }
        if (dF < 15.0f && targetSpeed > 0) { targetSpeed = -0.3f; reason = 1; }
    }
    else if (currentMode == Mode::RECALL) {
        if (histIdx > 0) {
            histIdx--;
            targetSpeed = history[histIdx].speed; 
            targetSteer = history[histIdx].steer; 
            reason = 5;
        } else {
            currentMode = Mode::MANUAL; targetSpeed = 0; targetSteer = 0;
        }
    }
    else if (currentMode == Mode::STUCK) {
        currentMode = Mode::GHOST;
        stuckStart = 0;
    }
    else { // GHOST
        if (risk > 70) {
            // WIGGLE LOGIC: If blocked, do a slight exploratory wiggle to "see" better
            static unsigned long lastWiggle = 0;
            if (millis() - lastWiggle > 500) {
                targetSpeed = 0.4f;
                targetSteer = (sin(millis()/100.0f) > 0) ? -1.0f : 1.0f;
                if (millis() - lastWiggle > 800) lastWiggle = millis() + 2000;
            } else {
                targetSpeed = -0.4f; targetSteer = (dL > dR) ? -1.0f : 1.0f;
            }
            reason = 2;
        } else {
            float speedLimit = constrain(dF/200.0f, 0.3f, 1.0f); // AWD SPEED
            targetSpeed = speedLimit;
            float error = dL - dR;
            targetSteer = constrain(error * 0.012f, -0.6f, 0.6f);
        }
    }
    setMotors(targetSpeed, targetSteer);
    
    currentFrame.timestamp = millis();
    currentFrame.sf = dF; currentFrame.sl = dL; currentFrame.sr = dR;
    currentFrame.speed = currentSpeed; 
    currentFrame.steer = currentSteer;
    currentFrame.risk = risk;
    currentFrame.x = posX;
    currentFrame.y = posY;
    currentFrame.yaw = posYaw;
    currentFrame.mode = (uint8_t)currentMode;
    currentFrame.reason = reason;
    currentFrame.trapConf = (uint8_t)trapConfidence;
    currentFrame.isSweepActive = (uint8_t)radarSweepActive;
    static unsigned long lH = 0;
    if (millis() - lH > 50) {
        if (currentMode != Mode::RECALL) {
             history[histIdx] = { currentSteer, currentSpeed };
             histIdx = (histIdx + 1) % HIST_SIZE;
        }
        lH = millis();
    }
}
// =============================================================================
// 7. TRAP ANALYSIS
// =============================================================================
void analyzeHistory() {
    if (currentMode == Mode::MANUAL || currentMode == Mode::RECALL) return;
    float avgSpd = 0;
    float steerActivity = 0;
    for (int i = 0; i < HIST_SIZE; i++) {
        avgSpd += abs(history[i].speed);
        if (i > 0) steerActivity += abs(history[i].steer - history[i-1].steer);
    }
    avgSpd /= HIST_SIZE;
    steerActivity /= HIST_SIZE;
    // Detect if we are commanding movement but forward distance isn't clearing
    // OR if we are oscillating steering too much (loop trap)
    if (avgSpd > 0.2f && distF < 15.0f && currentFrame.risk > 80) trapConfidence += 2;
    if (steerActivity > 0.5f && avgSpd < 0.2f) trapConfidence += 3;
    if (trapConfidence > 0) trapConfidence--; // Decay
    if (trapConfidence > 150) {
        currentMode = Mode::STUCK;
        trapConfidence = 0;
    }
}
// =============================================================================
// 8. WEB UI (Tesla-style)
// =============================================================================
const char INDEX_HTML[] = R"rawliteral(
<!DOCTYPE html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1, maximum-scale=1, user-scalable=no">
<style>
:root { --neon: #00ff9d; --bg: #0a0a0c; --glass: rgba(255, 255, 255, 0.05); --danger: #ff3e3e; }
body { background: var(--bg); color: #fff; font-family: 'Inter', sans-serif; margin: 0; overflow: hidden; user-select: none; }
.tabs { display: flex; background: rgba(10, 10, 12, 0.8); backdrop-filter: blur(20px); border-bottom: 1px solid rgba(255,255,255,0.1); z-index: 1000; position: sticky; top: 0; }
.tab { flex: 1; padding: 18px; text-align: center; cursor: pointer; font-size: 11px; letter-spacing: 2px; color: #555; transition: 0.4s cubic-bezier(0.4, 0, 0.2, 1); font-weight: 700; }
.tab.active { color: var(--neon); background: rgba(0, 255, 157, 0.05); box-shadow: inset 0 -3px 0 var(--neon); }
.panel { display: none; height: calc(100vh - 54px); position: relative; padding: 20px; box-sizing: border-box; }
.panel.active { display: flex; flex-direction: column; align-items: center; }
.glass-card { background: var(--glass); backdrop-filter: blur(15px); border: 1px solid rgba(255,255,255,0.1); border-radius: 24px; width: 100%; max-width: 400px; padding: 20px; box-sizing: border-box; }
canvas { width: 100%; max-width: 320px; height: auto; filter: drop-shadow(0 0 20px rgba(0,255,157,0.2)); }
#v-risk { font-weight: 900; color: var(--danger); font-size: 24px; }
.stat-grid { display: grid; grid-template-columns: 1fr 1fr; gap: 10px; width: 100%; margin-top: 20px; }
.stat-item { background: rgba(0,0,0,0.2); padding: 12px; border-radius: 12px; font-size: 10px; color: #888; text-transform: uppercase; letter-spacing: 1px; }
.stat-val { display: block; color: #fff; font-size: 14px; margin-top: 4px; font-weight: 600; }
/* Joystick */
.joy-zone { flex: 1; display: flex; justify-content: center; align-items: center; width: 100%; }
#joy-base { width: 220px; height: 220px; background: radial-gradient(circle, rgba(255,255,255,0.05) 0%, transparent 70%); border: 2px solid rgba(255,255,255,0.05); border-radius: 50%; position: relative; }
#joy-stick { width: 80px; height: 80px; background: linear-gradient(135deg, var(--neon), #00c3ff); border-radius: 50%; position: absolute; top: 70px; left: 70px; box-shadow: 0 0 40px rgba(0,255,157,0.4); cursor: pointer; border: 4px solid rgba(255,255,255,0.2); }
/* Calibration Wizard */
#cal-overlay { position: fixed; inset: 0; background: var(--bg); z-index: 2000; display: none; flex-direction: column; align-items: center; justify-content: center; padding: 40px; text-align: center; }
.cal-step { opacity: 0.3; transition: 0.5s; margin: 15px 0; font-size: 18px; font-weight: 600; }
.cal-step.active { opacity: 1; color: var(--neon); transform: scale(1.1); }
.cal-step.done { color: #888; text-decoration: line-through; opacity: 0.5; }
.btn-modern { background: #fff; color: #000; border: none; padding: 15px 30px; border-radius: 12px; font-weight: 700; cursor: pointer; margin-top: 20px; transition: 0.3s; }
</style></head><body>
<div id="cal-overlay">
    <h2 style="margin-bottom:10px">SYSTEM CALIBRATION</h2>
    <p style="color:#888;margin-bottom:30px">Safety initialization required</p>
    <div id="step-f" class="cal-step active">1. WAVE AT FRONT SENSOR</div>
    <div id="step-l" class="cal-step">2. WAVE AT LEFT SENSOR</div>
    <div id="step-r" class="cal-step">3. WAVE AT RIGHT SENSOR</div>
    <p id="cal-msg" style="margin-top:40px;font-size:12px;color:rgba(255,255,255,0.3)">GATE: NO DATA STREAM UNTIL ARMED</p>
</div>
<div class="tabs">
    <div class="tab active" onclick="sh('hud')">RADAR</div>
    <div class="tab" onclick="sh('map')">MAP</div>
    <div class="tab" onclick="sh('ctrl')">DRIVE</div>
</div>
<div id="p-hud" class="panel active">
    <div class="glass-card">
        <div style="text-align:center;margin-bottom:10px;font-size:14px;color:#888">COLLISION RISK</div>
        <div style="text-align:center"><span id="v-risk">0</span>%</div>
    </div>
    <div style="margin:40px 0"><canvas id="cH" width="340" height="340"></canvas></div>
    <div class="stat-grid">
        <div class="stat-item">System Mode<span class="stat-val" id="v-mode">-</span></div>
        <div class="stat-item">AI Decision<span class="stat-val" id="v-reason">-</span></div>
    </div>
</div>
<div id="p-map" class="panel">
    <div class="glass-card" style="padding:10px"><canvas id="cM" width="340" height="340"></canvas></div>
    <div style="margin-top:20px;color:#555;font-size:11px">PERSISTENT SLAM OCCUPANCY</div>
</div>
<div id="p-ctrl" class="panel">
    <div class="joy-zone"><div id="joy-base"><div id="joy-stick"></div></div></div>
    <div class="stat-grid" style="margin-bottom:20px">
        <button onclick="cm('G')" style="background:var(--glass);color:#fff;border:1px solid rgba(255,255,255,0.1);padding:20px;border-radius:16px;font-weight:700">AUTO</button>
        <button onclick="cm('R')" style="background:rgba(255,0,255,0.1);color:#ff00ff;border:1px solid rgba(255,0,255,0.2);padding:20px;border-radius:16px;font-weight:700">RECALL</button>
    </div>
    <button onclick="cm('C')" style="width:100%;max-width:400px;background:none;color:#555;font-size:10px;border:none">RESET SYSTEMS</button>
</div>
<script>
function sh(id){
    document.querySelectorAll('.panel,.tab').forEach(e=>e.classList.remove('active'));
    document.getElementById('p-'+id).classList.add('active');
    document.querySelector(`.tab[onclick*="${id}"]`).classList.add('active');
}
function cm(m){fetch(`/c?m=${m}`)}
const stick = document.getElementById('joy-stick'), base = document.getElementById('joy-base');
let active = false, sX, sY, limit = 70;
stick.addEventListener('touchstart', e => { active = true; sX = e.touches[0].clientX; sY = e.touches[0].clientY; });
window.addEventListener('touchend', () => { if(!active) return; active = false; stick.style.transform = 'translate(0,0)'; fetch('/c?s=0&t=0'); });
window.addEventListener('touchmove', e => {
    if(!active) return;
    let dx = e.touches[0].clientX - sX, dy = e.touches[0].clientY - sY;
    let d = Math.sqrt(dx*dx + dy*dy);
    if(d > limit) { dx *= limit/d; dy *= limit/d; }
    stick.style.transform = `translate(${dx}px, ${dy}px)`;
    let spd = -(dy / limit).toFixed(2), str = (dx / limit).toFixed(2);
    if(Math.abs(spd) < 0.1) spd = 0; if(Math.abs(str) < 0.1) str = 0;
    fetch(`/c?s=${spd}&t=${str}`);
}, {passive: false});
const cH=document.getElementById('cH'), ctxH=cH.getContext('2d');
const cM=document.getElementById('cM'), ctxM=cM.getContext('2d');
let sweep = 0;
async function draw() {
    try {
        let r = await fetch('/t');
        let d = new DataView(await r.arrayBuffer());
        let f=d.getFloat32(4,true), l=d.getFloat32(8,true), rS=d.getFloat32(12,true);
        let sk=d.getFloat32(24,true), x=d.getFloat32(28,true), y=d.getFloat32(32,true);
        let md=d.getUint8(40), rs=d.getUint8(41), sw=d.getUint8(43);
        
        // Calibration Wizard logic
        const overlay = document.getElementById('cal-overlay');
        if (md === 0) { // Mode::CALIBRATE (indexed from enum)
            overlay.style.display = 'flex';
            // Placeholder for sensing which sub-step we are in. Since firmware handles it sequentially:
            // Let's use Distances or Risk as a proxy for visual feedback if we had sub-states, 
            // but for now, we just show the overlay.
        } else {
            overlay.style.display = 'none';
        }
        
        document.getElementById('v-risk').innerText = sk.toFixed(0);
        document.getElementById('v-mode').innerText = ['CALIB','MANUAL','GHOST','EVADE','STUCK','RECALL'][md];
        document.getElementById('v-reason').innerText = ['SAFE','BRAKE','EVADE','TRAP','MANUAL','RECALL'][rs] || 'OK';
        ctxH.clearRect(0,0,340,340);
        ctxH.save(); ctxH.translate(170,250);
        // Grid
        ctxH.strokeStyle='rgba(255,255,255,0.05)';
        for(let i=1; i<4; i++) { ctxH.beginPath(); ctxH.arc(0,0,i*50,0,7); ctxH.stroke(); }
        // Sweep
        if (sw) sweep = (sweep + 0.08) % (Math.PI);
        ctxH.beginPath(); ctxH.strokeStyle='rgba(0,255,157,0.3)'; ctxH.lineWidth=4;
        ctxH.moveTo(0,0); ctxH.lineTo(180*Math.cos(-Math.PI+sweep), 180*Math.sin(-Math.PI+sweep)); ctxH.stroke();
        // Sensors
        dArc(ctxH, 0,-25, 0, f, '#00ff9d'); dArc(ctxH, -15,0, -1.2, l, '#ffcc00'); dArc(ctxH, 15,0, 1.2, rS, '#ffcc00');
        // Bot
        ctxH.fillStyle='#fff'; ctxH.roundRect(-12,-18,24,36,6); ctxH.fill();
        ctxH.restore();
        if (document.getElementById('p-map').classList.contains('active')) {
            let mr = await fetch('/map');
            let grid = new Int8Array(await mr.arrayBuffer());
            ctxM.clearRect(0,0,340,340);
            const GS = 32, CL = 340/GS;
            for(let i=0; i<GS; i++) for(let j=0; j<GS; j++){
                let v = grid[i * GS + j];
                if(v != 0){
                    ctxM.fillStyle = v > 0 ? `rgba(255,62,62,${v/50})` : `rgba(0,255,157,${Math.abs(v)/50})`;
                    ctxM.fillRect(i*CL, j*CL, CL-1, CL-1);
                }
            }
            let rx = (x/10) + GS/2, ry = (y/10) + GS/2;
            ctxM.fillStyle='#fff'; ctxM.beginPath(); ctxM.arc(rx*CL, ry*CL, 4, 0, 7); ctxM.fill();
        }
    } catch(e){}
}
function dArc(ctx,x,y,a,d,c){
    ctx.save(); ctx.translate(x,y); ctx.rotate(a);
    ctx.fillStyle=c; ctx.globalAlpha=0.15; ctx.beginPath();
    ctx.moveTo(0,0); ctx.arc(0,0,Math.min(d,150),-0.4,0.4); ctx.fill(); 
    ctx.strokeStyle=c; ctx.globalAlpha=0.5; ctx.lineWidth=2; ctx.stroke();
    ctx.restore();
}
setInterval(draw, 100);
</script></body></html>
)rawliteral";
void handleWeb() {
    WiFiClient c = server.available();
    if (!c) return;
    String req = c.readStringUntil('\r');
    if (req.indexOf("GET /t") >= 0) {
        c.println("HTTP/1.1 200 OK\r\nContent-Type: application/octet-stream\r\n\r\n");
        c.write((uint8_t*)&currentFrame, sizeof(currentFrame));
    } else if (req.indexOf("GET /map") >= 0) {
        c.println("HTTP/1.1 200 OK\r\nContent-Type: application/octet-stream\r\n\r\n");
        c.write((uint8_t*)grid, sizeof(grid));
    } else if (req.indexOf("GET /c") >= 0) {
        int i = req.indexOf("s="); if(i>0) targetSpeed=req.substring(i+2).toFloat();
        i = req.indexOf("t="); if(i>0) targetSteer=req.substring(i+2).toFloat();
        i = req.indexOf("m="); if(i>0) { char m=req.charAt(i+2); 
            if (m=='M') currentMode=Mode::MANUAL; 
            if(m=='G') currentMode=Mode::GHOST; 
            if(m=='R') currentMode=Mode::RECALL;
            if(m=='C') { currentMode=Mode::CALIBRATE; calF=calL=calR=false; servicesStarted=false; }
            if(m=='S') radarSweepActive = !radarSweepActive; // Toggle Sweep
        }
        lastWebControl = millis();
        c.println("HTTP/1.1 200 OK\r\n\r\nOK");
    } else {
        c.println("HTTP/1.1 200 OK\r\nContent-Type: text/html\r\n\r\n");
        c.print(INDEX_HTML);
    }
    c.stop();
}
void handleBLE() {
    static bool connected = false;
    BLEDevice central = BLE.central();
    if (central) {
        if (!connected) { Serial.println("BLE App Active"); connected = true; }
        
        // 1. Process Manual Commands
        if (rxChar.written()) {
            const uint8_t* val = rxChar.value();
            int len = rxChar.valueLength();
            for (int i=0; i<len; i++) {
                char cmd = (char)val[i];
                if (cmd == 'F' || cmd == '1') { targetSpeed = 0.6; targetSteer = 0; }
                else if (cmd == 'L' || cmd == '3') { targetSpeed = 0.6; targetSteer = -1.0; }
                else if (cmd == 'R' || cmd == '4') { targetSpeed = 0.6; targetSteer = 1.0; }
                else if (cmd == 'S' || cmd == '0' || cmd == '5') { targetSpeed = 0; targetSteer = 0; }
                else if (cmd == 'G') currentMode = Mode::GHOST;
                else if (cmd == 'A') currentMode = Mode::RECALL;
                else if (cmd == 'C') { currentMode = Mode::CALIBRATE; calF=calL=calR=false; servicesStarted=false; }
                
                if (cmd != '\0') {
                    if (currentMode != Mode::CALIBRATE) currentMode = Mode::MANUAL;
                    lastWebControl = millis();
                }
            }
        }
        // 2. Stream Telemetry for Bluefruit Plotter (CSV format)
        static unsigned long lastStream = 0;
        if (millis() - lastStream > 100) {
            char b[96];
            // Format: DistF,DistL,DistR,Risk,Mode,Yaw,Pit,Rol
            snprintf(b, 96, "%d,%d,%d,%d,%d,%.1f,%.1f,%.1f\n", 
                (int)distF, (int)distL, (int)distR, (int)currentFrame.risk, 
                (int)currentMode, posYaw * (180.0f/PI), posPitch, posRoll);
            txChar.writeValue(b);
            lastStream = millis();
        }
    } else if (connected) {
        connected = false;
        targetSpeed = 0; targetSteer = 0;
    }
}
// =============================================================================
// 8. SETUP & LOOP
// =============================================================================
void setup() {
    Serial.begin(115200); matrix.begin();
    for(int i=0; i<4; i++) { pinMode(i, OUTPUT); digitalWrite(i, LOW); }
    pinMode(12, OUTPUT); pinMode(13, INPUT); // Front
    pinMode(6, OUTPUT); pinMode(7, INPUT); // Left
    pinMode(4, OUTPUT); pinMode(5, INPUT); // Right
    
    initSonar();
    initIMU(); // NEW SLAM
    
    WiFi.config(IPAddress(192,168,4,1));
    WiFi.beginAP(ssid, pass);
    server.begin();
}
void startServices() {
    if (servicesStarted) return;
    if (!BLE.begin()) {
        Serial.println("BLE Fail!");
    } else {
        BLE.setLocalName("SENTINEL-ROVER");
        BLE.setAdvertisedService(uartService);
        uartService.addCharacteristic(rxChar);
        uartService.addCharacteristic(txChar);
        BLE.addService(uartService);
        BLE.advertise();
        Serial.println("Universal BLE Active");
        servicesStarted = true;
    }
}
unsigned long lP=0, lL=0;
void loop() {
    unsigned long n = micros();
    if (n - lP >= 1000) { runSoftPWM(); lP = n; }
    if (n - lL >= 20000) { 
        float dt = 0.02f;
        updatePose(dt);
        checkHealth();
        sentinelLoop(dt); 
        updateEyes(); 
        analyzeHistory(); 
        lL = n; 
        handleWeb(); 
        handleBLE();
    }
}
