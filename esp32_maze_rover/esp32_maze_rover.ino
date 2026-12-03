// =============================================================================
// ESP32 — Maze Rover Controller
//
// UART <-> FPGA (9600 baud, 8N1 via Serial on GPIO 1/3)
// Sensors: BH1750 (I2C light), S12SD (analog UV), Soil Moisture (analog + servo)
// Web dashboard: WiFi AP mode, controls + live sensor data + maze path map
//
// UART Protocol:
//   ESP32 -> FPGA:  0x01=START, 0x02=STOP, 0x03=RETURN
//                   0x04+byte=SET_SPEED_L, 0x05+byte=SET_SPEED_R, 0x06=CAL_DRIVE
//   FPGA -> ESP32:  0xD1=MAZE_DONE, 0xD2=RUNNING, 0xD3=IDLE
//                   0xE0=FORWARD, 0xE1=TURN_R, 0xE2=TURN_L, 0xE3=TURN_180
// =============================================================================

#include <WiFi.h>
#include <WebServer.h>
#include <Wire.h>
#include <BH1750.h>
#include <ESP32Servo.h>

// =============================================================================
// PIN DEFINITIONS
// =============================================================================
#define UV_SENSOR_PIN   34
#define SOIL_SENSOR_PIN 35
#define SERVO_PIN       18

// =============================================================================
// UART COMMAND BYTES
// =============================================================================
#define CMD_START       0x01
#define CMD_STOP        0x02
#define CMD_RETURN      0x03
#define CMD_CAL_SET_L   0x04
#define CMD_CAL_SET_R   0x05
#define CMD_CAL_DRIVE   0x06
#define CMD_TURN_RIGHT  0x07
#define CMD_TURN_LEFT   0x08
#define CMD_TURN_180    0x09

#define STATUS_MAZE_DONE  0xD1
#define STATUS_RUNNING    0xD2
#define STATUS_IDLE       0xD3

#define EVT_FORWARD     0xE0
#define EVT_TURN_RIGHT  0xE1
#define EVT_TURN_LEFT   0xE2
#define EVT_TURN_180    0xE3

// =============================================================================
// WiFi AP Configuration
// =============================================================================
const char* AP_SSID     = "MazeRover";
const char* AP_PASSWORD = "rover1234";

// =============================================================================
// GLOBAL OBJECTS
// =============================================================================
WebServer server(80);
BH1750 lightSensor;
Servo soilServo;

// =============================================================================
// SENSOR DATA
// =============================================================================
float lightLux     = 0.0;
float uvIndex      = 0.0;
int   soilMoisture = 0;
bool  lightRead    = false;
bool  uvRead       = false;
bool  soilRead     = false;

// =============================================================================
// ROVER STATE
// =============================================================================
String roverState    = "IDLE";
bool   mazeCompleted = false;
int    evtCount      = 0;
uint8_t prevMcState  = 8; // Track FPGA motor state for transition detection

// =============================================================================
// CALIBRATION STATE
// =============================================================================
int calSpeedL = 20;
int calSpeedR = 19;

// =============================================================================
// PATH TRACKING
// =============================================================================
#define MAX_PATH_LEN 500
int pathX[MAX_PATH_LEN];
int pathY[MAX_PATH_LEN];
int pathTurn[MAX_PATH_LEN]; // 0=forward, 1=right, -1=left, 2=turn_180
int pathLen = 0;
int curX = 0, curY = 0;
int heading = 0; // 0=North, 1=East, 2=South, 3=West

// =============================================================================
// SERVO POSITIONS
// =============================================================================
#define SERVO_UP    60
#define SERVO_DOWN  150

// Non-blocking soil reading state machine
enum SoilPhase { SOIL_IDLE, SOIL_LOWERING, SOIL_RAISING };
SoilPhase soilPhase = SOIL_IDLE;
unsigned long soilTimer = 0;

// GPIO-level fallback for MAZE_DONE detection
// When FPGA maze_done is active, it holds TX line (GPIO 3) LOW
unsigned long gpioLowSince = 0;
bool gpioWasLow = false;

// =============================================================================
// PATH TRACKING FUNCTIONS
// =============================================================================
void handleForwardEvent() {
    // Advance position in current heading direction
    switch (heading) {
        case 0: curY--; break; // North = -Y (up on screen)
        case 1: curX++; break; // East  = +X (right)
        case 2: curY++; break; // South = +Y (down)
        case 3: curX--; break; // West  = -X (left)
    }
    if (pathLen < MAX_PATH_LEN) {
        pathX[pathLen] = curX;
        pathY[pathLen] = curY;
        pathTurn[pathLen] = 0;
        pathLen++;
    }
}

void handleTurnEvent(int dir) {
    if (pathLen > 0) pathTurn[pathLen - 1] = dir;
    if (dir == 2) {
        heading = (heading + 2) % 4;
    } else {
        heading = (heading + dir + 4) % 4;
    }
}

void resetPath() {
    pathLen = 0;
    curX = 0; curY = 0;
    heading = 0;
    pathX[0] = 0; pathY[0] = 0;
    pathTurn[0] = 0;
    pathLen = 1;
    prevMcState = 8;
}

// =============================================================================
// SETUP
// =============================================================================
void setup() {
    // Pullup on RX to stabilize idle state against USB chip contention
    pinMode(3, INPUT_PULLUP);

    // Larger RX buffer to catch more heartbeat bytes
    Serial.setRxBufferSize(1024);

    // UART to FPGA at 9600 baud on GPIO 1 (TX) and GPIO 3 (RX)
    Serial.begin(9600);

    // Flush any boot garbage from the buffer
    delay(100);
    while (Serial.available()) Serial.read();

    // I2C + BH1750
    Wire.begin();
    lightSensor.begin(BH1750::CONTINUOUS_HIGH_RES_MODE);

    // Servo
    soilServo.attach(SERVO_PIN);
    soilServo.write(SERVO_UP);

    // ADC
    analogReadResolution(12);
    analogSetAttenuation(ADC_11db);

    // WiFi AP
    WiFi.softAP(AP_SSID, AP_PASSWORD);

    // Web server routes
    server.on("/",          HTTP_GET,  handleRoot);
    server.on("/data",      HTTP_GET,  handleData);
    server.on("/cmd",       HTTP_POST, handleCommand);
    server.on("/readlight", HTTP_POST, handleReadLight);
    server.on("/readuv",    HTTP_POST, handleReadUV);
    server.on("/readsoil",  HTTP_POST, handleReadSoil);
    server.on("/calibrate", HTTP_POST, handleCalibrate);
    server.on("/path",      HTTP_GET,  handlePath);
    server.on("/clearpath", HTTP_POST, handleClearPath);
    server.onNotFound(handleNotFound);
    server.begin();
}

// =============================================================================
// MAIN LOOP
// =============================================================================
void loop() {
    server.handleClient();
    checkFPGAMessages();
    runSoilStateMachine();
    delay(5);
}

// =============================================================================
// CHECK UART FROM FPGA
// =============================================================================
void checkFPGAMessages() {
    // Method 1: Standard UART byte reception
    while (Serial.available()) {
        uint8_t b = Serial.read();

        // Detailed motor state byte: 0xB0 | mc_state (new FPGA heartbeat)
        if ((b & 0xF0) == 0xB0) {
            uint8_t mc = b & 0x0F;
            if (mc == 9)      { roverState = "MAZE_DONE"; mazeCompleted = true; }
            else if (mc == 8) { roverState = "IDLE"; }
            else {
                roverState = "RUNNING";
                mazeCompleted = false;
                lightRead = false; uvRead = false; soilRead = false;
            }
            // Detect state transitions for path tracking
            if (mc != prevMcState) {
                // S_FORWARD (0) entered = forward step
                if (mc == 0) { handleForwardEvent(); evtCount++; }
                // S_RESUME (7) entered from a turn state = turn completed
                if (mc == 7) {
                    if (prevMcState == 3)      { handleTurnEvent(1);  evtCount++; }
                    else if (prevMcState == 4) { handleTurnEvent(-1); evtCount++; }
                    else if (prevMcState == 5) { handleTurnEvent(2);  evtCount++; }
                }
                prevMcState = mc;
            }
        }
        // Legacy coarse status bytes (old FPGA bitstream fallback)
        else if (b == STATUS_MAZE_DONE) {
            roverState = "MAZE_DONE"; mazeCompleted = true;
        }
        else if (b == STATUS_RUNNING) {
            roverState = "RUNNING"; mazeCompleted = false;
            lightRead = false; uvRead = false; soilRead = false;
        }
        else if (b == STATUS_IDLE) {
            roverState = "IDLE";
        }
        // Event bytes (debug counter only — path tracked via 0xBx state)
        else if (b == EVT_FORWARD || b == EVT_TURN_RIGHT ||
                 b == EVT_TURN_LEFT || b == EVT_TURN_180) {
            evtCount++;
        }
        // All other bytes silently discarded
    }

    // Method 2: GPIO-level fallback for MAZE_DONE
    // When FPGA maze_done is active, it forces TX line LOW continuously.
    // Detect sustained LOW on GPIO 3 for >20ms = maze completed.
    // This works even if UART byte reception is completely broken.
    if (digitalRead(3) == LOW) {
        if (!gpioWasLow) {
            gpioLowSince = millis();
            gpioWasLow = true;
        } else if (millis() - gpioLowSince > 20) {
            // Sustained LOW for >20ms — FPGA is signaling maze_done
            if (roverState != "MAZE_DONE") {
                roverState    = "MAZE_DONE";
                mazeCompleted = true;
            }
        }
    } else {
        gpioWasLow = false;
    }
}

// =============================================================================
// INDIVIDUAL SENSOR READ HANDLERS
// =============================================================================
void handleReadLight() {
    lightLux = lightSensor.readLightLevel();
    lightRead = true;
    String json = "{\"light\":" + String(lightLux, 1) + "}";
    server.send(200, "application/json", json);
}

void handleReadUV() {
    int uvRaw = analogRead(UV_SENSOR_PIN);
    float uvVoltage = uvRaw * (3.3 / 4095.0);
    uvIndex = uvVoltage / 0.1;
    uvRead = true;
    String json = "{\"uvIndex\":" + String(uvIndex, 2) + "}";
    server.send(200, "application/json", json);
}

void handleReadSoil() {
    if (soilPhase != SOIL_IDLE) {
        server.send(409, "application/json", "{\"error\":\"Soil reading in progress\"}");
        return;
    }
    // Start non-blocking soil sequence
    soilServo.write(SERVO_DOWN);
    soilTimer = millis();
    soilPhase = SOIL_LOWERING;
    server.send(200, "application/json", "{\"status\":\"reading\"}");
}

void runSoilStateMachine() {
    switch (soilPhase) {
        case SOIL_IDLE:
            break;
        case SOIL_LOWERING:
            if (millis() - soilTimer >= 3000) {
                int soilRaw = analogRead(SOIL_SENSOR_PIN);
                soilMoisture = map(soilRaw, 4095, 0, 0, 100);
                soilMoisture = constrain(soilMoisture, 0, 100);
                soilServo.write(SERVO_UP);
                soilTimer = millis();
                soilPhase = SOIL_RAISING;
            }
            break;
        case SOIL_RAISING:
            if (millis() - soilTimer >= 1000) {
                soilRead = true;
                soilPhase = SOIL_IDLE;
            }
            break;
    }
}

// =============================================================================
// HTTP: COMMAND HANDLER
// =============================================================================
void handleCommand() {
    if (!server.hasArg("cmd")) {
        server.send(400, "application/json", "{\"error\":\"Missing cmd\"}");
        return;
    }
    String cmd = server.arg("cmd");

    if (cmd == "start") {
        Serial.write(CMD_START);
        roverState    = "RUNNING";
        mazeCompleted = false;
        lightRead = false; uvRead = false; soilRead = false;
        evtCount = 0;
        resetPath();
        server.send(200, "application/json", "{\"status\":\"ok\",\"action\":\"start\"}");
    }
    else if (cmd == "stop") {
        Serial.write(CMD_STOP);
        roverState = "IDLE";
        server.send(200, "application/json", "{\"status\":\"ok\",\"action\":\"stop\"}");
    }
    else if (cmd == "return") {
        Serial.write(CMD_RETURN);
        roverState    = "RETURNING";
        mazeCompleted = false;
        server.send(200, "application/json", "{\"status\":\"ok\",\"action\":\"return\"}");
    }
    else if (cmd == "turn_right") {
        Serial.write(CMD_TURN_RIGHT);
        server.send(200, "application/json", "{\"status\":\"ok\",\"action\":\"turn_right\"}");
    }
    else if (cmd == "turn_left") {
        Serial.write(CMD_TURN_LEFT);
        server.send(200, "application/json", "{\"status\":\"ok\",\"action\":\"turn_left\"}");
    }
    else if (cmd == "turn_180") {
        Serial.write(CMD_TURN_180);
        server.send(200, "application/json", "{\"status\":\"ok\",\"action\":\"turn_180\"}");
    }
    else {
        server.send(400, "application/json", "{\"error\":\"Unknown command\"}");
    }
}

// =============================================================================
// HTTP: CALIBRATION HANDLER
// =============================================================================
void handleCalibrate() {
    if (server.hasArg("speedL")) calSpeedL = constrain(server.arg("speedL").toInt(), 0, 63);
    if (server.hasArg("speedR")) calSpeedR = constrain(server.arg("speedR").toInt(), 0, 63);

    String action = server.arg("action");
    if (action == "set" || action == "test") {
        // Send speed values to FPGA (2-byte sequences)
        Serial.write(CMD_CAL_SET_L);
        Serial.write((uint8_t)calSpeedL);
        delay(2);  // Small delay between UART commands
        Serial.write(CMD_CAL_SET_R);
        Serial.write((uint8_t)calSpeedR);

        if (action == "test") {
            delay(2);
            Serial.write(CMD_CAL_DRIVE);  // Start 3-second test drive
        }
    }

    String json = "{\"status\":\"ok\",\"speedL\":" + String(calSpeedL) + ",\"speedR\":" + String(calSpeedR) + "}";
    server.send(200, "application/json", json);
}

// =============================================================================
// HTTP: PATH DATA
// =============================================================================
void handlePath() {
    String json = "{\"heading\":" + String(heading);
    json += ",\"curX\":" + String(curX);
    json += ",\"curY\":" + String(curY);
    json += ",\"path\":[";
    for (int i = 0; i < pathLen; i++) {
        if (i > 0) json += ",";
        json += "[" + String(pathX[i]) + "," + String(pathY[i]) + "," + String(pathTurn[i]) + "]";
    }
    json += "]}";
    server.send(200, "application/json", json);
}

// =============================================================================
// HTTP: CLEAR PATH
// =============================================================================
void handleClearPath() {
    pathLen = 0;
    curX = 0; curY = 0;
    heading = 0;
    server.send(200, "application/json", "{\"status\":\"ok\"}");
}

// =============================================================================
// HTTP: SENSOR DATA
// =============================================================================
void handleData() {
    String json = "{";
    json += "\"roverState\":\"" + roverState + "\",";
    json += "\"mazeCompleted\":" + String(mazeCompleted ? "true" : "false") + ",";
    json += "\"lightRead\":" + String(lightRead ? "true" : "false") + ",";
    json += "\"uvRead\":" + String(uvRead ? "true" : "false") + ",";
    json += "\"soilRead\":" + String(soilRead ? "true" : "false") + ",";
    json += "\"soilBusy\":" + String(soilPhase != SOIL_IDLE ? "true" : "false") + ",";
    json += "\"light\":" + String(lightLux, 1) + ",";
    json += "\"uvIndex\":" + String(uvIndex, 2) + ",";
    json += "\"soilMoisture\":" + String(soilMoisture) + ",";
    json += "\"calSpeedL\":" + String(calSpeedL) + ",";
    json += "\"calSpeedR\":" + String(calSpeedR) + ",";
    json += "\"pathLen\":" + String(pathLen) + ",";
    json += "\"evtCount\":" + String(evtCount);
    json += "}";
    server.send(200, "application/json", json);
}

// =============================================================================
// HTTP: 404
// =============================================================================
void handleNotFound() {
    server.send(404, "text/plain", "Not Found");
}

// =============================================================================
// HTTP: DASHBOARD PAGE
// =============================================================================
void handleRoot() {
    String html = R"rawliteral(
<!DOCTYPE html>
<html lang="en">
<head>
    <meta charset="UTF-8">
    <meta name="viewport" content="width=device-width, initial-scale=1.0">
    <title>Maze Rover Dashboard</title>
    <style>
        * { margin: 0; padding: 0; box-sizing: border-box; }
        body {
            font-family: 'Segoe UI', system-ui, -apple-system, sans-serif;
            background: linear-gradient(135deg, #0f0c29, #302b63, #24243e);
            color: #e0e0e0;
            min-height: 100vh;
            padding: 20px;
        }
        .container { max-width: 700px; margin: 0 auto; }
        h1 {
            text-align: center; font-size: 2em; margin-bottom: 10px;
            background: linear-gradient(90deg, #00d2ff, #3a7bd5);
            -webkit-background-clip: text; -webkit-text-fill-color: transparent;
            background-clip: text;
        }
        .subtitle { text-align: center; color: #888; margin-bottom: 30px; font-size: 0.9em; }

        .card {
            background: rgba(255,255,255,0.05); backdrop-filter: blur(10px);
            border: 1px solid rgba(255,255,255,0.1); border-radius: 16px;
            padding: 24px; margin-bottom: 20px;
        }
        .status-row {
            display: flex; justify-content: space-between;
            align-items: center; margin-bottom: 12px;
        }
        .status-row:last-child { margin-bottom: 0; }
        .status-label { color: #aaa; font-size: 0.95em; }
        .status-value {
            font-weight: 600; font-size: 1.1em;
            padding: 4px 14px; border-radius: 20px;
        }
        .state-IDLE       { background: #555; color: #ccc; }
        .state-RUNNING    { background: #1b5e20; color: #69f0ae; }
        .state-MAZE_DONE  { background: #e65100; color: #ffcc80; }
        .state-RETURNING  { background: #0d47a1; color: #82b1ff; }

        .maze-badge {
            display: inline-block; padding: 6px 18px;
            border-radius: 20px; font-weight: 600; font-size: 0.95em;
        }
        .maze-yes { background: #00c853; color: #000; animation: pulse 1.5s infinite; }
        .maze-no  { background: #424242; color: #999; }
        @keyframes pulse {
            0%, 100% { box-shadow: 0 0 0 0 rgba(0,200,83,0.4); }
            50%      { box-shadow: 0 0 0 12px rgba(0,200,83,0); }
        }

        .controls { display: flex; gap: 12px; margin-bottom: 20px; }
        .btn {
            flex: 1; padding: 14px; border: none; border-radius: 12px;
            font-size: 1em; font-weight: 600; cursor: pointer;
            transition: transform 0.15s, box-shadow 0.15s; color: #fff;
        }
        .btn:hover { transform: translateY(-2px); box-shadow: 0 6px 20px rgba(0,0,0,0.3); }
        .btn:active { transform: translateY(0); }
        .btn-start  { background: linear-gradient(135deg, #00c853, #00e676); color: #000; }
        .btn-stop   { background: linear-gradient(135deg, #d32f2f, #ff5252); }
        .btn-return { background: linear-gradient(135deg, #1565c0, #42a5f5); }
        .btn:disabled { opacity: 0.4; cursor: not-allowed; transform: none; }
        .btn-turn { background: linear-gradient(135deg, #6a1b9a, #9c27b0); }

        /* Maze Map */
        .maze-title {
            font-size: 1.1em; font-weight: 600; margin-bottom: 16px; color: #ddd;
            text-align: center;
        }
        .canvas-wrap { text-align: center; }
        #mazeCanvas {
            width: 100%; max-width: 400px; border-radius: 10px;
            border: 1px solid rgba(255,255,255,0.1);
        }
        .maze-stats {
            display: flex; justify-content: center; gap: 20px;
            margin-top: 12px; color: #aaa; font-size: 0.85em; flex-wrap: wrap;
        }
        .maze-stats span { font-weight: 600; color: #00d2ff; }
        .maze-controls { margin-top: 12px; text-align: center; }
        .btn-clear {
            padding: 8px 20px; border: none; border-radius: 8px;
            background: rgba(255,255,255,0.08); color: #888;
            font-weight: 600; cursor: pointer; font-size: 0.85em;
            transition: all 0.15s;
        }
        .btn-clear:hover { background: rgba(255,82,82,0.25); color: #ff5252; transform: translateY(-1px); }

        /* Calibration Panel */
        .cal-header {
            display: flex; justify-content: space-between; align-items: center;
            cursor: pointer; font-size: 1.05em; font-weight: 600;
            color: #ddd; user-select: none;
        }
        .cal-header:hover { color: #fff; }
        .cal-body { padding-top: 16px; }
        .cal-row {
            display: flex; align-items: center; gap: 12px; margin: 10px 0;
        }
        .cal-row label { flex: 0 0 95px; color: #aaa; font-size: 0.9em; }
        .cal-row input[type=range] {
            flex: 1; -webkit-appearance: none; appearance: none;
            height: 6px; background: #333; border-radius: 3px; outline: none;
        }
        .cal-row input[type=range]::-webkit-slider-thumb {
            -webkit-appearance: none; appearance: none;
            width: 18px; height: 18px; border-radius: 50%;
            background: #7c4dff; cursor: pointer;
            box-shadow: 0 0 6px rgba(124,77,255,0.5);
        }
        .cal-val {
            flex: 0 0 32px; text-align: center; font-weight: 700;
            font-size: 1.15em; color: #7c4dff;
        }
        .cal-btns { display: flex; gap: 12px; margin-top: 16px; }
        .btn-cal {
            flex: 1; padding: 12px; border: none; border-radius: 10px;
            font-size: 0.9em; font-weight: 600; cursor: pointer; color: #fff;
            transition: transform 0.15s, box-shadow 0.15s;
        }
        .btn-cal:hover { transform: translateY(-2px); box-shadow: 0 4px 15px rgba(0,0,0,0.3); }
        .btn-cal:disabled { opacity: 0.4; cursor: not-allowed; transform: none; }
        .btn-cal-set  { background: linear-gradient(135deg, #7c4dff, #651fff); }
        .btn-cal-test { background: linear-gradient(135deg, #ff6f00, #ffa000); }
        .cal-status {
            margin-top: 12px; font-size: 0.85em; text-align: center;
            min-height: 1.4em; transition: color 0.3s;
        }
        .cal-note {
            margin-top: 8px; font-size: 0.78em; color: #666;
            text-align: center; font-style: italic;
        }

        /* Sensors */
        .sensors-grid {
            display: grid; grid-template-columns: 1fr 1fr 1fr;
            gap: 12px; margin-bottom: 20px;
        }
        .sensor-card {
            background: rgba(255,255,255,0.05);
            border: 1px solid rgba(255,255,255,0.08);
            border-radius: 14px; padding: 20px 16px; text-align: center;
        }
        .sensor-icon { font-size: 2em; margin-bottom: 8px; }
        .sensor-value { font-size: 1.8em; font-weight: 700; margin-bottom: 4px; }
        .sensor-unit { color: #888; font-size: 0.85em; }
        .sensor-label { color: #aaa; font-size: 0.8em; margin-top: 6px; }

        .btn-sensor {
            display: block; width: 100%; margin-top: 10px;
            padding: 8px 12px; border: none; border-radius: 8px;
            font-size: 0.85em; font-weight: 600; cursor: pointer;
            background: linear-gradient(135deg, #7c4dff, #651fff);
            color: #fff; transition: transform 0.15s, opacity 0.15s;
        }
        .btn-sensor:hover { transform: translateY(-1px); opacity: 0.9; }
        .btn-sensor:active { transform: translateY(0); }
        .btn-sensor:disabled { opacity: 0.4; cursor: not-allowed; transform: none; }
        .btn-sensor.reading {
            background: linear-gradient(135deg, #ff6f00, #ffa000);
            animation: blink 0.8s infinite;
        }
        @keyframes blink {
            0%, 100% { opacity: 1; }
            50% { opacity: 0.5; }
        }

        .footer { text-align: center; color: #555; font-size: 0.8em; margin-top: 20px; }
        @media (max-width: 500px) {
            .sensors-grid { grid-template-columns: 1fr; }
            .controls { flex-direction: column; }
            .cal-btns { flex-direction: column; }
        }
    </style>
</head>
<body>
    <div class="container">
        <h1>&#x1F916; Maze Rover</h1>
        <p class="subtitle">FPGA + ESP32 Autonomous Maze Solver</p>

        <!-- Status Card -->
        <div class="card">
            <div class="status-row">
                <span class="status-label">Rover State</span>
                <span id="roverState" class="status-value state-IDLE">IDLE</span>
            </div>
            <div class="status-row">
                <span class="status-label">Maze Status</span>
                <span id="mazeBadge" class="maze-badge maze-no">Not Completed</span>
            </div>
        </div>

        <!-- Controls -->
        <div class="controls">
            <button class="btn btn-start" id="btnStart" onclick="sendCmd('start')">&#x25B6; Start</button>
            <button class="btn btn-stop" id="btnStop" onclick="sendCmd('stop')">&#x23F9; Stop</button>
            <button class="btn btn-return" id="btnReturn" onclick="sendCmd('return')" disabled>&#x21A9; Return</button>
        </div>

        <!-- Manual Turn Controls -->
        <div class="controls">
            <button class="btn btn-turn" id="btnTurnLeft" onclick="sendCmd('turn_left')">&#x21B0; Left 90</button>
            <button class="btn btn-turn" id="btnTurn180" onclick="sendCmd('turn_180')">&#x1F504; 180&#xB0;</button>
            <button class="btn btn-turn" id="btnTurnRight" onclick="sendCmd('turn_right')">&#x21B1; Right 90</button>
        </div>

        <!-- Maze Path Map -->
        <div class="card">
            <div class="maze-title">&#x1F5FA; Maze Path Map</div>
            <div class="canvas-wrap">
                <canvas id="mazeCanvas" width="400" height="400"></canvas>
            </div>
            <div class="maze-stats">
                <div>Steps: <span id="pathSteps">0</span></div>
                <div>Position: <span id="pathPos">(0,0)</span></div>
                <div>Events: <span id="pathEvents">0</span></div>
            </div>
            <div class="maze-controls">
                <button class="btn-clear" onclick="clearPath()">&#x1F5D1; Clear Path</button>
            </div>
        </div>

        <!-- Motor Calibration (Collapsible) -->
        <div class="card">
            <div class="cal-header" onclick="toggleCal()">
                <span>&#x2699; Motor Calibration</span>
                <span id="calArrow">&#x25BC;</span>
            </div>
            <div id="calBody" class="cal-body" style="display:none;">
                <div class="cal-row">
                    <label>Left Speed</label>
                    <input type="range" id="sliderL" min="5" max="40" value="20" oninput="updateSlider('L')">
                    <span id="valL" class="cal-val">20</span>
                </div>
                <div class="cal-row">
                    <label>Right Speed</label>
                    <input type="range" id="sliderR" min="5" max="40" value="19" oninput="updateSlider('R')">
                    <span id="valR" class="cal-val">19</span>
                </div>
                <div class="cal-btns">
                    <button class="btn-cal btn-cal-set" onclick="calibrate('set')">&#x1F4D0; Set Speeds</button>
                    <button class="btn-cal btn-cal-test" id="btnCalTest" onclick="calibrate('test')">&#x1F697; Test Drive (3s)</button>
                </div>
                <div id="calStatus" class="cal-status"></div>
                <div class="cal-note">Stop the rover before test driving. Note the best L/R values for hardcoding.</div>
            </div>
        </div>

        <!-- Sensors -->
        <div class="sensors-grid">
            <div class="sensor-card">
                <div class="sensor-icon">&#x2600;</div>
                <div class="sensor-value" id="lightVal">--</div>
                <div class="sensor-unit">lux</div>
                <div class="sensor-label">Light (BH1750)</div>
                <button class="btn-sensor" id="btnLight" onclick="readSensor('light')">&#x1F4D6; Read Light</button>
            </div>
            <div class="sensor-card">
                <div class="sensor-icon">&#x1F31E;</div>
                <div class="sensor-value" id="uvVal">--</div>
                <div class="sensor-unit">UV Index</div>
                <div class="sensor-label">UV (S12SD)</div>
                <button class="btn-sensor" id="btnUV" onclick="readSensor('uv')">&#x1F4D6; Read UV</button>
            </div>
            <div class="sensor-card">
                <div class="sensor-icon">&#x1F4A7;</div>
                <div class="sensor-value" id="soilVal">--</div>
                <div class="sensor-unit">%</div>
                <div class="sensor-label">Soil Moisture</div>
                <button class="btn-sensor" id="btnSoil" onclick="readSensor('soil')">&#x1F4D6; Read Soil</button>
            </div>
        </div>

        <p class="footer">Auto-refreshes every 1s &bull; WiFi: MazeRover</p>
    </div>

    <script>
        // =====================================================================
        // MAZE PATH DATA
        // =====================================================================
        var mazeData = { path: [], heading: 0, curX: 0, curY: 0 };

        // =====================================================================
        // ROVER COMMANDS
        // =====================================================================
        function sendCmd(cmd) {
            fetch('/cmd', {
                method: 'POST',
                headers: {'Content-Type': 'application/x-www-form-urlencoded'},
                body: 'cmd=' + cmd
            })
            .then(r => r.json())
            .then(d => {
                fetchData();
                if (cmd === 'start') {
                    mazeData = { path: [[0,0,0]], heading: 0, curX: 0, curY: 0 };
                    fetchPath();
                }
            })
            .catch(e => console.error('CMD error:', e));
        }

        // =====================================================================
        // SENSOR READING
        // =====================================================================
        function readSensor(type) {
            let url, btnId, valId;
            if (type === 'light') { url = '/readlight'; btnId = 'btnLight'; valId = 'lightVal'; }
            else if (type === 'uv') { url = '/readuv'; btnId = 'btnUV'; valId = 'uvVal'; }
            else if (type === 'soil') { url = '/readsoil'; btnId = 'btnSoil'; valId = 'soilVal'; }

            const btn = document.getElementById(btnId);
            btn.disabled = true;
            btn.classList.add('reading');
            btn.textContent = '\u23F3 Reading...';

            fetch(url, { method: 'POST' })
            .then(r => r.json())
            .then(d => {
                if (type === 'light' && d.light !== undefined) {
                    document.getElementById(valId).textContent = d.light.toFixed(1);
                } else if (type === 'uv' && d.uvIndex !== undefined) {
                    document.getElementById(valId).textContent = d.uvIndex.toFixed(1);
                } else if (type === 'soil') {
                    btn.textContent = '\u23F3 Lowering servo...';
                    setTimeout(pollSoil, 4500);
                    return;
                }
                btn.disabled = false;
                btn.classList.remove('reading');
                btn.textContent = '\u2713 Done! Read Again';
                setTimeout(() => { btn.textContent = '\u{1F4D6} Read ' + capitalize(type); }, 3000);
            })
            .catch(e => {
                console.error('Sensor error:', e);
                btn.disabled = false;
                btn.classList.remove('reading');
                btn.textContent = '\u274C Error! Retry';
            });
        }

        function pollSoil() {
            fetch('/data').then(r => r.json()).then(d => {
                const btn = document.getElementById('btnSoil');
                if (d.soilRead) {
                    document.getElementById('soilVal').textContent = d.soilMoisture;
                    btn.disabled = false;
                    btn.classList.remove('reading');
                    btn.textContent = '\u2713 Done! Read Again';
                    setTimeout(() => { btn.textContent = '\u{1F4D6} Read Soil'; }, 3000);
                } else if (d.soilBusy) {
                    btn.textContent = '\u23F3 Measuring...';
                    setTimeout(pollSoil, 1000);
                } else {
                    btn.disabled = false;
                    btn.classList.remove('reading');
                    btn.textContent = '\u{1F4D6} Read Soil';
                }
            });
        }

        function capitalize(s) { return s.charAt(0).toUpperCase() + s.slice(1); }

        // =====================================================================
        // DATA POLLING
        // =====================================================================
        function fetchData() {
            fetch('/data')
            .then(r => r.json())
            .then(d => {
                const stateEl = document.getElementById('roverState');
                stateEl.textContent = d.roverState;
                stateEl.className = 'status-value state-' + d.roverState;

                const badge = document.getElementById('mazeBadge');
                if (d.mazeCompleted) {
                    badge.textContent = '\u2713 Maze Completed';
                    badge.className = 'maze-badge maze-yes';
                } else {
                    badge.textContent = 'Not Completed';
                    badge.className = 'maze-badge maze-no';
                }

                document.getElementById('btnReturn').disabled = !d.mazeCompleted;

                // Disable manual turns unless IDLE
                var isIdle = d.roverState === 'IDLE';
                document.getElementById('btnTurnLeft').disabled = !isIdle;
                document.getElementById('btnTurn180').disabled = !isIdle;
                document.getElementById('btnTurnRight').disabled = !isIdle;

                // Update event counter for map debugging
                if (d.evtCount !== undefined) document.getElementById('pathEvents').textContent = d.evtCount;

                // Disable test drive unless IDLE
                const calTest = document.getElementById('btnCalTest');
                if (calTest) calTest.disabled = (d.roverState !== 'IDLE');

                if (d.lightRead) document.getElementById('lightVal').textContent = d.light.toFixed(1);
                if (d.uvRead) document.getElementById('uvVal').textContent = d.uvIndex.toFixed(1);
                if (d.soilRead) document.getElementById('soilVal').textContent = d.soilMoisture;
            })
            .catch(e => console.error('Data fetch error:', e));
        }

        // =====================================================================
        // PATH FETCHING
        // =====================================================================
        function fetchPath() {
            fetch('/path')
            .then(r => r.json())
            .then(d => { mazeData = d; })
            .catch(e => console.error('Path error:', e));
        }

        function clearPath() {
            fetch('/clearpath', { method: 'POST' })
            .then(() => { mazeData = { path: [], heading: 0, curX: 0, curY: 0 }; })
            .catch(e => console.error('Clear error:', e));
        }

        // =====================================================================
        // CALIBRATION
        // =====================================================================
        function toggleCal() {
            const body = document.getElementById('calBody');
            const arrow = document.getElementById('calArrow');
            if (body.style.display === 'none') {
                body.style.display = 'block';
                arrow.innerHTML = '&#x25B2;';
            } else {
                body.style.display = 'none';
                arrow.innerHTML = '&#x25BC;';
            }
        }

        function updateSlider(side) {
            document.getElementById('val' + side).textContent =
                document.getElementById('slider' + side).value;
        }

        function calibrate(action) {
            const sL = document.getElementById('sliderL').value;
            const sR = document.getElementById('sliderR').value;
            const st = document.getElementById('calStatus');
            st.style.color = '#ffa000';
            st.textContent = action === 'test' ? '\u{1F697} Test driving...' : '\u{1F4D0} Setting speeds...';

            fetch('/calibrate', {
                method: 'POST',
                headers: {'Content-Type': 'application/x-www-form-urlencoded'},
                body: 'speedL=' + sL + '&speedR=' + sR + '&action=' + action
            })
            .then(r => r.json())
            .then(d => {
                st.style.color = '#69f0ae';
                if (action === 'test') {
                    st.textContent = '\u{1F697} Test drive started! L=' + sL + ' R=' + sR;
                    setTimeout(() => {
                        st.textContent = '\u2713 Test complete. Observe drift and adjust.';
                    }, 3500);
                } else {
                    st.textContent = '\u2713 Speeds set: L=' + sL + ' R=' + sR;
                }
            })
            .catch(e => {
                st.style.color = '#ff5252';
                st.textContent = '\u274C Error: ' + e;
            });
        }

        // =====================================================================
        // MAZE MAP CANVAS DRAWING
        // =====================================================================
        function drawMaze() {
            const canvas = document.getElementById('mazeCanvas');
            const ctx = canvas.getContext('2d');
            const W = canvas.width, H = canvas.height;

            // Background
            ctx.fillStyle = '#0d1117';
            ctx.fillRect(0, 0, W, H);

            const path = mazeData.path;
            if (!path || path.length === 0) {
                ctx.fillStyle = '#444';
                ctx.font = '14px "Segoe UI", sans-serif';
                ctx.textAlign = 'center';
                ctx.textBaseline = 'middle';
                ctx.fillText('No path data yet. Start the rover!', W / 2, H / 2);
                document.getElementById('pathSteps').textContent = '0';
                document.getElementById('pathPos').textContent = '(0,0)';
                return;
            }

            // Diagnostic: warn if no events received
            if (path.length <= 1) {
                var evts = parseInt(document.getElementById('pathEvents').textContent) || 0;
                if (evts === 0) {
                    ctx.fillStyle = '#ffd600';
                    ctx.font = 'bold 12px "Segoe UI", sans-serif';
                    ctx.textAlign = 'center';
                    ctx.fillText('Events: 0 — Re-program FPGA with latest RTL', W / 2, 20);
                }
            }

            // Find bounds of all path points
            let mnX = 0, mxX = 0, mnY = 0, mxY = 0;
            for (let i = 0; i < path.length; i++) {
                if (path[i][0] < mnX) mnX = path[i][0];
                if (path[i][0] > mxX) mxX = path[i][0];
                if (path[i][1] < mnY) mnY = path[i][1];
                if (path[i][1] > mxY) mxY = path[i][1];
            }
            // Include current position
            if (mazeData.curX < mnX) mnX = mazeData.curX;
            if (mazeData.curX > mxX) mxX = mazeData.curX;
            if (mazeData.curY < mnY) mnY = mazeData.curY;
            if (mazeData.curY > mxY) mxY = mazeData.curY;

            // Add padding around bounds
            const pad = 2;
            mnX -= pad; mxX += pad; mnY -= pad; mxY += pad;
            const cols = mxX - mnX + 1;
            const rows = mxY - mnY + 1;
            const cs = Math.min(W / cols, H / rows); // cell size

            const ox = (W - cols * cs) / 2;
            const oy = (H - rows * cs) / 2;

            // Convert grid coords to screen coords (center of cell)
            function sx(gx) { return ox + (gx - mnX) * cs + cs / 2; }
            function sy(gy) { return oy + (gy - mnY) * cs + cs / 2; }

            // Draw grid lines
            ctx.strokeStyle = 'rgba(255,255,255,0.04)';
            ctx.lineWidth = 0.5;
            for (let r = 0; r <= rows; r++) {
                ctx.beginPath();
                ctx.moveTo(ox, oy + r * cs);
                ctx.lineTo(ox + cols * cs, oy + r * cs);
                ctx.stroke();
            }
            for (let c = 0; c <= cols; c++) {
                ctx.beginPath();
                ctx.moveTo(ox + c * cs, oy);
                ctx.lineTo(ox + c * cs, oy + rows * cs);
                ctx.stroke();
            }

            // Draw visited cells (gradient teal -> blue)
            for (let i = 0; i < path.length; i++) {
                const ratio = path.length > 1 ? i / (path.length - 1) : 0;
                const cr = Math.round(0 + ratio * 58);
                const cg = Math.round(210 - ratio * 88);
                const cb = Math.round(255 - ratio * 42);
                ctx.fillStyle = 'rgba(' + cr + ',' + cg + ',' + cb + ',0.4)';
                ctx.fillRect(sx(path[i][0]) - cs / 2 + 1, sy(path[i][1]) - cs / 2 + 1,
                             cs - 2, cs - 2);
            }

            // Draw path line with glow effect
            if (path.length > 1) {
                ctx.save();
                ctx.strokeStyle = '#00d2ff';
                ctx.lineWidth = Math.max(3, cs * 0.12);
                ctx.shadowColor = '#00d2ff';
                ctx.shadowBlur = 14;
                ctx.lineJoin = 'round';
                ctx.lineCap = 'round';
                ctx.beginPath();
                ctx.moveTo(sx(path[0][0]), sy(path[0][1]));
                for (let i = 1; i < path.length; i++) {
                    ctx.lineTo(sx(path[i][0]), sy(path[i][1]));
                }
                ctx.stroke();
                ctx.restore();
            }

            // Draw start marker (gold circle with "S")
            var startSx = sx(path[0][0]), startSy = sy(path[0][1]);
            ctx.fillStyle = '#ffd600';
            ctx.beginPath();
            ctx.arc(startSx, startSy, Math.max(5, cs * 0.22), 0, Math.PI * 2);
            ctx.fill();
            ctx.fillStyle = '#000';
            ctx.font = 'bold ' + Math.max(9, cs * 0.28) + 'px sans-serif';
            ctx.textAlign = 'center';
            ctx.textBaseline = 'middle';
            ctx.fillText('S', startSx, startSy);

            // Draw turn markers (R=right, L=left, U=180)
            var turnLabels = {1:'R', '-1':'L', 2:'U'};
            var turnColors = {1:'#ff9800', '-1':'#4caf50', 2:'#f44336'};
            for (var ti = 0; ti < path.length; ti++) {
                var tt = path[ti][2] || 0;
                if (tt !== 0) {
                    var tpx = sx(path[ti][0]), tpy = sy(path[ti][1]);
                    var tr = Math.max(6, cs * 0.18);
                    ctx.fillStyle = turnColors[tt] || '#fff';
                    ctx.beginPath();
                    ctx.arc(tpx, tpy, tr, 0, Math.PI * 2);
                    ctx.fill();
                    ctx.fillStyle = '#fff';
                    ctx.font = 'bold ' + Math.max(7, cs * 0.2) + 'px sans-serif';
                    ctx.textAlign = 'center';
                    ctx.textBaseline = 'middle';
                    ctx.fillText(turnLabels[tt] || '?', tpx, tpy);
                }
            }

            // Draw current position
            var curSx = sx(mazeData.curX), curSy = sy(mazeData.curY);
            var isRunning = document.getElementById('roverState').textContent === 'RUNNING';
            if (isRunning) {
                var t = Date.now() / 300;
                var pulseR = Math.max(5, cs * 0.22) * (1 + 0.2 * Math.sin(t));
                ctx.save();
                ctx.fillStyle = 'rgba(0,230,118,' + (0.6 + 0.35 * Math.sin(t)) + ')';
                ctx.shadowColor = '#00e676';
                ctx.shadowBlur = 12;
                ctx.beginPath();
                ctx.arc(curSx, curSy, pulseR, 0, Math.PI * 2);
                ctx.fill();
                ctx.restore();
            } else if (path.length > 1) {
                // Red stop marker when not running
                ctx.save();
                ctx.fillStyle = '#ff1744';
                ctx.shadowColor = '#ff1744';
                ctx.shadowBlur = 10;
                ctx.beginPath();
                ctx.arc(curSx, curSy, Math.max(6, cs * 0.22), 0, Math.PI * 2);
                ctx.fill();
                ctx.restore();
                ctx.fillStyle = '#fff';
                ctx.font = 'bold ' + Math.max(7, cs * 0.18) + 'px sans-serif';
                ctx.textAlign = 'center';
                ctx.textBaseline = 'middle';
                ctx.fillText('X', curSx, curSy);
            } else {
                var t = Date.now() / 300;
                var pulseR = Math.max(5, cs * 0.22) * (1 + 0.15 * Math.sin(t));
                ctx.save();
                ctx.fillStyle = 'rgba(0,230,118,' + (0.6 + 0.3 * Math.sin(t)) + ')';
                ctx.shadowColor = '#00e676';
                ctx.shadowBlur = 10;
                ctx.beginPath();
                ctx.arc(curSx, curSy, pulseR, 0, Math.PI * 2);
                ctx.fill();
                ctx.restore();
            }

            // Update stats display
            document.getElementById('pathSteps').textContent = path.length;
            document.getElementById('pathPos').textContent = '(' + mazeData.curX + ',' + mazeData.curY + ')';
        }

        // Animate canvas (pulsing current position)
        function animateMaze() {
            drawMaze();
            requestAnimationFrame(animateMaze);
        }

        // =====================================================================
        // STARTUP
        // =====================================================================
        setInterval(fetchData, 1000);
        setInterval(fetchPath, 1500);
        fetchData();
        fetchPath();
        requestAnimationFrame(animateMaze);
    </script>
</body>
</html>
)rawliteral";

    server.send(200, "text/html", html);
}
